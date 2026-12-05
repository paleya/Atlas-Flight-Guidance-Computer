#include "serial.h"
#include "runtime.h"
#include "usart.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

enum { RX_CAP = 1024 };
typedef struct {
    uint8_t data[RX_CAP];
    volatile uint16_t head, tail;
    volatile uint32_t lost;
} Ring;
static Ring rx[PORT_COUNT];
static uint32_t gnss_rx_us[RX_CAP];
static uint32_t command_rx_ms[2][RX_CAP];
static uint8_t incoming[PORT_USB], uart_tx[PORT_USB][LINE_CAPACITY], usb_tx[LINE_CAPACITY];
static UART_HandleTypeDef *const uart[PORT_USB] = {
    [PORT_GNSS] = &huart1, [PORT_RADIO] = &huart3, [PORT_CAMERA] = &huart4};
static volatile bool restart[PORT_USB];
static volatile bool transmitting[PORT_USB];
static uint32_t transmit_at[PORT_USB], transmit_failures[PORT_USB];
static volatile bool gnss_tx_completed;
static volatile uint32_t gnss_tx_us;

static void push(Port port, uint8_t byte) {
    Ring *r = &rx[port];
    uint16_t next = (r->head + 1) % RX_CAP;
    if (next == r->tail) {
        r->lost++;
        return;
    }
    r->data[r->head] = byte;
    if (port==PORT_GNSS) gnss_rx_us[r->head]=__HAL_TIM_GET_COUNTER(&htim2);
    if (port==PORT_RADIO || port==PORT_USB)
        command_rx_ms[port==PORT_USB][r->head]=HAL_GetTick();
    __DMB();
    r->head = next;
}
static bool pop(Port port, uint8_t *b, uint32_t *received_ms) {
    if ((unsigned)port >= PORT_COUNT || !b) return false;
    /* CDC reset also updates tail from the USB IRQ. Keep the byte, timestamp
     * and tail commit indivisible with respect to that reset. */
    taskENTER_CRITICAL();
    Ring *r = &rx[port];
    if (r->tail == r->head) {
        taskEXIT_CRITICAL();
        return false;
    }
    __DMB();
    *b = r->data[r->tail];
    if (received_ms) *received_ms=command_rx_ms[port==PORT_USB][r->tail];
    __DMB();
    r->tail = (r->tail + 1) % RX_CAP;
    taskEXIT_CRITICAL();
    return true;
}
bool serial_pop(Port port, uint8_t *b) { return pop(port,b,NULL); }
bool serial_pop_timed(Port port, uint8_t *b, uint32_t *received_ms) {
    if ((port!=PORT_RADIO && port!=PORT_USB) || !received_ms) return false;
    return pop(port,b,received_ms);
}
bool serial_gnss_pop(uint8_t *b, uint32_t *received_us) {
    if (!b || !received_us) return false;
    Ring *r=&rx[PORT_GNSS];
    if (r->tail==r->head) return false;
    __DMB();
    *b=r->data[r->tail]; *received_us=gnss_rx_us[r->tail];
    __DMB();
    r->tail=(r->tail+1)%RX_CAP;
    return true;
}
bool serial_gnss_tx_completed(uint32_t *sent_us) {
    if (!sent_us) return false;
    taskENTER_CRITICAL();
    bool completed = gnss_tx_completed;
    if (completed) *sent_us = gnss_tx_us;
    taskEXIT_CRITICAL();
    return completed;
}
uint32_t serial_drops(Port p) {
    return (unsigned)p < PORT_COUNT ? rx[p].lost : 0;
}
uint32_t serial_tx_failures(Port p) {
    return (unsigned)p < PORT_USB ? transmit_failures[p] : 0;
}
void serial_usb_rx(const uint8_t *data, size_t length) {
    if (!data) return;
    for (size_t i = 0; i < length; i++) {
        push(PORT_USB, data[i]);
    }
}
void serial_usb_reset(void) {
    /* Called by CDC lifetime callbacks, with USB IRQ ownership. Discard old
     * host commands and advance the loss epoch so link.c drops partial frames. */
    rx[PORT_USB].tail=rx[PORT_USB].head;
    __DMB();
    rx[PORT_USB].lost++;
}
static void arm(Port p) {
    restart[p] = HAL_UART_Receive_IT(uart[p], &incoming[p], 1) != HAL_OK;
}
void serial_begin(void) {
    if (!ATLAS_GROUND) {
        MX_UART4_Init();
        arm(PORT_GNSS);
        arm(PORT_CAMERA);
    }
    arm(PORT_RADIO);
}
void serial_rearm(void) {
    USB_Device_PollVBUS();
    for (unsigned p = PORT_GNSS; p < PORT_USB; p++) {
        /* A maximum packet takes <167 ms at the slowest configured UART.
         * A missing completion interrupt must not wedge this port forever.
         * Abort only TX: reception and the other UARTs remain operational. */
        taskENTER_CRITICAL();
        if (transmitting[p] && uart[p]->gState == HAL_UART_STATE_READY)
            transmitting[p] = false;
        if (transmitting[p] && (uint32_t)(HAL_GetTick() - transmit_at[p]) >= 500) {
            HAL_UART_AbortTransmit(uart[p]);
            transmitting[p] = false;
            transmit_failures[p]++;
        }
        taskEXIT_CRITICAL();
        if (restart[p]) {
            taskENTER_CRITICAL();
            if (restart[p]) {
                HAL_UART_AbortReceive(uart[p]);
                arm((Port)p);
            }
            taskEXIT_CRITICAL();
        }
    }
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *u) {
    if (u != &huart1 && u != &huart3 && u != &huart4) return;
    Port p = u == &huart4 ? PORT_CAMERA : u == &huart1 ? PORT_GNSS : PORT_RADIO;
    push(p, incoming[p]);
    arm(p);
}
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *u) {
    if (u == &huart1 && transmitting[PORT_GNSS]) {
        gnss_tx_us = __HAL_TIM_GET_COUNTER(&htim2);
        gnss_tx_completed = true;
    }
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *u) {
    if (u != &huart1 && u != &huart3 && u != &huart4) return;
    Port p = u == &huart4 ? PORT_CAMERA : u == &huart1 ? PORT_GNSS : PORT_RADIO;
    rx[p].lost++;
    restart[p] = true;
}
static bool writable(Port port) {
    if (port != PORT_USB) {
        return uart[port]->gState == HAL_UART_STATE_READY;
    }
    USBD_CDC_HandleTypeDef *cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && cdc && !cdc->TxState;
}

bool serial_writable(Port port) {
    if ((unsigned)port >= PORT_COUNT) return false;
    taskENTER_CRITICAL();
    bool available = writable(port);
    taskEXIT_CRITICAL();
    return available;
}

bool serial_write(Port port, const uint8_t *data, size_t length) {
    if ((unsigned)port >= PORT_COUNT || !data || !length || length > LINE_CAPACITY) {
        return false;
    }
    bool sent = false;
    /* USB reset can dispose of the CDC state between checking and submitting. */
    taskENTER_CRITICAL();
    if (writable(port)) {
        if (port == PORT_USB) {
            memcpy(usb_tx, data, length);
            sent = CDC_Transmit_FS(usb_tx, (uint16_t)length) == USBD_OK;
        } else {
            memcpy(uart_tx[port], data, length);
            sent = HAL_UART_Transmit_IT(uart[port], uart_tx[port], (uint16_t)length) == HAL_OK;
            if (sent) {
                if (port == PORT_GNSS) gnss_tx_completed = false;
                transmitting[port] = true;
                transmit_at[port] = HAL_GetTick();
            }
        }
    }
    taskEXIT_CRITICAL();
    return sent;
}

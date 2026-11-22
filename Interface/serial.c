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
static uint8_t incoming[PORT_USB], uart_tx[PORT_USB][LINE_CAPACITY], usb_tx[LINE_CAPACITY];
static UART_HandleTypeDef *const uart[PORT_USB] = {
    [PORT_GNSS] = &huart1, [PORT_RADIO] = &huart3, [PORT_CAMERA] = &huart4};
static volatile bool restart[PORT_USB];

static void push(Port port, uint8_t byte) {
    Ring *r = &rx[port];
    uint16_t next = (r->head + 1) % RX_CAP;
    if (next == r->tail) {
        r->lost++;
        return;
    }
    r->data[r->head] = byte;
    if (port==PORT_GNSS) gnss_rx_us[r->head]=__HAL_TIM_GET_COUNTER(&htim2);
    __DMB();
    r->head = next;
}
bool serial_pop(Port port, uint8_t *b) {
    Ring *r = &rx[port];
    if (r->tail == r->head) {
        return false;
    }
    __DMB();
    *b = r->data[r->tail];
    __DMB();
    r->tail = (r->tail + 1) % RX_CAP;
    return true;
}
bool serial_gnss_pop(uint8_t *b, uint32_t *received_us) {
    Ring *r=&rx[PORT_GNSS];
    if (r->tail==r->head) return false;
    __DMB();
    *b=r->data[r->tail]; *received_us=gnss_rx_us[r->tail];
    __DMB();
    r->tail=(r->tail+1)%RX_CAP;
    return true;
}
uint32_t serial_drops(Port p) {
    return rx[p].lost;
}
void serial_usb_rx(const uint8_t *data, size_t length) {
    for (size_t i = 0; i < length; i++) {
        push(PORT_USB, data[i]);
    }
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
    Port p = u == &huart4 ? PORT_CAMERA : u == &huart1 ? PORT_GNSS : PORT_RADIO;
    push(p, incoming[p]);
    arm(p);
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *u) {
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
    taskENTER_CRITICAL();
    bool available = writable(port);
    taskEXIT_CRITICAL();
    return available;
}

bool serial_write(Port port, const uint8_t *data, size_t length) {
    if (!length || length > LINE_CAPACITY) {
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
        }
    }
    taskEXIT_CRITICAL();
    return sent;
}

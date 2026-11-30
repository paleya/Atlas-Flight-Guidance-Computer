/* Drive the production USB lifetime through the board's PA9 input. */
#include "main.h"
#include "usb_device.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "serial.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "USB line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
USBD_DescriptorsTypeDef FS_Desc;
USBD_ClassTypeDef USBD_CDC;
static bool powered, lose_power, prepared, registered, attached, irq_enabled, requested_disconnect;
static unsigned inits, starts, deinits;

void serial_usb_reset(void) {}
void serial_usb_rx(const uint8_t *data, size_t len) { (void)data; (void)len; }
uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *handle, uint8_t *buffer, uint32_t length) {
    CHECK(handle == &hUsbDeviceFS && buffer);
    (void)length;
    return USBD_OK;
}
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *handle, uint8_t *buffer) {
    CHECK(handle == &hUsbDeviceFS && buffer);
    return USBD_OK;
}
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *handle) {
    CHECK(handle == &hUsbDeviceFS);
    return USBD_OK;
}
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *handle) {
    CHECK(handle == &hUsbDeviceFS);
    return USBD_OK;
}
GPIO_PinState HAL_GPIO_ReadPin(const GPIO_TypeDef *port, uint16_t pin) {
    CHECK(port == GPIOA && pin == GPIO_PIN_9);
    return powered ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
void HAL_NVIC_DisableIRQ(IRQn_Type irq) {
    CHECK(irq == OTG_FS_IRQn && irq_enabled);
    irq_enabled = false;
}
USBD_StatusTypeDef USBD_Init(USBD_HandleTypeDef *handle, USBD_DescriptorsTypeDef *desc, uint8_t id) {
    CHECK(handle == &hUsbDeviceFS && desc == &FS_Desc && id == DEVICE_FS && powered && !prepared);
    CHECK(handle->NumClasses == 0);
    prepared = irq_enabled = true;
    inits++;
    if (lose_power) powered = false;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_RegisterClass(USBD_HandleTypeDef *handle, USBD_ClassTypeDef *cdc) {
    CHECK(handle == &hUsbDeviceFS && cdc == &USBD_CDC && prepared);
    handle->NumClasses++;
    return USBD_OK;
}
uint8_t USBD_CDC_RegisterInterface(USBD_HandleTypeDef *handle, USBD_CDC_ItfTypeDef *fops) {
    CHECK(handle == &hUsbDeviceFS && fops == &USBD_Interface_fops_FS && prepared);
    registered = true;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_Start(USBD_HandleTypeDef *handle) {
    CHECK(handle == &hUsbDeviceFS && registered && powered && !attached);
    starts++;
    attached = true;
    return USBD_OK;
}
USBD_StatusTypeDef USBD_DeInit(USBD_HandleTypeDef *handle) {
    CHECK(handle == &hUsbDeviceFS && (!powered || requested_disconnect) && registered && !irq_enabled);
    deinits++;
    prepared = registered = attached = false;
    return USBD_OK;
}
void Error_Handler(void) { abort(); }
static void line_coding(void) {
    USBD_CDC_ItfTypeDef *cdc = &USBD_Interface_fops_FS;
    const uint8_t defaults[] = {0x00, 0xc2, 0x01, 0x00, 0, 0, 8};
    uint8_t requested[] = {0x80, 0x25, 0, 0, 0, 0, 8};
    uint8_t observed[sizeof defaults] = {0};

    CHECK(cdc->Init() == USBD_OK);
    CHECK(cdc->Control(CDC_GET_LINE_CODING, observed, sizeof observed) == USBD_OK);
    CHECK(!memcmp(observed, defaults, sizeof observed));
    CHECK(cdc->Control(CDC_SET_LINE_CODING, requested, sizeof requested) == USBD_OK);
    CHECK(cdc->Control(CDC_SET_LINE_CODING, observed, sizeof observed - 1) == USBD_FAIL);
    CHECK(cdc->Control(CDC_GET_LINE_CODING, observed, sizeof observed) == USBD_OK);
    CHECK(!memcmp(observed, requested, sizeof observed));

    CHECK(cdc->DeInit() == USBD_OK && cdc->Init() == USBD_OK);
    CHECK(cdc->Control(CDC_GET_LINE_CODING, observed, sizeof observed) == USBD_OK);
    CHECK(!memcmp(observed, defaults, sizeof observed));
}
int main(void) {
    USB_Device_PollVBUS();
    CHECK(inits == 0 && starts == 0 && deinits == 0);
    powered = lose_power = true;
    USB_Device_PollVBUS();
    CHECK(!attached && !prepared && inits == 1 && starts == 0 && deinits == 1);
    lose_power = false;
    for (unsigned i = 1; i <= 2; i++) {
        powered = true;
        USB_Device_PollVBUS();
        USB_Device_PollVBUS();
        CHECK(attached && inits == i+1 && starts == i);
        powered = false;
        USB_Device_PollVBUS();
        USB_Device_PollVBUS();
        CHECK(!attached && !prepared && deinits == i+1);
    }
    puts("VBUS absent at boot, removed during initialization, attached, detached and reattached passed.");
    powered = true;
    USB_Device_PollVBUS();
    requested_disconnect = true;
    USB_Device_Disconnect();
    USB_Device_Disconnect();
    CHECK(!attached && !prepared && deinits == 4);
    requested_disconnect = false;
    USB_Device_PollVBUS();
    CHECK(attached && inits == 5 && starts == 4);
    line_coding();
    puts("CDC line coding defaults, round trip, bad length, and reinitialization passed.");
    return 0;
}

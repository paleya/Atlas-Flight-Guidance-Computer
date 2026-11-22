/* Drive the production USB lifetime through the board's PA9 input. */
#include "main.h"
#include "usb_device.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "USB line %d: %s\n", __LINE__, #x); exit(1); } } while (0)
USBD_DescriptorsTypeDef FS_Desc;
USBD_ClassTypeDef USBD_CDC;
USBD_CDC_ItfTypeDef USBD_Interface_fops_FS;
static bool powered, lose_power, prepared, registered, attached, irq_enabled;
static unsigned inits, starts, deinits;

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
    CHECK(handle == &hUsbDeviceFS && !powered && registered && !irq_enabled);
    deinits++;
    prepared = registered = attached = false;
    return USBD_OK;
}
void Error_Handler(void) { abort(); }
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
    return 0;
}

#include "dfu.h"
#include "stm32h7xx.h"
#include "usb_device.h"
#include "cmsis_os2.h"

/* The linker reserves a cache line in AXI SRAM outside .data, .bss and the heap.
 * The two complementary words allow startup to reject a partial request. */
extern volatile uint32_t atlas_dfu_marker[2];
#define DFU_MAGIC UINT32_C(0x41544446)

void dfu_request(void) {
    USB_Device_Disconnect();
    osDelay(100); /* At 1 kHz, leave the pull-up off for 100 ms before ROM attaches. */
    __disable_irq();
    atlas_dfu_marker[1] = ~DFU_MAGIC;
    atlas_dfu_marker[0] = DFU_MAGIC;
    if (SCB->CCR & SCB_CCR_DC_Msk)
        SCB_CleanDCache_by_Addr(atlas_dfu_marker, sizeof atlas_dfu_marker);
    NVIC_SystemReset(); /* Includes a DSB before SYSRESETREQ. */
}

bool dfu_take_request(void) {
    /* PINRSTF and the domain reset flags can accompany a software reset.
     * Normal startup records and clears RSR. Leave those diagnostics intact. */
    const uint32_t causes = RCC_RSR_SFTRSTF | RCC_RSR_PORRSTF | RCC_RSR_BORRSTF |
                            RCC_RSR_IWDG1RSTF | RCC_RSR_WWDG1RSTF | RCC_RSR_LPWRRSTF;
    bool requested = (RCC->RSR & causes) == RCC_RSR_SFTRSTF &&
                     atlas_dfu_marker[0] == DFU_MAGIC && atlas_dfu_marker[1] == ~DFU_MAGIC;
    atlas_dfu_marker[0] = 0;
    atlas_dfu_marker[1] = 0;
    __DSB();
    return requested;
}

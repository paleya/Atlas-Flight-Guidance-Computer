#include "memory_card.h"
#include "ff.h"
#include "diskio.h"
#include <string.h>

enum { SECTORS = 2048 };
static unsigned char sectors[SECTORS][512];
bool test_card_inserted = true, test_card_fail_sync;
int test_card_writes_before_failure = -1;
DSTATUS disk_initialize(BYTE drv) {
    return drv || !test_card_inserted ? STA_NOINIT : 0;
}
DSTATUS disk_status(BYTE drv) {
    return disk_initialize(drv);
}
DRESULT disk_read(BYTE drv, BYTE *out, DWORD sector, UINT n) {
    if (drv || !test_card_inserted || sector >= SECTORS || n > SECTORS - sector) {
        return RES_ERROR;
    }
    memcpy(out, sectors[sector], n * 512);
    return RES_OK;
}
DRESULT disk_write(BYTE drv, const BYTE *data, DWORD sector, UINT n) {
    if (drv || !test_card_inserted || sector >= SECTORS || n > SECTORS - sector ||
        test_card_writes_before_failure == 0) {
        return RES_ERROR;
    }
    if (test_card_writes_before_failure > 0) test_card_writes_before_failure--;
    memcpy(sectors[sector], data, n * 512);
    return RES_OK;
}
DRESULT disk_ioctl(BYTE drv, BYTE cmd, void *arg) {
    (void)arg;
    return !drv && test_card_inserted && cmd == CTRL_SYNC && !test_card_fail_sync ? RES_OK : RES_ERROR;
}
void test_card_format(void) {
    memset(sectors, 0, sizeof sectors);
    test_card_inserted = true;
    test_card_fail_sync = false;
    test_card_writes_before_failure = -1;
    unsigned char *b = sectors[0];
    b[0] = 0xeb;
    b[1] = 0x3c;
    b[2] = 0x90;
    memcpy(b + 3, "ATLASTST", 8);
    b[11] = 0;
    b[12] = 2;
    b[13] = 1;
    b[14] = 1;
    b[16] = 1;
    b[17] = 64;
    b[19] = 0;
    b[20] = 8;
    b[21] = 0xf8;
    b[22] = 6;
    b[38] = 0x29;
    memcpy(b + 54, "FAT12   ", 8);
    b[510] = 0x55;
    b[511] = 0xaa;
    sectors[1][0] = 0xf8;
    sectors[1][1] = 0xff;
    sectors[1][2] = 0xff;
}

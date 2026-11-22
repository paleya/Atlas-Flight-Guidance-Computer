/* Exercise the real FatFs code on a removable, fault-injectable FAT12 volume. */
#include "journal.h"
#include "diskio.h"
#include "record.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            fprintf(stderr, "line %d: %s\n", __LINE__, #x);                                        \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)
enum { SECTORS = 2048 };
static unsigned char sectors[SECTORS][512];
static bool inserted = true, fail_sync;
DSTATUS disk_initialize(BYTE drv) {
    return drv || !inserted ? STA_NOINIT : 0;
}
DSTATUS disk_status(BYTE drv) {
    return disk_initialize(drv);
}
DRESULT disk_read(BYTE drv, BYTE *out, DWORD sector, UINT n) {
    if (drv || !inserted || sector >= SECTORS || n > SECTORS - sector) {
        return RES_ERROR;
    }
    memcpy(out, sectors[sector], n * 512);
    return RES_OK;
}
DRESULT disk_write(BYTE drv, const BYTE *data, DWORD sector, UINT n) {
    if (drv || !inserted || sector >= SECTORS || n > SECTORS - sector) {
        return RES_ERROR;
    }
    memcpy(sectors[sector], data, n * 512);
    return RES_OK;
}
DRESULT disk_ioctl(BYTE drv, BYTE cmd, void *arg) {
    (void)arg;
    return !drv && inserted && cmd == CTRL_SYNC && !fail_sync ? RES_OK : RES_ERROR;
}
static void format_test_card(void) {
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
static void contains(const char *path, const char *expected) {
    FIL f;
    char buf[400];
    UINT n = 0;
    FRESULT opened = f_open(&f, path, FA_READ);
    if (opened != FR_OK) {
        fprintf(stderr, "%s FatFs result %d\n", path, opened);
    }
    CHECK(opened == FR_OK);
    CHECK(f_read(&f, buf, sizeof buf - 1, &n) == FR_OK);
    buf[n] = 0;
    CHECK(strstr(buf, expected) != NULL);
    CHECK(f_close(&f) == FR_OK);
}
static void make_row(char *line, size_t capacity, unsigned seq) {
    snprintf(line, capacity, "%u,%u,,calibration,device,device_id=2 result=0", seq, seq * 2);
}
static void check_segment(const char *path, unsigned first, unsigned count) {
    FIL file;
    UINT got;
    char expected[100], actual[100];
    CHECK(f_open(&file, path, FA_READ) == FR_OK);
    CHECK(f_read(&file, actual, strlen(CSV_HEADER), &got) == FR_OK);
    CHECK(got == strlen(CSV_HEADER) && !memcmp(actual, CSV_HEADER, got));
    for (unsigned i = first; i < first + count; i++) {
        make_row(expected, sizeof expected, i);
        strcat(expected, "\r\n");
        CHECK(f_read(&file, actual, strlen(expected), &got) == FR_OK);
        CHECK(got == strlen(expected) && !memcmp(actual, expected, got));
    }
    CHECK(f_eof(&file));
    CHECK(f_close(&file) == FR_OK);
}
static void size_rollover(void) {
    Journal mirror = {0};
    char line[100];
    CHECK(journal_open(&mirror, true) == JOURNAL_READY);
    for (unsigned i = 1; i <= 250; i++) {
        make_row(line, sizeof line, i);
        CHECK(journal_append(&mirror, line));
        if (i == 125) {
            CHECK(journal_sync(&mirror) == JOURNAL_FLUSHED);
            CHECK(mirror.synced_rows == 125 && mirror.synced_sequence == 125);
        }
    }
    CHECK(journal_sync(&mirror) == JOURNAL_NEXT_FILE);
    CHECK(!mirror.opened && mirror.batch_rows == 125 && mirror.synced_rows == 125);
    CHECK(journal_open(&mirror, true) == JOURNAL_READY);
    CHECK(mirror.file_number == 1 && mirror.synced_rows == 0 && mirror.batch_rows == 125);
    CHECK(journal_sync(&mirror) == JOURNAL_FLUSHED);
    CHECK(mirror.synced_rows == 125 && mirror.synced_sequence == 250);
    journal_detach(&mirror);
    FATFS readback;
    CHECK(f_mount(&readback, "0:", 1) == FR_OK);
    check_segment("0:G0000000.CSV", 1, 125);
    check_segment("0:G0000001.CSV", 126, 125);
    CHECK(f_mount(NULL, "0:", 0) == FR_OK);
}
void test_lifecycle(void);
int main(int argc, char **argv) {
    format_test_card();
    if (argc == 2 && !strcmp(argv[1], "lifecycle")) {
        test_lifecycle();
        return 0;
    }
    Journal first = {0}, second = {0};
    CHECK(journal_open(&first, false) == JOURNAL_READY);
    CHECK(journal_append(&first, "1,3,,calibration,boot,schema=1 role=0"));
    CHECK(journal_sync(&first) == JOURNAL_FLUSHED);
    CHECK(first.synced_sequence == 1 && first.synced_rows == 1 && first.batch_rows == 0);
    journal_detach(&first);
    CHECK(journal_open(&second, false) == JOURNAL_READY);
    contains("0:A0000000.CSV", "schema=1 role=0");
    CHECK(journal_append(&second, "2,80,,calibration,device,device_id=2 result=0"));
    CHECK(!journal_close(&second) && second.opened);
    fail_sync = true;
    CHECK(journal_sync(&second) == JOURNAL_WRITE_ERROR);
    CHECK(second.used > 0 && second.batch_rows == 1);
    CHECK(second.synced_sequence == 0 && second.synced_rows == 0 && second.synced_bytes == strlen(CSV_HEADER));
    journal_detach(&second);
    inserted = false;
    CHECK(journal_open(&second, false) == JOURNAL_IO_ERROR);
    inserted = true;
    fail_sync = false;
    CHECK(journal_open(&second, false) == JOURNAL_READY);
    CHECK(journal_sync(&second) == JOURNAL_FLUSHED);
    CHECK(!second.used && !second.batch_rows && second.synced_sequence == 2 && second.synced_rows == 1);
    CHECK(journal_append(&second, "3,32000,,landed,phase,previous=4 current=5"));
    CHECK(journal_sync(&second) == JOURNAL_FLUSHED && journal_close(&second) && !second.opened);
    journal_detach(&second);
    FATFS readback;
    CHECK(f_mount(&readback, "0:", 1) == FR_OK);
    contains("0:A0000002.CSV", "device_id=2 result=0");
    contains("0:A0000002.CSV", "3,32000,,landed,phase,previous=4 current=5");
    contains("0:A0000000.CSV", "schema=1 role=0");
    journal_detach(&second);
    size_rollover();
    puts("FatFs boot, confirmed rows, removal, sync recovery and size rollover passed.");
    return 0;
}

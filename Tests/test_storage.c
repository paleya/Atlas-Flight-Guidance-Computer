/* Exercise the real FatFs code on a removable, fault-injectable FAT12 volume. */
#include "journal.h"
#include "memory_card.h"
#include "record.h"
#include "diskio.h"
#include "storage.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
_Static_assert(sizeof(LONG) == 4 && sizeof(DWORD) == 4, "FatFs needs 32-bit disk fields");

#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            fprintf(stderr, "line %d: %s\n", __LINE__, #x);                                        \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)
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
void test_outage_status(void);
void test_runtime_resilience(void);
static void occupied_names(void) {
    test_card_format();
    Journal journal = {0};
    CHECK(journal_open(&journal, false) == JOURNAL_READY);
    CHECK(journal_append(&journal, "7,3,,calibration,boot,schema=1 role=0"));
    CHECK(journal_sync(&journal) == JOURNAL_FLUSHED && journal_close(&journal));
    CHECK(f_mkdir("0:A0000001.CSV") == FR_OK);
    DWORD root_sector = journal.volume.dirbase;
    journal_detach(&journal);

    /* Set the first root entry read-only, as a laptop can do between boots. */
    BYTE sector[512];
    CHECK(disk_read(0, sector, root_sector, 1) == RES_OK);
    CHECK(!memcmp(sector, "A0000000CSV", 11));
    sector[11] |= AM_RDO;
    CHECK(disk_write(0, sector, root_sector, 1) == RES_OK);
    Journal reboot = {0};
    CHECK(journal_open(&reboot, false) == JOURNAL_READY && reboot.file_number == 2);
    CHECK(journal_close(&reboot));
    FILINFO info;
    CHECK(f_stat("0:A0000000.CSV", &info) == FR_OK && (info.fattrib & AM_RDO));
    CHECK(f_stat("0:A0000001.CSV", &info) == FR_OK && (info.fattrib & AM_DIR));
    contains("0:A0000000.CSV", "7,3,,calibration,boot,schema=1 role=0");
    journal_detach(&reboot);
}

static void full_directory(void) {
    test_card_format();
    FATFS volume;
    CHECK(f_mount(&volume, "0:", 1) == FR_OK);
    for (unsigned i = 0; i < volume.n_rootdir; i++) {
        char path[16];
        FIL file;
        snprintf(path, sizeof path, "0:X%07u.CSV", i);
        CHECK(f_open(&file, path, FA_WRITE | FA_CREATE_NEW) == FR_OK);
        CHECK(f_close(&file) == FR_OK);
    }
    CHECK(f_mount(NULL, "0:", 0) == FR_OK);
    Journal journal = {0};
    CHECK(journal_open(&journal, true) == JOURNAL_IO_ERROR);
    CHECK(!journal.opened && journal.next_file == 0);
    journal_detach(&journal);
    test_card_format();
    CHECK(journal_open(&journal, true) == JOURNAL_READY && journal.file_number == 0);
    CHECK(journal_close(&journal));
    journal_detach(&journal);
}

static void full_data_area(void) {
    test_card_format();
    FATFS volume;
    FIL filler;
    const char sector[512] = {0};
    UINT written;
    CHECK(f_mount(&volume, "0:", 1) == FR_OK);
    CHECK(f_open(&filler, "0:FILL.BIN", FA_WRITE | FA_CREATE_NEW) == FR_OK);
    do {
        CHECK(f_write(&filler, sector, sizeof sector, &written) == FR_OK);
    } while (written == sizeof sector);
    CHECK(f_size(&filler) > 0 && f_close(&filler) == FR_OK);
    CHECK(f_mount(NULL, "0:", 0) == FR_OK);

    Journal journal = {0};
    char line[100];
    make_row(line, sizeof line, 1);
    CHECK(journal_append(&journal, line));
    for (unsigned retry = 0; retry < 65; retry++) {
        CHECK(journal_open(&journal, false) == JOURNAL_IO_ERROR);
        journal_detach(&journal);
    }

    /* Free data clusters while retaining the directory entry. Retries must
       not consume all the directory slots the recorder needs to recover. */
    CHECK(f_mount(&volume, "0:", 1) == FR_OK);
    CHECK(f_open(&filler, "0:FILL.BIN", FA_WRITE) == FR_OK);
    CHECK(f_truncate(&filler) == FR_OK && f_close(&filler) == FR_OK);
    CHECK(f_mount(NULL, "0:", 0) == FR_OK);

    CHECK(journal_open(&journal, false) == JOURNAL_READY && journal.file_number == 0);
    CHECK(journal_sync(&journal) == JOURNAL_FLUSHED && journal_close(&journal));
    check_segment("0:A0000000.CSV", 1, 1);
    journal_detach(&journal);
}

static void write_failures(void) {
    /* Fail each driver write in turn until one full real FatFs sync succeeds. */
    for (int budget = 0; budget < 100; budget++) {
        test_card_format();
        Journal journal = {0};
        CHECK(journal_open(&journal, false) == JOURNAL_READY);
        for (unsigned i = 1; i <= 50; i++) {
            char line[100];
            make_row(line, sizeof line, i);
            CHECK(journal_append(&journal, line));
        }
        size_t bytes = journal.used;
        test_card_writes_before_failure = budget;
        JournalFlush result = journal_sync(&journal);
        test_card_writes_before_failure = -1;
        if (result == JOURNAL_FLUSHED) {
            CHECK(budget > 0 && journal.synced_rows == 50);
            CHECK(journal_close(&journal));
            check_segment("0:A0000000.CSV", 1, 50);
            journal_detach(&journal);
            return;
        }
        CHECK(result == JOURNAL_WRITE_ERROR && journal.batch_rows == 50 && journal.used == bytes);
        CHECK(journal.synced_rows == 0 && journal.synced_bytes == strlen(CSV_HEADER));
        journal_detach(&journal);
        CHECK(journal_open(&journal, false) == JOURNAL_READY && journal.file_number == 1);
        CHECK(journal_sync(&journal) == JOURNAL_FLUSHED && journal_close(&journal));
        check_segment("0:A0000001.CSV", 1, 50);
        journal_detach(&journal);
    }
    CHECK(0);
}

static void interrupted_boots(void) {
    /* Model reset after each completed sector operation. This deliberately loses
       RAM and never retries the old batch; real torn-sector/card-cache behavior
       needs destructive testing on the selected card and power circuit. */
    for (int budget = 0; budget < 100; budget++) {
        test_card_format();
        Journal before = {0};
        CHECK(journal_open(&before, false) == JOURNAL_READY);
        for (unsigned i = 1; i <= 20; i++) {
            char line[100]; make_row(line, sizeof line, i);
            CHECK(journal_append(&before, line));
        }
        CHECK(journal_sync(&before) == JOURNAL_FLUSHED);
        for (unsigned i = 21; i <= 40; i++) {
            char line[100]; make_row(line, sizeof line, i);
            CHECK(journal_append(&before, line));
        }
        test_card_writes_before_failure = budget;
        JournalFlush result = journal_sync(&before);
        journal_detach(&before);
        test_card_writes_before_failure = -1;
        memset(&before, 0, sizeof before); /* Reset destroys all buffered state. */
        Journal after = {0};
        CHECK(journal_open(&after, false) == JOURNAL_READY && after.file_number == 1);
        CHECK(journal_append(&after, "1,0,,calibration,boot,schema=1 role=0"));
        CHECK(journal_sync(&after) == JOURNAL_FLUSHED && journal_close(&after));
        FIL file; UINT got;
        char actual[100], expected[100];
        CHECK(f_open(&file, "0:A0000000.CSV", FA_READ) == FR_OK);
        CHECK(f_read(&file, actual, strlen(CSV_HEADER), &got) == FR_OK && got == strlen(CSV_HEADER));
        for (unsigned i = 1; i <= 20; i++) {
            make_row(expected, sizeof expected, i); strcat(expected, "\r\n");
            CHECK(f_read(&file, actual, strlen(expected), &got) == FR_OK);
            CHECK(got == strlen(expected) && !memcmp(actual, expected, got));
        }
        CHECK(f_close(&file) == FR_OK);
        journal_detach(&after);
        if (result == JOURNAL_FLUSHED) { CHECK(budget > 0); return; }
        CHECK(result == JOURNAL_WRITE_ERROR);
    }
    CHECK(0);
}

static void ground_mirror_rows(void) {
    CHECK(ground_log_drops() == 0);
    CHECK(!ground_log_row("one\rtwo") && !ground_log_row("one\ntwo"));
    CHECK(!ground_log_row(""));
    char oversized[LINE_CAPACITY + 1];
    memset(oversized, 'x', sizeof oversized - 1);
    oversized[sizeof oversized - 1] = 0;
    CHECK(!ground_log_row(oversized) && ground_log_drops() == 4);
    for (unsigned i = 0; i < 16; i++) {
        CHECK(ground_log_row("1,3,,calibration,boot,schema=1 role=0"));
    }
    CHECK(!ground_log_row("2,4,,calibration,boot,schema=1 role=0") && ground_log_drops() == 5);
}

int main(int argc, char **argv) {
    test_card_format();
    if (argc == 2 && !strcmp(argv[1], "runtime-resilience")) {
        test_runtime_resilience();
        return 0;
    }
    if (argc == 2 && !strcmp(argv[1], "outage-status")) {
        test_outage_status();
        return 0;
    }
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
    test_card_fail_sync = true;
    CHECK(journal_sync(&second) == JOURNAL_WRITE_ERROR);
    CHECK(second.used > 0 && second.batch_rows == 1);
    CHECK(second.synced_sequence == 0 && second.synced_rows == 0 && second.synced_bytes == strlen(CSV_HEADER));
    journal_detach(&second);
    test_card_inserted = false;
    CHECK(journal_open(&second, false) == JOURNAL_IO_ERROR);
    test_card_inserted = true;
    test_card_fail_sync = false;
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
    occupied_names();
    full_directory();
    full_data_area();
    write_failures();
    interrupted_boots();
    ground_mirror_rows();
    puts("FatFs naming, full directory, confirmed rows, removal, write/sync recovery and rollover passed.");
    return 0;
}

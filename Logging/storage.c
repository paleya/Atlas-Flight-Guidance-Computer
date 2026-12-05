#include "runtime.h"
#include "storage.h"
#include "journal.h"
#include "diskio.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

static Journal journal;
static volatile uint32_t failures, ground_drops;
static volatile bool online;
static char pending[LINE_CAPACITY], remote[16][LINE_CAPACITY];
static unsigned nremote, reader, writer;
uint32_t sd_errors(void) {
    return failures;
}
bool sd_is_open(void) {
    return online;
}
uint32_t ground_log_drops(void) {
    return ground_drops;
}
bool ground_log_row(const char *csv) {
    size_t n = csv ? strcspn(csv, "\r\n") : 0;
    bool single_line = n > 0 && n < sizeof remote[0] && csv[n] == '\0';
    taskENTER_CRITICAL();
    bool ok = single_line && nremote < 16;
    if (ok) {
        memcpy(remote[writer], csv, n + 1);
        writer = (writer + 1) % 16;
        nremote++;
    } else {
        ground_drops++;
    }
    taskEXIT_CRITICAL();
    return ok;
}
static bool get_line(void) {
    if (ATLAS_GROUND) {
        taskENTER_CRITICAL();
        bool ok = nremote != 0;
        if (ok) {
            strcpy(pending, remote[reader]);
            reader = (reader + 1) % 16;
            nremote--;
        }
        taskEXIT_CRITICAL();
        return ok;
    }
    Record record;
    return take_log_record(&record) && record_csv(&record, pending, sizeof pending) > 0;
}
static void invalidate(void) {
    online = false;
    journal_detach(&journal);
    sd_forget();
    failures++;
}
void StorageTask(void *argument) {
    (void)argument;
    uint32_t last_sync = HAL_GetTick(), last_report = last_sync;
    uint32_t batch_bytes = 0, sync_ms = 0, peak_sync_ms = 0;
    for (;;) {
        service_alive(TASK_SD);
        uint32_t now = HAL_GetTick();
        bool finished = !ATLAS_GROUND && recorder_log_drained() && !journal.used;
        bool close_attempt = finished && journal.opened;
        bool finalized = false;
        if (close_attempt) {
            finalized = journal_close(&journal);
            if (!finalized) invalidate();
            online = false;
        }
        if (close_attempt || (!ATLAS_GROUND && !finished && now - last_report >= 1000)) {
            Record status = {.kind = SD_STATUS, .value = {
                online, (int32_t)journal.file_number, (int32_t)journal.synced_bytes,
                (int32_t)journal.synced_rows, (int32_t)journal.synced_sequence,
                (int32_t)journal.batch_rows, (int32_t)batch_bytes, (int32_t)sync_ms,
                (int32_t)peak_sync_ms, finalized}};
            publish(&status);
            last_report = now;
        }
        if (finished) {
            osDelay(100);
            continue;
        }
        if (!journal.opened) {
            JournalOpen result = journal_open(&journal, ATLAS_GROUND != 0);
            if (result == JOURNAL_MORE_NAMES) {
                osDelay(1);
                continue;
            }
            if (result == JOURNAL_IO_ERROR) {
                invalidate();
                osDelay(750);
                continue;
            }
            online = true;
        }
        if (disk_status(0)) {
            invalidate();
            continue;
        }
        while (journal.used < sizeof journal.batch - LINE_CAPACITY - 2 && get_line()) {
            journal_append(&journal, pending);
        }
        if (journal.used && (journal.used >= 4096 || HAL_GetTick() - last_sync >= 250 ||
                             (!ATLAS_GROUND && recorder_log_drained()))) {
            uint32_t started = HAL_GetTick();
            size_t bytes = journal.used;
            JournalFlush result = journal_sync(&journal);
            if (result == JOURNAL_FLUSHED) {
                last_sync = HAL_GetTick();
                batch_bytes = (uint32_t)bytes;
                sync_ms = last_sync - started;
                if (sync_ms > peak_sync_ms) {
                    peak_sync_ms = sync_ms;
                }
            } else if (result == JOURNAL_NEXT_FILE) {
                online = false;
            } else {
                invalidate();
                osDelay(750);
            }
        } else {
            osDelay(5);
        }
    }
}

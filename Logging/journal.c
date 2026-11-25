#include "journal.h"
#include "record.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef JOURNAL_FILE_LIMIT
#define JOURNAL_FILE_LIMIT UINT32_MAX
#endif
_Static_assert(JOURNAL_FILE_LIMIT >= sizeof(((Journal *)0)->batch) + sizeof(CSV_HEADER) - 1,
               "A new segment must fit one complete batch and the CSV header");

static bool write_all(FIL *file, const char *s, size_t n) {
    UINT wrote = 0;
    return f_write(file, s, (UINT)n, &wrote) == FR_OK && wrote == n;
}
void journal_detach(Journal *j) {
    /* Unregister without flushing metadata from the old card onto a newly inserted card. */
    f_mount(NULL, "0:", 0);
    j->opened = false;
}
bool journal_close(Journal *j) {
    if (j->used || (j->opened && f_close(&j->file) != FR_OK)) return false;
    j->opened = false;
    return true;
}
JournalOpen journal_open(Journal *j, bool ground) {
    if (j->opened) {
        return JOURNAL_READY;
    }
    if (f_mount(&j->volume, "0:", 1) != FR_OK) {
        return JOURNAL_IO_ERROR;
    }
    for (unsigned attempt = 0; attempt < 24 && j->next_file <= 9999999u; attempt++) {
        char path[16];
        snprintf(path, sizeof path, "0:%c%07u.CSV", ground ? 'G' : 'A', j->next_file);
        FRESULT result = f_open(&j->file, path, FA_WRITE | FA_CREATE_NEW);
        /* FatFs also reports FR_DENIED for an existing read-only file or directory.
           A full root directory can return the same error without a name collision. */
        if (result == FR_EXIST || (result == FR_DENIED && f_stat(path, NULL) == FR_OK)) {
            j->next_file++;
            continue;
        }
        if (result != FR_OK) {
            return JOURNAL_IO_ERROR;
        }
        j->next_file++;
        UINT written = 0;
        if (f_write(&j->file, CSV_HEADER, sizeof CSV_HEADER - 1, &written) != FR_OK) {
            return JOURNAL_IO_ERROR;
        }
        if (written != sizeof CSV_HEADER - 1) {
            /* A clean short write means the volume is full. Release the slot
               just created so retries do not fill the directory with empty files. */
            if (f_close(&j->file) == FR_OK && f_unlink(path) == FR_OK) {
                j->next_file--;
            }
            return JOURNAL_IO_ERROR;
        }
        if (f_sync(&j->file) != FR_OK) {
            return JOURNAL_IO_ERROR;
        }
        j->file_number = j->next_file - 1;
        j->synced_rows = 0;
        j->synced_sequence = 0;
        j->synced_bytes = (uint32_t)f_size(&j->file);
        j->opened = true;
        return JOURNAL_READY;
    }
    return j->next_file <= 9999999u ? JOURNAL_MORE_NAMES : JOURNAL_IO_ERROR;
}
bool journal_append(Journal *j, const char *line) {
    size_t n = strlen(line);
    if (n + 2 > sizeof j->batch - j->used) {
        return false;
    }
    memcpy(j->batch + j->used, line, n);
    j->used += n;
    j->batch[j->used++] = '\r';
    j->batch[j->used++] = '\n';
    j->batch_rows++;
    char *end;
    unsigned long long sequence = strtoull(line, &end, 10);
    j->batch_sequence = end != line && *end == ',' && sequence <= UINT32_MAX ? (uint32_t)sequence : 0;
    return true;
}
JournalFlush journal_sync(Journal *j) {
    if (!j->opened) {
        return JOURNAL_WRITE_ERROR;
    }
    if (!j->used) {
        return JOURNAL_FLUSHED;
    }
    if ((uint64_t)f_size(&j->file) + j->used > JOURNAL_FILE_LIMIT) {
        /* The previous batch was synced. Carry the entire next batch into a new file. */
        if (f_close(&j->file) != FR_OK) {
            return JOURNAL_WRITE_ERROR;
        }
        j->opened = false;
        return JOURNAL_NEXT_FILE;
    }
    if (!write_all(&j->file, j->batch, j->used) || f_sync(&j->file) != FR_OK) {
        return JOURNAL_WRITE_ERROR;
    }
    j->synced_rows += j->batch_rows;
    j->synced_sequence = j->batch_sequence;
    j->synced_bytes = (uint32_t)f_size(&j->file);
    j->batch_rows = 0;
    j->used = 0;
    return JOURNAL_FLUSHED;
}

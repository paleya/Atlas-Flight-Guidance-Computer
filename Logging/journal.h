#pragma once
#include "ff.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* The opening task owns this object for the whole boot, including card swaps. */
typedef struct {
    FATFS volume;
    FIL file;
    unsigned next_file, file_number;
    char batch[8192];
    size_t used;
    unsigned batch_rows;
    uint32_t batch_sequence, synced_sequence, synced_rows, synced_bytes;
    bool opened;
} Journal;
typedef enum { JOURNAL_READY, JOURNAL_MORE_NAMES, JOURNAL_IO_ERROR } JournalOpen;
typedef enum { JOURNAL_FLUSHED, JOURNAL_NEXT_FILE, JOURNAL_WRITE_ERROR } JournalFlush;
JournalOpen journal_open(Journal *j, bool ground);
void journal_detach(Journal *j);
bool journal_append(Journal *j, const char *line);
JournalFlush journal_sync(Journal *j);
bool journal_close(Journal *j);

#pragma once
#include "record.h"
typedef struct {
    char bytes[LINE_CAPACITY];
    size_t used;
    uint32_t errors;
    bool collecting;
} FrameReader;
uint16_t frame_crc(const char *data, size_t n);
size_t frame_encode(const char *payload, char *line, size_t capacity);
/* The returned payload belongs to reader and is valid until its next byte. */
const char *frame_read(FrameReader *reader, uint8_t byte);

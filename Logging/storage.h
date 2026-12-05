#pragma once
#include <stdbool.h>
#include <stdint.h>
uint32_t sd_errors(void);
bool sd_is_open(void);
/* Ground bridge records verbatim vehicle CSV rows, preserving both vehicle clocks. */
bool ground_log_row(const char *csv);
uint32_t ground_log_drops(void);
void sd_forget(void);

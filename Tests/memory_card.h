#pragma once
#include <stdbool.h>
extern bool test_card_inserted, test_card_fail_sync;
extern int test_card_writes_before_failure;
void test_card_format(void);

#pragma once
#include <stdint.h>

struct SortValue { uint32_t ohms; int8_t bin; };

static const SortValue SORT_VALUES[] = {
  {220,   1},
  {2700,  2},
  {3300,  2},
  {10000, 3},
};
static const int NUM_SORT_VALUES = sizeof(SORT_VALUES) / sizeof(SORT_VALUES[0]);

static const int8_t UNKNOWN_BIN = 0;

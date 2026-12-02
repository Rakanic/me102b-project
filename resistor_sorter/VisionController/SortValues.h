#pragma once
// The resistor values the sorter recognises (all 4-band, gold tolerance) and the
// turntable bin each one goes to. The reader only ever answers one of these values,
// or "unknown".
#include <stdint.h>

struct SortValue { uint32_t ohms; int8_t bin; };

static const SortValue SORT_VALUES[] = {
  {220,    1},
  {47000,  2},
  {56000,  2},
  {68000,  3},
  {82000,  4},
  {150000, 5},
  {180000, 5},
};
static const int NUM_SORT_VALUES = sizeof(SORT_VALUES) / sizeof(SORT_VALUES[0]);

// Unreadable, faded or unknown resistors (-1 would mean: send nothing).
static const int8_t UNKNOWN_BIN = 0;

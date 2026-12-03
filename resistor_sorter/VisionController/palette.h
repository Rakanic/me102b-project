#pragma once
#include <stdint.h>

#define N_PALETTE 10
static const char *const PALETTE_NAMES[N_PALETTE] = {"black", "brown", "red", "orange", "yellow", "green", "blue", "violet", "grey", "gold"};
static const uint8_t PALETTE_LAB[N_PALETTE][3] = {
  { 57, 118, 150},
  { 85, 137, 155},
  {111, 168, 147},
  {136, 152, 174},
  {184, 115, 190},
  {137,  94, 175},
  { 85, 127, 101},
  { 89, 147,  98},
  {134, 114, 136},
  {126, 121, 157},
};

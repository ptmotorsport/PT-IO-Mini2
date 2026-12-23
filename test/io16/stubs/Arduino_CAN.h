#pragma once
#include <stdint.h>

struct CanMsg {
  uint32_t id;
  uint8_t data_length;
  uint8_t data[8];
};

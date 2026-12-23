#pragma once

#include <stdint.h>

constexpr uint16_t DPO_MIN_HZ = 1;
constexpr uint16_t DPO_MAX_HZ = 20000; // Rated DPO range, not the GPT counter limit.
constexpr char DPO_FREQ_ERROR[] = "PWM frequency must be 1-20000 whole Hz; use duty for on/off";

constexpr bool validDpoFrequency(long hz) {
  return hz >= DPO_MIN_HZ && hz <= DPO_MAX_HZ;
}

constexpr uint16_t limitDpoFrequency(uint32_t hz) {
  return hz < DPO_MIN_HZ ? DPO_MIN_HZ : hz > DPO_MAX_HZ ? DPO_MAX_HZ : static_cast<uint16_t>(hz);
}

constexpr uint8_t pairedDpoFrequencyLocks(uint8_t mask) {
  return mask | ((mask & 0x55U) << 1U) | ((mask & 0xAAU) >> 1U);
}

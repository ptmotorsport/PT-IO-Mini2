#include "can_modes.h"
#include "dpo_frequency.h"
#include <cassert>
#include <cstdio>

static_assert(validDpoFrequency(1) && validDpoFrequency(33) && validDpoFrequency(20000),
              "Valid settings must survive the boot and USB range checks");
static_assert(!validDpoFrequency(-1) && !validDpoFrequency(0) &&
              !validDpoFrequency(20001) && !validDpoFrequency(65569),
              "Reject invalid values before narrowing to uint16_t");
static_assert(pairedDpoFrequencyLocks(0x01) == 0x03 && pairedDpoFrequencyLocks(0x80) == 0xC0 &&
              pairedDpoFrequencyLocks(0x24) == 0x3C && pairedDpoFrequencyLocks(0) == 0,
              "Lock exactly the hardware pairs with a selected channel");

int main() {
  uint16_t freq[8] = {};
  uint8_t duty[8] = {};
  uint8_t safe = 0, active = 0, pullups = 0;
  uint16_t configured[4] = {300, 300, 300, 300};
  auto receive = [&](uint8_t mode, const CanMsg &msg) {
    bool masksChanged = false, pullupsChanged = false;
    assert(canModeHandleRx(mode, msg, 0x640, 300, configured, freq, duty,
                           safe, active, masksChanged, pullups, pullupsChanged));
  };

  const struct { uint16_t hz, expected; } direct[] = {
    {0, 300}, {1, 1}, {33, 33}, {20000, 20000}, {20001, 20000}, {65535, 20000},
  };
  for (const auto &test : direct) {
    auto lo = static_cast<uint8_t>(test.hz);
    auto hi = static_cast<uint8_t>(test.hz >> 8);
    receive(CAN_MODE_PT_DEFAULT1, {0x640, 8, {lo, hi, 127, 0, lo, hi, 127, 0}});
    assert(freq[0] == test.expected && freq[1] == test.expected && duty[0] == 127 && duty[1] == 127);
    receive(CAN_MODE_HALTECH_IO16A, {0x6A8, 6, {0xC0, 0, 0x01, 0xF4, hi, lo}});
    assert(freq[0] == test.expected && duty[0] == 128);
    receive(CAN_MODE_MOTEC_E888, {0x0F3, 8, {0, 127, hi, lo, 0, 127, hi, lo}});
    assert(freq[0] == test.expected && freq[1] == test.expected && duty[0] == 127 && duty[1] == 127);
  }
  receive(CAN_MODE_PT_DEFAULT1, {0x640, 8, {33, 0, 127, 0, 0, 0, 127, 0}});
  assert(freq[0] == 33 && freq[1] == 20000);
  receive(CAN_MODE_PT_DEFAULT1, {0x640, 8, {}});
  assert(freq[0] == 33 && freq[1] == 20000);
  receive(CAN_MODE_HALTECH_IO16A, {0x6A8, 6, {0xC0}});
  assert(freq[0] == 300);
  receive(CAN_MODE_MOTEC_E888, {0x0F3, 8, {}});
  assert(freq[0] == 300 && freq[1] == 300);

  const struct { uint32_t ticks; uint16_t expected; } periods[] = {
    {100000, 1}, {12500, 8}, {3030, 33}, {0, 33}, {5, 20000}, {4, 20000}, {1048575, 1},
  };
  for (const auto &test : periods) {
    auto hi = static_cast<uint8_t>(test.ticks >> 16);
    auto mid = static_cast<uint8_t>(test.ticks >> 8);
    auto lo = static_cast<uint8_t>(test.ticks);
    receive(CAN_MODE_HALTECH_IO12A, {0x2D0, 8, {249, hi, mid, lo, 249, hi, mid, lo}});
    assert(freq[0] == test.expected && freq[1] == test.expected && duty[0] == 255 && duty[1] == 255);
  }
  std::puts("DPO frequency tests passed");
}

// g++ -std=c++11 -Itest/io16/stubs -Isrc test/io16/test_io16.cpp src/can_modes.cpp -o io16_test
#include "can_modes.h"
#include <cassert>
#include <cstdio>

static uint16_t word(const uint8_t *p) {
  return static_cast<uint16_t>((p[0] << 8) | p[1]);
}

static void testReceive(uint8_t mode, uint32_t base, uint32_t otherBase) {
  uint16_t freq[8] = {300, 300, 300, 300, 0, 0, 0, 0};
  uint8_t duty[8] = {};
  uint8_t safe = 0, active = 0x0F, pullups = 0;
  bool masksChanged, pullupsChanged;
  uint16_t configured[4] = {300, 300, 300, 300};
  auto receive = [&](const CanMsg &msg) {
    return canModeHandleRx(mode, msg, 0x640, 300, configured, freq, duty, safe,
                           active, masksChanged, pullups, pullupsChanged);
  };

  assert(io16BaseId(mode) == base);
  for (uint8_t i = 0; i < 4U; ++i) {
    CanMsg msg = {base, 8, {static_cast<uint8_t>(0xC0 + i), 0xFF, 0x01, 0xF4, 0x03, i, 0, 0}};
    assert(receive(msg));
    assert(!masksChanged && !pullupsChanged);
  }
  for (uint8_t i = 0; i < 4U; ++i) assert(freq[i] == 768U + i && duty[i] == 128U);

  assert(!receive({otherBase, 8, {0xC0}}));
  assert(!receive({base | 0x80000000U, 8, {0xC0}}));
  assert(!receive({base | 0x40000000U, 8, {0xC0}}));
  assert(!receive({base, 5, {0xC0}}));
  assert(!receive({base, 9, {0xC0}}));
  assert(!receive({base, 8, {0x40}}));
  assert(!receive({base, 8, {0xC0, 0, 0x03, 0xE9}}));
  assert(!receive({base, 8, {0xC4, 0, 0x03, 0xE8, 0x03, 0xE8}}));
  assert(!receive({base, 8, {0xC5, 0, 0x03, 0xE8, 0x03, 0xE8}}));
  assert(!receive({base + 1U, 2, {0xC4, 3}}));
  assert(!receive({base + 1U, 2, {0xC5, 3}}));
  for (uint8_t i = 0; i < 4U; ++i) assert(freq[i] == 768U + i && duty[i] == 128U);
  for (uint8_t i = 4; i < 8U; ++i) assert(freq[i] == 0U && duty[i] == 0U);
  assert(receive({base, 6, {0xC3}}));
  assert(freq[3] == 300U && duty[3] == 0U && freq[2] == 770U);

  assert(receive({base + 1U, 2, {0xC2, 2}}));
  assert(masksChanged && safe == 4U && active == 0x0BU);
  assert(!receive({base + 1U, 2, {0xC2, 4}}));
  assert(safe == 4U && active == 0x0BU);
  assert(receive({base + 1U, 2, {0x61, 2}}));
  assert(pullupsChanged && pullups == 2U);
  assert(receive({base + 1U, 2, {0xA2, 2}}));
  assert(pullups == 6U);

  assert(!receive({base + 1U, 5, {0x80}}));
  assert(receive({base + 1U, 6, {0x80, 0, 0x03, 0xE8, 0x07, 0xD0}})); // AV1 active low
  assert(receive({base + 1U, 6, {0x84, 0, 0x07, 0xD0, 0x03, 0xE8}})); // shared AV5 active high
  Io16InputSnapshot inputs = {};
  ModeTxFrame frames[4];
  auto checkAvi = [&](uint16_t raw, bool av1, bool av5) {
    inputs.analogRaw14[0] = inputs.analogRaw14[4] = raw;
    io16BuildHighFrames(mode, inputs, frames);
    assert(((word(frames[0].data) & 0x8000U) != 0) == av1);
    assert(((word(frames[1].data) & 0x8000U) != 0) == av5);
  };
  checkAvi(0, true, false);
  checkAvi(4915, true, false);  // ~1500 mV: retain prior state.
  checkAvi(8192, false, true);
  checkAvi(4915, false, true);
  io16ResetInputConfig();
  checkAvi(0, false, false);
  checkAvi(4915, true, true);
}

static void testFrames(uint8_t mode, uint32_t base, uint32_t highBase) {
  Io16InputSnapshot inputs = {};
  inputs.analogRaw14[0] = 16383;
  inputs.digitalInMask = 1;
  inputs.timerFreq[1] = 24000000;
  inputs.period[1] = 9600000;
  inputs.activeCounts[1] = 4800000;
  inputs.hasPeriod[1] = true;
  ModeTxFrame frames[4];
  io16BuildHighFrames(mode, inputs, frames);
  for (uint8_t i = 0; i < 4U; ++i) assert(frames[i].id == highBase + i && frames[i].len == 8U);
  assert(word(frames[0].data) == (0x8000U | 5000U));
  assert(word(frames[2].data) == 5000U && word(frames[2].data + 2) == 0x8000U);
  assert(word(frames[3].data) == 0U && word(frames[3].data + 2) == 10U);
  ModeTxFrame frame;
  Io16TxSchedule schedule;
  io16ResetTxSchedule(schedule, 0);
  for (uint8_t i = 0; i < 8U; ++i) {
    io16BuildInputMuxFrame(mode, inputs, schedule, frame);
    assert(frame.id == base + 3U && frame.len == 8U);
    assert(frame.data[0] == (i < 4U ? 0x60U + i : 0x80U + i - 4U));
    if (i == 1) {
      assert(frame.data[1] == 1U && word(frame.data + 2) == 0U);
      assert(word(frame.data + 4) == 500U && word(frame.data + 6) == 3U);
    }
    if (i == 4) assert(frame.data[1] == 1U && word(frame.data + 2) == 5000U);
  }
  assert(schedule.muxIndex == 0U);
  io16BuildStatusFrame(mode, 12, frame);
  assert(frame.id == base + 5U && frame.len == 8U);
  assert(word(frame.data) == 0x1000U && word(frame.data + 2) == 0x0102U);
}

static void testSchedule() {
  Io16TxSchedule schedule;
  Io16InputSnapshot inputs = {};
  ModeTxFrame frame;
  const uint32_t start = UINT32_MAX - 127U;
  io16ResetTxSchedule(schedule, start);
  unsigned high = 0, status = 0, mux[8] = {};
  for (uint32_t t = 0; t <= 1000000U; t += 50U) {
    uint8_t due = io16DueTxGroups(schedule, start + t);
    if (due & IO16_TX_HIGH) ++high;
    if (due & IO16_TX_STATUS) ++status;
    if (due & IO16_TX_INPUT_MUX) {
      ++mux[schedule.muxIndex];
      io16BuildInputMuxFrame(CAN_MODE_HALTECH_IO16A, inputs, schedule, frame);
    }
  }
  assert(high == 100U && status == 2U);
  for (unsigned count : mux) assert(count == 20U);
  io16ResetTxSchedule(schedule, 0);
  assert(io16DueTxGroups(schedule, 6249U) == 0U);
  assert(io16DueTxGroups(schedule, 6250U) == IO16_TX_INPUT_MUX);
  assert(io16DueTxGroups(schedule, 100000U) == (IO16_TX_HIGH | IO16_TX_INPUT_MUX));
  assert(io16DueTxGroups(schedule, 100001U) == 0U);
}

int main() {
  testSchedule();
  testReceive(CAN_MODE_HALTECH_IO16A, 0x6A8, 0x6B0);
  testReceive(CAN_MODE_HALTECH_IO16B, 0x6B0, 0x6A8);
  testFrames(CAN_MODE_HALTECH_IO16A, 0x6A8, 0x330);
  testFrames(CAN_MODE_HALTECH_IO16B, 0x6B0, 0x334);
  std::puts("DTM2 IO16 tests passed");
}

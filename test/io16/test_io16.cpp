#include "can_modes.h"
#include <cassert>
#include <cstdio>

static bool receive(uint8_t mode, CanMsg &msg, uint16_t freq[8], uint8_t duty[8],
                    uint8_t &safe, uint8_t &active, uint8_t &pullups) {
  bool masksChanged = false;
  bool pullupsChanged = false;
  uint16_t configured[4] = {300, 300, 300, 300};
  return canModeHandleRx(mode, msg, 0x640, 300, configured, freq, duty, safe,
                         active, masksChanged, pullups, pullupsChanged);
}

static uint16_t word(const uint8_t *p) {
  return static_cast<uint16_t>((p[0] << 8) | p[1]);
}

static void testReceive(uint8_t mode, uint32_t base) {
  uint16_t freq[8] = {300, 300, 300, 300, 300, 300, 300, 300};
  uint8_t duty[8] = {};
  uint8_t safe = 0, active = 0, pullups = 0;
  CanMsg msg = {};
  msg.id = base;
  msg.data_length = 8;
  msg.data[0] = 0xC1;
  msg.data[1] = 0xFF;
  msg.data[2] = 0x01;
  msg.data[3] = 0xF4;
  msg.data[4] = 0x03;
  msg.data[5] = 0xE8;
  assert(receive(mode, msg, freq, duty, safe, active, pullups));
  assert(duty[1] == 128 && duty[0] == 0);
  assert(freq[0] == 1000 && freq[1] == 1000);
  msg.data_length = 5;
  assert(!receive(mode, msg, freq, duty, safe, active, pullups));
  msg.data_length = 8;
  msg.data[0] = 0x40;
  assert(!receive(mode, msg, freq, duty, safe, active, pullups));
  msg.id = mode == CAN_MODE_HALTECH_IO16A ? 0x6B0 : 0x6A8;
  msg.data[0] = 0xC0;
  assert(!receive(mode, msg, freq, duty, safe, active, pullups));

  msg.id = base + 1;
  msg.data[0] = 0xC2;
  msg.data[1] = 3;
  assert(receive(mode, msg, freq, duty, safe, active, pullups));
  assert(safe == 4 && active == 4);
  msg.data[1] = 4;
  assert(!receive(mode, msg, freq, duty, safe, active, pullups));
  assert(safe == 4 && active == 4);
  msg.data[0] = 0x61;
  msg.data[1] = 2;
  assert(receive(mode, msg, freq, duty, safe, active, pullups));
  assert(pullups == 2);
  msg.data[0] = 0xA2;
  assert(receive(mode, msg, freq, duty, safe, active, pullups));
  assert(pullups == 6);
  msg.data[0] = 0x80;
  msg.data[2] = 0x03; msg.data[3] = 0xE8;
  msg.data[4] = 0x07; msg.data[5] = 0xD0;
  assert(receive(mode, msg, freq, duty, safe, active, pullups));

  Io16InputSnapshot inputs = {};
  ModeTxFrame frames[4];
  inputs.analogRaw14[0] = 0;
  io16BuildHighFrames(mode, inputs, frames);
  assert((frames[0].data[0] & 0x80) != 0);
  inputs.analogRaw14[0] = 4915;
  io16BuildHighFrames(mode, inputs, frames);
  assert((frames[0].data[0] & 0x80) != 0);
  inputs.analogRaw14[0] = 8192;
  io16BuildHighFrames(mode, inputs, frames);
  assert((frames[0].data[0] & 0x80) == 0);
  io16ResetInputConfig();
  inputs.analogRaw14[0] = 0;
  io16BuildHighFrames(mode, inputs, frames);
  assert((frames[0].data[0] & 0x80) == 0);
}

static void testFrames(uint8_t mode, uint32_t base, uint32_t highBase) {
  Io16InputSnapshot inputs = {};
  inputs.analogRaw14[0] = 16383;
  inputs.digitalInMask = 0x05;
  inputs.timerFreq[0] = 24000000;
  inputs.period[0] = 80000;
  inputs.activeCounts[0] = 20000;
  inputs.hasPeriod[0] = true;
  inputs.timerFreq[1] = 24000000;
  inputs.period[1] = 9600000;
  inputs.activeCounts[1] = 4800000;
  inputs.hasPeriod[1] = true;
  ModeTxFrame frames[4];
  io16BuildHighFrames(mode, inputs, frames);
  for (int i = 0; i < 4; i++) {
    assert(frames[i].id == highBase + static_cast<uint32_t>(i));
    assert(frames[i].len == 8);
  }
  assert((word(frames[0].data) & 0x7FFF) == 5000);
  assert(word(frames[2].data) == 5000);
  assert(word(frames[2].data + 2) == 0x8000);
  assert(word(frames[3].data) == 1200);
  assert(word(frames[3].data + 2) == 10);
  ModeTxFrame frame;
  io16BuildSpiMuxFrame(mode, inputs, 1, frame);
  assert(frame.id == base + 3 && frame.len == 8);
  assert(frame.data[0] == 0x61 && frame.data[1] == 1);
  assert(word(frame.data + 2) == 0 && word(frame.data + 4) == 500);
  assert(word(frame.data + 6) == 3);
  io16BuildAviMuxFrame(mode, inputs, 0, frame);
  assert(frame.id == base + 3 && frame.len == 8);
  assert(frame.data[0] == 0x80 && frame.data[1] == 1 && word(frame.data + 2) == 5000);
  assert(word(frame.data + 4) == 0 && word(frame.data + 6) == 0);
  io16BuildStatusFrame(mode, 11, frame);
  assert(frame.id == base + 5 && frame.len == 8);
  assert(frame.data[0] == 0x10 && frame.data[1] == 0 && frame.data[2] == 1 && frame.data[3] == 1);
}

static void testSchedule() {
  Io16TxSchedule schedule;
  io16ResetTxSchedule(schedule, 0);
  unsigned high = 0, mux = 0, status = 0, inputs[8] = {};
  for (uint32_t t = 0; t <= 1000000; t += 50) {
    uint8_t due = io16DueTxGroups(schedule, t);
    if (due & IO16_TX_HIGH) high++;
    if (due & IO16_TX_INPUT_MUX) {
      mux++;
      inputs[schedule.muxIndex]++;
      schedule.muxIndex = static_cast<uint8_t>((schedule.muxIndex + 1) % 8);
    }
    if (due & IO16_TX_STATUS) status++;
  }
  assert(high == 100 && mux == 160 && status == 2);
  for (unsigned count : inputs) assert(count == 20);
  io16ResetTxSchedule(schedule, 0xFFFFFF00U);
  assert(io16DueTxGroups(schedule, static_cast<uint32_t>(0xFFFFFF00U + 6249U)) == 0);
  assert(io16DueTxGroups(schedule, static_cast<uint32_t>(0xFFFFFF00U + 6250U)) == IO16_TX_INPUT_MUX);
  assert(io16DueTxGroups(schedule, static_cast<uint32_t>(0xFFFFFF00U + 10000U)) == IO16_TX_HIGH);
  io16ResetTxSchedule(schedule, 0);
  assert((io16DueTxGroups(schedule, 14000) & IO16_TX_INPUT_MUX) != 0);
  assert((io16DueTxGroups(schedule, 14001) & IO16_TX_INPUT_MUX) != 0);
  assert((io16DueTxGroups(schedule, 14002) & IO16_TX_INPUT_MUX) == 0);
  io16ResetTxSchedule(schedule, 0);
  assert((io16DueTxGroups(schedule, 100000) & IO16_TX_HIGH) != 0);
  assert(io16DueTxGroups(schedule, 100001) == 0);
}

int main() {
  testSchedule();
  testFrames(CAN_MODE_HALTECH_IO16A, 0x6A8, 0x330);
  testFrames(CAN_MODE_HALTECH_IO16B, 0x6B0, 0x334);
  testReceive(CAN_MODE_HALTECH_IO16A, 0x6A8);
  testReceive(CAN_MODE_HALTECH_IO16B, 0x6B0);
  std::puts("IO16 tests passed");
}

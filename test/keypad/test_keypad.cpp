#include "keypad.h"
#include <cassert>
#include <cstdio>

static void testRoutes(uint8_t diCount) {
  KeypadButtons keys;
  KeypadOutputs outputs;
  KeypadSettings config = {0, {1, -1, static_cast<int8_t>(-2 * diCount)}};
  uint16_t avi[8] = {};
  auto sample = [&](uint32_t t, bool di, uint16_t analog, bool adcOk = true) {
    avi[diCount - 1] = analog;
    keypadSample(keys, di ? 1 : 0, diCount, adcOk ? avi : nullptr, diCount, 20, t);
    keypadUpdateOutputs(outputs, keys, config, 4);
    return outputs.sinking;
  };

  assert(sample(0, true, 0) == 0);
  assert(sample(30, true, 0) == 0 && keys.pressed == 0); // Held and unconnected at boot.
  assert(sample(40, false, 8192) == 0);
  assert(sample(60, false, 8192) == 0);
  assert(sample(70, true, 0) == 0);
  assert(sample(80, false, 8192) == 0); // Bounce before the debounce interval.
  assert(sample(90, true, 0) == 0);
  assert(sample(110, true, 0) == 7);
  assert(sample(120, true, 5000) == 7); // AVI stays pressed in the hysteresis band.
  assert(sample(130, false, 8192) == 7);
  assert(sample(150, false, 8192) == 6);
  assert(sample(160, true, 8192) == 6);
  assert(sample(180, true, 8192) == 5); // Second rising edge toggles DPO2 off.
  assert(sample(181, true, 8192, false) == 1); // Loss of ADC releases latched AVI route.
  assert(sample(210, true, 0) == 1);
  assert(sample(240, true, 0) == 1); // ADC recovery with key held does not rearm.
  keys = {};
  outputs = {};
  assert(sample(250, true, 0) == 0);
  assert(sample(300, true, 0) == 0);

  assert(validKeypadRoute(-2 * diCount, 2 * diCount));
  assert(!validKeypadRoute(2 * diCount + 1, 2 * diCount));
  uint16_t crc = keypadSettingsCrc(config);
  config.routes[0] = -1;
  assert(keypadSettingsCrc(config) != crc);
}

static void testInputLevels(uint8_t diCount) {
  KeypadButtons keys;
  KeypadOutputs outputs;
  KeypadSettings config = {0, {1, -1, 1, -1}, 0x0C};
  auto sample = [&](uint32_t t, bool high) {
    keypadSample(keys, high ? 0 : 1, diCount, nullptr, diCount, 20, t);
    keypadUpdateOutputs(outputs, keys, config, 4);
    return outputs.sinking;
  };
  assert(sample(0, true) == 0 && sample(20, true) == 0); // Active at boot: high routes stay off.
  assert(sample(40, false) == 0 && sample(50, true) == 0); // A brief falling pulse does not trigger.
  assert(sample(60, false) == 0 && sample(80, false) == 3); // Low momentary + low latch.
  assert(keys.pressed == 1);
  assert(sample(90, true) == 3 && sample(110, true) == 14); // High momentary + high latch, low latch stays on.
  assert(keys.pressed == 0); // High local triggers do not change the CAN button level.
  assert(sample(120, false) == 14 && sample(140, false) == 9);
  assert(sample(150, true) == 9 && sample(170, true) == 4); // Second rising edge toggles the high latch off.
  outputs = {}; // Applying a change discards the latch and disarms a held input.
  assert(sample(180, true) == 0 && sample(200, true) == 0);

  keys = {};
  outputs = {};
  config = {0, {static_cast<int8_t>(-diCount - 1)}, 1};
  uint16_t avi[1] = {0};
  auto sampleAvi = [&](uint32_t t, uint16_t raw, bool valid = true) {
    avi[0] = raw;
    keypadSample(keys, 0, diCount, valid ? avi : nullptr, 1, 20, t);
    keypadUpdateOutputs(outputs, keys, config, 4);
    return outputs.sinking;
  };
  assert(sampleAvi(0, 0) == 0 && sampleAvi(20, 0) == 0);
  assert(sampleAvi(40, 8192) == 0 && sampleAvi(60, 8192) == 1);
  assert(sampleAvi(61, 8192, false) == 0); // Losing the ADC clears the latch.
  assert(sampleAvi(80, 8192) == 0 && sampleAvi(100, 8192) == 0); // Held high at recovery.
}

static void testSavedTriggers() {
  KeypadSettings settings;
  const KeypadRecord legacy = {0x4B01, 0xA992, {1, {1, -2}, 0xFF}}; // v1 CRC; the last byte was padding.
  assert(readKeypadRecord(legacy, settings, 8, 4));
  assert(settings.style == 1 && settings.routes[0] == 1 && settings.routes[1] == -2 && settings.triggerHighMask == 0);
  const KeypadRecord v2 = {0x4B02, 0x9681, {1, {1, -2}, 2, 0xFF}};
  assert(readKeypadRecord(v2, settings, 8, 4));
  assert(settings.triggerHighMask == 2 && settings.haltechProfile == HALTECH_3X5_A);
  const KeypadRecord v3 = {0x4B03, 0x521C, {1, {1, -2}, 2, HALTECH_2X4_B, 0xFF}};
  assert(readKeypadRecord(v3, settings, 8, 4));
  assert(settings.haltechProfile == HALTECH_2X4_B && settings.triggerHighMask == 2 && settings.blinkNodeId == 0x15);
  const KeypadRecord v4 = {0x4B04, 0x8569, {1, {1, -2}, 2, HALTECH_2X4_B, 0x1F, 0xFF}};
  assert(readKeypadRecord(v4, settings, 8, 4));
  assert(settings.blinkNodeId == 0x1F && settings.blinkStartupBrightness == 0x3F);
  uint8_t mode = CAN_MODE_LEGACY_HALTECH_KEYPAD_B;
  assert(migrateLegacyHaltechMode(mode, settings) && mode == CAN_MODE_HALTECH_KEYPAD && settings.haltechProfile == HALTECH_3X5_B);
  mode = CAN_MODE_LEGACY_HALTECH_KEYPAD_A_8;
  assert(migrateLegacyHaltechMode(mode, settings) && mode == CAN_MODE_HALTECH_KEYPAD && settings.haltechProfile == HALTECH_2X4_A);
  mode = CAN_MODE_BLINK_KEYPAD;
  assert(!migrateLegacyHaltechMode(mode, settings) && settings.triggerHighMask == 2 && settings.style == 1 && settings.routes[1] == -2);
  settings.triggerHighMask = 0x81;
  settings.haltechProfile = HALTECH_2X4_B;
  settings.blinkNodeId = 0x1F;
  settings.blinkStartupBrightness = 0x2D;
  KeypadRecord saved = {KEYPAD_EEPROM_MAGIC, keypadSettingsCrc(settings), settings};
  KeypadSettings restored;
  assert(readKeypadRecord(saved, restored, 16, 8) && restored.triggerHighMask == 0x81 && restored.haltechProfile == HALTECH_2X4_B);
  assert(restored.blinkNodeId == 0x1F && restored.blinkStartupBrightness == 0x2D);
  saved.settings.blinkStartupBrightness = 0x40;
  saved.crc = keypadSettingsCrc(saved.settings);
  assert(!readKeypadRecord(saved, restored, 16, 8));
  saved.settings = settings;
  saved.crc = keypadSettingsCrc(saved.settings);
  saved.settings.blinkNodeId = 0x1E;
  assert(!readKeypadRecord(saved, restored, 16, 8)); // The node ID is covered by the CRC.
  saved.settings.blinkNodeId = 0x20;
  saved.crc = keypadSettingsCrc(saved.settings);
  assert(!readKeypadRecord(saved, restored, 16, 8)); // Valid CRC, invalid CANLite address.
  saved.settings = settings;
  saved.crc = keypadSettingsCrc(saved.settings);
  assert(!readKeypadRecord(saved, restored, 8, 4)); // DTM2 has no DPO8.
  saved.settings.triggerHighMask = 1;
  assert(!readKeypadRecord(saved, restored, 16, 8)); // Trigger mask is covered by the CRC.
  saved.settings.haltechProfile = 4;
  saved.crc = keypadSettingsCrc(saved.settings);
  assert(!readKeypadRecord(saved, restored, 16, 8));
  assert(!validKeypadTriggerMask(-1, 8) && !validKeypadTriggerMask(256, 8));
  assert(!validBlinkNodeId(0, 0) && validBlinkNodeId(127, 0) && !validBlinkNodeId(128, 0));
  assert(validBlinkNodeId(0, BLINK_MOTORSPORT) && !validBlinkNodeId(-1, BLINK_MOTORSPORT));
}

static void testHaltech(uint8_t profile, uint32_t id, uint32_t heartbeatId) {
  constexpr auto mode = CAN_MODE_HALTECH_KEYPAD;
  KeypadSettings settings = {};
  settings.style = BLINK_MOTORSPORT;
  settings.blinkNodeId = 0x1F; // A custom Blink address must not affect Haltech.
  settings.haltechProfile = profile;
  bool compact = profile == HALTECH_2X4_A || profile == HALTECH_2X4_B;
  KeypadButtons keys;
  KeypadBus bus;
  ModeTxFrame frames[4];
  auto expectHeartbeat = [&]() { assert(frames[0].id == heartbeatId && frames[0].len == 1 && frames[0].data[0] == 5); };
  auto expectFrame = [&](uint32_t t, uint8_t first, uint8_t second) {
    uint8_t index = t == 0 ? 1 : 0;
    assert(keypadFrames(bus, mode, settings, keys, t, frames) == index + 1U);
    if (index) expectHeartbeat();
    const auto &frame = frames[index];
    assert(frame.id == id && frame.len == 3);
    assert(frame.data[0] == first && frame.data[1] == second && frame.data[2] == 0);
  };
  expectFrame(0, 0, 0);
  for (uint8_t key = 0; key < (compact ? 8U : 15U); key++) {
    keys.pressed = 1U << key;
    uint8_t bit = 1U << (key % 8U);
    expectFrame(key + 1U, key < 8 ? bit : 0U, key < 8 ? 0U : bit);
  }
  keys.pressed = 0xC181; // Keys 1, 8, 9, 15, and local-only 16.
  uint8_t second = compact ? 0U : 0x41U;
  expectFrame(16, 0x81, second);
  keys.pressed &= 0x7FFF;
  assert(keypadFrames(bus, mode, settings, keys, 17, frames) == 0);
  assert(keypadFrames(bus, mode, settings, keys, 115, frames) == 0);
  expectFrame(116, 0x81, second);
  keys.pressed = 0x8000;
  expectFrame(117, 0, 0);
  assert(keypadFrames(bus, mode, settings, keys, 149, frames) == 0);
  assert(keypadFrames(bus, mode, settings, keys, 150, frames) == 1);
  expectHeartbeat();
  assert(keypadFrames(bus, mode, settings, keys, 300, frames) == 2);
  expectHeartbeat();
  assert(frames[1].id == id && frames[1].len == 3);

  uint32_t lampId = id + 0x480U;
  uint8_t lights[8] = {0x22, 0, 0x62, 3, 0x80};
  assert(!keypadReceive(bus, mode, settings, lampId | 0x80000000U, lights, 5, frames[0]));
  assert(!keypadReceive(bus, mode, settings, lampId ^ 1U, lights, 5, frames[0]));
  assert(!keypadReceive(bus, mode, settings, lampId, lights, 4, frames[0]));
  assert(keypadReceive(bus, mode, settings, lampId, lights, 5, frames[0]));
  assert(frames[0].id == id + 0x400U && frames[0].len == 8 && frames[0].data[3] == 3);
  assert(frames[0].data[0] == (compact ? 0x22 : 0x60));
  for (uint8_t i = 4; i < 8; i++) assert(frames[0].data[i] == 0);
  lights[4] = 0;
  lights[7] = 1;
  assert(!keypadReceive(bus, mode, settings, lampId, lights, 8, frames[0]));
  lights[7] = 0;
  assert(keypadReceive(bus, mode, settings, lampId, lights, 8, frames[0]));
}

static void testHaltech3x5A() {
  constexpr auto mode = CAN_MODE_HALTECH_KEYPAD;
  KeypadSettings settings = {};
  KeypadButtons keys;
  KeypadBus bus;
  ModeTxFrame frames[4];
  auto heartbeat = [&]() { assert(frames[0].id == 0x70C && frames[0].len == 1 && frames[0].data[0] == 5); };
  auto keysFrame = [&](const ModeTxFrame &frame, uint8_t lo, uint8_t hi) {
    assert(frame.id == 0x18C && frame.len == 3 && frame.data[0] == lo && frame.data[1] == hi && frame.data[2] == 0);
  };
  assert(keypadFrames(bus, mode, settings, keys, 0, frames) == 1);
  heartbeat();
  assert(keypadFrames(bus, mode, settings, keys, 149, frames) == 0);
  assert(keypadFrames(bus, mode, settings, keys, 150, frames) == 1);
  heartbeat();
  for (uint8_t key = 0; key < 15U; key++) {
    keys.pressed = 1U << key;
    assert(keypadFrames(bus, mode, settings, keys, 151U + 2U * key, frames) == 1);
    uint8_t bit = 1U << (key % 8U);
    keysFrame(frames[0], key < 8U ? bit : 0U, key < 8U ? 0U : bit);
    keys.pressed = 0;
    assert(keypadFrames(bus, mode, settings, keys, 152U + 2U * key, frames) == 1);
    keysFrame(frames[0], 0, 0);
  }
  keys.pressed = 0x8000;
  assert(keypadFrames(bus, mode, settings, keys, 299, frames) == 0); // Local key 16 is not reported.
  keys.pressed = 0xC181;
  assert(keypadFrames(bus, mode, settings, keys, 300, frames) == 2);
  heartbeat();
  keysFrame(frames[1], 0x81, 0x41);
  assert(keypadFrames(bus, mode, settings, keys, 400, frames) == 0); // Held keys don't refresh.
  assert(keypadFrames(bus, mode, settings, keys, 450, frames) == 1);
  heartbeat();

  ModeTxFrame reply;
  HaltechLightWrite light;
  auto receive = [&](const CanMsg &msg) {
    return keypadReceive(bus, mode, settings, msg.id, msg.data, msg.data_length, reply, &light);
  };
  assert(!receive({0x60A, 5, {0x22, 0, 0x62, 1, 0xFF}}));
  assert(!receive({0x60D, 5, {0x22, 0, 0x62, 1, 0xFF}}));
  assert(!receive({0x8000060CU, 5, {0x22, 0, 0x62, 1, 0xFF}}));
  assert(!receive({0x60C, 5, {0x22, 0, 0x62, 7, 0xFF}}) && light == HaltechLightWrite::None);
  auto expectReply = [&](const CanMsg &msg, const uint8_t (&expected)[8], HaltechLightWrite command) {
    assert(receive(msg));
    assert(reply.id == 0x58C && reply.len == 8 && memcmp(reply.data, expected, 8) == 0);
    assert(light == command);
  };
  expectReply({0x60C, 5, {0x22, 0, 0x62, 4, 1}}, {0x60, 0, 0x62, 4}, HaltechLightWrite::Bank);
  expectReply({0x60C, 5, {0x22, 0, 0x62, 6, 0xFF}}, {0x60, 0, 0x62, 6}, HaltechLightWrite::Bank);
  expectReply({0x60C, 6, {0x22, 0x11, 0x64, 1, 0x99}}, {0x60, 0x11, 0x64, 1}, HaltechLightWrite::IndicatorBrightness);
  expectReply({0x60C, 6, {0x22, 0x11, 0x64, 2, 0x19}}, {0x60, 0x11, 0x64, 2}, HaltechLightWrite::None);
  expectReply({0x60C, 6, {0x22, 0x11, 0x64, 1, 0}}, {0x80, 0x11, 0x64, 1, 0x32, 0, 9, 6}, HaltechLightWrite::None);
}

static void testBlink(uint8_t style, uint8_t nodeId = 0x15) {
  KeypadSettings settings = {};
  settings.style = style;
  settings.haltechProfile = HALTECH_2X4_B;
  settings.blinkNodeId = nodeId;
  KeypadButtons keys;
  KeypadBus bus;
  ModeTxFrame frames[4];
  constexpr auto mode = CAN_MODE_BLINK_KEYPAD;
  keys.pressed = 0xC081; // Keys 1, 8, 15, and local-only 16.
  keys.phase[0] = keys.phase[7] = keys.phase[14] = 1;
  assert(keypadFrames(bus, mode, settings, keys, 0, frames) == 1);
  assert(frames[0].id == 0x700U + nodeId && frames[0].len == 1 && frames[0].data[0] == 0);
  uint8_t nmt[8] = {1, static_cast<uint8_t>(nodeId == 0x15U ? 0x16U : 0x15U)};
  keypadReceive(bus, mode, settings, 0, nmt, 2, frames[0]);
  assert(keypadFrames(bus, mode, settings, keys, 199, frames) == 0);
  nmt[1] = nodeId;
  nmt[7] = 0xFF;
  keypadReceive(bus, mode, settings, 0, nmt, 8, frames[0]);
  assert(keypadFrames(bus, mode, settings, keys, 199, frames) == 0);
  nmt[7] = 0;
  keypadReceive(bus, mode, settings, 0, nmt, 8, frames[0]);
  if (style == BLINK_MOTORSPORT) {
    assert(keypadFrames(bus, mode, settings, keys, 200, frames) == 3);
    for (uint8_t i = 0; i < 3; i++) {
      assert(frames[i].id == 0x180U + nodeId + 0x20U * i && frames[i].len == 8);
      assert(frames[i].data[0] == (1U << (2U * i)) && frames[i].data[1 + 2 * i] == 0x17);
      assert(frames[i].data[6] == 0 && frames[i].data[7] == 0);
    }
    keys.pressed = 0;
    assert(keypadFrames(bus, mode, settings, keys, 220, frames) == 3);
    assert(frames[0].data[0] == 0 && frames[0].data[1] == 0x16);
    keys.pressed = 1;
    keys.phase[0] = 2;
    assert(keypadFrames(bus, mode, settings, keys, 240, frames) == 3 && frames[0].data[1] == 0x29);
  } else {
    assert(keypadFrames(bus, mode, settings, keys, 200, frames) == 1);
    assert(frames[0].id == 0x180U + nodeId && frames[0].len == 5);
    assert(frames[0].data[0] == 0x81 && frames[0].data[1] == 0x40);
    assert(frames[0].data[2] == 0 && frames[0].data[3] == 0 && frames[0].data[4] == 2);
  }
  assert(keypadFrames(bus, mode, settings, keys, 1000, frames) == (style ? 4 : 2));
  assert(frames[0].id == 0x700U + nodeId && frames[0].data[0] == 5);
  nmt[0] = 2;
  nmt[1] = 0;
  keypadReceive(bus, mode, settings, 0, nmt, 2, frames[0]);
  assert(keypadFrames(bus, mode, settings, keys, 1100, frames) == 0);
  assert(keypadFrames(bus, mode, settings, keys, 2000, frames) == 1 && frames[0].data[0] == 4);
  nmt[0] = 0x81;
  keypadReceive(bus, mode, settings, 0, nmt, 2, frames[0]);
  assert(keypadFrames(bus, mode, settings, keys, 2100, frames) == 1 && frames[0].data[0] == 0);
}

static void testBlinkDiscovery(uint8_t node) {
  constexpr auto mode = CAN_MODE_BLINK_KEYPAD;
  KeypadSettings settings = {};
  settings.blinkNodeId = node;
  KeypadBus bus;
  ModeTxFrame reply;
  BlinkProgramming programming{125};
  const uint8_t probe[8] = {0x40, 0x18, 0x10, 0x01};
  const uint8_t expected[8] = {0x43, 0x18, 0x10, 0x01, 0xE2, 0x03};
  uint32_t requestId = 0x600U + node;
  auto scan = [&]() {
    uint8_t state = bus.blinkState;
    for (uint32_t id = 0x600U; id <= 0x67FU; ++id) {
      HaltechLightWrite light = HaltechLightWrite::Bank;
      assert(keypadReceive(bus, mode, settings, id, probe, sizeof(probe), reply, &light, &programming) == (id == requestId));
      assert(light == HaltechLightWrite::None && programming.write.setting == BlinkSetting::None);
      if (id == requestId) {
        assert(reply.id == 0x580U + node && reply.len == 8 && memcmp(reply.data, expected, sizeof(expected)) == 0);
      }
    }
    assert(bus.blinkState == state);
  };
  scan(); // Pre-operational.
  const uint8_t start[8] = {0x01}; // PCLink's padded broadcast NMT Start before scanning.
  assert(!keypadReceive(bus, mode, settings, 0, start, sizeof(start), reply) && bus.blinkState == 5);
  scan();

  assert(!keypadReceive(bus, mode, settings, requestId | 0x80000000U, probe, 8, reply));
  assert(!keypadReceive(bus, mode, settings, requestId, probe, 7, reply));
  const uint8_t otherRead[8] = {0x40, 0x18, 0x10, 0x04};
  const uint8_t write[8] = {0x23, 0x18, 0x10, 0x01, 0xE2, 0x03};
  assert(!keypadReceive(bus, mode, settings, requestId, otherRead, 8, reply));
  assert(!keypadReceive(bus, mode, settings, requestId, write, 8, reply));
  assert(!keypadReceive(bus, CAN_MODE_HALTECH_KEYPAD, settings, 0x60C, probe, 8, reply));
  const uint8_t stop[2] = {0x02};
  assert(!keypadReceive(bus, mode, settings, 0, stop, sizeof(stop), reply) && bus.blinkState == 4);
  assert(!keypadReceive(bus, mode, settings, requestId, probe, 8, reply));
  keypadReceive(bus, mode, settings, 0, start, sizeof(start), reply);
  settings.style = BLINK_MOTORSPORT;
  assert(!keypadReceive(bus, mode, settings, requestId, probe, 8, reply));
}

static void testBlinkProgramming() {
  constexpr auto mode = CAN_MODE_BLINK_KEYPAD;
  KeypadSettings settings = {};
  KeypadBus bus;
  ModeTxFrame reply;
  BlinkProgramming programming{125, 0x3F, 0x2D};
  auto exchange = [&](const uint8_t (&request)[8], const uint8_t (&expected)[8], uint32_t replyId = 0x595) {
    assert(keypadReceive(bus, mode, settings, 0x600U + settings.blinkNodeId, request, 8, reply, nullptr, &programming));
    assert(reply.id == replyId && reply.len == 8 && memcmp(reply.data, expected, 8) == 0);
  };
  exchange({0x40, 0x10, 0x20, 0}, {0x4F, 0x10, 0x20, 0, 4});
  const uint16_t rates[] = {1000, 0, 500, 250, 125, 0, 0, 0};
  for (uint8_t code = 0; code < 8; ++code) {
    if (rates[code]) {
      exchange({0x2F, 0x10, 0x20, 0, code}, {0x60, 0x10, 0x20, 0});
      assert(programming.write.setting == BlinkSetting::Bitrate && programming.write.value == rates[code]);
    } else {
      exchange({0x2F, 0x10, 0x20, 0, code}, {0x80, 0x10, 0x20, 0, 0x30, 0, 9, 6});
      assert(programming.write.setting == BlinkSetting::None);
    }
    assert(programming.bitrateKbps == 125); // Apply only after sending the reply.
  }
  const uint8_t padded[8] = {0x2F, 0x10, 0x20, 0, 2, 1};
  assert(!keypadReceive(bus, mode, settings, 0x615, padded, 8, reply, nullptr, &programming));
  assert(programming.write.setting == BlinkSetting::None);

  exchange({0x2F, 0x03, 0x20, 1, 0}, {0x60, 0x03, 0x20, 1});
  assert(programming.write.setting == BlinkSetting::Brightness && programming.write.value == 0);
  exchange({0x2F, 0x03, 0x20, 5, 0x2D}, {0x60, 0x03, 0x20, 5});
  assert(programming.write.setting == BlinkSetting::StartupBrightness && programming.write.value == 0x2D);
  exchange({0x40, 0x03, 0x20, 1}, {0x4F, 0x03, 0x20, 1, 0x3F});
  exchange({0x40, 0x03, 0x20, 5}, {0x4F, 0x03, 0x20, 5, 0x2D});
  exchange({0x2F, 0x03, 0x20, 5, 0x40}, {0x80, 0x03, 0x20, 5, 0x30, 0, 9, 6});
  exchange({0x2F, 0x03, 0x20, 6, 0x10}, {0x80, 0x03, 0x20, 6, 0x11, 0, 9, 6}); // No backlight.

  exchange({0x2F, 0x13, 0x20, 0, 0}, {0x80, 0x13, 0x20, 0, 0x30, 0, 9, 6});
  exchange({0x2F, 0x13, 0x20, 0, 0x17}, {0x60, 0x13, 0x20, 0}, 0x597);
  assert(programming.write.setting == BlinkSetting::NodeId && programming.write.value == 0x17 && settings.blinkNodeId == 0x15);
  settings.blinkNodeId = 0x17;
  exchange({0x40, 0x13, 0x20, 0}, {0x4F, 0x13, 0x20, 0, 0x17}, 0x597);
  const uint8_t reset[2] = {0x82, 0x17};
  assert(!keypadReceive(bus, mode, settings, 0, reset, 2, reply, nullptr, &programming));
  assert(programming.reset && programming.write.setting == BlinkSetting::None);
  settings.style = BLINK_MOTORSPORT;
  exchange({0x2F, 0x13, 0x20, 0, 32}, {0x80, 0x13, 0x20, 0, 0x30, 0, 9, 6}, 0x597);
  exchange({0x2F, 0x13, 0x20, 0, 0}, {0x60, 0x13, 0x20, 0}, 0x580);
  assert(programming.write.setting == BlinkSetting::NodeId && programming.write.value == 0);
}

int main() {
  testRoutes(4);
  testRoutes(8);
  testInputLevels(4);
  testInputLevels(8);
  testSavedTriggers();
  testHaltech(HALTECH_2X4_A, 0x18A, 0x70A);
  testHaltech(HALTECH_2X4_B, 0x18B, 0x70B);
  testHaltech(HALTECH_3X5_B, 0x18D, 0x70D);
  testHaltech3x5A();
  testBlink(0);
  testBlink(BLINK_MOTORSPORT);
  testBlink(0, 0x7F);
  testBlink(BLINK_MOTORSPORT, 0);
  testBlinkDiscovery(0x15);
  testBlinkDiscovery(0x16);
  testBlinkProgramming();
  std::puts("Keypad tests passed");
}

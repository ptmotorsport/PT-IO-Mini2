#include "keypad_lights.h"
#include <cassert>
#include <cstdio>

static constexpr uint32_t GREEN = 0x002000;
static constexpr uint32_t ORANGE = 0x200C00;
static constexpr uint32_t RED = 0x200000;
static constexpr uint32_t BLUE = 0x000020;

static uint32_t pixel(const KeypadLights &lights, uint8_t mode, uint8_t style, uint8_t key,
                      uint32_t now = 0, uint16_t localOn = 0xFFFF, bool canOverride = true,
                      uint8_t profile = HALTECH_3X5_A) {
  KeypadSettings settings = {};
  settings.style = style;
  settings.haltechProfile = profile;
  uint8_t grb[KEYPAD_PIXEL_BYTES] = {0x13, 0x24, 0x35};
  keypadRenderLights(lights, mode, settings, canOverride, localOn, now, grb);
  assert(grb[0] == 0x13 && grb[1] == 0x24 && grb[2] == 0x35); // Status pixel stays untouched.
  const uint8_t *p = grb + key * 3U;
  return (static_cast<uint32_t>(p[1]) << 16) | (static_cast<uint32_t>(p[0]) << 8) | p[2];
}

static void testLocalLatching() {
  KeypadButtons keys;
  KeypadOutputs outputs;
  KeypadLights lights;
  KeypadSettings settings = {0, {-1, -16, 2, -1}, 0x02}; // DI1 low, AV8 high, DI2 momentary, DI1 low.
  uint16_t avi[8] = {};
  auto sample = [&](uint32_t now, uint16_t lowDi, uint16_t av8) {
    avi[7] = av8;
    keypadSample(keys, lowDi, 8, avi, 8, 20, now);
    keypadUpdateOutputs(outputs, keys, settings, 8);
  };
  auto color = [&](uint8_t key, bool canOverride = false) {
    uint16_t localOn = keypadLocalLightMask(keys, settings, outputs, !canOverride);
    return pixel(lights, CAN_MODE_BLINK_KEYPAD, 0, key, 0, localOn, canOverride);
  };

  sample(0, 0, 0);
  sample(20, 0, 0);
  assert(color(1) == 0 && color(16) == 0);
  sample(30, 3, 8192);
  sample(50, 3, 8192);
  assert(color(1) == GREEN && color(2) == GREEN && color(16) == GREEN);
  assert((keys.pressed & 0x8000U) == 0); // AV8 triggers high, not a CAN key press.
  sample(60, 0, 0);
  sample(80, 0, 0);
  assert(color(1) == GREEN && color(2) == 0 && color(16) == GREEN); // Latches survive release.
  assert(color(1, true) == GREEN && color(16, true) == GREEN); // Active DPOs can light uncommanded keys.
  keypadBlinkLightsReceive(lights, settings, {0x215, 8, {0}});
  assert(color(1, true) == 0 && color(1) == GREEN && color(16, true) == GREEN);
  lights = {};

  sample(90, 1, 8192);
  sample(110, 1, 8192);
  assert((keys.pressed & 1U) != 0 && color(1) == GREEN && color(1, true) == 0 && color(16) == 0);
  sample(120, 0, 8192);
  sample(140, 0, 8192);
  assert(color(1) == 0); // The press lit key 1 in Follow Buttons, but the latch is off after release.
  outputs.sinking = 0x08; // A second latched DPO assigned to DI1 is still on.
  assert(color(1) == GREEN && color(1, true) == GREEN);
}

static void testLocalRouteOwnership() {
  KeypadButtons keys;
  keys.pressed = 0x05; // Key 1 is routed, key 3 is not.
  KeypadSettings settings = {0, {-1, 2}, 0x02};
  KeypadOutputs outputs;
  outputs.sinking = 0x82; // DPO2 is on; DPO8 has no key assigned.
  assert(keypadLocalLightMask(keys, settings, outputs, true) == 0x07);
  assert(keypadLocalLightMask(keys, settings, outputs, false) == 0x02);
  outputs.sinking = 0x80;
  assert(keypadLocalLightMask(keys, settings, outputs, true) == 0x05);
  assert(keypadLocalLightMask(keys, settings, outputs, false) == 0);
}

static void testCanopen() {
  KeypadLights lights;
  KeypadSettings settings = {};
  constexpr auto mode = CAN_MODE_BLINK_KEYPAD;
  auto receive = [&](const CanMsg &msg) { keypadBlinkLightsReceive(lights, settings, msg); };
  assert(pixel(lights, mode, 0, 1, 0, 0x8001) == GREEN); // First external pixel.
  assert(pixel(lights, mode, 0, 2, 0, 0x8001) == 0);
  assert(pixel(lights, mode, 0, 16, 0, 0x8001) == GREEN);
  receive({0x80000215U, 8, {0}});
  receive({0x215, 5, {0}});
  assert(lights.commanded == 0);

  receive({0x215, 8, {1, 0x40, 1, 0, 0x10, 0x40}});
  assert(pixel(lights, mode, 0, 1) == ORANGE); // Red + green, per the manual's amber example.
  assert(pixel(lights, mode, 0, 5) == BLUE);
  assert(pixel(lights, mode, 0, 15) == (RED | BLUE));
  assert(pixel(lights, mode, 0, 2) == 0); // Explicit ECU off overrides a held key.
  assert(pixel(lights, mode, 0, 2, 0, 0xFFFF, false) == GREEN);
  assert(pixel(lights, mode, 0, 16) == GREEN); // Not addressable over CAN.

  receive({0x215, 8, {1}});
  receive({0x315, 8, {1, 0, 0, 0, 1}});
  assert(pixel(lights, mode, 0, 1, 0) == RED);
  assert(pixel(lights, mode, 0, 1, 500) == BLUE); // Alternate red/blue, not red/magenta.
  receive({0x415, 8, {0x1F}});
  receive({0x415, 8, {0x40}}); // Invalid brightness must not change anything.
  assert(pixel(lights, mode, 0, 1, 0) == 0x100000);
  assert(pixel(lights, mode, 0, 16) == GREEN);
  receive({0x315, 8, {0}});
  assert(pixel(lights, mode, 0, 1, 500) == 0x100000); // Clear flashing only; steady red remains.
  receive({0x215, 8, {0}});
  assert(pixel(lights, mode, 0, 1) == 0);
}

static void testMotorsport() {
  KeypadLights lights;
  KeypadSettings settings = {};
  settings.style = BLINK_MOTORSPORT;
  constexpr auto mode = CAN_MODE_BLINK_KEYPAD;
  auto receive = [&](const CanMsg &msg) { keypadBlinkLightsReceive(lights, settings, msg); };
  auto color = [&](uint8_t key, uint32_t now = 0) { return pixel(lights, mode, BLINK_MOTORSPORT, key, now); };
  receive({0x215, 8, {2, 8, 0, 0, 5, 0x10, 6, 0}});
  assert(color(1) == GREEN && color(2) == ORANGE && color(5) == (GREEN | BLUE));
  assert(color(6) == GREEN); // No command for this group yet.
  receive({0x235, 8, {0, 3, 0, 7, 1}});
  receive({0x255, 8, {1, 0, 4, 0, 6}});
  assert(color(6) == 0 && color(7) == BLUE && color(9) == (RED | GREEN | BLUE));
  assert(color(10) == RED && color(11) == RED && color(13) == (RED | GREEN) && color(15) == 0x100020);
  receive({0x235, 8, {9, 1, 1, 1, 0xFF}}); // Invalid palette code rejects the entire group.
  assert(color(6) == 0 && color(7) == BLUE && color(10) == RED);
  receive({0x335, 8, {0, 3, 0, 0, 7}});
  assert(color(7, 0) == 0 && color(7, 500) == BLUE);
  assert(color(10, 0) == RED && color(10, 500) == (RED | GREEN | BLUE));
  assert(color(2, 500) == ORANGE && color(15, 500) == 0x100020);
  receive({0x235, 8, {0, 2}});
  assert(color(7, 0) == GREEN && color(7, 500) == GREEN && color(10, 500) == 0);
}

static void testCanopenPeriodicLedMasks() {
  KeypadLights lights;
  KeypadSettings settings = {};
  settings.blinkNodeId = 0x16;
  constexpr auto mode = CAN_MODE_BLINK_KEYPAD;
  const CanMsg steady = {0x216, 8, {0, 0, 1}}; // Key 1 steady green.
  const CanMsg flash = {0x316, 8, {0, 0, 2}}; // Key 2 flashing green.
  const CanMsg clear = {0x316, 8, {}};
  keypadBlinkLightsReceive(lights, settings, {0x215, 8, {0, 0, 1}});
  keypadBlinkLightsReceive(lights, settings, {0x315, 8, {0, 0, 2}});
  keypadBlinkLightsReceive(lights, settings, {0x415, 8, {0}});
  assert(lights.commanded == 0 && keypadBlinkBrightness(lights, settings) == 0x3F); // Ignore the old address.

  for (uint32_t now = 0; now <= 1000; now += 20) {
    // An ECU may refresh both frames. Neither may cancel the other's mask.
    keypadBlinkLightsReceive(lights, settings, (now % 40U) ? flash : steady);
    keypadBlinkLightsReceive(lights, settings, (now % 40U) ? steady : flash);
    assert(pixel(lights, mode, 0, 1, now) == GREEN);
    assert(pixel(lights, mode, 0, 2, now) == ((now / 500U) & 1U ? GREEN : 0U));
  }
  keypadBlinkLightsReceive(lights, settings, clear);
  assert(pixel(lights, mode, 0, 1, 500) == GREEN && pixel(lights, mode, 0, 2, 500) == 0);
  keypadBlinkLightsReceive(lights, settings, {0x416, 8, {0}});
  assert(pixel(lights, mode, 0, 1, 500) == 0x000100); // Minimum brightness, not off.

  keypadBlinkLightsReceive(lights, settings, {0x216, 8, {}});
  keypadBlinkLightsReceive(lights, settings, {0x316, 8, {0, 0, 1}});
  assert(pixel(lights, mode, 0, 1, 1000) == 0 && pixel(lights, mode, 0, 1, 1500) == 0x000100);
  keypadBlinkLightsReceive(lights, settings, clear);
  assert(pixel(lights, mode, 0, 1, 1500) == 0); // Off beats a local on even at minimum brightness.
}

static void testBlinkStartupBrightness() {
  KeypadSettings settings = {};
  settings.blinkStartupBrightness = 31;
  KeypadLights lights;
  auto green = [&]() {
    keypadBlinkLightsReceive(lights, settings, {0x215, 8, {0, 0, 1}});
    uint8_t grb[KEYPAD_PIXEL_BYTES] = {0x12, 0x23, 0x34};
    keypadRenderLights(lights, CAN_MODE_BLINK_KEYPAD, settings, true, 0, 0, grb);
    assert(grb[0] == 0x12 && grb[1] == 0x23 && grb[2] == 0x34); // Status LED is separate.
    return grb[3];
  };
  assert(green() == 16);
  lights.blinkBrightness = 0; // Same raw level used by the temporary SDO write.
  assert(green() == 1);
  lights.clearIndicators(); // CAN is restarted or the lighting mode changes, not a Blink reset.
  assert(lights.commanded == 0 && green() == 1);
  keypadBlinkLightsReceive(lights, settings, {0x415, 8, {0x3F}});
  assert(green() == 32 && keypadBlinkBrightness(lights, settings) == 0x3F);
  lights = {};
  assert(green() == 16); // Reset restores saved startup brightness.
}

static void testHaltech() {
  KeypadLights lights;
  KeypadBus bus;
  ModeTxFrame reply;
  constexpr auto mode = CAN_MODE_HALTECH_KEYPAD;
  KeypadSettings settings = {};
  settings.haltechProfile = HALTECH_2X4_A;
  auto receive = [&](const CanMsg &msg) {
    HaltechLightWrite command;
    keypadReceive(bus, mode, settings, msg.id, msg.data, msg.data_length, reply, &command);
    keypadHaltechLightsReceive(lights, command, msg.data);
  };
  auto color = [&](uint8_t key) { return pixel(lights, mode, 0, key, 0, 0xFFFF, true, settings.haltechProfile); };
  receive({0x60A, 5, {0x22, 0, 0x62, 1, 0xC3}});
  assert(color(1) == ORANGE && color(3) == ORANGE);
  receive({0x60A, 5, {0x22, 0, 0x62, 2, 1}});
  assert(color(3) == RED); // Key 3 is split across banks 1 and 2.
  receive({0x60A, 5, {0x22, 0, 0x62, 2, 0x80}});
  assert(color(3) == ORANGE && color(6) == GREEN);
  receive({0x60A, 5, {0x22, 0, 0x62, 3, 3}});
  assert(color(6) == RED);
  receive({0x60A, 5, {0x22, 0, 0x62, 1, 0}});
  assert(color(1) == 0 && color(6) == RED);
  receive({0x60A, 5, {0x22, 0, 0x62, 4, 0xFF}}); // No confirmed A commands beyond key 8.
  receive({0x60A, 6, {0x22, 0x11, 0x64, 2, 0, 0}}); // Backlight is not a key indicator.
  assert(color(6) == RED && color(9) == GREEN);
  receive({0x60A, 6, {0x22, 0x11, 0x64, 1, 128, 0}});
  assert(color(6) == 0x100000);
  receive({0x60A, 5, {0x22, 0, 0x62, 3, 0x80}});
  assert(color(8) == 0x100000);
}

static void testHaltechColors(uint8_t profile, uint32_t lampId, uint8_t keys) {
  KeypadBus bus;
  KeypadSettings settings = {};
  settings.haltechProfile = profile;
  constexpr auto mode = CAN_MODE_HALTECH_KEYPAD;
  const uint32_t colors[] = {GREEN, ORANGE, RED};
  for (uint8_t key = 1; key <= keys; key++) {
    KeypadLights lights;
    auto applyBank = [&](uint8_t bank, uint8_t bits, uint8_t length) {
      uint8_t data[8] = {0x22, 0x00, 0x62, bank, bits};
      ModeTxFrame reply;
      HaltechLightWrite command;
      assert(keypadReceive(bus, mode, settings, lampId, data, length, reply, &command));
      assert(command == HaltechLightWrite::Bank);
      keypadHaltechLightsReceive(lights, command, data);
    };
    for (uint8_t c = 0; c < 3; c++) {
      uint8_t bit = 3U * (key - 1U) + c;
      uint8_t bank = 1U + bit / 8U;
      applyBank(bank, 1U << (bit % 8U), 5);
      for (uint8_t other = 1; other <= KEYPAD_STRIP_PIXELS; other++) {
        assert(pixel(lights, mode, 0, other, 0, 0, true, profile) == (other == key ? colors[c] : 0U));
      }
      applyBank(bank, 0, 8);
      uint16_t localOn = 1U << (key - 1U);
      assert(pixel(lights, mode, 0, key, 0, localOn, true, profile) == 0); // Explicit ECU off defeats a local on.
      assert(pixel(lights, mode, 0, key, 0, localOn, false, profile) == GREEN);
    }
  }
}

static void testHaltech3x5Preview() {
  KeypadLights lights;
  KeypadBus bus;
  constexpr auto mode = CAN_MODE_HALTECH_KEYPAD;
  KeypadSettings settings = {};
  auto receive = [&](const CanMsg &msg) {
    ModeTxFrame reply;
    HaltechLightWrite command;
    assert(keypadReceive(bus, mode, settings, msg.id, msg.data, msg.data_length, reply, &command));
    keypadHaltechLightsReceive(lights, command, msg.data);
  };

  receive({0x60C, 6, {0x22, 0x11, 0x64, 1, 0xFF, 0}});
  for (uint8_t bank = 1; bank <= 6U; bank++) receive({0x60C, 5, {0x22, 0, 0x62, bank, 0xFF}});
  assert(lights.commanded == 0x7FFFU);
  for (uint8_t key = 1; key <= 15U; key++) assert(pixel(lights, mode, 0, key) == RED);
  assert(pixel(lights, mode, 0, 16) == GREEN);

  receive({0x60C, 6, {0x22, 0x11, 0x64, 2, 0x19, 0}}); // Backlight is acknowledged, not displayed.
  receive({0x60C, 6, {0x22, 0x11, 0x64, 1, 0x00, 0}}); // NSP's 0% request was rejected by the keypad.
  assert(pixel(lights, mode, 0, 15) == RED);
  for (uint8_t bank = 1; bank <= 6U; bank++) receive({0x60C, 5, {0x22, 0, 0x62, bank, 0}});
  for (uint8_t key = 1; key <= 15U; key++) assert(pixel(lights, mode, 0, key) == 0);

  receive({0x60C, 5, {0x22, 0, 0x62, 4, 1}}); // Captured Key 9 green.
  assert(pixel(lights, mode, 0, 8) == 0 && pixel(lights, mode, 0, 9) == GREEN && pixel(lights, mode, 0, 10) == 0);
  receive({0x60C, 6, {0x22, 0x11, 0x64, 1, 0x7F, 0}});
  assert(pixel(lights, mode, 0, 9) == 0x001000);

  receive({0x60C, 6, {0x22, 0x11, 0x64, 1, 0x01, 0}});
  assert(pixel(lights, mode, 0, 9) == 0x000100); // Minimum nonzero Haltech brightness.
  receive({0x60C, 5, {0x22, 0, 0x62, 4, 0}});
  assert(pixel(lights, mode, 0, 9) == 0);
}

int main() {
  testLocalLatching();
  testLocalRouteOwnership();
  testCanopen();
  testCanopenPeriodicLedMasks();
  testBlinkStartupBrightness();
  testMotorsport();
  testHaltech();
  testHaltechColors(HALTECH_2X4_A, 0x60A, 8);
  testHaltechColors(HALTECH_2X4_B, 0x60B, 8);
  testHaltechColors(HALTECH_3X5_A, 0x60C, 15);
  testHaltechColors(HALTECH_3X5_B, 0x60D, 15);
  testHaltech3x5Preview();
  std::puts("Keypad NeoPixel tests passed");
}

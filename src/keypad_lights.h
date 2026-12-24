#pragma once

#include "keypad.h"

enum KeypadLighting : uint8_t {
  KEYPAD_LIGHTS_OFF = 0,
  KEYPAD_LIGHTS_LOCAL = 1,
  KEYPAD_LIGHTS_CAN = 2,
};

constexpr uint8_t KEYPAD_STRIP_PIXELS = 16;
constexpr uint8_t KEYPAD_PIXEL_BYTES = (1U + KEYPAD_STRIP_PIXELS) * 3U;

struct KeypadLights {
  uint16_t commanded = 0;
  uint64_t haltechBits = 0;
  uint8_t steady[15] = {};
  uint8_t blink[15] = {};
  uint8_t brightness = 255;
  uint8_t blinkBrightness = 0xFF; // No temporary Blink brightness override.

  void clearIndicators() {
    uint8_t level = blinkBrightness;
    *this = {};
    blinkBrightness = level;
  }
};

inline uint8_t keypadBlinkBrightness(const KeypadLights &lights, const KeypadSettings &settings) {
  return lights.blinkBrightness <= BLINK_MAX_BRIGHTNESS ? lights.blinkBrightness : settings.blinkStartupBrightness;
}

void keypadHaltechLightsReceive(KeypadLights &lights, HaltechLightWrite command, const uint8_t *data);
void keypadBlinkLightsReceive(KeypadLights &lights, const KeypadSettings &settings, const CanMsg &msg);
uint16_t keypadLocalLightMask(const KeypadButtons &keys, const KeypadSettings &settings,
                              const KeypadOutputs &outputs, bool followButtons);
void keypadRenderLights(const KeypadLights &lights, uint8_t mode, const KeypadSettings &settings, bool canOverride,
                        uint16_t localOn, uint32_t now, uint8_t grb[KEYPAD_PIXEL_BYTES]);

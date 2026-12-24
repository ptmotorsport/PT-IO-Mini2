#pragma once

#include "can_modes.h"

constexpr uint8_t DEFAULT_BLINK_NODE_ID = 0x15;
constexpr uint8_t BLINK_MOTORSPORT = 1;
constexpr uint8_t BLINK_MAX_BRIGHTNESS = 0x3F;

enum HaltechKeypadProfile : uint8_t {
  HALTECH_3X5_A = 0,
  HALTECH_3X5_B = 1,
  HALTECH_2X4_A = 2,
  HALTECH_2X4_B = 3,
};

struct KeypadSettings {
  uint8_t style;
  int8_t routes[8];  // 0 = unassigned; +key = momentary, -key = latching.
  uint8_t triggerHighMask = 0; // Per DPO: 1 = input HIGH triggers, 0 = input LOW triggers.
  uint8_t haltechProfile = HALTECH_3X5_A;
  uint8_t blinkNodeId = DEFAULT_BLINK_NODE_ID;
  uint8_t blinkStartupBrightness = BLINK_MAX_BRIGHTNESS;
};

constexpr uint16_t KEYPAD_EEPROM_MAGIC = 0x4B05;
struct KeypadRecord {
  uint16_t magic;
  uint16_t crc;
  KeypadSettings settings;
};

uint16_t keypadSettingsCrc(const KeypadSettings &settings);
bool readKeypadRecord(const KeypadRecord &record, KeypadSettings &settings, uint8_t keyCount, uint8_t dpoCount);
bool migrateLegacyHaltechMode(uint8_t &mode, KeypadSettings &settings);

inline bool validHaltechKeypadProfile(int profile) {
  return profile >= HALTECH_3X5_A && profile <= HALTECH_2X4_B;
}

inline bool validBlinkNodeId(int nodeId, uint8_t style) {
  return style == BLINK_MOTORSPORT ? nodeId >= 0 && nodeId <= 0x1F
                                  : style == 0 && nodeId >= 1 && nodeId <= 0x7F;
}

inline bool validKeypadRoute(int route, uint8_t keyCount) {
  return route >= -static_cast<int>(keyCount) && route <= keyCount;
}

inline bool validKeypadTriggerMask(int mask, uint8_t dpoCount) {
  return mask >= 0 && mask < (1 << dpoCount);
}

struct KeypadButtons {
  uint16_t pressed = 0;
  uint16_t raw = 0;
  uint16_t valid = 0;
  uint16_t settled = 0;
  uint16_t armed = 0;
  uint32_t changedAt[16] = {};
  uint8_t phase[16] = {};  // Press count modulo 12 (for 2-, 3- and 4-step states).
};

void keypadSample(KeypadButtons &keys, uint16_t pressedDi, uint8_t diCount,
                  const uint16_t *avi, uint8_t aviCount, uint8_t debounceMs, uint32_t now);

struct KeypadOutputs {
  uint8_t armed = 0;
  uint8_t sinking = 0;
};

void keypadUpdateOutputs(KeypadOutputs &outputs, const KeypadButtons &keys,
                         const KeypadSettings &settings, uint8_t dpoCount);

struct KeypadBus {
  uint32_t lastKeysMs = 0;
  uint32_t lastStatusMs = 0;
  uint16_t lastKeys = 0;
  uint8_t blinkState = 0x7F;
  bool bootPending = true;
  bool keysPending = true;
};

enum class HaltechLightWrite : uint8_t { None, Bank, IndicatorBrightness };

enum class BlinkSetting : uint8_t { None, Bitrate, NodeId, Brightness, StartupBrightness };

struct BlinkWrite {
  BlinkSetting setting = BlinkSetting::None;
  uint16_t value = 0;
};

struct BlinkProgramming {
  uint16_t bitrateKbps;
  uint8_t brightness = 0xFF; // No indicator hardware if outside the Blink range.
  uint8_t startupBrightness = 0xFF;
  BlinkWrite write = {};
  bool reset = false;
};

bool keypadReceive(KeypadBus &bus, uint8_t mode, const KeypadSettings &settings, uint32_t id, const uint8_t *data,
                   uint8_t len, ModeTxFrame &reply, HaltechLightWrite *light = nullptr,
                   BlinkProgramming *programming = nullptr);
uint8_t keypadFrames(KeypadBus &bus, uint8_t mode, const KeypadSettings &settings, const KeypadButtons &keys,
                     uint32_t now, ModeTxFrame frames[4]);

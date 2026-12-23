#include "keypad.h"
#include <stddef.h>

static constexpr uint8_t HALTECH_NODES[] = {0x0C, 0x0D, 0x0A, 0x0B};

static uint16_t settingsCrc(const KeypadSettings &settings, size_t count) {
  uint16_t crc = 0xFFFF;
  const auto *bytes = reinterpret_cast<const uint8_t *>(&settings);
  for (size_t i = 0; i < count; i++) {
    crc ^= static_cast<uint16_t>(bytes[i]) << 8;
    for (uint8_t n = 0; n < 8; n++) crc = (crc << 1) ^ ((crc & 0x8000U) ? 0x1021U : 0U);
  }
  return crc;
}

uint16_t keypadSettingsCrc(const KeypadSettings &settings) {
  return settingsCrc(settings, sizeof(settings));
}

bool readKeypadRecord(const KeypadRecord &record, KeypadSettings &settings, uint8_t keyCount, uint8_t dpoCount) {
  static_assert(offsetof(KeypadSettings, triggerHighMask) == 9 && offsetof(KeypadSettings, haltechProfile) == 10 &&
                offsetof(KeypadSettings, blinkNodeId) == 11 && offsetof(KeypadSettings, blinkStartupBrightness) == 12 &&
                sizeof(KeypadRecord) == 18, "Keypad EEPROM layout changed");
  bool v1 = record.magic == 0x4B01U;
  bool v2 = record.magic == 0x4B02U;
  bool v3 = record.magic == 0x4B03U;
  bool v4 = record.magic == 0x4B04U;
  bool hasBrightness = record.magic == KEYPAD_EEPROM_MAGIC;
  bool hasNode = v4 || hasBrightness;
  if ((!v1 && !v2 && !v3 && !hasNode) || record.settings.style > BLINK_MOTORSPORT) return false;
  size_t count = v1 ? offsetof(KeypadSettings, triggerHighMask) :
                 v2 ? offsetof(KeypadSettings, haltechProfile) :
                 v3 ? offsetof(KeypadSettings, blinkNodeId) :
                 v4 ? offsetof(KeypadSettings, blinkStartupBrightness) : sizeof(KeypadSettings);
  if (record.crc != settingsCrc(record.settings, count)) return false;
  if (!v1 && !validKeypadTriggerMask(record.settings.triggerHighMask, dpoCount)) return false;
  if (!v1 && !v2 && !validHaltechKeypadProfile(record.settings.haltechProfile)) return false;
  if (hasNode && !validBlinkNodeId(record.settings.blinkNodeId, record.settings.style)) return false;
  if (hasBrightness && record.settings.blinkStartupBrightness > BLINK_MAX_BRIGHTNESS) return false;
  for (uint8_t i = 0; i < dpoCount; i++) {
    if (!validKeypadRoute(record.settings.routes[i], keyCount)) return false;
  }
  settings = record.settings;
  if (v1) settings.triggerHighMask = 0;
  if (v1 || v2) settings.haltechProfile = HALTECH_3X5_A;
  if (!hasNode) settings.blinkNodeId = DEFAULT_BLINK_NODE_ID;
  if (!hasBrightness) settings.blinkStartupBrightness = BLINK_MAX_BRIGHTNESS;
  return true;
}

bool migrateLegacyHaltechMode(uint8_t &mode, KeypadSettings &settings) {
  switch (mode) {
    case CAN_MODE_LEGACY_HALTECH_KEYPAD_B: settings.haltechProfile = HALTECH_3X5_B; break;
    case CAN_MODE_LEGACY_HALTECH_KEYPAD_A_8: settings.haltechProfile = HALTECH_2X4_A; break;
    default: return false;
  }
  mode = CAN_MODE_HALTECH_KEYPAD;
  return true;
}

void keypadSample(KeypadButtons &keys, uint16_t pressedDi, uint8_t diCount,
                  const uint16_t *avi, uint8_t aviCount, uint8_t debounceMs, uint32_t now) {
  uint16_t valid = (1U << diCount) - 1U;
  uint16_t raw = pressedDi & valid;
  if (avi != nullptr) {
    for (uint8_t i = 0; i < aviCount; i++) {
      uint16_t bit = 1U << (diCount + i);
      // Grounded switch: press at 1 V, release at 2 V (14-bit, 5 V full scale).
      if (avi[i] <= 3276U) {
        raw |= bit;
        valid |= bit;
      } else if (avi[i] >= 6554U) {
        valid |= bit;
      } else {
        raw |= keys.raw & bit;
        valid |= keys.valid & bit;
      }
    }
  }

  uint16_t changed = (keys.raw ^ raw) | (keys.valid ^ valid);
  keys.raw = raw;
  keys.valid = valid;
  keys.settled = 0;
  keys.armed &= valid;
  for (uint8_t i = 0; i < diCount + aviCount; i++) {
    uint16_t bit = 1U << i;
    if (!(valid & bit)) {
      keys.pressed &= ~bit;
      keys.phase[i] = 0;
      continue;
    }
    if (changed & bit) keys.changedAt[i] = now;
    if (now - keys.changedAt[i] < debounceMs) continue;
    keys.settled |= bit;
    if (!(raw & bit)) {
      keys.armed |= bit;
      keys.pressed &= ~bit;
    } else if ((keys.armed & bit) && !(keys.pressed & bit)) {
      keys.pressed |= bit;
      keys.phase[i] = (keys.phase[i] + 1U) % 12U;
    }
  }
}

void keypadUpdateOutputs(KeypadOutputs &outputs, const KeypadButtons &keys,
                         const KeypadSettings &settings, uint8_t dpoCount) {
  for (uint8_t i = 0; i < dpoCount; i++) {
    int route = settings.routes[i];
    uint8_t out = 1U << i;
    uint16_t input = route == 0 ? 0U : (1U << ((route < 0 ? -route : route) - 1));
    if (!(keys.valid & input)) {
      outputs.armed &= ~out;
      outputs.sinking &= ~out;
      continue;
    }
    if (!(keys.settled & input)) continue;

    bool inputHigh = (keys.raw & input) == 0U;
    bool triggerHigh = (settings.triggerHighMask & out) != 0U;
    if (inputHigh != triggerHigh) {
      outputs.armed |= out;
      if (route > 0) outputs.sinking &= ~out;
    } else if (outputs.armed & out) {
      outputs.armed &= ~out;
      if (route > 0) outputs.sinking |= out;
      else outputs.sinking ^= out;
    }
  }
}

static bool blinkSdoReceive(const KeypadSettings &settings, const uint8_t *data,
                            ModeTxFrame &reply, BlinkProgramming *programming) {
  bool read = data[0] == 0x40U;
  if (!read && data[0] != 0x2FU) return false;
  for (uint8_t i = read ? 4U : 5U; i < 8U; ++i) if (data[i] != 0U) return false;

  uint16_t index = (data[2] << 8U) | data[1];
  uint8_t sub = data[3];
  uint32_t replyId = 0x580U + settings.blinkNodeId;
  if (read && index == 0x1018U && sub == 1U && settings.style == 0) {
    reply = {replyId, {0x43, 0x18, 0x10, 0x01, 0xE2, 0x03}, 8};
    return true; // PCLink Find Devices.
  }
  if (!programming) return false;

  static constexpr uint16_t rates[] = {1000, 0, 500, 250, 125}; // Blink codes; 1 is reserved.
  constexpr uint32_t badValue = 0x06090030U;
  constexpr uint32_t badSubindex = 0x06090011U;
  uint8_t value = data[4];
  uint32_t error = 0;
  switch (index) {
    case 0x2010:
      if (sub != 0U) error = badSubindex;
      else if (read) {
        for (value = 0; value < sizeof(rates) / sizeof(rates[0]); ++value) {
          if (rates[value] == programming->bitrateKbps) break;
        }
        if (value == sizeof(rates) / sizeof(rates[0])) error = badValue;
      } else if (value >= sizeof(rates) / sizeof(rates[0]) || rates[value] == 0U) error = badValue;
      else programming->write = {BlinkSetting::Bitrate, rates[value]};
      break;
    case 0x2013:
      if (sub != 0U) error = badSubindex;
      else if (read) value = settings.blinkNodeId;
      else if (!validBlinkNodeId(value, settings.style)) error = badValue;
      else {
        programming->write = {BlinkSetting::NodeId, value};
        replyId = 0x580U + value; // The Blink manuals reply on the new node ID.
      }
      break;
    case 0x2003:
      if (programming->brightness > BLINK_MAX_BRIGHTNESS) error = 0x06020000U;
      else if (sub != 1U && sub != 5U) error = badSubindex;
      else if (read) value = sub == 1U ? programming->brightness : programming->startupBrightness;
      else if (value > BLINK_MAX_BRIGHTNESS) error = badValue;
      else programming->write = {sub == 1U ? BlinkSetting::Brightness : BlinkSetting::StartupBrightness, value};
      break;
    default:
      error = 0x06020000U; // No other objects are implemented.
      break;
  }

  reply = {replyId, {static_cast<uint8_t>(error ? 0x80 : read ? 0x4F : 0x60), data[1], data[2], sub}, 8};
  if (error) {
    for (uint8_t i = 0; i < 4U; ++i) reply.data[4U + i] = static_cast<uint8_t>(error >> (8U * i));
  } else if (read) reply.data[4] = value;
  return true;
}

bool keypadReceive(KeypadBus &bus, uint8_t mode, const KeypadSettings &settings, uint32_t id, const uint8_t *data,
                   uint8_t len, ModeTxFrame &reply, HaltechLightWrite *light, BlinkProgramming *programming) {
  if (light) *light = HaltechLightWrite::None;
  if (programming) {
    programming->write = {};
    programming->reset = false;
  }
  if (mode == CAN_MODE_HALTECH_KEYPAD) {
    if (!validHaltechKeypadProfile(settings.haltechProfile)) return false;
    bool compact = settings.haltechProfile >= HALTECH_2X4_A;
    uint8_t node = HALTECH_NODES[settings.haltechProfile];
    if (id != 0x600U + node || len < 5U || len > 8U || data[0] != 0x22U) return false;
    bool bank = data[1] == 0 && data[2] == 0x62U;
    uint8_t used = bank ? 5U : 6U;
    if (len < used) return false;
    for (uint8_t i = used; i < len; i++) if (data[i] != 0) return false;
    uint32_t replyId = 0x580U + node;
    // shortcut: B uses the same lamp objects and replies as A at its own node until a B capture says otherwise.
    if (bank) {
      if (data[3] < 1U || data[3] > (compact ? 3U : 6U)) return false;
      if (light) *light = HaltechLightWrite::Bank;
      reply = {replyId, {static_cast<uint8_t>(compact ? 0x22 : 0x60), data[1], data[2], data[3]}, 8};
      return true;
    }
    if (data[1] != 0x11U || data[2] != 0x64U || (data[3] != 1U && data[3] != 2U) || data[5] != 0) return false;
    if (!compact && data[3] == 1U && data[4] == 0) {
      reply = {replyId, {0x80, 0x11, 0x64, 0x01, 0x32, 0x00, 0x09, 0x06}, 8}; // Captured: indicator brightness below minimum.
      return true;
    }
    if (light && data[3] == 1U) *light = HaltechLightWrite::IndicatorBrightness;
    if (compact) return false;
    reply = {replyId, {0x60, 0x11, 0x64, data[3]}, 8};
    return true;
  }
  if (mode != CAN_MODE_BLINK_KEYPAD) return false;
  uint8_t node = settings.blinkNodeId;
  if (id == 0x600U + node && validBlinkNodeId(node, settings.style) &&
      (bus.blinkState == 0x7FU || bus.blinkState == 0x05U) && len == 8U) {
    return blinkSdoReceive(settings, data, reply, programming);
  }
  if (id != 0 || len < 2 || len > 8 || (data[1] != 0 && data[1] != node)) return false;
  for (uint8_t i = 2; i < len; i++) if (data[i] != 0) return false;

  switch (data[0]) {
    case 0x01: bus.blinkState = 0x05; bus.keysPending = true; break;
    case 0x00:
    case 0x02: bus.blinkState = 0x04; break;
    case 0x80: bus.blinkState = 0x7F; break;
    case 0x81:
    case 0x82:
      bus = {};
      if (programming) programming->reset = true;
      break;
  }
  return false;
}

static uint8_t blinkKeyState(const KeypadButtons &keys, uint8_t index) {
  uint8_t count = keys.phase[index];
  uint8_t step4 = count % 4U;
  return ((keys.pressed >> index) & 1U) | ((count & 1U) << 1) | ((count % 3U) << 2) |
         (step4 ? (1U << (step4 + 3U)) : 0U);
}

uint8_t keypadFrames(KeypadBus &bus, uint8_t mode, const KeypadSettings &settings, const KeypadButtons &keys,
                     uint32_t now, ModeTxFrame frames[4]) {
  bool blink = mode == CAN_MODE_BLINK_KEYPAD;
  bool haltech = mode == CAN_MODE_HALTECH_KEYPAD;
  if ((!blink && !haltech) || (haltech && !validHaltechKeypadProfile(settings.haltechProfile))) return 0;
  bool modernA = haltech && settings.haltechProfile == HALTECH_3X5_A;
  bool compact = haltech && settings.haltechProfile >= HALTECH_2X4_A;
  uint8_t node = blink ? settings.blinkNodeId : HALTECH_NODES[settings.haltechProfile];
  uint8_t count = 0;
  // shortcut: reuse the 150 ms heartbeat across Haltech slots; adjust 2x4 A or 3x5 B if a bench capture differs.
  if (bus.bootPending || now - bus.lastStatusMs >= (blink ? 1000U : 150U)) {
    uint8_t status = haltech ? 0x05U : (bus.bootPending ? 0U : bus.blinkState);
    frames[count++] = {0x700U + node, {status}, 1};
    bus.bootPending = false;
    bus.lastStatusMs = now;
  }
  if (blink && bus.blinkState != 0x05) return count;

  uint16_t mask = keys.pressed & (compact ? 0xFFU : 0x7FFFU);
  if (mask == bus.lastKeys && (modernA || (!bus.keysPending && now - bus.lastKeysMs < 100U))) return count;
  bus.keysPending = false;
  bus.lastKeys = mask;
  bus.lastKeysMs = now;

  if (haltech) {
    frames[count++] = {0x180U + node, {static_cast<uint8_t>(mask), static_cast<uint8_t>(mask >> 8), 0}, 3};
  } else if (settings.style == BLINK_MOTORSPORT) {
    for (uint8_t group = 0; group < 3; group++) {
      ModeTxFrame &frame = frames[count++];
      uint8_t first = group * 5U;
      frame = {0x180U + node + 0x20U * group, {static_cast<uint8_t>((mask >> first) & 0x1FU)}, 8};
      for (uint8_t i = 0; i < 5; i++) frame.data[i + 1U] = blinkKeyState(keys, first + i);
    }
  } else {
    frames[count++] = {0x180U + node, {static_cast<uint8_t>(mask), static_cast<uint8_t>(mask >> 8),
                                           0, 0, static_cast<uint8_t>(now / 100U)}, 5};
  }
  return count;
}

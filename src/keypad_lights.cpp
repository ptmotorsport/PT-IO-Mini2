#include "keypad_lights.h"

static constexpr uint32_t RED = 0xFF0000;
static constexpr uint32_t GREEN = 0x00FF00;
static constexpr uint32_t ORANGE = 0xFF6000;
static constexpr uint8_t MAX_PIXEL_LEVEL = 32;

void keypadHaltechLightsReceive(KeypadLights &lights, HaltechLightWrite command, const uint8_t *data) {
  if (command == HaltechLightWrite::Bank) {
    uint8_t shift = (data[3] - 1U) * 8U;
    uint64_t mask = 0xFFULL << shift;
    lights.haltechBits = (lights.haltechBits & ~mask) | (static_cast<uint64_t>(data[4]) << shift);
    for (uint8_t key = 0; key < 15; key++) {
      if (mask & (7ULL << (3U * key))) lights.commanded |= 1U << key;
    }
  } else if (command == HaltechLightWrite::IndicatorBrightness) {
    lights.brightness = data[4];
  }
}

void keypadBlinkLightsReceive(KeypadLights &lights, const KeypadSettings &settings, const CanMsg &msg) {
  const uint32_t onId = 0x200U + settings.blinkNodeId;
  const uint32_t blinkId = 0x300U + settings.blinkNodeId;
  if (msg.data_length != 8U) return;
  bool motorsport = settings.style == BLINK_MOTORSPORT;

  if (!motorsport && msg.id == 0x400U + settings.blinkNodeId) {
    if (msg.data[0] <= BLINK_MAX_BRIGHTNESS) lights.blinkBrightness = msg.data[0];
    return;
  }

  bool blinking = msg.id >= blinkId;
  uint32_t base = blinking ? blinkId : onId;
  if (msg.id < base) return;
  uint32_t offset = msg.id - base;
  if (motorsport ? (offset > 0x40U || offset % 0x20U != 0U) : offset != 0U) return;

  uint8_t first = (offset / 0x20U) * 5U;
  uint8_t count = motorsport ? 5 : 15;
  if (motorsport) {
    for (uint8_t i = 0; i < count; i++) if (msg.data[i] > 9U) return;
  }
  for (uint8_t i = 0; i < count; i++) {
    uint8_t color;
    if (motorsport) {
      color = msg.data[i];
    } else {
      uint8_t byte = i / 8U;
      uint8_t bit = i % 8U;
      color = ((msg.data[byte] >> bit) & 1U) |
              (((msg.data[byte + 2U] >> bit) & 1U) << 1) |
              (((msg.data[byte + 4U] >> bit) & 1U) << 2);
    }
    uint8_t key = first + i;
    if (blinking) {
      lights.blink[key] = color;
      if (motorsport && color == 0U) lights.steady[key] = 0;
    } else {
      lights.steady[key] = color;
      if (motorsport) lights.blink[key] = 0;
    }
    lights.commanded |= 1U << key;
  }
}

static uint32_t blinkColor(const KeypadLights &lights, uint8_t key, uint8_t style, bool phase) {
  static constexpr uint32_t canopenColors[] = {0, RED, GREEN, ORANGE, 0x0000FF, 0xFF00FF, 0x00FFFF, 0xFFFFFF};
  static constexpr uint32_t motorsportColors[] = {0, RED, GREEN, 0x0000FF, 0xFFFF00, 0x00FFFF,
                                                 0x8000FF, 0xFFFFFF, ORANGE, 0x80FF00};
  uint8_t steady = lights.steady[key];
  uint8_t blink = lights.blink[key];
  if (blink == 0U) return style == BLINK_MOTORSPORT ? motorsportColors[steady] : canopenColors[steady];
  if (style != BLINK_MOTORSPORT) return canopenColors[phase ? steady ^ blink : steady];
  return motorsportColors[phase ? blink : (steady == blink ? 0U : steady)];
}

uint16_t keypadLocalLightMask(const KeypadButtons &keys, const KeypadSettings &settings,
                              const KeypadOutputs &outputs, bool followButtons) {
  uint16_t litKeys = followButtons ? keys.pressed : 0U;
  for (uint8_t dpo = 0; dpo < sizeof(settings.routes); dpo++) {
    if (!(outputs.sinking & (1U << dpo))) continue;
    int route = settings.routes[dpo];
    int number = route < 0 ? -route : route;
    if (number == 0 || number > KEYPAD_STRIP_PIXELS) continue;
    litKeys |= 1U << (number - 1);
  }
  return litKeys;
}

void keypadRenderLights(const KeypadLights &lights, uint8_t mode, const KeypadSettings &settings, bool canOverride,
                        uint16_t localOn, uint32_t now, uint8_t grb[KEYPAD_PIXEL_BYTES]) {
  // shortcut: fixed 1 Hz Blink animation; match a measured keypad rate if timing matters.
  bool phase = (now / 500U) & 1U;
  bool haltech = mode == CAN_MODE_HALTECH_KEYPAD;
  uint16_t supported = 0;
  if (mode == CAN_MODE_BLINK_KEYPAD) supported = 0x7FFFU;
  if (haltech && validHaltechKeypadProfile(settings.haltechProfile)) {
    supported = settings.haltechProfile >= HALTECH_2X4_A ? 0xFFU : 0x7FFFU;
  }
  uint16_t owned = canOverride ? lights.commanded & supported : 0U;
  uint8_t canLevel = haltech ? (lights.brightness * MAX_PIXEL_LEVEL + 127U) / 255U
                             : (keypadBlinkBrightness(lights, settings) * MAX_PIXEL_LEVEL + 31U) / BLINK_MAX_BRIGHTNESS;
  if (canLevel == 0U && (!haltech || lights.brightness != 0U)) canLevel = 1U; // Blink zero brightness means minimum.
  for (uint8_t key = 0; key < KEYPAD_STRIP_PIXELS; key++) {
    uint32_t color = (localOn & (1U << key)) ? GREEN : 0U;
    uint8_t level = MAX_PIXEL_LEVEL;
    if (owned & (1U << key)) {
      if (haltech) {
        uint8_t indicators = (lights.haltechBits >> (3U * key)) & 7U;
        color = (indicators & 4U) ? RED : (indicators & 2U) ? ORANGE : (indicators & 1U) ? GREEN : 0U;
      } else {
        color = blinkColor(lights, key, settings.style, phase);
      }
      level = canLevel;
    }
    uint8_t *pixel = grb + (key + 1U) * 3U; // The onboard pixel comes before the strip.
    pixel[0] = (((color >> 8) & 0xFFU) * level + 127U) / 255U;
    pixel[1] = (((color >> 16) & 0xFFU) * level + 127U) / 255U;
    pixel[2] = ((color & 0xFFU) * level + 127U) / 255U;
  }
}

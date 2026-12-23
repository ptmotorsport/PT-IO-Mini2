#include "protocol.h"
#include "can_modes.h"
#include "dpo_frequency.h"
#include "keypad.h"
#include "keypad_lights.h"

// External config structure (defined in main.cpp)
extern struct Config {
  uint16_t magic;
  uint8_t version;
  uint16_t canSpeedKbps;
  uint16_t txBaseId;
  uint16_t rxBaseId;
  uint16_t eic10BaseId;
  uint16_t txRateHz;
  uint16_t rxTimeoutMs;
  uint16_t outFreqHz[4];
  uint8_t safeMask;
  uint8_t activeMask;
  uint8_t canMode;
  uint8_t inputPullupMask;
  uint8_t diDebounceMs;
  uint8_t keypadLighting;
  uint8_t dutyOverrideMask;
  uint8_t freqOverrideMask;
  uint8_t safeOverrideMask;
  uint8_t activeOverrideMask;
  uint16_t crc;
} config;

extern uint8_t outFreqFallbackMask;

// External functions from main.cpp
extern void saveConfig();
extern void applyOutputs(bool useSafeState);
extern void applyInputPullups();
extern bool setConfiguredCanBitrate(uint16_t kbps);
extern uint8_t getDiDebounceMs();
extern void setDiDebounceMs(uint8_t ms);
extern void applyOverrideDefaultsForMode(Config &cfg);
extern const uint8_t KEYPAD_KEY_COUNT;
extern const uint8_t KEYPAD_DPO_COUNT;
extern KeypadSettings keypadSettings;
extern void setKeypadSettings(const KeypadSettings &settings);
extern bool setKeypadLighting(uint8_t lighting);
extern uint8_t getBlinkBrightness();
extern void setBlinkBrightness(uint8_t brightness);
extern bool keypadOwnsOutput(uint8_t channel);
extern uint8_t keypadDuty(uint8_t channel, uint8_t fallback);

static char telemetryOutput[3072];
static size_t telemetryOutputLength = 0;
static size_t telemetryOutputOffset = 0;

bool telemetryOutputPending() {
  return telemetryOutputOffset < telemetryOutputLength;
}

void serviceTelemetryOutput() {
  if (!telemetryOutputPending()) return;
  if (!Serial) {
    telemetryOutputLength = 0;
    telemetryOutputOffset = 0;
    return;
  }
  int available = Serial.availableForWrite();
  if (available <= 0) return;
  size_t count = telemetryOutputLength - telemetryOutputOffset;
  if (count > static_cast<size_t>(available)) count = static_cast<size_t>(available);
  if (count > 64U) count = 64U;
  telemetryOutputOffset += Serial.write(
      reinterpret_cast<const uint8_t *>(telemetryOutput + telemetryOutputOffset), count);
}

// Send JSON hello message on connect
void sendJsonHello(uint8_t fwVersion, uint8_t canMode) {
  StaticJsonDocument<JSON_HELLO_DOC_SIZE> doc;
  
  doc["type"] = "hello";
  doc["version"] = PROTOCOL_VERSION;
  doc["fw"] = fwVersion;
  doc["board"] = "PT-IO-Mini2";
  doc["canMode"] = canMode;
  doc["canModeName"] = canModeName(canMode);
  
  JsonArray capabilities = doc.createNestedArray("capabilities");
  capabilities.add("analog");
  capabilities.add("digital");
  capabilities.add("pwm");
  capabilities.add("pairedFrequencyLock");
  capabilities.add("can");
  capabilities.add("config");
  capabilities.add("keypad");
  capabilities.add("haltechKeypadB");
  capabilities.add("haltechKeypad3x5A");
  
  doc["analogChannels"] = 8;
  doc["digitalIn"] = 8;
  doc["digitalOut"] = 8;
  
  serializeJson(doc, Serial);
  Serial.println();
}

// Send JSON response
void sendJsonResponse(bool success, const char* msg) {
  StaticJsonDocument<JSON_RESPONSE_DOC_SIZE> doc;
  
  doc["type"] = "response";
  doc["status"] = success ? "ok" : "error";
  if (msg != nullptr) {
    doc["msg"] = msg;
  }
  
  serializeJson(doc, Serial);
  Serial.println();
}

// Send JSON error
void sendJsonError(const char* msg) {
  StaticJsonDocument<JSON_RESPONSE_DOC_SIZE> doc;
  
  doc["type"] = "error";
  doc["msg"] = msg;
  
  serializeJson(doc, Serial);
  Serial.println();
}

// Send JSON telemetry frame
void sendJsonTelemetry(const DeviceState& state) {
  StaticJsonDocument<JSON_TELEMETRY_DOC_SIZE> doc;
  
  doc["type"] = "telemetry";
  doc["timestamp"] = state.nowMs;
  
  // Analog inputs (14-bit values)
  JsonArray analog = doc.createNestedArray("analog");
  for (uint8_t i = 0; i < state.numAnalog; i++) {
    analog.add(state.analogRaw14[i]);
  }
  
  // Digital inputs (state + frequency + duty)
  JsonArray digital = doc.createNestedArray("digital");
  for (uint8_t i = 0; i < state.numDigitalIn; i++) {
    JsonObject di = digital.createNestedObject();
    di["state"] = state.digitalInStates[i];
    bool activeLow = ((state.diActiveLowMask >> i) & 0x01U) != 0U;
    
    if (state.diHasPeriod[i] && state.diTimerFreq[i] > 0 && state.diPeriodCounts[i] > 0) {
      // Calculate frequency in Hz
      float freqHz = static_cast<float>(state.diTimerFreq[i]) / static_cast<float>(state.diPeriodCounts[i]);
      di["freq"] = serialized(String(freqHz, 2));  // 2 decimal places
      
      // Calculate duty cycle percentage
      if (state.diHasHigh[i]) {
        uint32_t periodCounts = state.diPeriodCounts[i];
        uint32_t highCounts = state.diHighCounts[i];
        if (highCounts > periodCounts) {
          highCounts = periodCounts;
        }
        uint32_t activeCounts = activeLow ? (periodCounts - highCounts) : highCounts;
        float dutyPct = (static_cast<float>(activeCounts) / static_cast<float>(periodCounts)) * 100.0f;
        di["duty"] = serialized(String(dutyPct, 1));  // 1 decimal place
      } else {
        di["duty"] = nullptr;
      }
    } else {
      di["freq"] = nullptr;
      di["duty"] = nullptr;
    }
  }
  
  // Digital outputs (duty + frequency + state flags)
  JsonArray outputs = doc.createNestedArray("outputs");
  for (uint8_t i = 0; i < state.numDigitalOut; i++) {
    JsonObject out = outputs.createNestedObject();
    
    // Duty as percentage. Report what is actually being applied to the pin right
    // now, not just the stored command - while Safe State is active, applyOutputs()
    // forces non-duty-locked channels to their Safe level without touching
    // outputDuty[], so mirror that same substitution here or telemetry would keep
    // showing the pre-safe-state value even though the output physically changed.
    uint8_t appliedDuty = state.outputDuty[i];
    bool dutyIsOverridden = (state.dutyOverrideMask & (1 << i)) != 0;
    if (state.outputsInSafeState && !dutyIsOverridden) {
      bool safeOn = (state.safeMask & (1 << i)) != 0;
      appliedDuty = safeOn ? 255 : 0;
    }
    appliedDuty = keypadDuty(i, appliedDuty);
    if (keypadOwnsOutput(i)) out["keypadSinking"] = appliedDuty != 0U;
    float dutyPct = (static_cast<float>(appliedDuty) / 255.0f) * 100.0f;
    out["duty"] = serialized(String(dutyPct, 1));
    
    // Frequency (Hz)
    out["freq"] = state.outputFreq[i & ~1U]; // A single GPT period drives the pair.
    
    // Safe state flag (what this output does in safe mode)
    bool safeState = (state.safeMask & (1 << i)) != 0;
    out["safe"] = safeState;
    
    // Active polarity (LOW=normal, HIGH=inverted)
    bool activeHigh = (state.activeMask & (1 << i)) != 0;
    out["activeHigh"] = activeHigh;

    // Last CAN-decoded values (before any app-override revert) - only
    // meaningfully differ from the applied fields above when this channel's
    // parameter is overridden; the app can show them as "(CAN: ...)".
    float canDutyPct = (static_cast<float>(state.canOutputDuty[i]) / 255.0f) * 100.0f;
    out["canDuty"] = serialized(String(canDutyPct, 1));
    out["canFreq"] = state.canOutputFreq[i];
    out["canSafe"] = (state.canSafeMask & (1 << i)) != 0;
    out["canActiveHigh"] = (state.canActiveMask & (1 << i)) != 0;
  }
  
  // CAN status
  JsonObject can = doc.createNestedObject("can");
  can["init"] = state.canInitOk;
  can["safeState"] = state.outputsInSafeState;
  can["rxCount"] = state.canRxCount;
  can["txCount"] = state.canTxCount;
  can["txFail"] = state.canTxFail;
  can["mode"] = state.canMode;
  can["speed"] = state.canSpeedKbps;
  can["lastRxMs"] = state.lastCanRxMs;
  can["rxTimeout"] = state.rxTimeoutMs;
  can["dutyOverrideMask"] = state.dutyOverrideMask;
  can["freqOverrideMask"] = state.freqOverrideMask;
  can["safeOverrideMask"] = state.safeOverrideMask;
  can["activeOverrideMask"] = state.activeOverrideMask;
  if (state.canMode == CAN_MODE_BLINK_KEYPAD) {
    can["blinkNodeId"] = keypadSettings.blinkNodeId;
    can["blinkBrightness"] = getBlinkBrightness();
    can["blinkStartupBrightness"] = keypadSettings.blinkStartupBrightness;
  }
  
  if (state.canMode == CAN_MODE_HALTECH_IO16A || state.canMode == CAN_MODE_HALTECH_IO16B || isKeypadMode(state.canMode)) {
    size_t length = measureJson(doc);
    if (doc.overflowed() || length + 1U > sizeof(telemetryOutput)) {
      sendJsonError("Telemetry output exceeds buffer");
      return;
    }
    telemetryOutputOffset = 0;
    telemetryOutputLength = serializeJson(doc, telemetryOutput, sizeof(telemetryOutput));
    telemetryOutput[telemetryOutputLength++] = '\n';
  } else {
    serializeJson(doc, Serial);
    Serial.println();
  }
}

// Send JSON config
void sendJsonConfig(const DeviceState& state) {
  StaticJsonDocument<JSON_RESPONSE_DOC_SIZE> doc;
  
  doc["type"] = "config";
  doc["canSpeed"] = state.canSpeedKbps;
  doc["txBaseId"] = state.txBaseId;
  doc["rxBaseId"] = state.rxBaseId;
  doc["eic10BaseId"] = state.eic10BaseId;
  doc["txRate"] = state.txRateHz;
  doc["rxTimeout"] = state.rxTimeoutMs;
  doc["canMode"] = state.canMode;
  doc["safeMask"] = state.safeMask;
  doc["activeMask"] = state.activeMask;
  doc["inputPullupMask"] = state.inputPullupMask;
  doc["diDebounceMs"] = state.diDebounceMs;
  doc["dutyOverrideMask"] = state.dutyOverrideMask;
  doc["freqOverrideMask"] = state.freqOverrideMask;
  doc["safeOverrideMask"] = state.safeOverrideMask;
  doc["activeOverrideMask"] = state.activeOverrideMask;
  
  // Report the stored setting here; telemetry reports the live CAN/lock result.
  JsonArray outFreqs = doc.createNestedArray("outFreq");
  for (uint8_t i = 0; i < state.numDigitalOut; i++) {
    outFreqs.add(config.outFreqHz[i / 2U]);
  }
  if (outFreqFallbackMask) doc["outFreqFallbackMask"] = outFreqFallbackMask;

  JsonObject keypad = doc["keypad"].to<JsonObject>();
  keypad["style"] = keypadSettings.style;
  keypad["lighting"] = config.keypadLighting;
  keypad["triggerHighMask"] = keypadSettings.triggerHighMask;
  keypad["haltechProfile"] = keypadSettings.haltechProfile;
  keypad["blinkNodeId"] = keypadSettings.blinkNodeId;
  keypad["blinkBrightness"] = getBlinkBrightness();
  keypad["blinkStartupBrightness"] = keypadSettings.blinkStartupBrightness;
  JsonArray routes = keypad["routes"].to<JsonArray>();
  for (uint8_t i = 0; i < KEYPAD_DPO_COUNT; i++) routes.add(keypadSettings.routes[i]);
  
  serializeJson(doc, Serial);
  Serial.println();
}

// Handle JSON commands
JsonCmdResult handleJsonCommand(const String& jsonLine,
                                 TelemetrySubscription& telemetrySub,
                                 uint8_t outputDuty[],
                                 uint16_t outputFreq[],
                                 uint8_t& safeMask,
                                 uint8_t& activeMask,
                                 uint8_t& inputPullupMask,
                                 bool& configChanged,
                                 bool& outputsChanged,
                                 bool& pullupChanged) {
  
  StaticJsonDocument<JSON_CMD_DOC_SIZE> doc;
  DeserializationError error = deserializeJson(doc, jsonLine);
  
  if (error) {
    return {false, String("JSON parse error: ") + error.c_str()};
  }
  
  const char* cmd = doc["cmd"];
  if (cmd == nullptr) {
    return {false, "Missing 'cmd' field"};
  }
  
  // Subscribe to telemetry streaming
  if (strcmp(cmd, "subscribe") == 0) {
    const char* stream = doc["stream"];
    if (stream == nullptr || strcmp(stream, "telemetry") != 0) {
      return {false, "Unknown stream type (use 'telemetry')"};
    }
    
    uint32_t interval = doc["interval"] | 100;  // Default 100ms
    if (interval < 10) {
      return {false, "Interval must be >= 10ms"};
    }
    
    telemetrySub.enabled = true;
    telemetrySub.format = TELEMETRY_FORMAT_JSON;
    telemetrySub.intervalMs = interval;
    telemetrySub.lastSendMs = 0;  // Force immediate send
    
    return {true, ""};
  }
  
  // Unsubscribe from telemetry
  if (strcmp(cmd, "unsubscribe") == 0) {
    telemetrySub.enabled = false;
    return {true, ""};
  }
  
  // Get hello message (device info / capabilities)
  if (strcmp(cmd, "getHello") == 0) {
    // This will be handled by caller to send hello message
    return {true, "getHello"};  // Special marker
  }
  
  // Set output (individual channel)
  if (strcmp(cmd, "setOutput") == 0) {
    uint8_t ch = doc["ch"] | 0;
    int duty = doc["duty"] | -1;
    
    if (ch < 1 || ch > 8) {
      return {false, "Channel must be 1-8"};
    }
    if (duty < 0 || duty > 100) {
      return {false, "Duty must be 0-100"};
    }
    
    outputDuty[ch - 1] = static_cast<uint8_t>((duty * 255 + 50) / 100);
    // Does NOT touch dutyOverrideMask - locking is a separate, explicit setOverride action.
    configChanged = true;
    outputsChanged = true;
    
    return {true, ""};
  }
  
  // Set output frequency
  if (strcmp(cmd, "setOutputFreq") == 0) {
    int ch = doc["ch"] | 0;
    long freq = doc["freq"] | 0L;
    
    if (ch < 1 || ch > 8) {
      return {false, "Channel must be 1-8"};
    }
    if (!doc["freq"].is<long>() || !validDpoFrequency(freq)) {
      return {false, DPO_FREQ_ERROR};
    }
    
    // Update pair frequency
    uint8_t pair = (ch - 1) / 2;
    config.outFreqHz[pair] = freq;
    outputFreq[pair * 2] = freq;
    outputFreq[pair * 2 + 1] = freq;
    outFreqFallbackMask &= ~(0x03U << (pair * 2U));
    // Does NOT touch freqOverrideMask - locking is a separate, explicit setOverride action.
    configChanged = true;
    outputsChanged = true;
    
    return {true, ""};
  }
  
  // Set safe state for a channel
  if (strcmp(cmd, "setSafe") == 0) {
    uint8_t ch = doc["ch"] | 0;
    bool val = doc["value"] | false;
    
    if (ch < 1 || ch > 8) {
      return {false, "Channel must be 1-8"};
    }
    
    uint8_t mask = 1 << (ch - 1);
    safeMask = (safeMask & ~mask) | (val ? mask : 0);
    config.safeMask = safeMask;
    // Does NOT touch safeOverrideMask - locking is a separate, explicit setOverride action.
    configChanged = true;
    outputsChanged = true;
    
    return {true, ""};
  }
  
  // Set active polarity for a channel
  if (strcmp(cmd, "setActive") == 0) {
    uint8_t ch = doc["ch"] | 0;
    bool activeHigh = doc["activeHigh"] | false;
    
    if (ch < 1 || ch > 8) {
      return {false, "Channel must be 1-8"};
    }
    
    uint8_t mask = 1 << (ch - 1);
    activeMask = (activeMask & ~mask) | (activeHigh ? mask : 0);
    config.activeMask = activeMask;
    // Does NOT touch activeOverrideMask - locking is a separate, explicit setOverride action.
    configChanged = true;
    outputsChanged = true;
    
    return {true, ""};
  }
  
  // Set input pullup
  if (strcmp(cmd, "setInputPullup") == 0) {
    uint8_t ch = doc["ch"] | 0;
    bool enabled = doc["enabled"] | false;
    
    if (ch < 1 || ch > 8) {
      return {false, "Channel must be 1-8"};
    }
    
    uint8_t mask = 1 << (ch - 1);
    inputPullupMask = (inputPullupMask & ~mask) | (enabled ? mask : 0);
    config.inputPullupMask = inputPullupMask;
    configChanged = true;
    pullupChanged = true;
    
    return {true, ""};
  }
  
  // Set input debounce
  if (strcmp(cmd, "setDebounce") == 0) {
    uint8_t ms = doc["ms"] | 0;
    
    if (ms > 100) {
      return {false, "Debounce must be 0-100 ms"};
    }
    
    setDiDebounceMs(ms);
    configChanged = true;
    
    return {true, ""};
  }
  
  // Get current config (sends separate JSON config message)
  if (strcmp(cmd, "getConfig") == 0) {
    // This will be handled by caller to build DeviceState and call sendJsonConfig
    return {true, "getConfig"};  // Special marker
  }
  
  // Get status (sends one telemetry frame)
  if (strcmp(cmd, "getStatus") == 0) {
    // This will be handled by caller to send telemetry
    return {true, "getStatus"};  // Special marker
  }
  
  if (strcmp(cmd, "setKeypadConfig") == 0) {
    if (!isKeypadMode(config.canMode)) return {false, "Select a keypad CAN mode first"};
    JsonVariantConst style = doc["style"];
    JsonArrayConst routes = doc["routes"].as<JsonArrayConst>();
    if (!style.is<int>() || style.as<int>() < 0 || style.as<int>() > BLINK_MOTORSPORT) {
      return {false, "Keypad style must be 0 (CANopen) or 1 (Motorsport)"};
    }
    uint8_t lighting = config.keypadLighting;
    if (doc.containsKey("lighting")) {
      JsonVariantConst value = doc["lighting"];
      if (!value.is<int>() || value.as<int>() < KEYPAD_LIGHTS_OFF || value.as<int>() > KEYPAD_LIGHTS_CAN) {
        return {false, "Keypad lighting must be 0 (off), 1 (local), or 2 (ECU override)"};
      }
      lighting = value.as<uint8_t>();
    }
    if (routes.size() != KEYPAD_DPO_COUNT) return {false, "Provide one keypad route per physical output"};
    KeypadSettings settings = keypadSettings;
    bool blink = config.canMode == CAN_MODE_BLINK_KEYPAD;
    if (blink) settings.style = style.as<uint8_t>();
    int nodeId = settings.blinkNodeId;
    if (doc.containsKey("blinkNodeId")) {
      if (!blink) return {false, "Node ID can only be set in Blink keypad mode"};
      if (!doc["blinkNodeId"].is<int>()) return {false, "Blink node ID must be a whole number"};
      nodeId = doc["blinkNodeId"].as<int>();
    }
    if (!validBlinkNodeId(nodeId, settings.style)) {
      return {false, settings.style == BLINK_MOTORSPORT ? "Blink CANLite node ID must be 0-31"
                                                       : "Blink CANopen node ID must be 1-127"};
    }
    settings.blinkNodeId = static_cast<uint8_t>(nodeId);
    int brightness = -1;
    if (doc.containsKey("blinkBrightness") || doc.containsKey("blinkStartupBrightness")) {
      if (!blink) return {false, "Indicator brightness can only be set in Blink keypad mode"};
      if (doc.containsKey("blinkBrightness")) {
        JsonVariantConst value = doc["blinkBrightness"];
        if (!value.is<uint8_t>() || value.as<uint8_t>() > BLINK_MAX_BRIGHTNESS) {
          return {false, "Blink indicator brightness must be 0-63"};
        }
        brightness = value.as<uint8_t>();
      }
      if (doc.containsKey("blinkStartupBrightness")) {
        JsonVariantConst value = doc["blinkStartupBrightness"];
        if (!value.is<uint8_t>() || value.as<uint8_t>() > BLINK_MAX_BRIGHTNESS) {
          return {false, "Blink startup brightness must be 0-63"};
        }
        settings.blinkStartupBrightness = value.as<uint8_t>();
      }
    }
    if (doc.containsKey("haltechProfile")) {
      JsonVariantConst profile = doc["haltechProfile"];
      if (!profile.is<int>() || !validHaltechKeypadProfile(profile.as<int>())) {
        return {false, "Haltech keypad profile must be 0-3"};
      }
      settings.haltechProfile = profile.as<uint8_t>();
    }
    if (doc.containsKey("triggerHighMask")) {
      JsonVariantConst mask = doc["triggerHighMask"];
      if (!mask.is<int>() || !validKeypadTriggerMask(mask.as<int>(), KEYPAD_DPO_COUNT)) {
        return {false, "Keypad trigger mask is outside the physical output range"};
      }
      settings.triggerHighMask = mask.as<uint8_t>();
    }
    for (uint8_t i = 0; i < KEYPAD_DPO_COUNT; i++) {
      if (!routes[i].is<int>() || !validKeypadRoute(routes[i].as<int>(), KEYPAD_KEY_COUNT)) {
        return {false, "Keypad route is outside the physical button range"};
      }
      settings.routes[i] = routes[i].as<int8_t>();
    }
    setKeypadSettings(settings);
    if (setKeypadLighting(lighting)) configChanged = true;
    if (brightness >= 0) setBlinkBrightness(static_cast<uint8_t>(brightness));
    return {true, ""};
  }

  // Set CAN configuration
  if (strcmp(cmd, "setCanConfig") == 0) {
    bool changed = false;
    
    if (doc.containsKey("canSpeed")) {
      JsonVariantConst value = doc["canSpeed"];
      uint16_t speed = value.as<uint16_t>();
      if (!value.is<uint16_t>() || (speed != 125 && speed != 250 && speed != 500 && speed != 1000)) {
        return {false, "CAN speed must be 125, 250, 500, or 1000"};
      }
      changed = speed != config.canSpeedKbps;
      if (!setConfiguredCanBitrate(speed)) return {false, "Could not apply CAN bitrate"};
    }
    
    if (doc.containsKey("txBaseId")) {
      uint16_t id = doc["txBaseId"];
      if (id > 0x7FF) {
        return {false, "CAN ID must be 0x000-0x7FF"};
      }
      config.txBaseId = id;
      changed = true;
    }
    
    if (doc.containsKey("rxBaseId")) {
      uint16_t id = doc["rxBaseId"];
      if (id > 0x7FF) {
        return {false, "CAN ID must be 0x000-0x7FF"};
      }
      config.rxBaseId = id;
      changed = true;
    }

    if (doc.containsKey("eic10BaseId")) {
      uint16_t id = doc["eic10BaseId"];
      if (id > 0x7FF) {
        return {false, "CAN ID must be 0x000-0x7FF"};
      }
      config.eic10BaseId = id;
      changed = true;
    }
    
    if (doc.containsKey("txRate")) {
      uint16_t rate = doc["txRate"];
      if (rate == 0) {
        return {false, "TX rate must be > 0"};
      }
      config.txRateHz = rate;
      changed = true;
    }
    
    if (doc.containsKey("rxTimeout")) {
      uint16_t timeout = doc["rxTimeout"];
      if (timeout < 100) {
        return {false, "RX timeout must be >= 100ms"};
      }
      config.rxTimeoutMs = timeout;
      changed = true;
    }
    
    if (doc.containsKey("canMode")) {
      uint8_t mode = doc["canMode"];
      if (mode >= 16) {  // CAN_MODE_COUNT
        return {false, "CAN mode must be 0-15"};
      }
      KeypadSettings settings = keypadSettings;
      bool legacy = migrateLegacyHaltechMode(mode, settings);
      if (mode != config.canMode) {
        config.canMode = mode;
        applyOverrideDefaultsForMode(config);
      }
      if (legacy) setKeypadSettings(settings);
      changed = true;
    }
    
    if (changed) {
      configChanged = true;
    }
    
    return {true, ""};
  }
  
  // Reset to defaults
  if (strcmp(cmd, "resetDefaults") == 0) {
    // This will be handled by caller (needs access to setDefaults function)
    return {true, "resetDefaults"};  // Special marker
  }
  
  // Set per-parameter app-vs-CAN override (duty/freq/safe/active), per-channel
  // or as a full mask. While a parameter is overridden for a channel, CAN
  // cannot change it - see handleCanRx()'s decode-then-revert in main.cpp.
  if (strcmp(cmd, "setOverride") == 0) {
    const char* param = doc["param"];
    if (param == nullptr) {
      return {false, "Missing 'param' field"};
    }

    uint8_t *maskPtr;
    if (strcmp(param, "duty") == 0) {
      maskPtr = &config.dutyOverrideMask;
    } else if (strcmp(param, "freq") == 0) {
      maskPtr = &config.freqOverrideMask;
    } else if (strcmp(param, "safe") == 0) {
      maskPtr = &config.safeOverrideMask;
    } else if (strcmp(param, "active") == 0) {
      maskPtr = &config.activeOverrideMask;
    } else {
      return {false, "param must be 'duty', 'freq', 'safe', or 'active'"};
    }

    if (doc.containsKey("mask")) {
      *maskPtr = doc["mask"] | 0;
    } else if (doc.containsKey("ch")) {
      uint8_t ch = doc["ch"] | 0;
      bool enabled = doc["enabled"] | false;

      if (ch < 1 || ch > 8) {
        return {false, "Channel must be 1-8"};
      }

      uint8_t bit = 1U << (ch - 1);
      if (maskPtr == &config.freqOverrideMask) bit = pairedDpoFrequencyLocks(bit);
      if (enabled) {
        *maskPtr |= bit;
      } else {
        *maskPtr &= ~bit;
      }
    } else {
      return {false, "Requires 'mask' or 'ch'+'enabled' fields"};
    }

    if (maskPtr == &config.freqOverrideMask) {
      config.freqOverrideMask = pairedDpoFrequencyLocks(config.freqOverrideMask);
      for (uint8_t i = 0; i < 8; ++i) {
        if (config.freqOverrideMask & (1U << i)) outputFreq[i] = config.outFreqHz[i / 2U];
      }
      outputsChanged = true;
    }
    configChanged = true;
    return {true, ""};
  }
  
  // Unknown command
  return {false, String("Unknown command: ") + cmd};
}

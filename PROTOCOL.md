# PT-IO-Mini2 — GUI Communication Protocol

## Overview

The PT-IO-Mini2 device supports bidirectional communication over USB Serial (CDC) using either **text commands** (CLI) or **JSON messages** (GUI). Both protocols can coexist—the device auto-detects message format and responds accordingly.

**Transport:** USB CDC Serial, 115200 baud (default on RA4M1 USB CDC)  
**Framing:** Newline-delimited (`\n`)  
**Encoding:** UTF-8 text (JSON) or ASCII (text CLI)  
**Protocol Version:** 1  
**Firmware Version:** Reported in hello message as `fw` field

---

## Message Format

All messages are **newline-terminated** strings. The device uses `\n` as the frame delimiter.

### JSON Messages

JSON messages start with `{` and are auto-detected by the firmware.

**Structure:**
```json
{"cmd":"<command>", "param1":value1, ...}\n
```

**Response:**
```json
{"type":"response", "status":"ok"}\n
```

**Error:**
```json
{"type":"error", "msg":"error description"}\n
```

### Text Commands (CLI)

Text commands are uppercase strings (e.g., `STATUS`, `OUT 3 50`). See existing CLI documentation for details. Text commands remain fully supported for backward compatibility.

---

## Connection Handshake

When the device detects a serial connection (USB CDC enumeration), it automatically sends a **hello** message:

```json
{
  "type": "hello",
  "version": 1,
  "fw": 8,
  "canMode": 0,
  "canModeName": "PT_Default1",
  "capabilities": ["analog", "digital", "pwm", "can", "config"],
  "analogChannels": 8,
  "digitalIn": 8,
  "digitalOut": 8
}
```

**Fields:**
- `version`: Protocol version (currently 1)
- `fw`: Firmware version (hex, e.g., `0x08` for v0.0.8)
- `canMode`: Active CAN mode ID (0-15)
- `canModeName`: Human-readable CAN mode name
- `capabilities`: Array of supported features
- `analogChannels`: Number of analog input channels
- `digitalIn`: Number of digital input channels with freq/duty capture
- `digitalOut`: Number of PWM output channels

**Important:** If your app connects after the device has booted, or if you miss the initial hello message, use the `getHello` command to retrieve device information on-demand (see command reference below).

**Usage:** GUI should parse this message to auto-configure UI and validate compatibility.

---

## JSON Commands (GUI → Device)

### 1. Subscribe to Telemetry

**Request:**
```json
{"cmd":"subscribe", "stream":"telemetry", "interval":100}
```

**Parameters:**
- `stream`: Must be `"telemetry"` (only supported stream type)
- `interval`: Update interval in milliseconds (min: 10ms, default: 100ms)

**Response:**
```json
{"type":"response", "status":"ok"}
```

**Behavior:**
- Device begins streaming telemetry frames at the specified interval
- Telemetry frames continue until `unsubscribe` command is sent
- Overrides any text `MONITOR` command settings

**Bandwidth:** At 10Hz (100ms interval), telemetry uses ~2.5 KB/s (~1% of USB CDC capacity).

---

### 2. Unsubscribe from Telemetry

**Request:**
```json
{"cmd":"unsubscribe"}
```

**Response:**
```json
{"type":"response", "status":"ok"}
```

**Behavior:** Stops telemetry streaming.

---

### 3. Get Hello (Device Info)

**Request:**
```json
{"cmd":"getHello"}
```

**Response:** Same as connection handshake message:
```json
{
  "type": "hello",
  "version": 1,
  "fw": 6,
  "canMode": 0,
  "canModeName": "PT_Default1",
  "capabilities": ["analog", "digital", "pwm", "can", "config"],
  "analogChannels": 8,
  "digitalIn": 8,
  "digitalOut": 8
}
```

**Usage:** 
- Use this if your app connects after device boot and misses the initial hello
- Use to refresh device capabilities after configuration changes
- Good practice to call this on app startup before subscribing to telemetry

---

### 4. Set Output Duty Cycle

**Request:**
```json
{"cmd":"setOutput", "ch":3, "duty":75}
```

**Parameters:**
- `ch`: Output channel (1-8)
- `duty`: Duty cycle percentage (0-100)

**Response:**
```json
{"type":"response", "status":"ok"}
```

**Side effects:**
- Sets the override bit for this channel (enables serial control)
- Applies new duty immediately

---

### 5. Set Output Frequency

**Request:**
```json
{"cmd":"setOutputFreq", "ch":5, "freq":33}
```

**Parameters:**
- `ch`: Output channel (1-8)
- `freq`: Whole Hz (1–20,000). Invalid values, including zero, are rejected without changing the setting. Use duty for on/off.

**Response:**
```json
{"type":"response", "status":"ok"}
```

**Note:** DPO1/2, 3/4, 5/6 and 7/8 each share one GPT period and frequency lock. Setting Hz or the frequency lock on either channel updates both. Updated firmware advertises `pairedFrequencyLock` in `hello.capabilities`.

**Side effects:**
- Saves the requested setting to EEPROM; all valid values, including 33 Hz, survive a restart
- Applies frequency change immediately
- Does not enable the frequency lock; set `setOverride` with `param: "freq"` to keep the saved value instead of ECU frequency requests

For CAN, nonzero requests use the same rated range. Values above 20,000 Hz
are limited to 20,000 Hz. PT Default 1 and IO12 keep the frequency for a zero
frequency/period field; IO16 and E888 retain their 300 Hz fallback for zero.
IO12 converts its 10 µs period steps to whole Hz. CAN commands do not save Hz.

---

### 6. Set Safe State

**Request:**
```json
{"cmd":"setSafe", "ch":2, "value":true}
```

**Parameters:**
- `ch`: Output channel (1-8)
- `value`: `true` = HIGH in safe state, `false` = LOW in safe state

**Response:**
```json
{"type":"response", "status":"ok"}
```

**Side effects:** Saves to EEPROM, applies if currently in safe state.

---

### 7. Set Active Polarity

**Request:**
```json
{"cmd":"setActive", "ch":4, "activeHigh":false}
```

**Parameters:**
- `ch`: Output channel (1-8)
- `activeHigh`: `true` = active-HIGH, `false` = active-LOW

**Response:**
```json
{"type":"response", "status":"ok"}
```

**Side effects:** Saves to EEPROM, applies immediately.

---

### 8. Set Input Pullup

**Request:**
```json
{"cmd":"setInputPullup", "ch":6, "enabled":true}
```

**Parameters:**
- `ch`: Digital input channel (1-8)
- `enabled`: `true` = enable pullup, `false` = disable

**Response:**
```json
{"type":"response", "status":"ok"}
```

**Side effects:** Saves to EEPROM, reconfigures pin immediately.

---

### 9. Set Input Debounce

**Request:**
```json
{"cmd":"setDebounce", "ms":50}
```

**Parameters:**
- `ms`: Debounce time in milliseconds (0-100)

**Response:**
```json
{"type":"response", "status":"ok"}
```

**Usage:** Controls how long a digital input must remain stable before its state is updated. This filters out noise and contact bounce from mechanical switches.
- `0` ms = no debouncing (immediate state changes)
- `20` ms = default (good for most mechanical switches)
- `50-100` ms = high noise environments

**Side effects:** Saves to EEPROM, applies immediately to all digital inputs.

---

### 10. Get Configuration

**Request:**
```json
{"cmd":"getConfig"}
```

**Response:**
```json
{
  "type": "config",
  "canSpeed": 1000,
  "txBaseId": 1792,
  "rxBaseId": 1600,
  "txRate": 10,
  "rxTimeout": 2000,
  "canMode": 0,
  "safeMask": 0,
  "activeMask": 255,
  "inputPullupMask": 0,
  "diDebounceMs": 20,
  "outFreq": [300, 300, 300, 300, 300, 300, 300, 300]
}
```

**Fields:**
- `canSpeed`: CAN bus speed in kbps
- `txBaseId`: CAN TX base ID (11-bit)
- `rxBaseId`: CAN RX base ID (11-bit)
- `txRate`: Configured CAN TX cycle rate in Hz; IO16 and keypad modes use fixed protocol rates instead
- `rxTimeout`: CAN RX timeout in ms (triggers safe state)
- `canMode`: CAN mode ID (0-15)
- `safeMask`: Bitmask of safe state levels (bit=1 → HIGH in safe mode)
- `activeMask`: Bitmask of active polarity (bit=1 → active-HIGH)
- `inputPullupMask`: Bitmask of input pullups (bit=1 → pullup enabled)
- `diDebounceMs`: Digital input debounce time in ms (0-100)
- `outFreq`: Array of 8 saved output frequencies (Hz), pairs share values; use telemetry for live Hz
- `outFreqFallbackMask`: Optional bitmask (bit 0 = DPO1). An affected saved frequency was outside 1–20,000 Hz at boot and the firmware used 300 Hz. Setting a valid Hz for the pair clears its bits.
- `keypad`: Keypad settings object (`style` and `routes`); absent on older firmware

---

### 11. Get Status (One-Shot Telemetry)

**Request:**
```json
{"cmd":"getStatus"}
```

**Response:** Single telemetry frame (see Telemetry Frame Format below).

---

### 12. Set CAN Configuration

**Request:**
```json
{
  "cmd": "setCanConfig",
  "canSpeed": 500,
  "txBaseId": 1792,
  "rxBaseId": 1600,
  "txRate": 20,
  "rxTimeout": 1000,
  "canMode": 1
}
```

**Parameters (all optional):**
- `canSpeed`: CAN speed in kbps (125, 250, 500, or 1000)
- `txBaseId`: CAN TX base ID (0x000-0x7FF)
- `rxBaseId`: CAN RX base ID (0x000-0x7FF)
- `txRate`: TX cycle rate in Hz (>0); ignored in IO16 A/B modes
- `rxTimeout`: RX timeout in ms (>=100)
- `canMode`: CAN mode (0-15)

**Haltech IO16 A/B (modes 4/5):** Set CAN speed to 1000 kbps. These modes use
fixed rates regardless of `txRate`: the four high-priority AVI/SPI frames run
at 100 Hz, each of the four SPI and four AVI multiplexed messages at 20 Hz, and the device
status at 2 Hz. IDs are fixed by the selected A/B mode; the configured base
IDs do not change them. The firmware uses DI1-4 as SPI1-4 and AV1-8 as AVI1-8.
The IO16 specification marks AVI7-8 as dash-only; their transmission here is
retained for Mini2 compatibility.

The SPI inputs are digital: their reported voltage is synthesized as 0 or
5000 mV, not measured. SPI pull-up requests control the MCU's digital input
pull-ups, which are not equivalent to Haltech's specified external pull-ups.
AVI switch thresholds received over CAN are applied in RAM until reset or a
mode change and are refreshed when the ECU/dash resends them. AVI pull-ups, SPI analogue
thresholds, edge selection and glitch filtering are not implemented.

DPO1-6 use the documented multiplexed control and configuration messages.
PWM frequency is shared by each pair of Mini2 outputs. In IO16 mode the
output watchdog is refreshed by valid DPO control messages, not unrelated CAN
traffic; it is a single device-wide watchdog, not a per-output timeout.
Following a watchdog timeout, outputs without a fresh command remain at their
configured safe duties when the first new DPO command arrives.
Open-circuit safe state and DPO pull-up settings are not implemented. An
open-circuit or invalid safe-state request is ignored and reported on serial;
configure an active or inactive safe state instead. Mini2 DPO7-8 are not
mapped in IO16 mode.

The status message identifies the Mini2 firmware; it does not claim to be a
specific Haltech firmware version. Diagnostic rail voltages, temperatures,
serial number and CAN ID swap/reset are not emulated. No fabricated diagnostic
sensor values are sent. Compatibility with every NSP device check has not
been established.

In IO16 modes, JSON telemetry is buffered and sent in bounded USB chunks.
Brief scheduling delays can still cause jitter and bounded catch-up traffic;
the specified rates are targets, not a hard real-time guarantee under heavy
USB, CAN or debug load.

**Response:**
```json
{"type":"response", "status":"ok"}
```

**Side effects:** Saves to EEPROM, applies changes immediately.

**Errors:**
- Invalid CAN speed → `{"type":"error", "msg":"CAN speed must be 125, 250, 500, or 1000"}`
- Invalid CAN ID → `{"type":"error", "msg":"CAN ID must be 0x000-0x7FF"}`

---

### Set Keypad Configuration

Select CAN mode 9 (Haltech CAN Keypad) or 10 (Blink Marine) before sending:

```json
{"cmd":"setKeypadConfig","style":0,"haltechProfile":0,"routes":[1,-2,0,0,0,0,0,0],"lighting":2,"triggerHighMask":2}
```

`style` is `0` for CANopen or `1` for Motorsport (CANLite) and affects only mode 10.
Optional `blinkNodeId` is a decimal integer accepted only in mode 10. Use 1–127
for CANopen or 0–31 for CANLite. Omission keeps the saved node; a style change
must leave a valid node or provide a new one. `getConfig.keypad` reports it on
supporting firmware. Older keypad EEPROM records keep their other settings
and use node 21 (`0x15`) if they did not have a node ID. Changing node or style
via USB resets Blink's CAN state and clears ECU LED overrides, not the saved
assignments.

`blinkBrightness` and `blinkStartupBrightness` are optional integers from
0–63 in mode 10, and are reported by `getConfig.keypad`. The former changes
only the live indicator level; the latter saves only the startup level.
The last valid USB or CAN write applied to each setting wins. Omitting a
field leaves its current value intact. Telemetry reports `can.speed` (kbit/s)
and, in mode 10, `can.blinkNodeId`, `can.blinkBrightness`, and
`can.blinkStartupBrightness` for live readback.

Blink uses `0x180 + node` for CANopen buttons and `0x700 + node` for boot-up and
heartbeat. CANLite adds `0x1A0 + node` and `0x1C0 + node` for the other buttons.
The receiver must send NMT Start on ID `0x000` with `01 <node>` or `01 00` for
broadcast. Neither keypad mode uses the generic TX/RX base IDs or TX rate.

Blink SDO programming uses standard 8-byte frames on `0x600 + node` in
pre-operational and operational states. `40` reads (reply `4F` for one byte),
`2F` writes a single byte at offset 4 (reply `60`), and the index is little
endian with subindex at offset 3. Unused request bytes must be zero. Replies
use `0x580 + node` except as noted below.

- `0x1018:01` (CANopen discovery only) returns `43 18 10 01 E2 03 00 00`.
- `0x2010:00`: bitrate codes `00` = 1000, `02` = 500, `03` = 250, `04` = 125
  kbit/s. Other codes are rejected. A valid change waits for the reply at the
  old bitrate before restarting CAN and saving. Send NMT Start at the new rate.
- `0x2013:00`: node ID, 1–127 in CANopen or 0–31 in CANLite. The write ACK is
  on `0x580 + new node`; the new address is saved without changing the NMT state.
- `0x2003:01`: live indicator brightness (0–63, 0 = minimum, not off).
  `0x2003:05` saves the startup value without changing live brightness. A reset
  restores the saved value. Only ECU-controlled keypad pixels use these levels.

Backlight and other CANopen configuration objects are unsupported. Programming
does not change the onboard LED or local output assignments.

Optional `haltechProfile` affects only mode 9: `0` (3×5 A), `1` (3×5 B), `2` (2×4 A),
or `3` (2×4 B). Omitting it preserves the saved selection. `getConfig.keypad`
reports it when supported. Legacy modes 11 and 12 migrate to profiles `1` and `2`.
`routes` has one integer per physical DPO: `0` means unassigned, `+N` follows button N,
and `-N` toggles its output on each press. DI1–8 are buttons 1–8; AV1–8 are buttons
9–16. Buttons beyond the CAN format's limit can still drive local outputs.
The firmware validates all routes before saving, returns a normal acknowledgement,
and includes the settings in `getConfig`. Settings persist; latched states do not.

Optional `triggerHighMask` has one bit per DPO (bit 0 = DPO1): `0` triggers on
input low and `1` on input high. The example uses low for DPO1 and high for DPO2.
Omitting the mask preserves it. Older EEPROM keypad settings retain their routes
and migrate to input low. A routed DPO always sinks on activation; the mask does
not affect CAN key states or change the DPO's stored output polarity. Telemetry
includes `keypadSinking` for assigned outputs in keypad modes.

The optional `lighting` field is `0` (off, normal status LED), `1` (Follow buttons),
or `2` (Follow buttons + ECU override). In mode `1` a pixel lights when its key
is pressed or any DPO assigned to it is on. In mode `2` the ECU command wins,
including explicit off. With no ECU command for the key, only an assigned DPO
that is on lights its pixel; a press alone does not.
Omitting it keeps the saved selection. Supporting Mini2 firmware reports
`getConfig.keypad.lighting`; older firmware and DTM2 omit the field. The onboard
NeoPixel stays a status LED. Key 1 starts at physical pixel 2; keys 2–16 follow
in strip order; connect strip DIN to NEO on the back of the Mini2. CAN overrides
are volatile. Blink lamp PDOs are addressed relative to the Blink node and
accepted in the selected style while operational. CANopen steady and flashing
masks update independently on `0x200 + node` and `0x300 + node`; clear both
to switch a pixel off. `0x400 + node` selects indicator brightness (0 = dimmest,
63 = brightest). Haltech 3×5 profiles handle six indicator banks;
2×4 profiles handle three. The B slots mirror A's lamp format on their own node
IDs pending bench verification. See the app CAN guide
for wiring.

Haltech sends `[1] 05` at startup and every 150 ms: `0x70C` for 3×5 A, `0x70D`
for 3×5 B, `0x70A` for 2×4 A, or `0x70B` for 2×4 B. All four passed initial
NSP recognition. Button IDs are `0x18C`, `0x18D`, `0x18A`,
and `0x18B` respectively, all DLC 3. 2×4 sends keys 1–8 in byte 0 and zeros
in bytes 1–2. Key 16 (AV8) may drive a local output but is not transmitted.

For 3×5 A lamp writes, accept `0x60C` `[5] 22 00 62 bank mask` (banks 1–6) and
respond on `0x58C` `[8] 60 00 62 bank 00 00 00 00`. Brightness uses `0x60C`
`[6] 22 11 64 sub value 00` (`01` indicators, `02` backlight), with the same
acknowledgement format. A zero indicator value returns the captured abort
`80 11 64 01 32 00 09 06`. Backlight is acknowledged but not rendered. The ECU,
not the keypad, sends the all-on and all-off lamp banks seen during NSP preview.

Lamp and brightness writes use `0x600 + node`, with replies on `0x580 + node`
when applicable. For 2×4, the lamp response starts with `22`, per the 2×4 A
reference. For B use node `0x0B` (2×4) or `0x0D` (3×5). A write may be padded
with trailing zeros to DLC 8. `mask=00` clears that bank, not other banks.

---

### 13. Reset to Defaults

**Request:**
```json
{"cmd":"resetDefaults"}
```

**Response:**
```json
{"type":"response", "status":"ok", "msg":"Defaults restored"}
```

**Side effects:**
- Restores all config to factory defaults
- Saves to EEPROM
- Applies output frequencies and states immediately

---

### 14. Set Serial Override

Control which output channels are under serial/app control vs CAN control. Channels with override enabled ignore CAN commands and are not affected by the CAN watchdog timeout.

**Method 1: Set entire mask (all channels at once)**

**Request:**
```json
{"cmd":"setSerialOverride", "mask":0x07}
```

**Parameters:**
- `mask`: 8-bit bitmask (0x00-0xFF)
  - Bit 0 = channel 1, bit 1 = channel 2, ... bit 7 = channel 8
  - `0x00` = all channels under CAN control
  - `0xFF` = all channels under serial/app control
  - `0x07` = channels 1-3 under app control, 4-8 under CAN control

**Method 2: Set individual channel**

**Request:**
```json
{"cmd":"setSerialOverride", "ch":3, "enabled":true}
```

**Parameters:**
- `ch`: Output channel (1-8)
- `enabled`: `true` = enable override (app control), `false` = disable (CAN control)

**Response:**
```json
{"type":"response", "status":"ok"}
```

**Behavior:**
- **Overridden channels (bit=1):**
  - Controlled by app via `setOutput` commands
  - Ignore CAN RX messages
  - Not affected by CAN watchdog timeout
  - Remain at commanded value even if CAN bus fails
  
- **Non-overridden channels (bit=0):**
  - Controlled by CAN messages
  - Go to safe state on CAN RX timeout
  - App cannot change these channels (CAN has priority)

**Use Cases:**
- **Mixed control:** CAN controls safety-critical outputs (e.g., fuel pump), app controls auxiliary outputs (e.g., LEDs)
- **Testing:** Override specific channels for diagnostics while CAN controls others
- **Failsafe:** Critical outputs remain under CAN watchdog protection

**Note:** Calling `setOutput` automatically sets the override bit for that channel, so manual override control is optional.

---

## Telemetry Frame Format (Device → GUI)

Sent automatically when subscribed, or as one-shot response to `getStatus`.

```json
{
  "type": "telemetry",
  "timestamp": 12345678,
  "analog": [2048, 1536, 4096, 0, 8192, 1024, 512, 16383],
  "digital": [
    {"state": true, "freq": "300.25", "duty": "45.2"},
    {"state": false, "freq": null, "duty": null},
    ...
  ],
  "outputs": [
    {"duty": "50.0", "freq": 300, "safe": false, "activeHigh": true},
    {"duty": "0.0", "freq": 300, "safe": false, "activeHigh": true},
    ...
  ],
  "can": {
    "init": true,
    "safeState": false,
    "rxCount": 1234,
    "txCount": 567,
    "txFail": 2,
    "mode": 0,
    "lastRxMs": 12345600,
    "rxTimeout": 2000
  }
}
```

**Fields:**

### `analog` (array of 8 integers)
14-bit ADC raw values (0-16383). To convert to voltage:
```
voltage = (analogValue / 16383.0) * 5.0
```

### `digital` (array of 8 objects)
- `state`: Boolean pin level (after debounce)
- `freq`: Frequency in Hz as string (2 decimal places), or `null` if no signal
- `duty`: Duty cycle in % as string (1 decimal place), or `null` if no signal

### `outputs` (array of 8 objects)
- `duty`: Current duty cycle in % as string (1 decimal place)
- `freq`: Current frequency in Hz (integer)
- `safe`: Safe state level (`true` = HIGH in safe mode, `false` = LOW)
- `activeHigh`: Active polarity (`true` = active-HIGH, `false` = active-LOW)

### `can` (object)
- `init`: CAN bus initialized successfully
- `safeState`: Outputs currently in safe state (CAN RX timeout or boot)
- `rxCount`: Total CAN frames received
- `txCount`: Total CAN frames transmitted
- `txFail`: CAN TX failures (buffer full)
- `mode`: Active CAN mode ID (0-15)
- `lastRxMs`: Timestamp of last CAN RX (millis)
- `rxTimeout`: Configured RX timeout in ms

---

## Error Handling

### Parse Errors

If JSON is malformed:
```json
{"type":"error", "msg":"JSON parse error: ..."}
```

### Validation Errors

If parameters are out of range:
```json
{"type":"error", "msg":"Channel must be 1-8"}
```

### Unknown Commands

If `cmd` field is not recognized:
```json
{"type":"error", "msg":"Unknown command: xyz"}
```

**Device behavior:** Device continues operating normally after errors. GUI should display error to user and allow retry.

---

## Example GUI Session

```
[Device connects, sends hello]
← {"type":"hello","version":1,"fw":8,"canMode":0,...}

[If GUI missed hello or connected late, request it:]
→ {"cmd":"getHello"}
← {"type":"hello","version":1,"fw":8,"canMode":0,...}

[GUI subscribes to telemetry at 100ms]
→ {"cmd":"subscribe","stream":"telemetry","interval":100}
← {"type":"response","status":"ok"}

[Device streams telemetry every 100ms]
← {"type":"telemetry","timestamp":1000,...}
← {"type":"telemetry","timestamp":1100,...}
← {"type":"telemetry","timestamp":1200,...}

[User sets output 3 to 75%]
→ {"cmd":"setOutput","ch":3,"duty":75}
← {"type":"response","status":"ok"}
[Note: Channel 3 override bit is automatically set]

[Next telemetry shows updated output]
← {"type":"telemetry",...,"outputs":[...{"duty":"75.0",...}...],...}

[User wants mixed control: app controls ch 1-3, CAN controls ch 4-8]
→ {"cmd":"setSerialOverride","mask":0x07}
← {"type":"response","status":"ok"}
[Now CAN messages will only affect channels 4-8]

[User adjusts debounce for noisy switch]
→ {"cmd":"setDebounce","ms":50}
← {"type":"response","status":"ok"}

[User requests config]
→ {"cmd":"getConfig"}
← {"type":"config","canSpeed":1000,"diDebounceMs":50,...}

[User unsubscribes]
→ {"cmd":"unsubscribe"}
← {"type":"response","status":"ok"}

[Telemetry stops]
```

---

## Implementation Notes

### Bandwidth

- **Telemetry frame size:** ~750 bytes (with all channels populated)
- **At 10 Hz (100ms):** 7.5 KB/s = 60 kbps (~3% of USB CDC bandwidth)
- **At 50 Hz (20ms):** 37.5 KB/s = 300 kbps (~15% of USB CDC bandwidth)
- **At 100 Hz (10ms):** 75 KB/s = 600 kbps (~30% of USB CDC bandwidth)

Recommended: **10 Hz (100ms)** for dashboard applications, **50 Hz (20ms)** for real-time monitoring.

### Parsing Overhead (Device Side)

- **JSON parsing time:** ~2ms per frame on 24 MHz RA4M1 (ArduinoJson)
- **CPU usage at 10 Hz:** < 5%
- **CPU usage at 50 Hz:** ~20%
- **RAM usage:** ~1.5 KB (static allocation, no heap fragmentation)

### GUI Libraries

**Desktop (C++/Qt):**
- `QSerialPort` for serial communication
- `QJsonDocument` for JSON parsing

**Desktop (Python):**
- `pyserial` for serial communication
- `json` module for parsing

**Web (JavaScript):**
- Web Serial API (`navigator.serial`)
- `JSON.parse()` / `JSON.stringify()`

**Desktop (C#/.NET):**
- `System.IO.Ports.SerialPort`
- `System.Text.Json` or `Newtonsoft.Json`

---

## Backward Compatibility

### Text CLI Commands

All existing text commands (`STATUS`, `OUT`, `CONFIG`, `MONITOR`, etc.) remain fully functional alongside JSON. The device auto-detects message format based on whether the line starts with `{`.

**Example:** You can mix JSON and text in the same session:
```
→ STATUS                           (text command)
← [text status output]

→ {"cmd":"subscribe",...}          (JSON command)
← {"type":"response","status":"ok"}

→ OUT 5 50                         (text command)
← OK: DPO5 = 50%
```

### Text MONITOR vs JSON Subscribe

Both mechanisms can coexist. If both are enabled:
- JSON subscription takes priority for timing
- Text `MONITOR` command will not send duplicate data if JSON subscription is active

**Recommendation:** GUIs should use JSON `subscribe` and avoid text `MONITOR`.

---

## Future Extensions

Potential additions (not yet implemented):
- Event-based telemetry (send only on change, not periodic)
- Bulk configuration (`setAllOutputs`, `setBulkConfig`)
- Firmware update protocol
- Data logging to onboard storage
- CAN bus passthrough / sniffer mode

---

## Testing Tools

### Command-Line Testing (PuTTY / Serial Monitor)

```
{"cmd":"getStatus"}
{"cmd":"subscribe","stream":"telemetry","interval":500}
{"cmd":"setOutput","ch":1,"duty":50}
{"cmd":"unsubscribe"}
```

### Python Test Script

```python
import serial
import json
import time

ser = serial.Serial('COM3', 115200, timeout=1)

# Read hello
hello = json.loads(ser.readline().decode())
print("Device:", hello)

# Subscribe
ser.write(b'{"cmd":"subscribe","stream":"telemetry","interval":100}\n')
response = json.loads(ser.readline().decode())
print("Subscribe:", response)

# Read telemetry for 5 seconds
start = time.time()
while time.time() - start < 5:
    line = ser.readline().decode()
    if line:
        data = json.loads(line)
        if data['type'] == 'telemetry':
            print(f"Analog[0]: {data['analog'][0]}")

# Unsubscribe
ser.write(b'{"cmd":"unsubscribe"}\n')
response = json.loads(ser.readline().decode())
print("Unsubscribe:", response)

ser.close()
```

---

## Version History

| Version | Date | Changes |
|---------|------|---------|
| 1       | 2026-04-08 | Initial JSON protocol implementation |

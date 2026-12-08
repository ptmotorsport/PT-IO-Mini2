#include "can_modes.h"

static const char *CAN_MODE_NAMES[CAN_MODE_COUNT] = {
  "PT_Default1",
  "Haltech IO12A",
  "Haltech IO12B",
  "Haltech IO12A&B",
  "Haltech IO16A",
  "Haltech IO16B",
  "ECU Master CANSWB v3",
  "Motec E888",
  "Emtron",
  "reserved",
  "reserved",
  "reserved",
  "reserved",
  "reserved",
  "reserved",
  "reserved",
};

static uint16_t clampU16(uint32_t value) {
  return static_cast<uint16_t>(value > 65535UL ? 65535UL : value);
}

static uint8_t clampU8(uint32_t value) {
  return static_cast<uint8_t>(value > 255UL ? 255UL : value);
}

static constexpr uint32_t HALTECH_AVI_STATUS_ID_1 = 0x330;
static constexpr uint32_t HALTECH_AVI_STATUS_ID_2 = 0x331;
static constexpr uint32_t HALTECH_SPI_STATUS_ID_1 = 0x332;
static constexpr uint32_t HALTECH_SPI_STATUS_ID_2 = 0x333;
static constexpr uint8_t HALTECH_MUX_ID_DPO = 6;
static constexpr uint8_t HALTECH_MUX_ID_SPI = 3;
static constexpr uint8_t HALTECH_MUX_ID_AVI = 4;
static constexpr uint8_t HALTECH_MUX_ID_DPI = 5;
static constexpr uint32_t HALTECH_IO16_BASE_ID_A = 0x6A8;
static constexpr uint32_t HALTECH_IO16_BASE_ID_B = 0x6B0;

static constexpr uint32_t IO12_AVI_TX_ID_A = 0x2C0;
static constexpr uint32_t IO12_DPI_TX_ID_1_A = 0x2C2;
static constexpr uint32_t IO12_DPI_TX_ID_2_A = 0x2C4;
static constexpr uint32_t IO12_DPO_RX_ID_1_A = 0x2D0;
static constexpr uint32_t IO12_DPO_RX_ID_2_A = 0x2D2;
static constexpr uint32_t IO12_KEEPALIVE_TX_ID_1 = 0x2C6;
static constexpr uint32_t IO12_KEEPALIVE_TX_ID_2 = 0x2C7;
static constexpr uint8_t IO12_KEEPALIVE_DATA[5] = {0x10, 0x09, 0x0D, 0x01, 0x00};

static constexpr uint32_t MOTEC_E888_PWM_RX_ID_0 = 0xF3;
static constexpr uint32_t MOTEC_E888_PWM_RX_ID_1 = 0xF7;
static constexpr uint32_t MOTEC_E888_PWM_RX_ID_2 = 0xFB;
static constexpr uint32_t MOTEC_E888_PWM_RX_ID_3 = 0xFF;
static constexpr uint32_t MOTEC_E888_INPUTS_TX_ID = 0xF0;
static constexpr uint32_t MOTEC_E888_DIAG_TX_ID = 0xF1;

struct Io12TxState {
  uint8_t digitalInMask;
  uint8_t selectedBank;
  uint8_t diCallIndex;
  bool mode3Toggle;
};

struct MotecE888TxState {
  uint8_t currentMuxIndex;
  uint8_t digitalInMask;
  uint16_t freqTenthsHz[4];
};

static Io12TxState io12TxState = {0, 0, 0, false};
static uint16_t io16AviOnMv[8] = {100, 100, 100, 100, 100, 100, 100, 100};
static uint16_t io16AviOffMv[8] = {100, 100, 100, 100, 100, 100, 100, 100};
static uint8_t io16AviState = 0;
static MotecE888TxState motecE888TxState = {0, 0, {0, 0, 0, 0}};

void io16ResetInputConfig() {
  for (uint8_t i = 0; i < 8U; i++) {
    io16AviOnMv[i] = 100U;
    io16AviOffMv[i] = 100U;
  }
  io16AviState = 0;
}

static bool isHaltechIo16Mode(uint8_t mode) {
  return mode == CAN_MODE_HALTECH_IO16A ||
         mode == CAN_MODE_HALTECH_IO16B;
}

static uint32_t io16IdShiftForMode(uint8_t mode) {
  return (mode == CAN_MODE_HALTECH_IO16B) ? 4U : 0U;
}

static bool isHaltechIo12Mode(uint8_t mode) {
  return mode == CAN_MODE_HALTECH_IO12A ||
         mode == CAN_MODE_HALTECH_IO12B ||
         mode == CAN_MODE_HALTECH_IO12AB;
}

static uint32_t io12IdShiftForModeBank(uint8_t mode, uint8_t bank) {
  if (mode == CAN_MODE_HALTECH_IO12B) {
    return 1U;
  }
  if (mode == CAN_MODE_HALTECH_IO12AB) {
    return (bank == 0U) ? 0U : 1U;
  }
  return 0U;
}

static uint8_t io12BankStartForModeBank(uint8_t mode, uint8_t bank) {
  if (mode == CAN_MODE_HALTECH_IO12AB) {
    return (bank == 0U) ? 0U : 4U;
  }
  return 0U;
}

static uint8_t io12MapRawOutToDuty255(uint8_t rawOut) {
  if (rawOut == 0U) {
    return 0U;
  }
  if (rawOut >= 250U) {
    return 255U;
  }
  return clampU8((static_cast<uint32_t>(rawOut) * 255UL + 124UL) / 249UL);
}

static uint32_t io12DecodePeriodMs20(uint8_t flagsByte, uint8_t periodMid, uint8_t periodLsb) {
  return (static_cast<uint32_t>(flagsByte & 0x0FU) << 16)
       | (static_cast<uint32_t>(periodMid) << 8)
       | static_cast<uint32_t>(periodLsb);
}

static uint16_t io12PeriodScaledToHz(uint32_t periodScaled) {
  if (periodScaled == 0U) {
    return 0U;
  }

  // IO12 packed period uses 10 microsecond units:
  // periodScaled = period_us / 10
  // => Hz = 1,000,000 / period_us = 100,000 / periodScaled
  uint32_t hz = (100000UL + (periodScaled / 2UL)) / periodScaled;
  if (hz == 0U) {
    hz = 1U;
  }
  if (hz < 10U) {
    hz = 10U;
  }
  if (hz > 10000U) {
    hz = 10000U;
  }
  return clampU16(hz);
}

static uint32_t io12PeriodScaledFromCapture(uint32_t timerFreqHz, uint32_t periodCounts, bool hasPeriod) {
  if (!hasPeriod || timerFreqHz == 0U || periodCounts == 0U) {
    return 0U;
  }
  uint32_t periodUs = static_cast<uint32_t>((static_cast<uint64_t>(periodCounts) * 1000000ULL) / timerFreqHz);
  uint32_t periodScaled = periodUs / 10UL;
  if (periodScaled > 0xFFFFFU) {
    periodScaled = 0xFFFFFU;
  }
  return periodScaled;
}

static uint8_t io12DutyByteFromCapture(uint32_t periodCounts, uint32_t highCounts, bool hasPeriod) {
  if (!hasPeriod || periodCounts == 0U) {
    return 0U;
  }
  uint32_t dutyPct = (highCounts * 100UL) / periodCounts;
  if (dutyPct > 100UL) {
    dutyPct = 100UL;
  }
  return clampU8((dutyPct * 250UL + 50UL) / 100UL);
}

static bool io12DpiStateFromMask(uint8_t mask, uint8_t channelIndex) {
  if (channelIndex >= 8U) {
    return false;
  }
  bool pinLevelHigh = ((mask >> channelIndex) & 0x01U) != 0;
  return !pinLevelHigh;
}

static void io12BuildDpiFrame1(uint32_t txId,
                               uint8_t channelStart,
                               uint8_t digitalInMask,
                               uint32_t timerFreq0,
                               uint32_t period0,
                               uint32_t high0,
                               bool hasPeriod0,
                               uint32_t timerFreq1,
                               uint32_t period1,
                               uint32_t high1,
                               bool hasPeriod1,
                               ModeTxFrame &frame) {
  frame.id = txId;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));

  // DPI1 (output A)
  uint8_t dutyByte0 = io12DutyByteFromCapture(period0, high0, hasPeriod0);
  uint32_t periodScaled0 = io12PeriodScaledFromCapture(timerFreq0, period0, hasPeriod0);
  bool dpi1State = io12DpiStateFromMask(digitalInMask, channelStart);

  frame.data[0] = dutyByte0;
  frame.data[1] |= static_cast<uint8_t>((dpi1State ? 1U : 0U) << 5);
  frame.data[1] |= static_cast<uint8_t>((periodScaled0 >> 16) & 0x0FU);
  frame.data[2] = static_cast<uint8_t>((periodScaled0 >> 8) & 0xFFU);
  frame.data[3] = static_cast<uint8_t>(periodScaled0 & 0xFFU);

  // DPI2 (output B)
  uint8_t dutyByte1 = io12DutyByteFromCapture(period1, high1, hasPeriod1);
  uint32_t periodScaled1 = io12PeriodScaledFromCapture(timerFreq1, period1, hasPeriod1);
  bool dpi2State = io12DpiStateFromMask(digitalInMask, static_cast<uint8_t>(channelStart + 1U));

  frame.data[4] = dutyByte1;
  frame.data[5] |= static_cast<uint8_t>((dpi2State ? 1U : 0U) << 5);
  frame.data[5] |= static_cast<uint8_t>((periodScaled1 >> 16) & 0x0FU);
  frame.data[6] = static_cast<uint8_t>((periodScaled1 >> 8) & 0xFFU);
  frame.data[7] = static_cast<uint8_t>(periodScaled1 & 0xFFU);
}

static void io12BuildDpiFrame2(uint32_t txId,
                               uint8_t channelStart,
                               uint8_t digitalInMask,
                               uint32_t timerFreq0,
                               uint32_t period0,
                               uint32_t high0,
                               bool hasPeriod0,
                               uint32_t timerFreq1,
                               uint32_t period1,
                               uint32_t high1,
                               bool hasPeriod1,
                               ModeTxFrame &frame) {
  frame.id = txId;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));

  // DPI3 (output A)
  uint8_t dutyByte0 = io12DutyByteFromCapture(period0, high0, hasPeriod0);
  uint32_t periodScaled0 = io12PeriodScaledFromCapture(timerFreq0, period0, hasPeriod0);
  bool dpi3State = io12DpiStateFromMask(digitalInMask, static_cast<uint8_t>(channelStart + 2U));

  frame.data[0] = dutyByte0;
  frame.data[1] |= static_cast<uint8_t>((dpi3State ? 1U : 0U) << 5);
  frame.data[1] |= static_cast<uint8_t>((periodScaled0 >> 16) & 0x0FU);
  frame.data[2] = static_cast<uint8_t>((periodScaled0 >> 8) & 0xFFU);
  frame.data[3] = static_cast<uint8_t>(periodScaled0 & 0xFFU);

  // DPI4 (output B)
  uint8_t dutyByte1 = io12DutyByteFromCapture(period1, high1, hasPeriod1);
  uint32_t periodScaled1 = io12PeriodScaledFromCapture(timerFreq1, period1, hasPeriod1);
  bool dpi4State = io12DpiStateFromMask(digitalInMask, static_cast<uint8_t>(channelStart + 3U));

  frame.data[4] = dutyByte1;
  frame.data[5] |= static_cast<uint8_t>((dpi4State ? 1U : 0U) << 5);
  frame.data[5] |= static_cast<uint8_t>((periodScaled1 >> 16) & 0x0FU);
  frame.data[6] = static_cast<uint8_t>((periodScaled1 >> 8) & 0xFFU);
  frame.data[7] = static_cast<uint8_t>(periodScaled1 & 0xFFU);
}

static uint16_t scaleAnalog14ToMv5000(uint16_t analogRaw14) {
  uint32_t mv = (static_cast<uint32_t>(analogRaw14) * 5000UL + 8191UL) / 16383UL;
  if (mv > 5000UL) {
    mv = 5000UL;
  }
  return static_cast<uint16_t>(mv);
}

static uint8_t mapDuty1000To255(uint16_t dutyRaw1000) {
  if (dutyRaw1000 > 1000U) {
    dutyRaw1000 = 1000U;
  }
  return static_cast<uint8_t>((static_cast<uint32_t>(dutyRaw1000) * 255UL + 500UL) / 1000UL);
}

// Calculate frequency in Hz for IO16 SPI
static uint16_t io16CalcFreqHz(uint32_t timerFreqHz,
                               uint32_t periodCounts,
                               bool hasPeriod) {
  if (!hasPeriod || timerFreqHz == 0U || periodCounts == 0U) {
    return 0U;
  }
  uint64_t hz = (static_cast<uint64_t>(timerFreqHz) + periodCounts / 2U) / periodCounts;
  return static_cast<uint16_t>(hz > 65535ULL ? 65535ULL : hz);
}

// Calculate duty cycle in 0.1% units (1000 = 100.0%) for IO16 SPI
static uint16_t io16CalcDutyTenths(uint32_t periodCounts,
                                   uint32_t highCounts,
                                   bool hasPeriod) {
  if (!hasPeriod || periodCounts == 0U) {
    return 0U;
  }
  // Calculate duty as percentage * 10
  uint32_t dutyTenths = static_cast<uint32_t>((static_cast<uint64_t>(highCounts) * 1000ULL) / periodCounts);
  if (dutyTenths > 1000UL) {
    dutyTenths = 1000UL;
  }
  return static_cast<uint16_t>(dutyTenths);
}

// Calculate frequency for MOTEC E888 digital input channels
static uint16_t motecE888CalcFreqTenthsHz(uint32_t timerFreqHz,
                                           uint32_t periodCounts,
                                           bool hasPeriod) {
  if (!hasPeriod || timerFreqHz == 0U || periodCounts == 0U) {
    return 0U;
  }
  uint32_t hz = (timerFreqHz + (periodCounts / 2U)) / periodCounts;
  return clampU16(hz);
}

static void packHaltechStateAndMv(uint16_t mv, bool state, uint8_t &byteMsbState, uint8_t &byteLsb) {
  byteMsbState = static_cast<uint8_t>(((state ? 1U : 0U) << 7) | ((mv >> 8) & 0x7FU));
  byteLsb = static_cast<uint8_t>(mv & 0xFFU);
}

uint16_t mode0ScaleAnalogTo12Bit(uint16_t analogRaw14) {
  uint32_t scaled = (static_cast<uint32_t>(analogRaw14) * 4095UL + 8191UL) / 16383UL;
  if (scaled > 4095UL) {
    scaled = 4095UL;
  }
  return static_cast<uint16_t>(scaled);
}

bool mode0HandleRx(const CanMsg &msg,
                   uint16_t rxBaseId,
                   uint16_t defaultPwmFreqHz,
                   uint16_t outputFreq[8],
                   uint8_t outputDuty[8],
                   uint8_t &safeMask,
                   uint8_t &activeMask,
                   bool &maskChanged,
                   uint8_t &inputPullupMask,
                   bool &pullupChanged) {
  maskChanged = false;
  pullupChanged = false;

  uint32_t id = msg.id;
  if (id == (rxBaseId + 4U)) {
    if (msg.data_length < 1) {
      return false;
    }
    uint8_t newMask = msg.data[0];
    pullupChanged = (newMask != inputPullupMask);
    inputPullupMask = newMask;
    return true;
  }

  if (id < rxBaseId || id > (rxBaseId + 3U)) {
    return false;
  }

  if (msg.data_length < 8) {
    return false;
  }

  uint8_t idxPair = static_cast<uint8_t>(id - rxBaseId); // 0..3
  uint8_t outA = static_cast<uint8_t>(idxPair * 2U);
  uint8_t outB = static_cast<uint8_t>(outA + 1U);

  uint16_t freqA = static_cast<uint16_t>(msg.data[0] | (msg.data[1] << 8));
  uint8_t dutyA = msg.data[2];
  uint8_t flagsA = msg.data[3];

  uint16_t freqB = static_cast<uint16_t>(msg.data[4] | (msg.data[5] << 8));
  uint8_t dutyB = msg.data[6];
  uint8_t flagsB = msg.data[7];

  if (freqA != 0U) {
    if (freqA < 50U) freqA = 50U;
    if (freqA > 10000U) freqA = 10000U;
    outputFreq[outA] = freqA;
  } else if (outputFreq[outA] == 0U) {
    outputFreq[outA] = defaultPwmFreqHz;
  }

  if (freqB != 0U) {
    if (freqB < 50U) freqB = 50U;
    if (freqB > 10000U) freqB = 10000U;
    outputFreq[outB] = freqB;
  } else if (outputFreq[outB] == 0U) {
    outputFreq[outB] = defaultPwmFreqHz;
  }

  outputDuty[outA] = dutyA;
  outputDuty[outB] = dutyB;

  bool safeA = (flagsA & 0x01U) != 0;
  bool activeA = (flagsA & 0x02U) != 0;
  bool safeB = (flagsB & 0x01U) != 0;
  bool activeB = (flagsB & 0x02U) != 0;

  uint8_t newSafeMask = safeMask;
  uint8_t newActiveMask = activeMask;

  newSafeMask = static_cast<uint8_t>((newSafeMask & ~(1U << outA)) | (safeA ? (1U << outA) : 0U));
  newSafeMask = static_cast<uint8_t>((newSafeMask & ~(1U << outB)) | (safeB ? (1U << outB) : 0U));
  newActiveMask = static_cast<uint8_t>((newActiveMask & ~(1U << outA)) | (activeA ? (1U << outA) : 0U));
  newActiveMask = static_cast<uint8_t>((newActiveMask & ~(1U << outB)) | (activeB ? (1U << outB) : 0U));

  maskChanged = (newSafeMask != safeMask) || (newActiveMask != activeMask);
  safeMask = newSafeMask;
  activeMask = newActiveMask;

  return true;
}

void mode0BuildTxAnalogFrames(uint16_t txBaseId,
                              const uint16_t analogRaw14[8],
                              ModeTxFrame &frame0,
                              ModeTxFrame &frame1) {
  frame0.id = txBaseId;
  frame0.len = 8;
  memset(frame0.data, 0, sizeof(frame0.data));
  for (int i = 0; i < 4; i++) {
    uint16_t v = mode0ScaleAnalogTo12Bit(analogRaw14[i]);
    frame0.data[i * 2] = static_cast<uint8_t>(v & 0xFF);
    frame0.data[i * 2 + 1] = static_cast<uint8_t>((v >> 8) & 0xFF);
  }

  frame1.id = txBaseId + 1;
  frame1.len = 8;
  memset(frame1.data, 0, sizeof(frame1.data));
  for (int i = 0; i < 4; i++) {
    uint16_t v = mode0ScaleAnalogTo12Bit(analogRaw14[i + 4]);
    frame1.data[i * 2] = static_cast<uint8_t>(v & 0xFF);
    frame1.data[i * 2 + 1] = static_cast<uint8_t>((v >> 8) & 0xFF);
  }
}

void mode0BuildTxStateFrame(uint16_t txBaseId,
                            uint8_t digitalInMask,
                            uint8_t analogStateMask,
                            uint8_t digitalOutMask,
                            uint8_t safeMask,
                            uint8_t activeMask,
                            uint8_t fwVersion,
                            ModeTxFrame &frame) {
  frame.id = txBaseId + 2;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));
  frame.data[0] = digitalInMask;
  frame.data[1] = analogStateMask;
  frame.data[2] = digitalOutMask;
  frame.data[3] = safeMask;
  frame.data[4] = activeMask;
  frame.data[7] = fwVersion;
}

void mode0BuildTxDiPairFrame(uint32_t baseId,
                             uint32_t timerFreq0,
                             uint32_t period0,
                             uint32_t high0,
                             bool hasPeriod0,
                             uint32_t timerFreq1,
                             uint32_t period1,
                             uint32_t high1,
                             bool hasPeriod1,
                             ModeTxFrame &frame) {
  uint16_t freq0 = 0;
  uint16_t freq1 = 0;
  uint8_t duty0 = 0;
  uint8_t duty1 = 0;

  if (hasPeriod0 && period0 > 0 && timerFreq0 > 0) {
    freq0 = clampU16(timerFreq0 / period0);
    duty0 = static_cast<uint8_t>((high0 > 0) ? ((high0 * 255UL) / period0 > 255UL ? 255UL : (high0 * 255UL) / period0) : 0UL);
  }
  if (hasPeriod1 && period1 > 0 && timerFreq1 > 0) {
    freq1 = clampU16(timerFreq1 / period1);
    duty1 = static_cast<uint8_t>((high1 > 0) ? ((high1 * 255UL) / period1 > 255UL ? 255UL : (high1 * 255UL) / period1) : 0UL);
  }

  frame.id = baseId;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));
  frame.data[0] = static_cast<uint8_t>(freq0 & 0xFF);
  frame.data[1] = static_cast<uint8_t>((freq0 >> 8) & 0xFF);
  frame.data[2] = duty0;
  frame.data[4] = static_cast<uint8_t>(freq1 & 0xFF);
  frame.data[5] = static_cast<uint8_t>((freq1 >> 8) & 0xFF);
  frame.data[6] = duty1;
}

void mode0BuildTxStatusFrame(uint16_t txBaseId,
                             const Mode0Status &status,
                             ModeTxFrame &frame) {
  bool canSilent = (status.lastCanRxMs == 0)
                     ? (status.nowMs > status.rxTimeoutMs)
                     : ((status.nowMs - status.lastCanRxMs) > status.rxTimeoutMs);

  frame.id = txBaseId + 7;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));
  frame.data[0] = static_cast<uint8_t>((status.canInitOk ? 0x01 : 0x00) |
                                       (canSilent ? 0x02 : 0x00) |
                                       (status.outputsInSafeState ? 0x04 : 0x00));
  frame.data[1] = static_cast<uint8_t>(status.canRxCount & 0xFF);
  frame.data[2] = static_cast<uint8_t>((status.canRxCount >> 8) & 0xFF);
  frame.data[3] = static_cast<uint8_t>(status.canTxCount & 0xFF);
  frame.data[4] = static_cast<uint8_t>((status.canTxCount >> 8) & 0xFF);
  frame.data[5] = static_cast<uint8_t>(status.canTxFail & 0xFF);
  frame.data[6] = static_cast<uint8_t>((status.canTxFail >> 8) & 0xFF);
  frame.data[7] = status.canMode;
}

// ECU Master CANSWB v3 mode
// RX: BaseId (0x640)+3 contains L1-L4 PWM duty bytes
// TX: Always uses 0x640+0..2 for analog, switches, outputs, heartbeat
static constexpr uint32_t ECU_MASTER_CANSWB_BASE_ID = 0x640;
static uint8_t ecuMasterHeartbeat = 0;

static uint16_t ecuMasterScaleAnalogToMv(uint16_t analogRaw14) {
  // Scale 14-bit ADC (0..16383) to mV (0..5000)
  uint32_t mv = (static_cast<uint32_t>(analogRaw14) * 5000UL) / 16383UL;
  if (mv > 5000UL) {
    mv = 5000UL;
  }
  return static_cast<uint16_t>(mv);
}

static bool ecuMasterCanswbHandleRx(const CanMsg &msg,
                                     uint16_t rxBaseId,
                                     uint16_t defaultPwmFreqHz,
                                     uint16_t outputFreq[8],
                                     uint8_t outputDuty[8],
                                     uint8_t &safeMask,
                                     uint8_t &activeMask,
                                     bool &maskChanged,
                                     uint8_t &inputPullupMask,
                                     bool &pullupChanged) {
  (void)defaultPwmFreqHz;
  (void)outputFreq;
  (void)safeMask;
  (void)activeMask;
  (void)inputPullupMask;
  (void)pullupChanged;

  maskChanged = false;

  // RX ID is always BaseId+3 for ECU Master CANSWB
  if (msg.id != (rxBaseId + 3U)) {
    return false;
  }

  if (msg.data_length < 4) {
    return false;
  }

  // Bytes 0-3 contain L1-L4 PWM duty values, each 0x00-0xFF
  // Map directly to DPO1-4 (indices 0-3)
  for (uint8_t i = 0; i < 4; i++) {
    outputDuty[i] = msg.data[i];
  }

  return true;
}

static void ecuMasterCanswbBuildTxAnalogFrames(uint16_t txBaseId,
                                               const uint16_t analogRaw14[8],
                                               ModeTxFrame &frame0,
                                               ModeTxFrame &frame1) {
  (void)txBaseId;  // Ignore config txBaseId; always use 0x640 for ECU Master CANSWB

  // Frame 0 (0x640): AV1-AV4 in mV, u16-be (big-endian)
  frame0.id = ECU_MASTER_CANSWB_BASE_ID;
  frame0.len = 8;
  memset(frame0.data, 0, sizeof(frame0.data));
  for (int i = 0; i < 4; i++) {
    uint16_t mv = ecuMasterScaleAnalogToMv(analogRaw14[i]);
    frame0.data[i * 2] = static_cast<uint8_t>((mv >> 8) & 0xFF);  // MSB first (big-endian)
    frame0.data[i * 2 + 1] = static_cast<uint8_t>(mv & 0xFF);     // LSB
  }

  // Frame 1 (0x641): AV5-AV8 in mV, u16-be
  frame1.id = ECU_MASTER_CANSWB_BASE_ID + 1;
  frame1.len = 8;
  memset(frame1.data, 0, sizeof(frame1.data));
  for (int i = 0; i < 4; i++) {
    uint16_t mv = ecuMasterScaleAnalogToMv(analogRaw14[i + 4]);
    frame1.data[i * 2] = static_cast<uint8_t>((mv >> 8) & 0xFF);  // MSB first (big-endian)
    frame1.data[i * 2 + 1] = static_cast<uint8_t>(mv & 0xFF);     // LSB
  }
}

static void ecuMasterCanswbBuildTxStateFrame(uint16_t txBaseId,
                                             uint8_t digitalInMask,
                                             uint8_t analogStateMask,
                                             uint8_t digitalOutMask,
                                             uint8_t safeMask,
                                             uint8_t activeMask,
                                             uint8_t fwVersion,
                                             ModeTxFrame &frame) {
  (void)txBaseId;      // Ignore config txBaseId; always use 0x640 for ECU Master CANSWB
  (void)fwVersion;     // Ignore fwVersion; use heartbeat counter instead
  (void)safeMask;
  (void)activeMask;

  // Frame 2 (0x642): Rotaries, Switches, Outputs, Heartbeat
  // Per spec:
  //   Bytes 0-3: Rotaries 1-8 (4-bit each) - not used, set to 0
  //   Byte 4: Switches 1-8 (1-bit each) = DI state (digitalInMask)
  //   Byte 5: Analog switches 1-8 (1-bit each) = analog state (analogStateMask)
  //   Byte 6: Outputs 1-4 (bits 0-3) = DO state (digitalOutMask lower nibble)
  //   Byte 7: Heartbeat counter (incremented each frame)
  frame.id = ECU_MASTER_CANSWB_BASE_ID + 2;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));
  frame.data[0] = 0;  // Rotaries byte 1 (unused)
  frame.data[1] = 0;  // Rotaries byte 2 (unused)
  frame.data[2] = 0;  // Rotaries byte 3 (unused)
  frame.data[3] = 0;  // Rotaries byte 4 (unused)
  frame.data[4] = digitalInMask;              // Switches 1-8
  frame.data[5] = analogStateMask;            // Analog switches (threshold: 2V=0, 3V=1)
  frame.data[6] = (digitalOutMask & 0x0FU);  // Outputs 1-4 in lower nibble
  frame.data[7] = ecuMasterHeartbeat++;       // Heartbeat counter, increment after use
}

const char *canModeName(uint8_t mode) {
  if (mode < CAN_MODE_COUNT) {
    return CAN_MODE_NAMES[mode];
  }
  return "invalid";
}

static bool modeStubHandleRx(const CanMsg &msg,
                             uint16_t rxBaseId,
                             uint16_t defaultPwmFreqHz,
                             uint16_t outputFreq[8],
                             uint8_t outputDuty[8],
                             uint8_t &safeMask,
                             uint8_t &activeMask,
             bool &maskChanged,
             uint8_t &inputPullupMask,
             bool &pullupChanged) {
  return mode0HandleRx(msg,
                       rxBaseId,
                       defaultPwmFreqHz,
                       outputFreq,
                       outputDuty,
                       safeMask,
                       activeMask,
           maskChanged,
           inputPullupMask,
           pullupChanged);
}

static void modeStubBuildTxAnalogFrames(uint16_t txBaseId,
                                        const uint16_t analogRaw14[8],
                                        ModeTxFrame &frame0,
                                        ModeTxFrame &frame1) {
  mode0BuildTxAnalogFrames(txBaseId, analogRaw14, frame0, frame1);
}

static void modeStubBuildTxStateFrame(uint16_t txBaseId,
                                      uint8_t digitalInMask,
                                      uint8_t analogStateMask,
                                      uint8_t digitalOutMask,
                                      uint8_t safeMask,
                                      uint8_t activeMask,
                                      uint8_t fwVersion,
                                      ModeTxFrame &frame) {
  mode0BuildTxStateFrame(txBaseId,
                         digitalInMask,
                         analogStateMask,
                         digitalOutMask,
                         safeMask,
                         activeMask,
                         fwVersion,
                         frame);
}

static void modeStubBuildTxDiPairFrame(uint32_t baseId,
                                       uint32_t timerFreq0,
                                       uint32_t period0,
                                       uint32_t high0,
                                       bool hasPeriod0,
                                       uint32_t timerFreq1,
                                       uint32_t period1,
                                       uint32_t high1,
                                       bool hasPeriod1,
                                       ModeTxFrame &frame) {
  mode0BuildTxDiPairFrame(baseId,
                          timerFreq0,
                          period0,
                          high0,
                          hasPeriod0,
                          timerFreq1,
                          period1,
                          high1,
                          hasPeriod1,
                          frame);
}

static void modeStubBuildTxStatusFrame(uint16_t txBaseId,
                                       const Mode0Status &status,
                                       ModeTxFrame &frame) {
  mode0BuildTxStatusFrame(txBaseId, status, frame);
}

static bool haltechIo16HandleRx(uint8_t mode,
                            const CanMsg &msg,
                            uint16_t defaultPwmFreqHz,
                            uint16_t outputFreq[8],
                            uint8_t outputDuty[8],
                            uint8_t &safeMask,
                            uint8_t &activeMask,
                            bool &maskChanged,
                            uint8_t &inputPullupMask,
                            bool &pullupChanged) {
  maskChanged = false;
  pullupChanged = false;
  uint32_t baseId = (mode == CAN_MODE_HALTECH_IO16B) ? HALTECH_IO16_BASE_ID_B : HALTECH_IO16_BASE_ID_A;

  if (msg.id == baseId) {
    if (msg.data_length < 6) {
      return false;
    }

    uint8_t muxId = static_cast<uint8_t>((msg.data[0] >> 5) & 0x07);
    uint8_t muxIndex = static_cast<uint8_t>(msg.data[0] & 0x0F);
    if (muxId != HALTECH_MUX_ID_DPO || muxIndex >= 6) {
      return false;
    }

    uint16_t dutyRaw = static_cast<uint16_t>((msg.data[2] << 8) | msg.data[3]);
    uint16_t hz = static_cast<uint16_t>((msg.data[4] << 8) | msg.data[5]);
    if (hz == 0U) {
      hz = defaultPwmFreqHz;
    }
    uint8_t duty255 = mapDuty1000To255(dutyRaw);

    uint8_t idx = muxIndex;
    if (idx < 8) {
      outputDuty[idx] = duty255;
      outputFreq[idx & ~1U] = hz;
      outputFreq[idx | 1U] = hz;
    }
    return true;
  }

  if (msg.id == baseId + 1U) {
    if (msg.data_length < 2) {
      return false;
    }

    uint8_t muxId = static_cast<uint8_t>((msg.data[0] >> 5) & 0x07);
    uint8_t muxIndex = static_cast<uint8_t>(msg.data[0] & 0x0F);
    if (muxId == HALTECH_MUX_ID_DPO && muxIndex < 6) {
      uint8_t safeRaw = static_cast<uint8_t>((msg.data[1] >> 1) & 0x03);
      // The hardware/configuration model only represents active and inactive.
      if (safeRaw > 1U) {
        return false;
      }
      bool safeOn = safeRaw == 1U;
      bool activeHigh = (msg.data[1] & 0x01U) != 0;
      uint8_t channel = muxIndex;
      uint8_t mask = static_cast<uint8_t>(1U << channel);
      uint8_t newSafe = static_cast<uint8_t>((safeMask & ~mask) | (safeOn ? mask : 0U));
      uint8_t newActive = static_cast<uint8_t>((activeMask & ~mask) | (activeHigh ? mask : 0U));
      if (newSafe != safeMask || newActive != activeMask) {
        maskChanged = true;
      }
      safeMask = newSafe;
      activeMask = newActive;
      return true;
    }

    if (muxId == HALTECH_MUX_ID_AVI && muxIndex < 8U) {
      if (msg.data_length < 6U) {
        return false;
      }
      io16AviOnMv[muxIndex] = static_cast<uint16_t>((msg.data[2] << 8) | msg.data[3]);
      io16AviOffMv[muxIndex] = static_cast<uint16_t>((msg.data[4] << 8) | msg.data[5]);
      return true;
    }

    if ((muxId != HALTECH_MUX_ID_SPI && muxId != HALTECH_MUX_ID_DPI) || muxIndex >= 4) {
      return false;
    }

    // Bits 1:1-1:2 contain pullup setting (0=disable, 1=enable)
    uint8_t pullupBits = static_cast<uint8_t>((msg.data[1] >> 1) & 0x03);
    bool pullupEnable = (pullupBits == 1U);

    // Update the pullup mask for this DI
    uint8_t mask = static_cast<uint8_t>(1U << muxIndex);
    uint8_t newPullupMask = static_cast<uint8_t>((inputPullupMask & ~mask) | (pullupEnable ? mask : 0U));
    
    if (newPullupMask != inputPullupMask) {
      inputPullupMask = newPullupMask;
      pullupChanged = true;
    }

    return true;
  }

  return false;
}

static bool io16AviSwitchState(uint8_t index, uint16_t mv) {
  uint8_t mask = static_cast<uint8_t>(1U << index);
  bool state = (io16AviState & mask) != 0;
  if (io16AviOnMv[index] < io16AviOffMv[index]) {
    if (mv <= io16AviOnMv[index]) state = true;
    else if (mv >= io16AviOffMv[index]) state = false;
  } else {
    if (mv > io16AviOnMv[index]) state = true;
    else if (mv <= io16AviOffMv[index]) state = false;
  }
  io16AviState = static_cast<uint8_t>((io16AviState & ~mask) | (state ? mask : 0U));
  return state;
}

static void haltechIo16BuildTxAnalogFrames(uint8_t mode,
                                           const uint16_t analogRaw14[8],
                                           ModeTxFrame &frame0,
                                           ModeTxFrame &frame1) {
  uint32_t shift = io16IdShiftForMode(mode);

  frame0.id = HALTECH_AVI_STATUS_ID_1 + shift;
  frame0.len = 8;
  memset(frame0.data, 0, sizeof(frame0.data));

  frame1.id = HALTECH_AVI_STATUS_ID_2 + shift;
  frame1.len = 8;
  memset(frame1.data, 0, sizeof(frame1.data));

  for (int i = 0; i < 4; i++) {
    uint16_t mv = scaleAnalog14ToMv5000(analogRaw14[i]);
    packHaltechStateAndMv(mv, io16AviSwitchState(i, mv), frame0.data[i * 2], frame0.data[i * 2 + 1]);
  }

  for (int i = 0; i < 4; i++) {
    uint8_t index = static_cast<uint8_t>(i + 4);
    uint16_t mv = scaleAnalog14ToMv5000(analogRaw14[index]);
    packHaltechStateAndMv(mv, io16AviSwitchState(index, mv), frame1.data[i * 2], frame1.data[i * 2 + 1]);
  }
}

// Build multiplexed SPI status frame (Base CAN ID + 3)
// Format per attached protocol image:
// - Byte 0: bits[7:5]=Mux Type (3 for SPI), bits[3:0]=SPI Index (0-3)
// - Byte 1: State (bit 0: 0=High/OFF, 1=Low/ON)
// - Bytes 2-3: Voltage in mV (0 or 5000)
// - Bytes 4-5: Duty cycle in 0.1% (1000 = 100.0%)
// - Bytes 6-7: Frequency in Hz
static void haltechIo16BuildTxSpiMuxFrame(uint8_t mode,
                                          uint8_t spiIndex,
                                          uint8_t digitalInMask,
                                          uint16_t freqHz,
                                          uint16_t dutyTenths,
                                          ModeTxFrame &frame) {
  if (spiIndex >= 4) {
    frame.id = 0;
    frame.len = 0;
    return;
  }

  uint32_t baseId = (mode == CAN_MODE_HALTECH_IO16B) ? HALTECH_IO16_BASE_ID_B : HALTECH_IO16_BASE_ID_A;
  
  frame.id = baseId + 3U;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));

  // Byte 0: Mux ID (type=3 for SPI, index=0-3)
  frame.data[0] = static_cast<uint8_t>((HALTECH_MUX_ID_SPI << 5) | (spiIndex & 0x0F));

  // Get pin state: user specified 1=Low, 0=High
  bool pinHigh = ((digitalInMask >> spiIndex) & 0x01U) != 0U;
  bool state = !pinHigh;  // 1=Low, 0=High
  
  // Byte 1: State (bit 0)
  frame.data[1] = state ? 0x01U : 0x00U;

  // Bytes 2-3: Voltage in mV (5000 for high, 0 for low)
  uint16_t mv = pinHigh ? 5000U : 0U;
  frame.data[2] = static_cast<uint8_t>((mv >> 8) & 0xFFU);
  frame.data[3] = static_cast<uint8_t>(mv & 0xFFU);

  // Bytes 4-5: Duty cycle in 0.1% units (1000 = 100.0%)
  frame.data[4] = static_cast<uint8_t>((dutyTenths >> 8) & 0xFFU);
  frame.data[5] = static_cast<uint8_t>(dutyTenths & 0xFFU);

  // Bytes 6-7: Frequency in Hz
  frame.data[6] = static_cast<uint8_t>((freqHz >> 8) & 0xFFU);
  frame.data[7] = static_cast<uint8_t>(freqHz & 0xFFU);
}

static bool io16TimerDue(uint32_t &lastUs, uint32_t nowUs, uint32_t periodUs) {
  uint32_t elapsed = nowUs - lastUs;
  if (elapsed < periodUs) return false;
  lastUs = (elapsed >= periodUs * 4U) ? nowUs : lastUs + periodUs;
  return true;
}

void io16ResetTxSchedule(Io16TxSchedule &schedule, uint32_t nowUs) {
  schedule.highUs = nowUs;
  schedule.inputUs = nowUs;
  schedule.statusUs = nowUs;
  schedule.muxIndex = 0;
}

uint8_t io16DueTxGroups(Io16TxSchedule &schedule, uint32_t nowUs) {
  uint8_t groups = 0;
  if (io16TimerDue(schedule.highUs, nowUs, 10000U)) groups |= IO16_TX_HIGH;
  if (io16TimerDue(schedule.inputUs, nowUs, 6250U)) groups |= IO16_TX_INPUT_MUX;
  if (io16TimerDue(schedule.statusUs, nowUs, 500000U)) groups |= IO16_TX_STATUS;
  return groups;
}

void io16BuildHighFrames(uint8_t mode, const Io16InputSnapshot &inputs, ModeTxFrame frames[4]) {
  haltechIo16BuildTxAnalogFrames(mode, inputs.analogRaw14, frames[0], frames[1]);
  uint32_t shift = io16IdShiftForMode(mode);
  frames[2].id = HALTECH_SPI_STATUS_ID_1 + shift;
  frames[2].len = 8;
  frames[3].id = HALTECH_SPI_STATUS_ID_2 + shift;
  frames[3].len = 8;
  for (uint8_t i = 0; i < 4; i++) {
    bool pinHigh = ((inputs.digitalInMask >> i) & 1U) != 0U;
    packHaltechStateAndMv(pinHigh ? 5000U : 0U, !pinHigh,
                          frames[2].data[i * 2U], frames[2].data[i * 2U + 1U]);
    uint16_t quarterHz = 0;
    if (inputs.hasPeriod[i] && inputs.timerFreq[i] != 0U && inputs.period[i] != 0U) {
      uint64_t raw = (static_cast<uint64_t>(inputs.timerFreq[i]) * 4ULL + inputs.period[i] / 2U) / inputs.period[i];
      quarterHz = static_cast<uint16_t>(raw > 65535ULL ? 65535ULL : raw);
    }
    frames[3].data[i * 2U] = static_cast<uint8_t>(quarterHz >> 8);
    frames[3].data[i * 2U + 1U] = static_cast<uint8_t>(quarterHz);
  }
}

void io16BuildSpiMuxFrame(uint8_t mode, const Io16InputSnapshot &inputs, uint8_t index, ModeTxFrame &frame) {
  if (index >= 4U) {
    frame.id = 0;
    frame.len = 0;
    return;
  }
  haltechIo16BuildTxSpiMuxFrame(mode, index, inputs.digitalInMask,
                               io16CalcFreqHz(inputs.timerFreq[index], inputs.period[index], inputs.hasPeriod[index]),
                               io16CalcDutyTenths(inputs.period[index], inputs.activeCounts[index], inputs.hasPeriod[index]),
                               frame);
}

void io16BuildAviMuxFrame(uint8_t mode, const Io16InputSnapshot &inputs, uint8_t index, ModeTxFrame &frame) {
  if (index >= 4U) {
    frame.id = 0;
    frame.len = 0;
    return;
  }
  frame.id = (mode == CAN_MODE_HALTECH_IO16B ? HALTECH_IO16_BASE_ID_B : HALTECH_IO16_BASE_ID_A) + 3U;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));
  frame.data[0] = static_cast<uint8_t>((HALTECH_MUX_ID_AVI << 5) | index);
  uint16_t mv = scaleAnalog14ToMv5000(inputs.analogRaw14[index]);
  frame.data[1] = io16AviSwitchState(index, mv) ? 1U : 0U;
  frame.data[2] = static_cast<uint8_t>(mv >> 8);
  frame.data[3] = static_cast<uint8_t>(mv);
}

void io16BuildStatusFrame(uint8_t mode, uint8_t fwVersion, ModeTxFrame &frame) {
  frame.id = (mode == CAN_MODE_HALTECH_IO16B ? HALTECH_IO16_BASE_ID_B : HALTECH_IO16_BASE_ID_A) + 5U;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));
  frame.data[0] = 0x10U;
  frame.data[2] = static_cast<uint8_t>(fwVersion / 10U);
  frame.data[3] = static_cast<uint8_t>(fwVersion % 10U);
}

static bool haltechIo12HandleRx(uint8_t mode,
                                const CanMsg &msg,
                                uint16_t defaultPwmFreqHz,
                                uint16_t outputFreq[8],
                                uint8_t outputDuty[8],
                                uint8_t &safeMask,
                                uint8_t &activeMask,
                                bool &maskChanged,
                                bool &pullupChanged) {
  maskChanged = false;
  pullupChanged = false;

  auto applyFrame = [&](uint8_t channelStart) {
    if (msg.data_length < 8) {
      return false;
    }

    uint8_t rawOutA = msg.data[0];
    uint8_t flagsA = msg.data[1];
    uint32_t periodScaledA = io12DecodePeriodMs20(flagsA, msg.data[2], msg.data[3]);
    uint8_t rawOutB = msg.data[4];
    uint8_t flagsB = msg.data[5];
    uint32_t periodScaledB = io12DecodePeriodMs20(flagsB, msg.data[6], msg.data[7]);

    auto applyOne = [&](uint8_t channel, uint8_t rawOut, uint8_t flags, uint32_t periodScaled) {
      if (channel >= 8U) {
        return;
      }

      outputDuty[channel] = io12MapRawOutToDuty255(rawOut);
      uint16_t hz = io12PeriodScaledToHz(periodScaled);
      if (hz != 0U) {
        outputFreq[channel] = hz;
      } else if (outputFreq[channel] == 0U) {
        outputFreq[channel] = defaultPwmFreqHz;
      }

      bool safeOn = (flags & 0x10U) != 0;
      bool activeHigh = (flags & 0x20U) != 0; // bit set = active high (requires external pull-up)

      uint8_t bitMask = static_cast<uint8_t>(1U << channel);
      uint8_t newSafe = static_cast<uint8_t>((safeMask & ~bitMask) | (safeOn ? bitMask : 0U));
      uint8_t newActive = static_cast<uint8_t>((activeMask & ~bitMask) | (activeHigh ? bitMask : 0U));
      if (newSafe != safeMask || newActive != activeMask) {
        maskChanged = true;
      }
      safeMask = newSafe;
      activeMask = newActive;

    };

    applyOne(channelStart, rawOutA, flagsA, periodScaledA);
    applyOne(static_cast<uint8_t>(channelStart + 1U), rawOutB, flagsB, periodScaledB);
    return true;
  };

  uint32_t shiftA = io12IdShiftForModeBank(mode, 0);
  if (msg.id == IO12_DPO_RX_ID_1_A + shiftA) {
    return applyFrame(io12BankStartForModeBank(mode, 0));
  }
  if (msg.id == IO12_DPO_RX_ID_2_A + shiftA) {
    return applyFrame(static_cast<uint8_t>(io12BankStartForModeBank(mode, 0) + 2U));
  }

  if (mode == CAN_MODE_HALTECH_IO12AB) {
    uint32_t shiftB = io12IdShiftForModeBank(mode, 1);
    if (msg.id == IO12_DPO_RX_ID_1_A + shiftB) {
      return applyFrame(io12BankStartForModeBank(mode, 1));
    }
    if (msg.id == IO12_DPO_RX_ID_2_A + shiftB) {
      return applyFrame(static_cast<uint8_t>(io12BankStartForModeBank(mode, 1) + 2U));
    }
  }

  return false;
}

static void haltechIo12BuildTxAnalogFrame(uint8_t mode,
                                          const uint16_t analogRaw14[8],
                                          ModeTxFrame &frame) {
  uint8_t bank = 0;
  if (mode == CAN_MODE_HALTECH_IO12AB) {
    bank = io12TxState.mode3Toggle ? 1U : 0U;
    io12TxState.mode3Toggle = !io12TxState.mode3Toggle;
  }
  io12TxState.selectedBank = bank;
  io12TxState.diCallIndex = 0;

  uint32_t shift = io12IdShiftForModeBank(mode, bank);
  uint8_t channelStart = io12BankStartForModeBank(mode, bank);

  frame.id = IO12_AVI_TX_ID_A + shift;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));

  for (int i = 0; i < 4; i++) {
    uint16_t v = mode0ScaleAnalogTo12Bit(analogRaw14[channelStart + i]);
    frame.data[i * 2] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    frame.data[i * 2 + 1] = static_cast<uint8_t>(v & 0xFFU);
  }
}

static void haltechIo12BuildKeepAliveFrame(uint32_t txId,
                                           ModeTxFrame &frame) {
  frame.id = txId;
  frame.len = 5;
  memset(frame.data, 0, sizeof(frame.data));
  memcpy(frame.data, IO12_KEEPALIVE_DATA, sizeof(IO12_KEEPALIVE_DATA));
}

static bool isMotecE888PwmRxId(uint32_t id) {
  return (id == MOTEC_E888_PWM_RX_ID_0) ||
         (id == MOTEC_E888_PWM_RX_ID_1) ||
         (id == MOTEC_E888_PWM_RX_ID_2) ||
         (id == MOTEC_E888_PWM_RX_ID_3);
}

static bool motecE888HandleRx(const CanMsg &msg,
                               uint16_t defaultPwmFreqHz,
                               uint16_t outputFreq[8],
                               uint8_t outputDuty[8]) {
  if (!isMotecE888PwmRxId(msg.id)) {
    return false;
  }
  
  if (msg.data_length < 8) {
    return false;
  }

  // Byte 0 bits [7:0] = Mux index  
  uint8_t muxIndex = msg.data[0];
  if (muxIndex > 3) {
    return false;
  }

  // Each mux contains 2 PWM channels
  uint8_t baseChannel = muxIndex * 2;
  
  // First PWM channel (bytes 1-4)
  uint8_t duty1 = msg.data[1];
  uint16_t freq1 = static_cast<uint16_t>((msg.data[2] << 8) | msg.data[3]);
  
  // Second PWM channel (bytes 5-7 + 4)
  uint8_t duty2 = msg.data[5];
  uint16_t freq2 = static_cast<uint16_t>((msg.data[6] << 8) | msg.data[7]);
  
  // Duty: 255 = 100%, convert to 0-255 scale
  // DBC shows: 0.3921568627 %/count which is 100/255
  uint8_t duty1_255 = duty1;
  uint8_t duty2_255 = duty2;
  
  // Frequency in Hz (direct 1:1)
  uint16_t freq1_hz = (freq1 == 0U) ? defaultPwmFreqHz : freq1;
  uint16_t freq2_hz = (freq2 == 0U) ? defaultPwmFreqHz : freq2;
  
  // Apply to output channels
  if (baseChannel < 8) {
    outputDuty[baseChannel] = duty1_255;
    outputFreq[baseChannel] = freq1_hz;
  }
  if ((baseChannel + 1) < 8) {
    outputDuty[baseChannel + 1] = duty2_255;
    outputFreq[baseChannel + 1] = freq2_hz;
  }
  
  return true;
}

static void motecE888BuildTxAnalogFrame(const uint16_t analogRaw14[8],
                                         ModeTxFrame &frame) {
  // MOTEC E888 uses multiplexed message on ID 0xF0
  // Cycles through mux indices 0-4:
  // m0: AV1, AV2  m1: AV3, AV4  m2: AV5, AV6  m3: AV7  m4: AV8
  
  uint8_t muxIndex = motecE888TxState.currentMuxIndex;
  
  frame.id = MOTEC_E888_INPUTS_TX_ID;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));
  
  // Byte 0: bits[7:5] = mux index (3 bits at bit position 7)
  frame.data[0] = static_cast<uint8_t>(muxIndex << 5);
  
  // Convert 14-bit ADC to millivolts (0-5V = 0-16383 ADC = 0-5000mV)
  auto toMillivolts = [](uint16_t raw14) -> uint16_t {
    uint32_t mv = (static_cast<uint32_t>(raw14) * 5000UL) / 16383UL;
    return static_cast<uint16_t>(mv);
  };
  
  switch (muxIndex) {
    case 0: { // AV1, AV2
      uint16_t av1 = toMillivolts(analogRaw14[0]);
      uint16_t av2 = toMillivolts(analogRaw14[1]);
      // AV1: at byte 0, u16 be, 13 bits (formula view shows "at byte 0")
      // Encode as big-endian uint16 in bytes 0-1, low 13 bits significant
      frame.data[0] |= static_cast<uint8_t>((av1 >> 8) & 0x1F);
      frame.data[1] = static_cast<uint8_t>(av1 & 0xFF);
      // AV2: at byte 2, s16 be (formula view shows "at byte 2")
      // Encode as big-endian int16 in bytes 2-3
      frame.data[2] = static_cast<uint8_t>((av2 >> 8) & 0xFF);
      frame.data[3] = static_cast<uint8_t>(av2 & 0xFF);
      break;
    }
    case 1: { // AV3, AV4
      uint16_t av3 = toMillivolts(analogRaw14[2]);
      uint16_t av4 = toMillivolts(analogRaw14[3]);
      // AV3: at byte 0, u16 be, 13 bits
      frame.data[0] |= static_cast<uint8_t>((av3 >> 8) & 0x1F);
      frame.data[1] = static_cast<uint8_t>(av3 & 0xFF);
      // AV4: at byte 2, s16 be
      frame.data[2] = static_cast<uint8_t>((av4 >> 8) & 0xFF);
      frame.data[3] = static_cast<uint8_t>(av4 & 0xFF);
      break;
    }
    case 2: { // AV5, AV6
      uint16_t av5 = toMillivolts(analogRaw14[4]);
      uint16_t av6 = toMillivolts(analogRaw14[5]);
      // AV5: at byte 0, u16 be, 13 bits
      frame.data[0] |= static_cast<uint8_t>((av5 >> 8) & 0x1F);
      frame.data[1] = static_cast<uint8_t>(av5 & 0xFF);
      // AV6: at byte 2, s16 be
      frame.data[2] = static_cast<uint8_t>((av6 >> 8) & 0xFF);
      frame.data[3] = static_cast<uint8_t>(av6 & 0xFF);
      break;
    }
    case 3: { // AV7, Freq1, Freq2 (DIG1, DIG2)
      uint16_t av7 = toMillivolts(analogRaw14[6]);
      // AV7: at byte 0, u16 be, 13 bits
      frame.data[0] |= static_cast<uint8_t>((av7 >> 8) & 0x1F);
      frame.data[1] = static_cast<uint8_t>(av7 & 0xFF);
      // TC7: at byte 2, s16 be (unused, zero)
      frame.data[2] = 0;
      frame.data[3] = 0;
      // Freq1: at byte 4, s16 be
      frame.data[4] = static_cast<uint8_t>((motecE888TxState.freqTenthsHz[0] >> 8) & 0xFF);
      frame.data[5] = static_cast<uint8_t>(motecE888TxState.freqTenthsHz[0] & 0xFF);
      // Freq2: at byte 6, s16 be
      frame.data[6] = static_cast<uint8_t>((motecE888TxState.freqTenthsHz[1] >> 8) & 0xFF);
      frame.data[7] = static_cast<uint8_t>(motecE888TxState.freqTenthsHz[1] & 0xFF);
      break;
    }
    case 4: { // AV8, Freq3, Freq4 (DIG3, DIG4)
      uint16_t av8 = toMillivolts(analogRaw14[7]);
      // AV8: at byte 0, u16 be, 13 bits
      frame.data[0] |= static_cast<uint8_t>((av8 >> 8) & 0x1F);
      frame.data[1] = static_cast<uint8_t>(av8 & 0xFF);
      // TC8: at byte 2, s16 be (unused, zero)
      frame.data[2] = 0;
      frame.data[3] = 0;
      // Freq3: at byte 4, s16 be
      frame.data[4] = static_cast<uint8_t>((motecE888TxState.freqTenthsHz[2] >> 8) & 0xFF);
      frame.data[5] = static_cast<uint8_t>(motecE888TxState.freqTenthsHz[2] & 0xFF);
      // Freq4: at byte 6, s16 be
      frame.data[6] = static_cast<uint8_t>((motecE888TxState.freqTenthsHz[3] >> 8) & 0xFF);
      frame.data[7] = static_cast<uint8_t>(motecE888TxState.freqTenthsHz[3] & 0xFF);
      break;
    }
  }
  
  // Advance to next mux index (0-4 cycle)
  motecE888TxState.currentMuxIndex = (motecE888TxState.currentMuxIndex + 1) % 5;
}

static void motecE888BuildTxDiagFrame(uint8_t digitalInMask,
                                       uint8_t fwVersion,
                                       ModeTxFrame &frame) {
  // MOTEC E888 diagnostics on ID 0xF1, mux index 0
  // Contains digital input states (DIG1-6 only, DIG7-8 are NC)
  
  frame.id = MOTEC_E888_DIAG_TX_ID;
  frame.len = 8;
  memset(frame.data, 0, sizeof(frame.data));
  
  // Byte 0: bits[7:4] = mux index (0 for diagnostics with DI states)
  frame.data[0] = 0x00; // Mux index 0
  
  // Digital input states: bits[48:53] (6 bits for DIG1-6)
  // Extract first 6 bits of digitalInMask
  uint8_t diStates = digitalInMask & 0x3F;
  frame.data[6] = diStates;
  
  // Could add other diagnostics here if needed
  // For now, keep it simple
  
  (void)fwVersion; // Not used in E888 diag frame
}

// Emtron EIC16M input-expander emulation.
// Protocol: https://docs.emtronaustralia.com.au/accessories/input-expander/index.html
// Fixed base ID 705/0x2C1 (EIC16M factory default) - like Haltech/Motec/ECU Master,
// this mode owns a hardcoded address range and ignores config.txBaseId entirely, since
// the connected ECU expects data at its own well-known IDs, not a user-configurable one.
// Transmit-only (no RX side to decode), 8-byte LE frames:
//   base+0: AN Voltage 1-4, base+1: AN Voltage 5-8 (0.001 V/count, 0.0-5.0 V)
//   base+2: AN Voltage 9-12, base+3: AN Voltage 13-16 (same encoding) - Mini2
//     has no more than 8 real analog inputs, so these are synthesized from
//     DI1-8 instead (digital high/low read back as 5.0V/0.0V), letting users
//     wire a basic switch to a spare DI and read it as an AV channel in
//     EMtune when they've run out of real AVs. See emtronBuildTxDigitalAnalogFrames.
//   base+4: Frequency 1-4  (0.1 Hz/count)
//
// Mini2 has 8 digital inputs but EIC16M only has 4 Frequency channels, so
// DI5-8 are emulated as a second Emtron device, the EIC10 (EMtune picker:
// "73: Emtron EIC10 x1 Device", CAN PID 718-721) - its base ID stays
// user-configurable via `config.eic10BaseId` (default 718), since unlike the
// EIC16M there's no single factory address for a chosen "second device"
// slot. No public EIC10 datasheet exists; per TODO_EMTRON_CAN_MODE.md §3
// this assumes the same per-value encoding as EIC16M and only sends the
// Frequency frame (base+3) since Mini2 has no spare analog channels to fill
// the EIC10's AV slots - UNCONFIRMED against real hardware, bench-test
// before trusting this mapping.
static constexpr uint32_t EMTRON_BASE_ID = 0x2C1U;
static void emtronBuildTxAnalogFrames(uint16_t txBaseId,
                                      const uint16_t analogRaw14[8],
                                      ModeTxFrame &frame0,
                                      ModeTxFrame &frame1) {
  (void)txBaseId;
  frame0.id = EMTRON_BASE_ID;
  frame0.len = 8;
  memset(frame0.data, 0, sizeof(frame0.data));
  for (int i = 0; i < 4; i++) {
    uint16_t mv = scaleAnalog14ToMv5000(analogRaw14[i]);
    frame0.data[i * 2] = static_cast<uint8_t>(mv & 0xFF);
    frame0.data[i * 2 + 1] = static_cast<uint8_t>((mv >> 8) & 0xFF);
  }

  frame1.id = EMTRON_BASE_ID + 1U;
  frame1.len = 8;
  memset(frame1.data, 0, sizeof(frame1.data));
  for (int i = 0; i < 4; i++) {
    uint16_t mv = scaleAnalog14ToMv5000(analogRaw14[i + 4]);
    frame1.data[i * 2] = static_cast<uint8_t>(mv & 0xFF);
    frame1.data[i * 2 + 1] = static_cast<uint8_t>((mv >> 8) & 0xFF);
  }
}

// AV9-16 (base+2/+3) synthesized from DI1-8: no real analog hardware behind
// them, just 5000mV when the DI reads high, 0mV when low - enough for a user
// to wire a basic on/off switch to a spare DI and treat it as an AV channel.
static void emtronBuildTxDigitalAnalogFrames(uint8_t digitalInMask,
                                             ModeTxFrame &frame2,
                                             ModeTxFrame &frame3) {
  frame2.id = EMTRON_BASE_ID + 2U;
  frame2.len = 8;
  memset(frame2.data, 0, sizeof(frame2.data));
  for (int i = 0; i < 4; i++) {
    uint16_t mv = ((digitalInMask >> i) & 0x01U) ? 5000U : 0U;
    frame2.data[i * 2] = static_cast<uint8_t>(mv & 0xFF);
    frame2.data[i * 2 + 1] = static_cast<uint8_t>((mv >> 8) & 0xFF);
  }

  frame3.id = EMTRON_BASE_ID + 3U;
  frame3.len = 8;
  memset(frame3.data, 0, sizeof(frame3.data));
  for (int i = 0; i < 4; i++) {
    uint16_t mv = ((digitalInMask >> (i + 4)) & 0x01U) ? 5000U : 0U;
    frame3.data[i * 2] = static_cast<uint8_t>(mv & 0xFF);
    frame3.data[i * 2 + 1] = static_cast<uint8_t>((mv >> 8) & 0xFF);
  }
}

static uint16_t emtronCalcFreqTenthsHz(uint32_t timerFreqHz,
                                       uint32_t periodCounts,
                                       bool hasPeriod) {
  if (!hasPeriod || timerFreqHz == 0U || periodCounts == 0U) {
    return 0U;
  }
  uint32_t tenthsHz = (timerFreqHz * 10UL + (periodCounts / 2U)) / periodCounts;
  return clampU16(tenthsHz);
}

// Outputs have no home in the EIC16M/EIC10 spec either (input-only devices),
// so output control instead rides on EMtune's "Custom Tx Data Set" feature
// (4x "User Duty Cycle" params), the same approach PT Motorsport already
// shipped on earlier Haltech-based boards - confirmed from their public
// reference firmware and write-up (see TODO_EMTRON_CAN_MODE.md §5):
// https://www.ptmotorsport.com.au/emtron-can-information-for-use-with-pt-motorsport-io-expanders/
// One 8-byte frame at rxBaseId (configure to 722/0x2D2 in EMtune), 4x uint16
// LE, 0-1000 = 0.0-100.0% duty, driving DPO1-4. Mini2 has 8 physical outputs,
// so a second Custom Tx Data Set at rxBaseId+1 drives DPO5-8. The duty words
// carry no frequency, so PWM frequency instead always comes from the
// app-configured, persisted config.outFreqHz (set it once in the app, then
// just vary duty from the ECU) - covers all 8 outputs since they already
// share PWM timers in pairs there. Unlike the reference firmware, this
// deliberately does NOT decode any safe/active flag bits packed into spare
// bits of the duty words - the firmware's existing CAN-RX-timeout safe-state
// mechanism (config.safeMask/activeMask, app-programmable, applied once CAN
// goes silent) already covers that and stays dormant while Emtron frames are
// actively arriving, rather than being confounded by a format Emtron itself
// doesn't define.
static bool emtronDecodeDutyFrame(const CanMsg &msg,
                                  const uint16_t configOutFreqHz[4],
                                  uint16_t defaultPwmFreqHz,
                                  uint8_t channelStart,
                                  uint16_t outputFreq[8],
                                  uint8_t outputDuty[8]) {
  (void)defaultPwmFreqHz; // superseded by configOutFreqHz (see below)
  if (msg.data_length < 8) {
    return false;
  }

  for (uint8_t i = 0; i < 4U; i++) {
    uint16_t dutyRaw1000 = static_cast<uint16_t>(msg.data[i * 2U] | (msg.data[i * 2U + 1U] << 8));
    if (dutyRaw1000 > 1000U) {
      dutyRaw1000 = 1000U;
    }
    uint8_t ch = static_cast<uint8_t>(channelStart + i);
    outputDuty[ch] = mapDuty1000To255(dutyRaw1000);
    // The Custom Tx Data Set has no frequency field at all, so always drive
    // from the app-configured, persisted frequency instead of a hardcoded
    // default - set it once in the app, then only duty is live-controlled
    // from the ECU. Mini2's 8 physical outputs share PWM timers in pairs
    // (ch 0&1, 2&3, 4&5, 6&7 all read config.outFreqHz[ch/2] - see the
    // resetDefaults pairing in main.cpp), which also means all 8 outputs -
    // not just DPO1-4 - already have a persisted slot to read from.
    outputFreq[ch] = configOutFreqHz[ch / 2U];
  }
  return true;
}

static bool emtronHandleRx(const CanMsg &msg,
                           uint16_t rxBaseId,
                           const uint16_t configOutFreqHz[4],
                           uint16_t defaultPwmFreqHz,
                           uint16_t outputFreq[8],
                           uint8_t outputDuty[8]) {
  if (msg.id == rxBaseId) {
    return emtronDecodeDutyFrame(msg, configOutFreqHz, defaultPwmFreqHz, 0U, outputFreq, outputDuty);
  }
  if (msg.id == rxBaseId + 1U) {
    return emtronDecodeDutyFrame(msg, configOutFreqHz, defaultPwmFreqHz, 4U, outputFreq, outputDuty);
  }
  return false;
}

bool canModeHandleRx(uint8_t mode,
                     const CanMsg &msg,
                     uint16_t rxBaseId,
                     uint16_t defaultPwmFreqHz,
                     const uint16_t configOutFreqHz[4],
                     uint16_t outputFreq[8],
                     uint8_t outputDuty[8],
                     uint8_t &safeMask,
                     uint8_t &activeMask,
                     bool &maskChanged,
                     uint8_t &inputPullupMask,
                     bool &pullupChanged) {
  switch (mode) {
    case CAN_MODE_PT_DEFAULT1:
      return mode0HandleRx(msg,
                           rxBaseId,
                           defaultPwmFreqHz,
                           outputFreq,
                           outputDuty,
                           safeMask,
                           activeMask,
                           maskChanged,
                           inputPullupMask,
                           pullupChanged);

    case CAN_MODE_HALTECH_IO16A:
    case CAN_MODE_HALTECH_IO16B:
      return haltechIo16HandleRx(mode,
                                 msg,
                                 defaultPwmFreqHz,
                                 outputFreq,
                                 outputDuty,
                                 safeMask,
                                 activeMask,
                                 maskChanged,
                                 inputPullupMask,
                                 pullupChanged);

    case CAN_MODE_HALTECH_IO12A:
    case CAN_MODE_HALTECH_IO12B:
    case CAN_MODE_HALTECH_IO12AB:
      (void)rxBaseId;
      return haltechIo12HandleRx(mode,
                                 msg,
                                 defaultPwmFreqHz,
                                 outputFreq,
                                 outputDuty,
                                 safeMask,
                                 activeMask,
                                 maskChanged,
                                 pullupChanged);

    case CAN_MODE_ECUMASTER_CANSWB_V3:
      return ecuMasterCanswbHandleRx(msg,
                                     rxBaseId,
                                     defaultPwmFreqHz,
                                     outputFreq,
                                     outputDuty,
                                     safeMask,
                                     activeMask,
                                     maskChanged,
                                     inputPullupMask,
                                     pullupChanged);

    case CAN_MODE_MOTEC_E888:
      (void)rxBaseId;
      (void)safeMask;
      (void)activeMask;
      (void)maskChanged;
      (void)inputPullupMask;
      (void)pullupChanged;
      return motecE888HandleRx(msg, defaultPwmFreqHz, outputFreq, outputDuty);

    case CAN_MODE_EMTRON:
      // EIC16M/EIC10 themselves are transmit-only; output duty is decoded from
      // EMtune's Custom Tx Data Set frame instead (see emtronHandleRx).
      (void)safeMask;
      (void)activeMask;
      (void)inputPullupMask;
      maskChanged = false;
      pullupChanged = false;
      return emtronHandleRx(msg, rxBaseId, configOutFreqHz, defaultPwmFreqHz, outputFreq, outputDuty);

    case CAN_MODE_RESERVED_9:
    case CAN_MODE_RESERVED_10:
    case CAN_MODE_RESERVED_11:
    case CAN_MODE_RESERVED_12:
    case CAN_MODE_RESERVED_13:
    case CAN_MODE_RESERVED_14:
    case CAN_MODE_RESERVED_15:
      return modeStubHandleRx(msg,
                              rxBaseId,
                              defaultPwmFreqHz,
                              outputFreq,
                              outputDuty,
                              safeMask,
                              activeMask,
                              maskChanged,
                              inputPullupMask,
                              pullupChanged);

    default:
      maskChanged = false;
      pullupChanged = false;
      return false;
  }
}

void canModeBuildTxAnalogFrames(uint8_t mode,
                                uint16_t txBaseId,
                                const uint16_t analogRaw14[8],
                                ModeTxFrame &frame0,
                                ModeTxFrame &frame1) {
  (void)txBaseId;

  if (isHaltechIo12Mode(mode)) {
    haltechIo12BuildTxAnalogFrame(mode, analogRaw14, frame0);
    frame1.id = 0;
    frame1.len = 0;
    memset(frame1.data, 0, sizeof(frame1.data));
    return;
  }

  if (isHaltechIo16Mode(mode)) {
    haltechIo16BuildTxAnalogFrames(mode, analogRaw14, frame0, frame1);
    return;
  }

  if (mode == CAN_MODE_PT_DEFAULT1) {
    mode0BuildTxAnalogFrames(txBaseId, analogRaw14, frame0, frame1);
    return;
  }

  if (mode == CAN_MODE_ECUMASTER_CANSWB_V3) {
    ecuMasterCanswbBuildTxAnalogFrames(txBaseId, analogRaw14, frame0, frame1);
    return;
  }

  if (mode == CAN_MODE_MOTEC_E888) {
    motecE888BuildTxAnalogFrame(analogRaw14, frame0);
    frame1.id = 0;
    frame1.len = 0;
    memset(frame1.data, 0, sizeof(frame1.data));
    return;
  }

  if (mode == CAN_MODE_EMTRON) {
    emtronBuildTxAnalogFrames(txBaseId, analogRaw14, frame0, frame1);
    return;
  }

  modeStubBuildTxAnalogFrames(txBaseId, analogRaw14, frame0, frame1);
}

// Second pair of analog frames, currently only populated for Emtron (DI1-8
// synthesized as AV9-16 - see emtronBuildTxDigitalAnalogFrames). All other
// modes send nothing here (zero-length frames, same convention as the other
// Tx builders above when a mode has no use for a given frame slot).
void canModeBuildTxDigitalAnalogFrames(uint8_t mode,
                                       uint8_t digitalInMask,
                                       ModeTxFrame &frame2,
                                       ModeTxFrame &frame3) {
  if (mode == CAN_MODE_EMTRON) {
    emtronBuildTxDigitalAnalogFrames(digitalInMask, frame2, frame3);
    return;
  }

  frame2.id = 0;
  frame2.len = 0;
  memset(frame2.data, 0, sizeof(frame2.data));
  frame3.id = 0;
  frame3.len = 0;
  memset(frame3.data, 0, sizeof(frame3.data));
}

void canModeBuildTxStateFrame(uint8_t mode,
                              uint16_t txBaseId,
                              uint8_t digitalInMask,
                              uint8_t analogStateMask,
                              uint8_t digitalOutMask,
                              uint8_t safeMask,
                              uint8_t activeMask,
                              uint8_t fwVersion,
                              ModeTxFrame &frame) {
  (void)digitalInMask;
  (void)analogStateMask;
  (void)digitalOutMask;
  (void)safeMask;
  (void)activeMask;
  (void)fwVersion;

  if (mode == CAN_MODE_HALTECH_IO12A || mode == CAN_MODE_HALTECH_IO12AB) {
    io12TxState.digitalInMask = digitalInMask;
    haltechIo12BuildKeepAliveFrame(IO12_KEEPALIVE_TX_ID_1, frame);
    return;
  }

  if (mode == CAN_MODE_HALTECH_IO12B) {
    io12TxState.digitalInMask = digitalInMask;
    frame.id = 0;
    frame.len = 0;
    memset(frame.data, 0, sizeof(frame.data));
    return;
  }

  if (isHaltechIo16Mode(mode)) {
    frame.id = 0;
    frame.len = 0;
    memset(frame.data, 0, sizeof(frame.data));
    return;
  }

  if (mode == CAN_MODE_PT_DEFAULT1) {
    mode0BuildTxStateFrame(txBaseId,
                           digitalInMask,
                           analogStateMask,
                           digitalOutMask,
                           safeMask,
                           activeMask,
                           fwVersion,
                           frame);
    return;
  }

  if (mode == CAN_MODE_ECUMASTER_CANSWB_V3) {
    ecuMasterCanswbBuildTxStateFrame(txBaseId,
                                     digitalInMask,
                                     analogStateMask,
                                     digitalOutMask,
                                     safeMask,
                                     activeMask,
                                     fwVersion,
                                     frame);
    return;
  }

  if (mode == CAN_MODE_MOTEC_E888) {
    motecE888TxState.digitalInMask = digitalInMask;
    motecE888BuildTxDiagFrame(digitalInMask, fwVersion, frame);
    return;
  }

  if (mode == CAN_MODE_EMTRON) {
    // No equivalent frame in the EIC16M/EIC10 spec; don't add non-spec bus traffic.
    frame.id = 0;
    frame.len = 0;
    memset(frame.data, 0, sizeof(frame.data));
    return;
  }

  modeStubBuildTxStateFrame(txBaseId,
                            digitalInMask,
                            analogStateMask,
                            digitalOutMask,
                            safeMask,
                            activeMask,
                            fwVersion,
                            frame);
}

void canModeBuildTxDiPairFrame(uint8_t mode,
                               uint32_t baseId,
                               uint32_t timerFreq0,
                               uint32_t period0,
                               uint32_t high0,
                               bool hasPeriod0,
                               uint32_t timerFreq1,
                               uint32_t period1,
                               uint32_t high1,
                               bool hasPeriod1,
                               ModeTxFrame &frame) {
  (void)baseId;

  if (isHaltechIo12Mode(mode)) {
    uint8_t bankStart = io12BankStartForModeBank(mode, io12TxState.selectedBank);
    uint32_t shift = io12IdShiftForModeBank(mode, io12TxState.selectedBank);

    if (bankStart == 0U) {
      if (io12TxState.diCallIndex == 0U) {
        io12BuildDpiFrame1(IO12_DPI_TX_ID_1_A + shift,
                           bankStart,
                           io12TxState.digitalInMask,
                           timerFreq0, period0, high0, hasPeriod0,
                           timerFreq1, period1, high1, hasPeriod1,
                           frame);
      } else if (io12TxState.diCallIndex == 1U) {
        io12BuildDpiFrame2(IO12_DPI_TX_ID_2_A + shift,
                           bankStart,
                           io12TxState.digitalInMask,
                           timerFreq0, period0, high0, hasPeriod0,
                           timerFreq1, period1, high1, hasPeriod1,
                           frame);
      } else {
        frame.id = 0;
        frame.len = 0;
        memset(frame.data, 0, sizeof(frame.data));
      }
    } else {
      if (io12TxState.diCallIndex == 2U) {
        io12BuildDpiFrame1(IO12_DPI_TX_ID_1_A + shift,
                           bankStart,
                           io12TxState.digitalInMask,
                           timerFreq0, period0, high0, hasPeriod0,
                           timerFreq1, period1, high1, hasPeriod1,
                           frame);
      } else if (io12TxState.diCallIndex == 3U) {
        io12BuildDpiFrame2(IO12_DPI_TX_ID_2_A + shift,
                           bankStart,
                           io12TxState.digitalInMask,
                           timerFreq0, period0, high0, hasPeriod0,
                           timerFreq1, period1, high1, hasPeriod1,
                           frame);
      } else {
        frame.id = 0;
        frame.len = 0;
        memset(frame.data, 0, sizeof(frame.data));
      }
    }

    io12TxState.diCallIndex = static_cast<uint8_t>(io12TxState.diCallIndex + 1U);
    return;
  }

  if (isHaltechIo16Mode(mode)) {
    frame.id = 0;
    frame.len = 0;
    memset(frame.data, 0, sizeof(frame.data));
    return;
  }

  if (mode == CAN_MODE_MOTEC_E888) {
    // MOTEC E888 only uses DIG1-6, but frequency is only for DIG1-4
    // Store frequency data in 0.1Hz units for first 4 digital inputs
    // This function is called 4 times per TX cycle with pairs (DI1+DI2, DI3+DI4, DI5+DI6, DI7+DI8)
    // We only need first 2 calls for DIG1-4
    
    static uint8_t diPairIndex = 0;
    
    if (diPairIndex == 0) {
      // DIG1 (DI1), DIG2 (DI2)
      motecE888TxState.freqTenthsHz[0] = motecE888CalcFreqTenthsHz(timerFreq0, period0, hasPeriod0);
      motecE888TxState.freqTenthsHz[1] = motecE888CalcFreqTenthsHz(timerFreq1, period1, hasPeriod1);
    } else if (diPairIndex == 1) {
      // DIG3 (DI3), DIG4 (DI4)
      motecE888TxState.freqTenthsHz[2] = motecE888CalcFreqTenthsHz(timerFreq0, period0, hasPeriod0);
      motecE888TxState.freqTenthsHz[3] = motecE888CalcFreqTenthsHz(timerFreq1, period1, hasPeriod1);
    }
    // DIG5-6 states are captured in digitalInMask but no frequency measurement
    
    diPairIndex = (diPairIndex + 1) % 4;
    
    frame.id = 0;
    frame.len = 0;
    memset(frame.data, 0, sizeof(frame.data));
    return;
  }

  if (mode == CAN_MODE_EMTRON) {
    // This function is called once per DI pair, 4 times per TX cycle:
    // (DI1,DI2), (DI3,DI4), (DI5,DI6), (DI7,DI8).
    //   calls 0-1 (DI1-4) -> accumulate, emit EIC16M Frequency 1-4 at `baseId`
    //     (txBaseId+4) on call 1.
    //   calls 2-3 (DI5-8) -> accumulate, emit a second Frequency frame for the
    //     EIC10 "second device" at `baseId` (eic10BaseId+3, see main.cpp call
    //     site) on call 3 - but only if DI5-8 actually have real data, so
    //     DTM2-style hardware (no DI5-8) never emits this extra frame.
    static uint8_t emtronCallIndex = 0;
    static uint16_t emtronFreqTenths[4] = {0, 0, 0, 0};
    static bool emtronSecondaryHasData = false;

    uint8_t pairIndex = static_cast<uint8_t>(emtronCallIndex % 2U);
    uint16_t freq0 = emtronCalcFreqTenthsHz(timerFreq0, period0, hasPeriod0);
    uint16_t freq1 = emtronCalcFreqTenthsHz(timerFreq1, period1, hasPeriod1);
    emtronFreqTenths[pairIndex * 2U] = freq0;
    emtronFreqTenths[pairIndex * 2U + 1U] = freq1;
    if (emtronCallIndex >= 2U && (hasPeriod0 || hasPeriod1)) {
      emtronSecondaryHasData = true;
    }

    bool isPrimaryCall = (emtronCallIndex == 1U);
    bool emit = isPrimaryCall ||
                (emtronCallIndex == 3U && emtronSecondaryHasData);
    if (emit) {
      // Primary (DI1-4) frame always goes to the fixed EIC16M address;
      // secondary (DI5-8) frame keeps using the configurable eic10BaseId
      // passed in via `baseId`, since that "second device" slot has no
      // single factory address.
      frame.id = isPrimaryCall ? (EMTRON_BASE_ID + 4U) : baseId;
      frame.len = 8;
      memset(frame.data, 0, sizeof(frame.data));
      for (uint8_t i = 0; i < 4U; i++) {
        frame.data[i * 2U] = static_cast<uint8_t>(emtronFreqTenths[i] & 0xFFU);
        frame.data[i * 2U + 1U] = static_cast<uint8_t>((emtronFreqTenths[i] >> 8) & 0xFFU);
      }
    } else {
      frame.id = 0;
      frame.len = 0;
      memset(frame.data, 0, sizeof(frame.data));
    }

    emtronCallIndex = static_cast<uint8_t>((emtronCallIndex + 1U) % 4U);
    if (emtronCallIndex == 0U) {
      emtronSecondaryHasData = false;
    }
    return;
  }

  if (mode == CAN_MODE_PT_DEFAULT1) {
    mode0BuildTxDiPairFrame(baseId,
                            timerFreq0,
                            period0,
                            high0,
                            hasPeriod0,
                            timerFreq1,
                            period1,
                            high1,
                            hasPeriod1,
                            frame);
    return;
  }
  modeStubBuildTxDiPairFrame(baseId,
                             timerFreq0,
                             period0,
                             high0,
                             hasPeriod0,
                             timerFreq1,
                             period1,
                             high1,
                             hasPeriod1,
                             frame);
}

void canModeBuildTxStatusFrame(uint8_t mode,
                               uint16_t txBaseId,
                               const Mode0Status &status,
                               ModeTxFrame &frame) {
  (void)txBaseId;
  (void)status;

  if (mode == CAN_MODE_HALTECH_IO12B || mode == CAN_MODE_HALTECH_IO12AB) {
    haltechIo12BuildKeepAliveFrame(IO12_KEEPALIVE_TX_ID_2, frame);
    return;
  }

  if (mode == CAN_MODE_HALTECH_IO12A) {
    frame.id = 0;
    frame.len = 0;
    memset(frame.data, 0, sizeof(frame.data));
    return;
  }

  if (isHaltechIo16Mode(mode)) {
    frame.id = 0;
    frame.len = 0;
    memset(frame.data, 0, sizeof(frame.data));
    return;
  }

  if (mode == CAN_MODE_PT_DEFAULT1) {
    mode0BuildTxStatusFrame(txBaseId, status, frame);
    return;
  }

  if (mode == CAN_MODE_EMTRON) {
    // No equivalent frame in the EIC16M/EIC10 spec; don't add non-spec bus traffic.
    frame.id = 0;
    frame.len = 0;
    memset(frame.data, 0, sizeof(frame.data));
    return;
  }
  modeStubBuildTxStatusFrame(txBaseId, status, frame);
}
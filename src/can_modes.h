#pragma once

#include <Arduino.h>
#include <Arduino_CAN.h>

constexpr uint8_t CAN_MODE_COUNT = 16;

enum CanModeId : uint8_t {
  CAN_MODE_PT_DEFAULT1 = 0,
  CAN_MODE_HALTECH_IO12A = 1,
  CAN_MODE_HALTECH_IO12B = 2,
  CAN_MODE_HALTECH_IO12AB = 3,
  CAN_MODE_HALTECH_IO16A = 4,
  CAN_MODE_HALTECH_IO16B = 5,
  CAN_MODE_ECUMASTER_CANSWB_V3 = 6,
  CAN_MODE_MOTEC_E888 = 7,
  CAN_MODE_EMTRON = 8,
  CAN_MODE_HALTECH_KEYPAD = 9,
  CAN_MODE_BLINK_KEYPAD = 10,
  CAN_MODE_LEGACY_HALTECH_KEYPAD_B = 11,
  CAN_MODE_LEGACY_HALTECH_KEYPAD_A_8 = 12,
  CAN_MODE_RESERVED_13 = 13,
  CAN_MODE_RESERVED_14 = 14,
  CAN_MODE_RESERVED_15 = 15,
};

inline bool isKeypadMode(uint8_t mode) {
  return mode == CAN_MODE_HALTECH_KEYPAD || mode == CAN_MODE_BLINK_KEYPAD;
}

struct ModeTxFrame {
  uint32_t id;
  uint8_t data[8];
  uint8_t len;
};

struct Mode0Status {
  bool canInitOk;
  bool outputsInSafeState;
  uint16_t canRxCount;
  uint16_t canTxCount;
  uint16_t canTxFail;
  uint8_t canMode;
  uint32_t lastCanRxMs;
  uint16_t rxTimeoutMs;
  uint32_t nowMs;
};

struct Io16InputSnapshot {
  uint16_t analogRaw14[8];
  uint8_t digitalInMask;
  uint32_t timerFreq[4];
  uint32_t period[4];
  uint32_t activeCounts[4];
  bool hasPeriod[4];
};

struct Io16TxSchedule {
  uint32_t highUs;
  uint32_t inputUs;
  uint32_t statusUs;
  uint8_t muxIndex;
};

constexpr uint8_t IO16_DPO_COUNT = 4U;
constexpr uint8_t IO16_TX_HIGH = 1U;
constexpr uint8_t IO16_TX_INPUT_MUX = 2U;
constexpr uint8_t IO16_TX_STATUS = 4U;
bool isHaltechIo16Mode(uint8_t mode);
uint32_t io16BaseId(uint8_t mode);
void io16ResetInputConfig();
void io16ResetTxSchedule(Io16TxSchedule &schedule, uint32_t nowUs);
uint8_t io16DueTxGroups(Io16TxSchedule &schedule, uint32_t nowUs);
void io16BuildHighFrames(uint8_t mode, const Io16InputSnapshot &inputs, ModeTxFrame frames[4]);
void io16BuildInputMuxFrame(uint8_t mode, const Io16InputSnapshot &inputs, Io16TxSchedule &schedule, ModeTxFrame &frame);
void io16BuildStatusFrame(uint8_t mode, uint8_t fwVersion, ModeTxFrame &frame);

uint16_t mode0ScaleAnalogTo12Bit(uint16_t analogRaw14);

bool mode0HandleRx(const CanMsg &msg,
                   uint16_t rxBaseId,
                   uint16_t defaultPwmFreqHz,
                   uint16_t outputFreq[8],
                   uint8_t outputDuty[8],
                   uint8_t &safeMask,
                   uint8_t &activeMask,
                   bool &maskChanged,
                   uint8_t &inputPullupMask,
                   bool &pullupChanged);

void mode0BuildTxAnalogFrames(uint16_t txBaseId,
                              const uint16_t analogRaw14[8],
                              ModeTxFrame &frame0,
                              ModeTxFrame &frame1);

void mode0BuildTxStateFrame(uint16_t txBaseId,
                            uint8_t digitalInMask,
                            uint8_t analogStateMask,
                            uint8_t digitalOutMask,
                            uint8_t safeMask,
                            uint8_t activeMask,
                            uint8_t fwVersion,
                            ModeTxFrame &frame);

void mode0BuildTxDiPairFrame(uint32_t baseId,
                             uint32_t timerFreq0,
                             uint32_t period0,
                             uint32_t high0,
                             bool hasPeriod0,
                             uint32_t timerFreq1,
                             uint32_t period1,
                             uint32_t high1,
                             bool hasPeriod1,
                             ModeTxFrame &frame);

                    void mode0BuildTxOutputVoltageFrame(uint16_t txBaseId,
                               const uint16_t outputVoltageMv[4],
                               ModeTxFrame &frame);

// Emtron EIC16M AN Voltage 9-12 frame (base+2), literal 0.001V/count LE uint16 -
// matches the format EIC16M itself uses, unlike mode0's own PT-scaled frame.
void emtronBuildTxOutputVoltageFrame(uint16_t txBaseId,
                                     const uint16_t outputVoltageMv[4],
                                     ModeTxFrame &frame);

void mode0BuildTxStatusFrame(uint16_t txBaseId,
                             const Mode0Status &status,
                             ModeTxFrame &frame);

const char *canModeName(uint8_t mode);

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
                     bool &pullupChanged);

void canModeBuildTxAnalogFrames(uint8_t mode,
                                uint16_t txBaseId,
                                const uint16_t analogRaw14[8],
                                ModeTxFrame &frame0,
                                ModeTxFrame &frame1);

void canModeBuildTxStateFrame(uint8_t mode,
                              uint16_t txBaseId,
                              uint8_t digitalInMask,
                              uint8_t analogStateMask,
                              uint8_t digitalOutMask,
                              uint8_t safeMask,
                              uint8_t activeMask,
                              uint8_t fwVersion,
                              ModeTxFrame &frame);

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
                               ModeTxFrame &frame);

void canModeBuildTxStatusFrame(uint8_t mode,
                               uint16_t txBaseId,
                               const Mode0Status &status,
                               ModeTxFrame &frame);
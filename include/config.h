#pragma once
#include <stdint.h>

namespace Comms {
constexpr uint32_t kUsbBaudRate = 115200;
constexpr uint32_t kI2cClockHz = 100000;
constexpr uint8_t kOledAddress = 0x3C;
}

namespace Debug {
// Default for the routine diagnostics below. Override a category to isolate its logs.
constexpr bool kEnabled = false;
constexpr bool kDebugDisplay = kEnabled;
constexpr bool kDebugSensors = true;
}

namespace BnoConfig {
constexpr uint8_t kAddresses[] = {0x4A, 0x4B};
constexpr uint32_t kReportFreshnessMs = 250;
constexpr uint32_t kAdvanceReportFreshnessMs = 120;
constexpr uint32_t kSetupTimeoutMs = 1000;
constexpr uint32_t kReportPeriodUs = 10000;
// Poll period while waiting for the first report at setup.
constexpr uint32_t kSetupPollMs = 2;
}

namespace VlxConfig {
constexpr uint8_t kStartupAttempts = 2;
constexpr uint32_t kStartupRetryMs = 100;
constexpr uint16_t kRangePeriodMs = 40;  // The timing budget is 33 ms.
constexpr uint32_t kRangeFreshnessMs = 2 * kRangePeriodMs;
constexpr float kOutOfRangeCm = 819.0f;
// Wait after writing a new I2C address, before checking it.
constexpr uint32_t kAddressChangeMs = 10;
// Time a soft reset is held before release.
constexpr uint32_t kSoftResetHoldMs = 2;
// Boot time after releasing XSHUT or a soft reset.
constexpr uint32_t kBootMs = 15;
// Settle after pulling every XSHUT low, before sweeping the bus.
constexpr uint32_t kShutdownSettleMs = 10;
}

namespace TcsConfig {
constexpr uint8_t kRegEnable = 0x00;
constexpr uint8_t kRegAtime = 0x01;
constexpr uint8_t kRegControl = 0x0F;
constexpr uint8_t kRegId = 0x12;
constexpr uint8_t kRegStatus = 0x13;
constexpr uint8_t kRegCdata = 0x14;
// ID register values of the TCS34725 and TCS34727.
constexpr uint8_t kChipIdTcs34725 = 0x44;
constexpr uint8_t kChipIdTcs34727 = 0x4D;
// Enable register bits: PON powers the oscillator, AEN starts the RGBC conversions.
constexpr uint8_t kEnablePon = 0x01;
constexpr uint8_t kEnableAen = 0x02;
// Control register: 4x gain.
constexpr uint8_t kGain4x = 0x01;
// Oscillator warm-up after PON, before enabling the conversions.
constexpr uint32_t kPowerOnWaitMs = 3;
// Floor classification: a channel matches a reference within this many counts.
constexpr int kColorTolerance = 20;
// Calibrated blue: channel-to-clear ratios within this tolerance, in thousandths.
constexpr uint32_t kBlueRatioTolerancePermille = 12;
// Calibrated blue: clear channel at least this percent of the reference.
constexpr uint32_t kBlueMinimumClearPercent = 50;
// Calibration is rejected when two references are closer than this (squared RGB distance).
constexpr uint32_t kMinReferenceDistanceSquared = 16 * 16;
}

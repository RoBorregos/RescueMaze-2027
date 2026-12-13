#include "hardware/VLX.h"
#include <Arduino.h>
#include <Wire.h>

namespace {
constexpr uint8_t kDefaultAddress = 0x29;
constexpr uint8_t kFirstAssignedAddress = 0x30;
constexpr uint8_t kStartupAddress = 0x38;
constexpr uint8_t kAddressRegister = 0x8A;
constexpr uint8_t kSoftResetRegister = 0xBF;
constexpr uint8_t kAddressNack = 2;
constexpr uint8_t kSignalFail = 2;
constexpr uint8_t kPhaseFail = 4;
uint8_t probeAddress(uint8_t address) {
    Wire.beginTransmission(address);
    return Wire.endTransmission();
}

bool writeRegister(uint8_t address, uint8_t reg, uint8_t value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool moveAddress(uint8_t from, uint8_t to) {
    if (probeAddress(to) != kAddressNack || !writeRegister(from, kAddressRegister, to)) return false;
    delay(VlxConfig::kAddressChangeMs);
    return probeAddress(to) == 0 && probeAddress(from) == kAddressNack;
}

bool resetAtDefaultAddress() {
    if (!writeRegister(kDefaultAddress, kSoftResetRegister, 0)) return false;
    delay(VlxConfig::kSoftResetHoldMs);
    if (!writeRegister(kDefaultAddress, kSoftResetRegister, 1)) return false;
    delay(VlxConfig::kBootMs);
    return true;
}

bool stageUnswitchedSensor() {
    uint8_t found = 0;
    // A Teensy reset can leave the powered sensor at a previously assigned address.
    for (uint8_t address = kDefaultAddress; address <= kStartupAddress;
         address = address == kDefaultAddress ? kFirstAssignedAddress : address + 1) {
        const uint8_t result = probeAddress(address);
        if (result == kAddressNack) continue;
        if (result != 0 || found != 0) return false;
        found = address;
    }
    return found == 0 || found == kStartupAddress || moveAddress(found, kStartupAddress);
}

}

VLX::VLX() {}

bool VLX::prepareBus() {
  for (uint8_t i = 0; i < sizeof(Pins::vlxXshut); ++i) {
    if (i + 1 == Pins::vlxWithoutXshut) continue;
    digitalWrite(Pins::vlxXshut[i], LOW);
    pinMode(Pins::vlxXshut[i], OUTPUT);
  }
  delay(VlxConfig::kShutdownSettleMs);
  // After a Teensy reset, a released switched VLX answers at 0x29 only once the bus has been
  // swept, so sweep it with every XSHUT low.
  for (uint8_t address = 0x08; address < 0x78; ++address) probeAddress(address);
  return stageUnswitchedSensor();
}

bool VLX::beginInstalled(VLX (&sensors)[kSlotCount]) {
    if (!prepareBus()) {
        Serial.println("VLX bus isolation failed before assigning sensor addresses.");
        return false;
    }

    // Keep 0x29 free until the switched sensors have unique addresses.
    bool allSensorsInitialized = true;
    uint8_t unswitchedSlot = kSlotCount;
    for (uint8_t connector = 1; connector <= sizeof(Pins::vlxXshut); ++connector) {
        for (uint8_t slot = 0; slot < kSlotCount; ++slot) {
            if (vlxID::connectors[slot] != connector) continue;
            if (connector == Pins::vlxWithoutXshut) {
                unswitchedSlot = slot;
            } else if (!sensors[slot].begin(connector)) {
                allSensorsInitialized = false;
                // Isolate a failed sensor before releasing another at 0x29.
                const uint8_t pin = Pins::vlxXshut[connector - 1];
                digitalWrite(pin, LOW);
                pinMode(pin, OUTPUT);
            }
            break;
        }
    }
    if (unswitchedSlot != kSlotCount && !sensors[unswitchedSlot].begin(Pins::vlxWithoutXshut)) {
        delay(VlxConfig::kStartupRetryMs);
        if (!sensors[unswitchedSlot].begin(Pins::vlxWithoutXshut)) {
            allSensorsInitialized = false;
        }
    }
    return allSensorsInitialized;
}

bool VLX::begin(uint8_t connector) {
  initialized = false;
  lastRangeMm_ = 0;
  distance = NAN;
  if (connector < 1 || connector > sizeof(Pins::vlxXshut)) return false;
  const bool hasXshut = connector != Pins::vlxWithoutXshut;
  const uint8_t address = hasXshut ? kFirstAssignedAddress + connector - 1 : kDefaultAddress;
  if (hasXshut) {
    pinMode(Pins::vlxXshut[connector - 1], INPUT);
    delay(VlxConfig::kBootMs);
  } else {
    if (probeAddress(kStartupAddress) == 0 && !moveAddress(kStartupAddress, kDefaultAddress)) {
      Serial.printf("VLX%u: could not restore 0x29 from 0x%02X.\n",
                    unsigned(connector), unsigned(kStartupAddress));
      return false;
    }
    if (probeAddress(kDefaultAddress) == 0 && !resetAtDefaultAddress()) {
      Serial.printf("VLX%u: soft reset failed at 0x29.\n", unsigned(connector));
      return false;
    }
  }
  const uint8_t probe = probeAddress(kDefaultAddress);
  const char *failure = nullptr;
  if (probe != 0) failure = "no response at 0x29";
  else if (!VLX_.begin(address, false, &Wire)) failure = "identification or address assignment";
  else if (!VLX_.setMeasurementTimingBudgetMicroSeconds(kTimingBudget)) failure = "timing budget";
  else if (!VLX_.startRangeContinuous(VlxConfig::kRangePeriodMs)) failure = "continuous ranging";
  initialized = failure == nullptr;
  if (!initialized || !hasXshut) {
    Serial.printf("VLX%u Wire 0x%02X: %s (I2C=%u, status=%d).\n",
                  unsigned(connector), unsigned(address), initialized ? "ready" : failure,
                  unsigned(probe), int(VLX_.Status));
  }
  return initialized;
}

float VLX::getDistance() {
  uint16_t millimeters;
  const RangeReading reading = pollRange(millimeters);
  if (reading == RangeReading::kDistance) {
    distance = millimeters / 10.0f;
  } else if (reading == RangeReading::kNoEcho) {
    distance = VlxConfig::kOutOfRangeCm;
  } else if (reading == RangeReading::kInvalid || lastRangeMm_ == 0 ||
             millis() - lastRangeMs_ > VlxConfig::kRangeFreshnessMs) {
    distance = NAN;
  } else {
    distance = lastRangeMm_ / 10.0f;
  }
  return distance;
}

RangeReading VLX::pollRange(uint16_t &millimeters) {
  if (!initialized) return RangeReading::kInvalid;
  const bool complete = VLX_.isRangeComplete();
  if (VLX_.Status != VL53L0X_ERROR_NONE) {
    lastRangeMm_ = 0;
    return RangeReading::kInvalid;
  }
  if (!complete) return RangeReading::kPending;

  const uint16_t sample = VLX_.readRangeResult();
  lastRangeMm_ = 0;
  if (VLX_.Status != VL53L0X_ERROR_NONE) return RangeReading::kInvalid;
  const uint8_t status = VLX_.readRangeStatus();
  if (status == kSignalFail || status == kPhaseFail) return RangeReading::kNoEcho;
  if (status != 0 || sample == 0 || sample == 0xFFFF) return RangeReading::kInvalid;

  lastRangeMm_ = sample;
  lastRangeMs_ = millis();
  millimeters = sample;
  return RangeReading::kDistance;
}

bool VLX::readValidMillimeters(uint16_t &millimeters, uint32_t *sampleTimeMs) {
  const RangeReading reading = pollRange(millimeters);
  if (reading == RangeReading::kInvalid || reading == RangeReading::kNoEcho) return false;
  // Reuse the last valid sample between continuous measurements.
  if (lastRangeMm_ == 0 || millis() - lastRangeMs_ > VlxConfig::kRangeFreshnessMs)
    return false;
  millimeters = lastRangeMm_;
  if (sampleTimeMs) *sampleTimeMs = lastRangeMs_;
  return true;
}

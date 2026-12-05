#include "Pins_ID.h"
#include "config.h"
#include "hardware/BNO.h"
#include "hardware/TCS.h"
#include "hardware/VLX.h"
#include "hardware/display.h"
#include <Arduino.h>
#include <Wire.h>

namespace {
BNO bno;
TCS tcs;
VLX vlx[VLX::kSlotCount];

void beginI2cBuses() {
  Wire.setSDA(Pins::i2cSda);
  Wire.setSCL(Pins::i2cScl);
  Wire.begin();
  Wire.setClock(Comms::kI2cClockHz);
  Wire1.setSDA(Pins::i2c1Sda);
  Wire1.setSCL(Pins::i2c1Scl);
  Wire1.begin();
  Wire1.setClock(Comms::kI2cClockHz);
}

void beginVlxSensors() {
  for (unsigned attempt = 1; attempt <= VlxConfig::kStartupAttempts; ++attempt) {
    if (VLX::beginInstalled(vlx)) return;
    if (attempt < VlxConfig::kStartupAttempts) {
      if (Debug::kDebugSensors) Serial.println("Retrying the VLX bus.");
      delay(VlxConfig::kStartupRetryMs);
      Wire.begin();
      Wire.setClock(Comms::kI2cClockHz);
    }
  }
  Serial.println("VLX bus setup failed; distance sensors unavailable.");
}
}

void setup() {
  Serial.begin(Comms::kUsbBaudRate);
  beginI2cBuses();
  bno.setupBNO();
  beginVlxSensors();
  tcs.init();
  Display::begin();
  bno.resetOrientation();
}

void loop() {}

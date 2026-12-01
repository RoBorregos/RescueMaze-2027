#include "RobotStartup.h"

#include "KitDispenser.h"
#include "Pins_ID.h"
#include "config.h"
#include "display.h"
#include "motors.h"
#include <Arduino.h>
#include <Wire.h>

namespace {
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

void beginVlxSensors(motors &robot) {
    for (unsigned attempt = 1; attempt <= VlxConfig::kStartupAttempts; ++attempt) {
        if (VLX::beginInstalled(robot.vlx)) {
            return;
        }
        if (attempt < VlxConfig::kStartupAttempts) {
            if (Debug::kDebugSensors) Serial.println("Retrying the VLX bus.");
            delay(VlxConfig::kStartupRetryMs);
            Wire.begin();
            Wire.setClock(Comms::kI2cClockHz);
        }
    }
    Serial.println("VLX bus setup failed; distance sensors unavailable.");
}

void beginSensors(motors &robot) {
    robot.bno.setupBNO();
    beginVlxSensors(robot);
    if (MazeConfig::kUseFloorColor) {
        robot.tcs_.init();
    }
    robot.bno.resetOrientation();
}
}

void RobotStartup::begin(motors &robot) {
    beginI2cBuses();
    beginSensors(robot);
    robot.setupMotors();
    KitDispenser::begin();
    Display::begin();
}

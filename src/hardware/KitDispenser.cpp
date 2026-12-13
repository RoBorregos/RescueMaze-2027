#include "hardware/KitDispenser.h"

#include "Pins_ID.h"
#include "util/Timing.h"
#include "config.h"
#include <Arduino.h>
#include <Servo.h>

namespace {
using KitDispenser::Side;

struct Dispenser {
    int pin;
    uint16_t centerDegrees;
    uint16_t feedDegrees;
    uint16_t releaseDegrees;
    Servo servo;
};

Dispenser left{Pins::leftServoPin, KitConfig::kLeftCenterDegrees,
               KitConfig::kLeftFeedDegrees, KitConfig::kLeftReleaseDegrees, {}};
Dispenser right{Pins::rightServoPin, KitConfig::kRightCenterDegrees,
                KitConfig::kRightFeedDegrees, KitConfig::kRightReleaseDegrees, {}};

Dispenser *forSide(Side side) {
    switch (side) {
    case Side::kLeft:
        return &left;
    case Side::kRight:
        return &right;
    case Side::kNone:
        return nullptr;
    }
    return nullptr;
}

void writeAngle(Dispenser &dispenser, uint16_t degrees) {
    dispenser.servo.write(degrees);
    Timing::waitMs(KitConfig::kServoSettleMs);
}

void moveToFeedPosition(Dispenser &dispenser) {
    writeAngle(dispenser, dispenser.feedDegrees);
    for (uint8_t i = 0; i < 4; ++i) {
        dispenser.servo.write(dispenser.feedDegrees - KitConfig::kWiggleDegrees);
        Timing::waitMs(KitConfig::kWiggleStepMs);
        dispenser.servo.write(dispenser.feedDegrees + KitConfig::kWiggleDegrees);
        Timing::waitMs(KitConfig::kWiggleStepMs);
    }
}

void beginSide(Dispenser &dispenser, Side side) {
    if (dispenser.pin == Pins::kUnassignedPin || dispenser.servo.attached()) {
        return;
    }
    dispenser.servo.attach(dispenser.pin);
    KitDispenser::centerServo(side);
}
}

void KitDispenser::begin() {
    beginSide(left, Side::kLeft);
    beginSide(right, Side::kRight);
}

void KitDispenser::dispense(Side side, uint8_t count) {
    Dispenser *dispenser = forSide(side);
    if (!dispenser || !dispenser->servo.attached()) {
        return;
    }

    for (uint8_t i = 0; i < count; ++i) {
        moveToFeedPosition(*dispenser);
        writeAngle(*dispenser, dispenser->releaseDegrees);
        moveToFeedPosition(*dispenser);
        centerServo(side);
    }
}

void KitDispenser::centerServo(Side side) {
    Dispenser *dispenser = forSide(side);
    if (dispenser && dispenser->servo.attached()) {
        writeAngle(*dispenser, dispenser->centerDegrees);
    }
}

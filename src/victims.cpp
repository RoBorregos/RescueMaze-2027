#include "victims.h"

#include "Pins_ID.h"
#include "util/Timing.h"
#include "config.h"
#include <Arduino.h>

namespace {
void signalVictim() {
    if (Pins::ledsPin == Pins::kUnassignedPin) {
        return;
    }

    pinMode(Pins::ledsPin, OUTPUT);
    for (uint8_t cycle = 0; cycle < KitConfig::kVictimBlinkCycles; ++cycle) {
        digitalWrite(Pins::ledsPin, HIGH);
        Timing::waitMs(KitConfig::kVictimBlinkMs);
        digitalWrite(Pins::ledsPin, LOW);
        Timing::waitMs(KitConfig::kVictimBlinkMs);
    }
}
}

void Victims::attend(Type type, KitDispenser::Side side) {
    signalVictim();

    switch (type) {
    case Type::kHarmed:
        KitDispenser::dispense(side, KitConfig::kHarmedKits);
        break;
    case Type::kStable:
        KitDispenser::dispense(side, KitConfig::kStableKits);
        break;
    case Type::kUnharmed:
        break;
    }
}

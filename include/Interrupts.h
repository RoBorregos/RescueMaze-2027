#pragma once

#include "Pins_ID.h"
#include <Arduino.h>

// Interrupt handlers attached in setup().
namespace Interrupts {
void backRightEncoder();
void backLeftEncoder();
void frontRightEncoder();
void frontLeftEncoder();
void lackOfProgress();
}; // namespace Interrupts

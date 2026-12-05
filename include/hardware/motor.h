#pragma once
#include "Pins_ID.h"
#include <Arduino.h>

class Motor {
private:
  uint8_t in1;
  uint8_t in2;
  uint8_t enable;
  bool inverted = false;
  uint8_t encoderC2Pin;
  bool encoderInverted = false;
  uint16_t speed;
  float ticksSpeed = 0;
  uint32_t speedSampleMs_ = 0;
  int speedSampleTicks_ = 0;
  volatile uint32_t totalEncoderTicks_ = 0;

public:
  volatile int ticks;
  void initialize(uint8_t, uint8_t, uint8_t, uint8_t);
  Motor();
  void updateTicks();
  void setSpeed(uint16_t);
  void ahead();
  void back();
  void stop();
  double getSpeed();
  void resetTicks();
  int getTicks();
  uint32_t getTotalEncoderTicks() const;
  float getTicksSpeed(uint32_t *sampleMs = nullptr);
};

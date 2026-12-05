#include "hardware/motor.h"
#include "config.h"

void Motor::initialize(uint8_t in_1, uint8_t in_2, uint8_t en,
                      uint8_t numMotor) {
  in1 = in_1;
  in2 = in_2;
  enable = en;
  inverted = Pins::motorInverted[numMotor];
  encoderC2Pin = Pins::encoderC2[numMotor];
  encoderInverted = Pins::encoderInverted[numMotor];
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(enable, OUTPUT);
  pinMode(Pins::encoder[numMotor], INPUT);
  pinMode(encoderC2Pin, INPUT);
  analogWriteFrequency(enable, Control::kPwmFrequencyHz);
  analogWrite(enable, 0);
  resetTicks();
}

Motor::Motor() {
}
void Motor::updateTicks() {
  ++totalEncoderTicks_;
  // Channel A is high here, so channel B high is positive before inversion.
  const bool channelBHigh = digitalRead(encoderC2Pin) == HIGH;
  const int step = (channelBHigh != encoderInverted) ? 1 : -1;
  ticks += step;
}
void Motor::resetTicks() {
  ticks = 0;
  speedSampleTicks_ = 0;
  speedSampleMs_ = millis();
  ticksSpeed = 0.0f;
}
int Motor::getTicks() { return ticks; }
void Motor::setSpeed(uint16_t velocity) {
  speed = velocity;
  speed = constrain(speed, 0, static_cast<int>(Control::kPwmMax));
  analogWrite(enable, speed);
}
void Motor::ahead() {
  digitalWrite(in1, inverted ? LOW : HIGH);
  digitalWrite(in2, inverted ? HIGH : LOW);
}
void Motor::back() {
  digitalWrite(in1, inverted ? HIGH : LOW);
  digitalWrite(in2, inverted ? LOW : HIGH);
}
void Motor::stop() {
  digitalWrite(in1, 1);
  digitalWrite(in2, 1);
}
double Motor::getSpeed() { return speed; }
uint32_t Motor::getTotalEncoderTicks() const { return totalEncoderTicks_; }
float Motor::getTicksSpeed(uint32_t *sampleMs) {
  const uint32_t now = millis();
  const uint32_t elapsed = now - speedSampleMs_;
  if (elapsed >= Control::kEncoderSpeedWindowMs) {
    const int currentTicks = ticks;
    ticksSpeed = (currentTicks - speedSampleTicks_) *
                static_cast<float>(Control::kEncoderSpeedWindowMs) / elapsed;
    speedSampleTicks_ = currentTicks;
    speedSampleMs_ = now;
  }
  if (sampleMs) *sampleMs = speedSampleMs_;
  return ticksSpeed;
}

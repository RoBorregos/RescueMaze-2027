#include "robot/Motors.h"
#include "Pins_ID.h"

namespace {
// Wheel labels for logs, indexed by MotorID::kFrontLeft..kBackRight.
const char *wheelName(uint8_t wheel) {
  static const char *const kNames[] = {"FL", "FR", "BL", "BR"};
  return wheel < MotorID::kCount ? kNames[wheel] : "?";
}
} // namespace

void Motors::setup() {
  for (uint8_t i = 0; i < MotorID::kCount; i++) {
    motor[i].initialize(Pins::digitalOne[i], Pins::digitalTwo[i], Pins::pwmPin[i], i);
    wheelPid_[i].changeConstants(Control::kWheelKp, Control::kWheelKi, Control::kWheelKd,
                                 Control::kWheelPidPeriodMs);
  }
}

bool Motors::checkEncoderHealth() {
  uint32_t ticks[MotorID::kCount];
  uint16_t pwm[MotorID::kCount];
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel) {
    ticks[wheel] = motor[wheel].getTotalEncoderTicks();
    pwm[wheel] = static_cast<uint16_t>(motor[wheel].getSpeed());
  }
  const EncoderHealthUpdate update = health_.update(ticks, pwm, millis());
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel) {
    const uint8_t bit = 1u << wheel;
    if (update.excluded & bit) {
      Serial.printf("Encoder %s excluded: no ticks while the other wheels moved.\n",
                    wheelName(wheel));
    }
    if (update.restored & bit) {
      wheelPid_[wheel].reset();
      Serial.printf("Encoder %s restored: ticks again.\n", wheelName(wheel));
    }
  }
  if (update.stalled) {
    stallDetected_ = true;
    if (Debug::kDebugMotion)
      Serial.println("Wheels stalled: no encoder progress.");
  }
  if (health_.hasFeedback())
    return true;
  if (inMotion)
    Serial.println("Stopped: no encoder feedback.");
  stop();
  return false;
}

bool Motors::consumeStall() {
  const bool stalled = stallDetected_;
  stallDetected_ = false;
  return stalled;
}

void Motors::pidWheel(float targetSpeed, uint8_t i, bool turning) {
  if (!checkEncoderHealth())
    return;
  const uint8_t partner = EncoderHealth::partner(i);
  if (health_.failed(i)) {
    if (health_.failed(partner)) {
      // No encoder on this side: drive it open loop. A turn needs more torque to break friction.
      constexpr float kTurnSpeedTicks = Control::toWheelPidTicks(Motion::kTurnSpeedCmS);
      const float fullSpeed = turning ? kTurnSpeedTicks : kMaxSpeedForward;
      const float minPwm = turning ? Motion::kOpenLoopTurnMinPwm : Motion::kNoEncoderMinPwm;
      const float maxPwm = turning ? Motion::kOpenLoopTurnMaxPwm : Motion::kNoEncoderMaxPwm;
      const float fraction = constrain(targetSpeed / fullSpeed, 0.0f, 1.0f);
      const int pwm = targetSpeed > 0.0f ? minPwm + fraction * (maxPwm - minPwm) : 0;
      motor[i].setSpeed(pwm);
      wheelPwm_[i] = pwm;
    }
    return;
  }
  uint32_t sampleMs = 0;
  const float speedTicks = fabsf(motor[i].getTicksSpeed(&sampleMs));
  if (turning && sampleMs == turnSpeedSampleMs_[i])
    return;
  double correction = 0.0;
  if (!wheelPid_[i].tryCalculate(targetSpeed, speedTicks, correction))
    return;
  if (turning) {
    turnSpeedSampleMs_[i] = sampleMs;
    correction = constrain(correction, -Control::kTurnPwmStepMax, Control::kTurnPwmStepMax);
  }
  if (Debug::kDebugPid) {
    Serial.printf("PID %s: target=%.1f ticks, measured=%.1f ticks, pwm=%.0f.\n", wheelName(i),
                  targetSpeed, float(speedTicks), float(wheelPwm_[i]));
  }
  const float maxPwm =
      health_.hasFeedbackOnBothSides() ? Control::kPwmMax : Motion::kNoEncoderMaxPwm;
  // Add the speed correction to the previous PWM, then keep it within the allowed range.
  wheelPwm_[i] = constrain(wheelPwm_[i] + static_cast<float>(correction), 0.0f, maxPwm);
  const uint16_t speed = static_cast<uint16_t>(wheelPwm_[i]);
  motor[i].setSpeed(speed);
  if (health_.failed(partner)) {
    motor[partner].setSpeed(speed);
    wheelPwm_[partner] = wheelPwm_[i];
  }
}

void Motors::pidAllWheels(float targetSpeed) {
  for (uint8_t i = 0; i < 4; i++) {
    pidWheel(targetSpeed, i, true);
    if (!health_.hasFeedback())
      break;
  }
}

void Motors::setSpeed(uint16_t speed) {
  if (speed != 0 && !checkEncoderHealth())
    return;
  for (uint8_t i = 0; i < 4; i++) {
    motor[i].setSpeed(speed);
    wheelPwm_[i] = motor[i].getSpeed();
  }
}

void Motors::setAhead() {
  for (int i = 0; i < 4; i++) {
    motor[i].ahead();
  }
  inMotion = true;
}

void Motors::setBack() {
  for (int i = 0; i < 4; i++) {
    motor[i].back();
  }
}

void Motors::setRight() {
  motor[MotorID::kBackLeft].ahead();
  motor[MotorID::kBackRight].back();
  motor[MotorID::kFrontLeft].ahead();
  motor[MotorID::kFrontRight].back();
}

void Motors::setLeft() {
  motor[MotorID::kBackLeft].back();
  motor[MotorID::kBackRight].ahead();
  motor[MotorID::kFrontLeft].back();
  motor[MotorID::kFrontRight].ahead();
}

void Motors::stop() {
  for (uint8_t i = 0; i < 4; i++) {
    motor[i].stop();
    wheelPid_[i].reset();
  }
  setSpeed(0);
  health_.endMotion();
  inMotion = false;
}

// Wheel feedback
void Motors::resetTicks() {
  for (uint8_t i = 0; i < 4; i++) {
    motor[i].resetTicks();
  }
}

double Motors::averageTicks() {
  checkEncoderHealth();
  int counts[MotorID::kCount];
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel)
    counts[wheel] = abs(motor[wheel].getTicks());
  // A failing encoder loses pulses; it does not add them. Trust the side that measured more,
  // so one undercounting side cannot make the robot overshoot the tile. A side without
  // feedback averages to 0, so the healthy side is used alone.
  return max(health_.leftAverage(counts), health_.rightAverage(counts));
}

float Motors::distanceCm() { return averageTicks() * Geometry::kCmPerRisingTick; }

float Motors::encoderTurnDegrees(const int *startTicks) {
  int ticks[MotorID::kCount];
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel)
    ticks[wheel] = motor[wheel].getTicks() - startTicks[wheel];
  const float difference = health_.leftAverage(ticks) - health_.rightAverage(ticks);
  const float degrees =
      difference * Geometry::kCmPerRisingTick * 180.0f / (Geometry::kPi * Geometry::kTrackWidthCm);
  return Motion::scaleEncoderTurn(degrees);
}

void Motors::markTurnSpeedSamples() {
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel) {
    motor[wheel].getTicksSpeed(&turnSpeedSampleMs_[wheel]);
  }
}

void Motors::readTicks(int (&ticks)[MotorID::kCount]) {
  for (uint8_t wheel = 0; wheel < MotorID::kCount; ++wheel)
    ticks[wheel] = motor[wheel].getTicks();
}

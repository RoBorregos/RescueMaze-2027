#include "Interrupts.h"
#include "robot/Robot.h"

void Interrupts::backRightEncoder() {
  robot.motors.motor[MotorID::kBackRight].updateTicks();
}
void Interrupts::backLeftEncoder() {
  robot.motors.motor[MotorID::kBackLeft].updateTicks();
}
void Interrupts::frontRightEncoder() {
  robot.motors.motor[MotorID::kFrontRight].updateTicks();
}
void Interrupts::frontLeftEncoder() {
  robot.motors.motor[MotorID::kFrontLeft].updateTicks();
}
void Interrupts::lackOfProgress() {
  if ((millis() - robot.buttonTime) > Comms::kButtonDebounceMs) {
    robot.buttonPressed = !robot.buttonPressed;
    robot.buttonTime = millis();
  }
}

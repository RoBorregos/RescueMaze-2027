#include "Interrupts.h"
#include "robot/Robot.h"

void Interrupts::backRightEncoder() {
  robot.chassis.motor[MotorID::kBackRight].updateTicks();
}
void Interrupts::backLeftEncoder() {
  robot.chassis.motor[MotorID::kBackLeft].updateTicks();
}
void Interrupts::frontRightEncoder() {
  robot.chassis.motor[MotorID::kFrontRight].updateTicks();
}
void Interrupts::frontLeftEncoder() {
  robot.chassis.motor[MotorID::kFrontLeft].updateTicks();
}
void Interrupts::lackOfProgress() {
  if ((millis() - robot.buttonTime) > Comms::kButtonDebounceMs) {
    robot.buttonPressed = !robot.buttonPressed;
    robot.buttonTime = millis();
  }
}

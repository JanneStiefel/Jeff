/*
 * 01_motorshield.ino  (Jeff v2)
 *
 * Hardware init kept compatible with v1. Encoder ISRs removed
 * (no closed-loop drive in v2 — Jetson sends raw wheel PWMs).
 *
 * Adds the single low-level wheel driver setWheels(left, right).
 */

#include "03_defines.h"

void initMotorShield() {
  AFMStop.begin();
  AFMSbot.begin();

  motorR->setSpeed(0);
  motorL->setSpeed(0);
  motorR->run(RELEASE);
  motorL->run(RELEASE);

  panServo.attach(SERVOPIN1);
  tiltServo.attach(SERVOPIN2);
  panServo.write(PAN_CENTER);
  tiltServo.write(TILT_CENTER);
}

// Signed PWM per wheel. Range -255..255. The only motion primitive.
void setWheels(int left, int right) {
  left  = constrain(left,  -255, 255);
  right = constrain(right, -255, 255);

  if (left >= 0) {
    motorL->run(FORWARD);
    motorL->setSpeed(left);
  } else {
    motorL->run(BACKWARD);
    motorL->setSpeed(-left);
  }

  if (right >= 0) {
    motorR->run(FORWARD);
    motorR->setSpeed(right);
  } else {
    motorR->run(BACKWARD);
    motorR->setSpeed(-right);
  }
}

void haltMotors() {
  motorR->setSpeed(0);
  motorL->setSpeed(0);
  motorR->run(RELEASE);
  motorL->run(RELEASE);
}

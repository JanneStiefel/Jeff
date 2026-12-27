/*
 * 06_pantilt.ino  (Jeff v2 — unchanged from v1)
 */

#include "03_defines.h"

void setPan(int angle) {
  panAngle = constrain(angle, PAN_MIN, PAN_MAX);
  panServo.write(panAngle);
}

void setTilt(int angle) {
  tiltAngle = constrain(angle, TILT_MIN, TILT_MAX);
  tiltServo.write(tiltAngle);
}

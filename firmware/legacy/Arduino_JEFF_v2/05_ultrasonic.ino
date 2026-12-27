/*
 * 05_ultrasonic.ino  (Jeff v2)
 *
 * Same hardware approach as v1 — TRIG/ECHO on pins 0/1, blocking
 * pulseIn. Called only on explicit `D` request from the Jetson, never
 * streamed, so it doesn't fight the UART continuously.
 *
 * Pin 0 is briefly switched to OUTPUT for the trigger pulse, then
 * restored. Pin 1 (ECHO / TX) is read as INPUT only during the
 * pulseIn window. The Jetson side must not send bytes during a
 * distance request (the bridge node enforces this).
 */

#include "03_defines.h"

long readDistanceCm() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long dt = pulseIn(ECHO_PIN, HIGH, 25000UL);  // ~4 m max
  if (dt == 0) {
    lastDistance = 999;
  } else {
    long cm = (long)(dt * 0.01715);
    if (cm < 1)   cm = 1;
    if (cm > 400) cm = 999;
    lastDistance = cm;
  }
  return lastDistance;
}

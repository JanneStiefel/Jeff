void updateDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long duration = pulseIn(ECHO_PIN, HIGH, 30000); // 30ms timeout (~5m max)
  if (duration > 0) {
    lastDistance = (duration / 2.0) * 0.03432;
  }
}

// Returns true if obstacle is too close. Reads sensor + stops motors.
bool checkSafety() {
  updateDistance();
  if (lastDistance > 0 && lastDistance < SAFETY_DISTANCE) {
    motorR->setSpeed(0);
    motorL->setSpeed(0);
    motorR->run(RELEASE);
    motorL->run(RELEASE);
    emergencyStopped = true;
    return true;
  }
  return false;
}
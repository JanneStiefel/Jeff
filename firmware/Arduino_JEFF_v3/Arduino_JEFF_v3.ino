/*
 * Arduino_JEFF_v3.ino
 *
 * Low-level base controller for Jeff. The Jetson (ROS 2 arduino_bridge
 * node) decides where to go; this sketch only:
 *   - runs a PI speed loop per wheel on the encoder ticks
 *   - streams encoder ticks, ultrasonic distance and pan angle at 20 Hz
 *   - drives the pan/tilt servos
 *   - stops on its own if commands stop arriving (watchdog) or if the
 *     ultrasonic sees something too close while driving forward
 *
 * WIRING CHANGE vs v1/v2: the ultrasonic sensor moved OFF the serial pins.
 *   TRIG -> D7, ECHO -> D8   (was TRIG -> D1, ECHO -> D0)
 * Encoders stay on D2 (right) / D3 (left), servos on D10 (pan) / D9 (tilt).
 *
 * Serial: 115200 baud, '\n' terminated lines.
 *
 *   Jetson -> Arduino
 *     V <l_tps> <r_tps>     wheel speed targets in encoder ticks/s (signed)
 *     W <l_pwm> <r_pwm>     raw PWM -255..255, bypasses the speed loop (calibration)
 *     H                     halt
 *     K                     keepalive (feeds the watchdog only)
 *     P <deg>               pan servo 0..180 (0 = full left, 90 = ahead)
 *     T <deg>               tilt servo 0..180 (90 = level)
 *     L <cm>                safety stop distance (5..100)
 *     G <kff> <kp> <ki> <pwm_min>   speed loop gains, kff/kp/ki x1000, saved to EEPROM
 *     Q                     print gains
 *
 *   Arduino -> Jetson
 *     E <ms> <l_ticks> <r_ticks> <dist_cm> <pan_deg> <flags>   every 50 ms
 *         ticks are cumulative and signed, dist 999 = no echo
 *         flags: bit0 watchdog, bit1 safety stop active, bit2 raw PWM mode
 *     ! <message>           boot banner, errors, replies to G/Q/L
 */

#include <Wire.h>
#include <Adafruit_MotorShield.h>
#include <Servo.h>
#include <EEPROM.h>

// ─── Pins ─────────────────────────────────────────────────────────────
const uint8_t ENC_R_PIN = 2;
const uint8_t ENC_L_PIN = 3;
const uint8_t TRIG_PIN  = 7;
const uint8_t ECHO_PIN  = 8;
const uint8_t PAN_PIN   = 10;
const uint8_t TILT_PIN  = 9;

const int PAN_CENTER  = 90;
const int TILT_CENTER = 90;
const int PAN_SAFETY_TOLERANCE = 20;   // safety stop only trusted when the sensor looks ahead

// ─── Timing ───────────────────────────────────────────────────────────
const unsigned long CONTROL_MS   = 20;    // 50 Hz speed loop
const unsigned long TELEMETRY_MS = 50;    // 20 Hz telemetry
const unsigned long PING_MS      = 60;    // HC-SR04 needs >= 60 ms between pings
const unsigned long ECHO_WAIT_MS = 40;    // no echo after this = nothing in range
const unsigned long WATCHDOG_MS  = 500;

// ─── Hardware objects (same shields/ports as v1) ──────────────────────
Adafruit_MotorShield shieldTop = Adafruit_MotorShield(0x60);
Adafruit_MotorShield shieldBot = Adafruit_MotorShield(0x61);
Adafruit_DCMotor *motorR = shieldTop.getMotor(4);
Adafruit_DCMotor *motorL = shieldBot.getMotor(4);
Servo panServo;
Servo tiltServo;

// ─── Speed loop gains (overwritten from EEPROM if saved) ──────────────
struct Gains {
  uint16_t magic;
  float kff;      // PWM per tick/s
  float kp;       // PWM per tick/s of error
  float ki;       // PWM per tick of accumulated error
  int16_t pwmMin; // PWM needed to overcome static friction
};
const uint16_t GAINS_MAGIC = 0x4A33;  // "J3"
Gains gains = {GAINS_MAGIC, 0.06f, 0.02f, 0.05f, 50};

// ─── State ────────────────────────────────────────────────────────────
volatile unsigned long rPulses = 0;
volatile unsigned long lPulses = 0;
unsigned long lastRPulses = 0, lastLPulses = 0;
long rTicks = 0, lTicks = 0;           // signed, cumulative

struct Wheel {
  float target;     // ticks/s
  float measured;   // ticks/s
  float integral;
  int pwm;          // last applied, signed
};
Wheel wheelL = {0, 0, 0, 0};
Wheel wheelR = {0, 0, 0, 0};

bool rawMode = false;
int rawL = 0, rawR = 0;

int panAngle = PAN_CENTER;
int tiltAngle = TILT_CENTER;

long distanceCm = 999;
int safetyCm = 15;
bool safetyActive = false;
bool watchdogTripped = true;  // no motion until the first command

unsigned long lastCmdMs = 0, lastControlMs = 0, lastTelemetryMs = 0, lastPingMs = 0;

volatile unsigned long echoStartUs = 0;
volatile unsigned long echoDurationUs = 0;
volatile bool echoDone = false;
bool echoPending = false;

char lineBuf[48];
uint8_t lineLen = 0;

// ─── Interrupts ───────────────────────────────────────────────────────
void rIsr() { rPulses++; }
void lIsr() { lPulses++; }

void echoEdge() {
  if (digitalRead(ECHO_PIN)) {
    echoStartUs = micros();
  } else {
    echoDurationUs = micros() - echoStartUs;
    echoDone = true;
  }
}

#if defined(__AVR_ATmega328P__)
// D2/D3 are the only external interrupts on an Uno R3 and both are encoders,
// so the echo pin uses a pin-change interrupt (D8 = PB0 = PCINT0).
ISR(PCINT0_vect) { echoEdge(); }
#endif

void attachEchoInterrupt() {
#if defined(__AVR_ATmega328P__)
  PCICR  |= _BV(PCIE0);
  PCMSK0 |= _BV(PCINT0);
#else
  attachInterrupt(digitalPinToInterrupt(ECHO_PIN), echoEdge, CHANGE);
#endif
}

// ─── Motors ───────────────────────────────────────────────────────────
void writeMotor(Adafruit_DCMotor *m, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm > 0) {
    m->run(FORWARD);
    m->setSpeed(pwm);
  } else if (pwm < 0) {
    m->run(BACKWARD);
    m->setSpeed(-pwm);
  } else {
    m->setSpeed(0);
    m->run(RELEASE);
  }
}

void halt() {
  wheelL.target = wheelR.target = 0;
  wheelL.integral = wheelR.integral = 0;
  rawMode = false;
  rawL = rawR = 0;
}

// Zero the forward part of a (left, right) pair but keep the rotation, so the
// robot can still turn away from an obstacle or back off.
void removeForward(float &l, float &r) {
  float forward = (l + r) / 2.0f;
  if (forward > 0) {
    l -= forward;
    r -= forward;
  }
}

int speedLoop(Wheel &w, float dt) {
  if (w.target == 0) {
    w.integral = 0;
    return 0;
  }
  float err = w.target - w.measured;
  w.integral += err * dt;
  float iLimit = 100.0f / max(gains.ki, 0.001f);
  w.integral = constrain(w.integral, -iLimit, iLimit);

  float sign = w.target > 0 ? 1.0f : -1.0f;
  float out = sign * gains.pwmMin + gains.kff * w.target + gains.kp * err + gains.ki * w.integral;
  // Never let the loop drive a wheel against its target direction.
  if (out * sign < 0) out = 0;
  return (int)constrain(out, -255.0f, 255.0f);
}

// ─── Sensors ──────────────────────────────────────────────────────────
void updateTicks(float dt) {
  noInterrupts();
  unsigned long r = rPulses;
  unsigned long l = lPulses;
  interrupts();
  long dr = (long)(r - lastRPulses);
  long dl = (long)(l - lastLPulses);
  lastRPulses = r;
  lastLPulses = l;

  // Single-channel encoders can't tell direction; use the direction we drive.
  int signR = wheelR.pwm != 0 ? (wheelR.pwm > 0 ? 1 : -1) : (wheelR.target >= 0 ? 1 : -1);
  int signL = wheelL.pwm != 0 ? (wheelL.pwm > 0 ? 1 : -1) : (wheelL.target >= 0 ? 1 : -1);
  rTicks += signR * dr;
  lTicks += signL * dl;
  wheelR.measured = signR * dr / dt;
  wheelL.measured = signL * dl / dt;
}

void updateUltrasonic(unsigned long now) {
  if (echoPending) {
    noInterrupts();
    bool done = echoDone;
    unsigned long us = echoDurationUs;
    interrupts();
    if (done) {
      long cm = (long)(us * 0.01715f);
      distanceCm = (cm < 2 || cm > 400) ? 999 : cm;
      echoPending = false;
    } else if (now - lastPingMs > ECHO_WAIT_MS) {
      distanceCm = 999;
      echoPending = false;
    }
  }
  if (!echoPending && now - lastPingMs >= PING_MS) {
    lastPingMs = now;
    echoDone = false;
    echoPending = true;
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
  }
}

// ─── Control ──────────────────────────────────────────────────────────
void control(unsigned long now) {
  float dt = (now - lastControlMs) / 1000.0f;
  lastControlMs = now;
  if (dt <= 0) return;

  updateTicks(dt);

  if (!watchdogTripped && now - lastCmdMs > WATCHDOG_MS) {
    watchdogTripped = true;
    halt();
  }

  bool lookingAhead = abs(panAngle - PAN_CENTER) <= PAN_SAFETY_TOLERANCE;
  bool tooClose = lookingAhead && distanceCm < safetyCm;

  if (rawMode) {
    float l = rawL, r = rawR;
    safetyActive = tooClose && (l + r) > 0;
    if (tooClose) removeForward(l, r);
    wheelL.pwm = (int)l;
    wheelR.pwm = (int)r;
  } else {
    float l = wheelL.target, r = wheelR.target;
    safetyActive = tooClose && (l + r) > 0;
    if (safetyActive) {
      removeForward(l, r);
      wheelL.target = l;
      wheelR.target = r;
    }
    wheelL.pwm = speedLoop(wheelL, dt);
    wheelR.pwm = speedLoop(wheelR, dt);
  }

  writeMotor(motorL, wheelL.pwm);
  writeMotor(motorR, wheelR.pwm);
}

void sendTelemetry(unsigned long now) {
  uint8_t flags = 0;
  if (watchdogTripped) flags |= 0x01;
  if (safetyActive)    flags |= 0x02;
  if (rawMode)         flags |= 0x04;
  Serial.print(F("E "));
  Serial.print(now);
  Serial.print(' ');
  Serial.print(lTicks);
  Serial.print(' ');
  Serial.print(rTicks);
  Serial.print(' ');
  Serial.print(distanceCm);
  Serial.print(' ');
  Serial.print(panAngle);
  Serial.print(' ');
  Serial.println(flags);
}

void printGains() {
  Serial.print(F("! gains "));
  Serial.print((long)(gains.kff * 1000));
  Serial.print(' ');
  Serial.print((long)(gains.kp * 1000));
  Serial.print(' ');
  Serial.print((long)(gains.ki * 1000));
  Serial.print(' ');
  Serial.println(gains.pwmMin);
}

// ─── Serial commands ──────────────────────────────────────────────────
void handleLine(char *s) {
  lastCmdMs = millis();
  watchdogTripped = false;

  char *a = strtok(s + 1, " ");
  char *b = a ? strtok(NULL, " ") : NULL;
  char *c = b ? strtok(NULL, " ") : NULL;
  char *d = c ? strtok(NULL, " ") : NULL;

  switch (s[0]) {
    case 'V':
      rawMode = false;
      wheelL.target = a ? atol(a) : 0;
      wheelR.target = b ? atol(b) : 0;
      break;
    case 'W':
      rawMode = true;
      rawL = constrain(a ? atoi(a) : 0, -255, 255);
      rawR = constrain(b ? atoi(b) : 0, -255, 255);
      break;
    case 'H':
      halt();
      break;
    case 'K':
      break;
    case 'P':
      panAngle = constrain(a ? atoi(a) : PAN_CENTER, 0, 180);
      panServo.write(panAngle);
      break;
    case 'T':
      tiltAngle = constrain(a ? atoi(a) : TILT_CENTER, 0, 180);
      tiltServo.write(tiltAngle);
      break;
    case 'L':
      safetyCm = constrain(a ? atoi(a) : 15, 5, 100);
      Serial.print(F("! safety_cm "));
      Serial.println(safetyCm);
      break;
    case 'G':
      if (d) {
        gains.kff = atol(a) / 1000.0f;
        gains.kp = atol(b) / 1000.0f;
        gains.ki = atol(c) / 1000.0f;
        gains.pwmMin = constrain(atoi(d), 0, 200);
        gains.magic = GAINS_MAGIC;
        EEPROM.put(0, gains);
        printGains();
      } else {
        Serial.println(F("! bad_args G"));
      }
      break;
    case 'Q':
      printGains();
      break;
    default:
      Serial.print(F("! bad_cmd "));
      Serial.println(s[0]);
      break;
  }
}

void readSerial() {
  while (Serial.available() > 0) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      lineBuf[lineLen] = '\0';
      if (lineLen > 0) handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = ch;
    } else {
      lineLen = 0;
      Serial.println(F("! overflow"));
    }
  }
}

// ─── Main ─────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  Gains saved;
  EEPROM.get(0, saved);
  if (saved.magic == GAINS_MAGIC) gains = saved;

  shieldTop.begin();
  shieldBot.begin();
  writeMotor(motorL, 0);
  writeMotor(motorR, 0);

  panServo.attach(PAN_PIN);
  tiltServo.attach(TILT_PIN);
  panServo.write(panAngle);
  tiltServo.write(tiltAngle);

  pinMode(ENC_R_PIN, INPUT_PULLUP);
  pinMode(ENC_L_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_R_PIN), rIsr, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_L_PIN), lIsr, RISING);

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  attachEchoInterrupt();

  unsigned long now = millis();
  lastCmdMs = lastControlMs = lastTelemetryMs = lastPingMs = now;

  Serial.println(F("! boot jeff_fw_v3"));
  printGains();
}

void loop() {
  unsigned long now = millis();
  readSerial();
  updateUltrasonic(now);
  if (now - lastControlMs >= CONTROL_MS) control(now);
  if (now - lastTelemetryMs >= TELEMETRY_MS) {
    lastTelemetryMs = now;
    sendTelemetry(now);
  }
}

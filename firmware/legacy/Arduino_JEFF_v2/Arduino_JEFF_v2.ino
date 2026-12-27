/*
 * Arduino_JEFF_v2.ino
 *
 * Dumb wheel driver for Jeff. The Jetson decides motion; the Arduino
 * obeys, with a hard 300 ms watchdog and an 8 cm ultrasonic safety stop.
 *
 * Constraints respected from v1 hardware:
 *   - 03_defines.h is byte-identical to v1 (motor shield, pins, instances)
 *   - Encoder ISRs deleted; no closed-loop drive
 *   - TRIG/ECHO stay on pins 0/1 (UART). Therefore the ultrasonic is
 *     POLLED on explicit `D` request — never streamed — so it doesn't
 *     fight continuous serial traffic.
 *   - Baud 9600, matching v1.
 *
 * Wire protocol (line-based, '\n' terminated):
 *
 *   Jetson -> Arduino:
 *     V <left> <right>   set wheel PWMs, range -255..255
 *     P <angle>          pan servo  (0..180)
 *     T <angle>          tilt servo (0..180)
 *     H                  halt motors
 *     K                  keepalive (feeds watchdog only)
 *     D                  request distance reading
 *     S                  request status flags
 *
 *   Arduino -> Jetson:
 *     D <cm>             reply to D    (999 = no obstacle)
 *     S <flags>          reply to S    (bit0=watchdog, bit1=safety)
 *     ! <msg>            async errors / boot banner
 */

#include "03_defines.h"

// ─── Watchdog ─────────────────────────────────────────────────────────
static const unsigned long WATCHDOG_MS = 300;
static unsigned long lastCmdMs = 0;
static bool watchdogTripped = false;

// ─── Last commanded wheel PWMs (for safety re-check) ──────────────────
static int lastLeftCmd  = 0;
static int lastRightCmd = 0;
static bool safetyTripped = false;

// ─── Line buffer ──────────────────────────────────────────────────────
static char    lineBuf[48];
static uint8_t lineLen = 0;

// Apply motion with safety override: if obstacle < 8 cm and command would
// drive forward, zero the forward component but allow reverse.
static void applyMotion(int l, int r) {
  lastLeftCmd  = l;
  lastRightCmd = r;
  if (lastDistance < SAFETY_DISTANCE && (l > 0 || r > 0)) {
    safetyTripped = true;
    setWheels(l < 0 ? l : 0, r < 0 ? r : 0);
  } else {
    safetyTripped = false;
    setWheels(l, r);
  }
}

static void handleLine(char *s) {
  lastCmdMs = millis();
  watchdogTripped = false;

  switch (s[0]) {
    case 'V': {
      char *tok = strtok(s + 1, " ");
      int l = tok ? atoi(tok) : 0;
      tok = strtok(NULL, " ");
      int r = tok ? atoi(tok) : 0;
      applyMotion(l, r);
      break;
    }
    case 'P': setPan(atoi(s + 1));  break;
    case 'T': setTilt(atoi(s + 1)); break;
    case 'H': applyMotion(0, 0);    break;
    case 'K': /* keepalive only */  break;
    case 'D': {
      long cm = readDistanceCm();
      // Re-check safety against the fresh reading.
      if (cm < SAFETY_DISTANCE && (lastLeftCmd > 0 || lastRightCmd > 0)) {
        safetyTripped = true;
        setWheels(lastLeftCmd < 0 ? lastLeftCmd : 0,
                  lastRightCmd < 0 ? lastRightCmd : 0);
      }
      Serial.print(F("D "));
      Serial.println(cm);
      break;
    }
    case 'S': {
      uint8_t flags = 0;
      if (watchdogTripped) flags |= 0x01;
      if (safetyTripped)   flags |= 0x02;
      Serial.print(F("S "));
      Serial.println(flags);
      break;
    }
    default:
      Serial.print(F("! bad_cmd "));
      Serial.println(s[0]);
      break;
  }
}

static void readSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      lineBuf[lineLen] = '\0';
      if (lineLen > 0) handleLine(lineBuf);
      lineLen = 0;
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;
      Serial.println(F("! overflow"));
    }
  }
}

static void checkWatchdog() {
  if (!watchdogTripped && (millis() - lastCmdMs) > WATCHDOG_MS) {
    watchdogTripped = true;
    setWheels(0, 0);
    lastLeftCmd = lastRightCmd = 0;
  }
}

void setup() {
  Serial.begin(9600);
  initMotorShield();
  lastCmdMs = millis();
  Serial.println(F("! boot jeff_fw_v2"));
}

void loop() {
  readSerial();
  checkWatchdog();
}

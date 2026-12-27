#include "03_defines.h" // Das File 03_Defines.h muss in jedem .ino File eingebunden werden.

// ─── Global state ───────────────────────────────────────────
int currentSpeed = 100;
unsigned long lastCommandTime = 0;
const unsigned long WATCHDOG_TIMEOUT = 10000; // ms

void drive(int ticks) {
  rTicks = 0;
  lTicks = 0;

  delay(50);

  motorR->setSpeed(100);
  motorL->setSpeed(100);

  if (ticks > 0) {
    motorR->run(FORWARD);
    motorL->run(FORWARD);
  } else {
    motorR->run(BACKWARD);
    motorL->run(BACKWARD);
    ticks *= -1;
  }


  while(true) {
    noInterrupts();
    long avg = (rTicks + lTicks) / 2;
    interrupts();

    if (avg > ticks) {
      break;
    }
  }

  motorR->setSpeed(0);
  motorL->setSpeed(0);
}

void drive_timed(int time, int speed){
  int dir = 1;

  if (speed > 0) { 
    dir = 1;
  } else {
    dir = -1;
    speed *= (-1);
  }
  motorR->setSpeed(speed);
  motorL->setSpeed(speed);
  
  if (dir == 1) {
    motorR->run(FORWARD);
    motorL->run(FORWARD);
  } else {
    motorR->run(BACKWARD);
    motorL->run(BACKWARD);
  }
  unsigned long start = millis();
  while (millis() - start < (unsigned long)time) {
    if (checkSafety()) {
      break;  // obstacle detected, motors already stopped by checkSafety()
    }
  }

  motorR->run(RELEASE);
  motorL->run(RELEASE);
}

void driveEncode(int ticks, int speed) {
  rTicks = 0;
  lTicks = 0;

  delay(50);
  int dir = 1;
  int ep = ENCODER_P;
  if (ticks < 0) {
    dir = -1;
    ticks *= -1;
    ep = ENCODER_P_BACK;
  }

  motorR->setSpeed(speed);
  motorL->setSpeed(speed);
  if (dir == 1) {
    motorR->run(FORWARD);
    motorL->run(FORWARD);
  } else {
    motorR->run(BACKWARD);
    motorL->run(BACKWARD);
  }
  

  while(true) {
    noInterrupts();
    long avg = (rTicks + lTicks) / 2;
    long diff = rTicks - lTicks;
    interrupts();

    if (avg > ticks) {
      break;
    }
    motorR->setSpeed(speed - diff * ep * dir);
    motorL->setSpeed(speed + diff * ep * dir);
  }

  motorR->setSpeed(0);
  motorL->setSpeed(0);
  motorR->run(RELEASE);
  motorL->run(RELEASE);
}

void turnx(int dir, int degrees) {
  int ticks = 2200 / 180 * degrees;
  rTicks = 0;
  lTicks = 0;

  delay(50);

  int speed = 100;
  int ep = ENCODER_P;

  motorR->setSpeed(speed);
  motorL->setSpeed(speed);

  if (dir == 1) {
    motorL->run(FORWARD);
    motorR->run(BACKWARD);
  } else {
    motorR->run(FORWARD);
    motorL->run(BACKWARD);
  }

  while (true) {
    noInterrupts();
    long avg = (rTicks + lTicks) / 2;
    long diff = rTicks - lTicks;
    interrupts();

    if (avg >= ticks) break;

    int speedR = constrain(speed - diff * ep * dir, 30, 255);
    int speedL = constrain(speed + diff * ep * dir, 30, 255);

    if (dir == 1) {
      motorL->setSpeed(speedL);
      motorR->setSpeed(speedR);
    } else {
      motorR->setSpeed(speedR);
      motorL->setSpeed(speedL);
    }
  }

  motorR->setSpeed(0);
  motorL->setSpeed(0);
  motorR->run(RELEASE);
  motorL->run(RELEASE);
}



void stop() {
  motorR->setSpeed(0);
  motorL->setSpeed(0);
  motorR->run(RELEASE);
  motorL->run(RELEASE);
}

void setSpeed(int speed) {
  currentSpeed = constrain(speed, 0, 255);
  motorR->setSpeed(currentSpeed);
  motorL->setSpeed(currentSpeed);
}

void getPosition() {
  noInterrupts();
  long r = rTicks;
  long l = lTicks;
  interrupts();
  
  Serial.print("pos:");
  Serial.print(r);
  Serial.print(",");
  Serial.println(l);
}

void drive_forward(int speed){
  int dir = 1;
  if (speed < 0) {
    dir = -1;
    speed *= -1;
  }
  motorR->setSpeed(speed);
  motorL->setSpeed(speed);

  if (dir == 1) {
    motorR->run(FORWARD);
    motorL->run(FORWARD);
  } else {
    motorR->run(BACKWARD);
    motorL->run(BACKWARD);
  }
}

void watchdog() {
  if (millis() - lastCommandTime > WATCHDOG_TIMEOUT) {
    stop();
  }
}

// void turn180(int dir) {
//   int ticks = 2200;
//   rTicks = 0;
//   lTicks = 0;

//   delay(50);

//   motorR->setSpeed(100);
//   motorL->setSpeed(100);
//   if (dir == 1) {
//     motorL->run(FORWARD);
//     motorR->run(BACKWARD);
//   } else if (dir == -1) {
//     motorR->run(FORWARD);
//     motorL->run(BACKWARD);
//   }

//  while(true) {
//     noInterrupts();
//     long avg = (rTicks + lTicks) / 2;
//     interrupts();

//     if (avg > ticks) {
//       break;
//     }
//   }

//   motorR->setSpeed(0);
//   motorL->setSpeed(0);
// }

// void turn90(int dir) {
//   int ticks = 1100;
//   rTicks = 0;
//   lTicks = 0;

//   delay(50);

//   motorR->setSpeed(100);
//   motorL->setSpeed(100);
//   if (dir == 1) {
//     motorL->run(FORWARD);
//     motorR->run(BACKWARD);
//   } else if (dir == -1) {
//     motorR->run(FORWARD);
//     motorL->run(BACKWARD);
//   }

//  while(true) {
//     noInterrupts();
//     long avg = (rTicks + lTicks) / 2;
//     interrupts();

//     if (avg > ticks) {
//       break;
//     }
//   }

//   motorR->setSpeed(0);
//   motorL->setSpeed(0);
// }


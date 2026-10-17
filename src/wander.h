// Kleleu Nybble: autonomous house wandering with the Petoi RGB ultrasonic "eyes",
// plus an automatic sleep after a period without user interaction.
//
// Behaviour
//   - Path clear (> WANDER_CLEAR_CM): walk forward (wkF), green eyes.
//     Every WANDER_RANDOM_TURN_MIN..MAX ms it curves left/right (wkL/wkR) to explore.
//   - Obstacle ahead (WANDER_STOP_CM..WANDER_CLEAR_CM): turn in place (vtL/vtR) until clear, yellow eyes.
//   - Too close (< WANDER_STOP_CM): back up (bk), then turn in place, red eyes.
//   - After WANDER_SLEEP_MS without any user command, it lies down (rest), shuts the servos,
//     dims the eyes and stops wandering.
//   - Any serial / IR command wakes it and takes manual control (wandering stops).
//     Token 'w' (or IR key 9) toggles wandering on/off.
//   - Token 'f' (or IR key VOL-) toggles follow mode: it keeps a target about FOLLOW_CM in front of
//     its eyes, walking forward when the target moves away and backing up when it comes too close.
//   - Capsize recovery: the accelerometer is read directly (no DMP, to save flash). When the cat lies
//     on its side or back it rolls back up with a tail-boosted recovery move, then stands up.
//   - Token 'v' prints the IMU id, the stored calibration offsets and live accel / gyro readings.

#include "rgbUltrasonic/RgbUltrasonic.h"

#define T_WANDER 'w'
#define T_FOLLOW 'f'
#define T_IMU_LEVEL 'l'  // re-zero the IMU with the body level
#define FOLLOW_CM 30
#define FOLLOW_BAND 6
#define FOLLOW_LOST_CM 120

#define IMU_ADDR 0x68
#ifndef IMU_LAT_AXIS
#define IMU_LAT_AXIS 1  // accelerometer axis pointing sideways (0 = x, 1 = y)
#endif
#define TIP_UP 6500  // vertical accel < 0.4 g (tilted > ~65 deg): on a side or on its back
#define TIP_READS 5     // consecutive 100 ms readings before reacting
#define GET_UP_TRIES 4

#ifndef WANDER_SIGNAL_PIN
#define WANDER_SIGNAL_PIN 6  // RGB ultrasonic module: signal on D6, RGB LEDs on D7
#define WANDER_RGB_PIN 7
#endif
#ifndef WANDER_SLEEP_MS
#define WANDER_SLEEP_MS 600000UL  // 10 minutes
#endif
#define WANDER_CLEAR_CM 40
#define WANDER_STOP_CM 18
#define WANDER_BOOT_DELAY 5000
#define WANDER_SAMPLE_MS 70
#define WANDER_RANDOM_TURN_MIN 8000
#define WANDER_RANDOM_TURN_MAX 20000

RgbUltrasonic ultrasonic(WANDER_SIGNAL_PIN, WANDER_RGB_PIN);

enum { W_WALK,
       W_CURVE,
       W_TURN,
       W_BACK };

#ifdef WANDER_AUTOSTART
bool wanderQ = true;
#else
bool wanderQ = false;
#endif
bool asleepQ = false;
bool followQ = false;
byte followMode = 0;  // 0 stay, 1 forward, 2 back
unsigned long lastSeen = 0;
byte imuState = 0;  // 0 not set up, 1 ok, 2 missing
int16_t imuRaw[7];  // ax ay az temp gx gy gz
byte tipCount = 0;
byte getUpTries = 0;
unsigned long nextTiltCheck = 0;
byte wanderState = W_WALK;
char turnSide = 'L';
unsigned long lastActivity = 0;
unsigned long wanderPhaseEnd = 0;
unsigned long nextWanderSample = WANDER_BOOT_DELAY;
unsigned long nextRandomTurn = WANDER_BOOT_DELAY + WANDER_RANDOM_TURN_MIN;
int distSamples[3] = { 400, 400, 400 };
byte distIdx = 0;

void wanderEyes(long color) {
  static long lastColor = -1;
  if (color != lastColor && !manualEyeColorQ) {
    ultrasonic.SetRgbColor(E_RGB_ALL, color);
    lastColor = color;
  }
}

// The library's GetUltrasonicDistance() waits up to 1 s and prints to serial, so use a short timeout here.
int readEyeDistance() {
  pinMode(WANDER_SIGNAL_PIN, OUTPUT);
  digitalWrite(WANDER_SIGNAL_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(WANDER_SIGNAL_PIN, HIGH);
  delayMicroseconds(20);
  digitalWrite(WANDER_SIGNAL_PIN, LOW);
  pinMode(WANDER_SIGNAL_PIN, INPUT);
  unsigned long t = pulseIn(WANDER_SIGNAL_PIN, HIGH, 25000UL);
  int d = t > 1 ? t / 58 : 400;  // no echo means nothing in range
  distSamples[distIdx] = d;
  distIdx = (distIdx + 1) % 3;
  int a = distSamples[0], b = distSamples[1], c = distSamples[2];  // median of the last 3 readings
  return max(min(a, b), min(max(a, b), c));
}

void wanderSkill(const char *name) {
  if (token != T_SKILL || strcmp(lastCmd, name)) {
    token = T_SKILL;
    strcpy(newCmd, name);
    newCmdIdx = 5;
  }
}

void imuWrite(byte reg, byte val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

byte imuReadByte(byte reg) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom(IMU_ADDR, 1);
  return Wire.available() ? Wire.read() : 0xFF;
}

void imuLiteSetup() {
  imuWrite(0x6B, 0);  // wake up, internal clock
  delay(30);
  byte who = imuReadByte(0x75);
  imuState = (who == 0xFF || who == 0) ? 2 : 1;
  if (imuState == 2)
    return;
  imuWrite(0x1A, 3);  // 44 Hz low-pass filter against walking vibration
  for (byte axis = 0; axis < 6; axis++) {  // offsets saved by the config firmware's IMU calibration
    int off = EEPROMReadInt(MPUCALIB + axis * 2);
    byte reg = axis < 3 ? (who == 0x68 ? 0x06 + axis * 2 : 0x77 + axis * 3) : 0x13 + (axis - 3) * 2;
    imuWrite(reg, off >> 8);
    imuWrite(reg + 1, off & 0xFF);
  }
}

bool readImu() {
  if (!imuState)
    imuLiteSetup();
  if (imuState != 1)
    return false;
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false))
    return false;
  if (Wire.requestFrom(IMU_ADDR, 14) != 14)
    return false;
  for (byte i = 0; i < 7; i++) {
    imuRaw[i] = Wire.read() << 8;
    imuRaw[i] |= Wire.read();
  }
  return true;
}

void printImu() {
  if (!imuState)
    imuLiteSetup();
  PTF("IMU id 0x");
  PTL(String(imuReadByte(0x75), HEX));
  PTF("offsets:");
  for (byte axis = 0; axis < 6; axis++) {
    PT(' ');
    PT(EEPROMReadInt(MPUCALIB + axis * 2));
  }
  PTL();
  if (readImu()) {
    PTF("acc g*100:");  // flat and still: about 0 0 100
    for (byte i = 0; i < 3; i++) {
      PT(' ');
      PT(long(imuRaw[i]) * 100 / 16384);
    }
    PTF("  gyro dps:");  // still: about 0 0 0
    for (byte i = 4; i < 7; i++) {
      PT(' ');
      PT(imuRaw[i] / 131);
    }
    PTL();
  }
}

// Re-zero the IMU: put the cat's BODY level and still, then send 'l'.
// Averages readings and nudges the MPU offset registers so it reads 0 0 1g and no rotation.
void imuLevel() {
  if (!imuState)
    imuLiteSetup();
  if (imuState != 1)
    return;
  PTLF("leveling IMU, keep still");
  for (byte pass = 0; pass < 4; pass++) {
    long sum[6] = { 0, 0, 0, 0, 0, 0 };
    for (byte n = 0; n < 100; n++) {
      readImu();
      for (byte i = 0; i < 3; i++) {
        sum[i] += imuRaw[i] - (i == 2 ? 16384 : 0);
        sum[i + 3] += imuRaw[i + 4];
      }
      delay(5);
    }
    for (byte axis = 0; axis < 6; axis++) {
      int off = EEPROMReadInt(MPUCALIB + axis * 2);
      int err = sum[axis] / 100;
      if (axis < 3)  // accel offsets are in 16g units (8x coarser); bit 0 is reserved
        off = ((off - err / 8) & ~1) | (off & 1);
      else  // gyro offsets are in 1000 dps units (4x coarser)
        off -= err / 4;
      EEPROMWriteInt(MPUCALIB + axis * 2, off);
    }
    imuLiteSetup();
    delay(50);
  }
  printImu();
}

// OpenCat's "rc" recovery move with a much stronger tail swing. side = 1 or -1 mirrors it.
const int8_t getUpFrames[3][DOF] PROGMEM = {
  { 30, -74, 70, 0, 0, 0, 0, 0, 30, 30, -30, -30, 30, 30, -59, -31 },
  { 62, 0, -80, 0, 0, 0, 0, 0, -3, -99, 115, 0, 81, 9, -9, -71 },
  { 0, 17, 0, 0, 0, 0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30 },
};
const byte getUpSpeed[3] = { 2, 8, 2 };
const int getUpDelay[3] = { 600, 500, 300 };

void getUp(int8_t side) {
  int8_t f[DOF];
  for (byte k = 0; k < 3; k++) {
    for (byte i = 0; i < DOF; i++)
      f[i] = pgm_read_byte(&getUpFrames[k][i]);
    if (side < 0) {
      f[0] = -f[0];
      f[2] = -f[2];
      for (byte i = 4; i < DOF; i += 2) {
        int8_t t = f[i];
        f[i] = f[i + 1];
        f[i + 1] = t;
      }
    }
    transform(f, 1, getUpSpeed[k]);
    delay(getUpDelay[k]);
  }
}

void stopModes() {
  wanderQ = false;
  followQ = false;
}

// Returns true when it reacted to a capsize.
bool checkCapsize(unsigned long now) {
  if (token == T_REST || token == T_PAUSE || now < nextTiltCheck || !readImu())
    return false;
  nextTiltCheck = now + 100;
  int lat = imuRaw[IMU_LAT_AXIS];
  if (imuRaw[2] > TIP_UP) {
    tipCount = 0;
    getUpTries = 0;
    return false;
  }
  if (++tipCount < TIP_READS)
    return false;
  tipCount = 0;
  if (getUpTries >= GET_UP_TRIES) {  // could not get up: lie still and call for help
    getUpTries = 0;
    stopModes();
    PTLF("stuck");
    wanderEyes(RGB_PURPLE);
    meow(3);
    token = T_REST;
    newCmd[0] = '\0';
    newCmdIdx = 5;
    return true;
  }
  int8_t side = (lat >= 0) ? 1 : -1;
  if (getUpTries % 2)
    side = -side;
  getUpTries++;
  PTF("capsized, get up ");
  PTL(side);
  wanderEyes(RGB_PURPLE);
  getUp(side);
  lastCmd[0] = '\0';
  token = T_SKILL;
  strcpy(newCmd, "up");
  newCmdIdx = 5;
  nextTiltCheck = now + 2500;  // let it settle before judging again
  return true;
}

void follow(int d, unsigned long now) {
  if (d > FOLLOW_LOST_CM) {  // target lost: look around for a while, then wait
    if (now - lastSeen > 9000) {
      wanderEyes(RGB_BLUE);
      wanderSkill("up");
    } else if (now - lastSeen > 1500) {
      wanderEyes(RGB_YELLOW);
      wanderSkill(turnSide == 'L' ? "vtL" : "vtR");
    }
    followMode = 0;
    return;
  }
  lastSeen = now;
  lastActivity = now;  // a target in view keeps it awake
  if (d > FOLLOW_CM + FOLLOW_BAND || (followMode == 1 && d > FOLLOW_CM))
    followMode = 1;
  else if (d < FOLLOW_CM - FOLLOW_BAND || (followMode == 2 && d < FOLLOW_CM))
    followMode = 2;
  else
    followMode = 0;
  if (followMode == 1) {
    wanderEyes(RGB_GREEN);
    wanderSkill("wkF");
  } else if (followMode == 2) {
    wanderEyes(RGB_RED);
    wanderSkill("bk");
  } else {
    wanderEyes(RGB_BLUE);
    wanderSkill("up");
  }
}

void startWander() {
  wanderQ = true;
  followQ = false;
  asleepQ = false;
  wanderState = W_WALK;
  lastActivity = millis();
  nextRandomTurn = lastActivity + WANDER_RANDOM_TURN_MIN;
  PTLF("wander on");
}

void wanderSleep() {
  asleepQ = true;
  stopModes();
  PTLF("sleep");
  token = T_REST;  // lie down and shut the servos
  newCmd[0] = '\0';
  newCmdIdx = 5;
  wanderEyes(0x000008);
}

// Called from readSignal() whenever a serial / IR command arrives.
void wanderOnUserCommand() {
  lastActivity = millis();
  asleepQ = false;
  if (token == T_WANDER) {
    if (wanderQ) {
      wanderQ = false;
      PTLF("wander off");
      token = T_SKILL;
      strcpy(newCmd, "up");
    } else {
      startWander();
      idleTimer = 0;  // start right away instead of waiting IDLE_TIME
    }
  } else if (token == T_FOLLOW) {
    if (followQ) {
      followQ = false;
      PTLF("follow off");
      token = T_SKILL;
      strcpy(newCmd, "up");
    } else {
      wanderQ = false;
      followQ = true;
      followMode = 0;
      lastSeen = millis();
      PTLF("follow on");
      idleTimer = 0;
    }
  } else if (token == T_PRINT_GYRO) {
    printImu();
  } else if (token == T_IMU_LEVEL) {
    imuLevel();
  } else if (wanderQ || followQ) {
    stopModes();
    PTLF("wander off");
  }
  if (!wanderQ && !followQ)
    wanderEyes(RGB_WHITE);
}

// Called from readSignal() while there is no user command.
void wander() {
  unsigned long now = millis();
  if (asleepQ)
    return;
  if (checkCapsize(now))
    return;
  if (now - lastActivity > WANDER_SLEEP_MS) {
    wanderSleep();
    return;
  }
  if ((!wanderQ && !followQ) || now < nextWanderSample)
    return;
  nextWanderSample = now + WANDER_SAMPLE_MS;
  int d = readEyeDistance();
  if (followQ) {
    follow(d, now);
    return;
  }

  switch (wanderState) {
    case W_BACK:
      if (now > wanderPhaseEnd) {
        wanderState = W_TURN;
        wanderPhaseEnd = now + 1500 + random(1500);
      }
      break;
    case W_TURN:
      if (d < WANDER_STOP_CM) {
        wanderState = W_BACK;
        wanderPhaseEnd = now + 1500;
      } else if (now > wanderPhaseEnd && d > WANDER_CLEAR_CM) {
        wanderState = W_WALK;
        nextRandomTurn = now + random(WANDER_RANDOM_TURN_MIN, WANDER_RANDOM_TURN_MAX);
      }
      break;
    case W_CURVE:
    case W_WALK:
      if (d < WANDER_STOP_CM) {
        wanderState = W_BACK;
        wanderPhaseEnd = now + 1500;
        if (random(10) < 3)
          turnSide = 'L' + 'R' - turnSide;
        meow(1);
      } else if (d < WANDER_CLEAR_CM) {
        wanderState = W_TURN;
        wanderPhaseEnd = now + 800;
        if (random(10) < 3)
          turnSide = 'L' + 'R' - turnSide;
      } else if (wanderState == W_CURVE && now > wanderPhaseEnd) {
        wanderState = W_WALK;
        nextRandomTurn = now + random(WANDER_RANDOM_TURN_MIN, WANDER_RANDOM_TURN_MAX);
      } else if (wanderState == W_WALK && now > nextRandomTurn) {
        wanderState = W_CURVE;
        turnSide = random(2) ? 'L' : 'R';
        wanderPhaseEnd = now + 1000 + random(2000);
      }
      break;
  }

  switch (wanderState) {
    case W_WALK:
      wanderEyes(RGB_GREEN);
      wanderSkill("wkF");
      break;
    case W_CURVE:
      wanderEyes(RGB_GREEN);
      wanderSkill(turnSide == 'L' ? "wkL" : "wkR");
      break;
    case W_TURN:
      wanderEyes(RGB_YELLOW);
      wanderSkill(turnSide == 'L' ? "vtL" : "vtR");
      break;
    case W_BACK:
      wanderEyes(RGB_RED);
      wanderSkill("bk");
      break;
  }
}

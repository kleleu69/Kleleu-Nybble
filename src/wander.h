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

#include "rgbUltrasonic/RgbUltrasonic.h"

#define T_WANDER 'w'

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

void startWander() {
  wanderQ = true;
  asleepQ = false;
  wanderState = W_WALK;
  lastActivity = millis();
  nextRandomTurn = lastActivity + WANDER_RANDOM_TURN_MIN;
  PTLF("wander on");
}

void wanderSleep() {
  asleepQ = true;
  wanderQ = false;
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
  } else if (wanderQ) {
    wanderQ = false;
    PTLF("wander off");
  }
  if (!wanderQ)
    wanderEyes(RGB_WHITE);
}

// Called from readSignal() while there is no user command.
void wander() {
  unsigned long now = millis();
  if (asleepQ)
    return;
  if (now - lastActivity > WANDER_SLEEP_MS) {
    wanderSleep();
    return;
  }
  if (!wanderQ || now < nextWanderSample)
    return;
  nextWanderSample = now + WANDER_SAMPLE_MS;
  int d = readEyeDistance();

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

/*
 * ============================================================================
 *  SIMPLE MAZE SOLVER - CLAUDE SMOOTH VERSION
 * ============================================================================
 *  Copied from : CLAUDE_MAZE\claude_maze_smooth.cpp
 *  Category    : Simple working maze solver (no object sensor, no return)
 *
 *  WHAT IT DOES
 *  - Five digital IR sensors (A1..A5), left-hand-rule maze solving.
 *  - Records L / R / S / B moves and shortens the path with a lookup table.
 *  - Proportional steering: if the right-near sensor sees the line, it slows
 *    the right wheel; if the left-near sensor sees it, it slows the left.
 *  - Pulsed turns at turnSpeed 80, U-turn at uTurnSpeed 70.
 *  - At the end patch it blinks, waits 10 seconds, then replays the path.
 *  - No ultrasonic sensor and no return-to-origin.
 *
 *  HARDWARE
 *  - Line sensors (digital): leftFar A1, leftNear A2, center A3,
 *    rightNear A4, rightFar A5
 *  - Motor driver: leftMotor1 3, leftMotor2 4, rightMotor1 6,
 *    rightMotor2 7, enableA 9, enableB 10
 *  - Status LED: 13
 *
 *  TUNING
 *  - botspeed 100, baseSpeed 110, slowSpeed 70.
 *  - turnSpeed 80, uTurnSpeed 70.
 *  - base 0, line 1.
 *
 *  NOTES
 *  - Smoother variant of the CLAUDE rewrite: simpler proportional correction
 *    and pulsed turns, with a resetSpeed() fix after each straight().
 *  - Replay-only; no obstacle sensor and no return to start.
 *  - path[100] with a 99-entry guard.
 * ============================================================================
 */
#define leftFarSensor     A1
#define leftNearSensor    A2
#define CenterSensor      A3
#define rightNearSensor   A4
#define rightFarSensor    A5

#define base  0
#define line  1

int CenterReading;
int leftNearReading;
int leftFarReading;
int rightNearReading;
int rightFarReading;

int replaystage = 0;

#define leapTime 250

#define leftMotor1  3
#define leftMotor2  4
#define rightMotor1 6
#define rightMotor2 7

#define enableA 9
#define enableB 10

#define botspeed 100
#define baseSpeed 110
#define slowSpeed 70

#define turnSpeed  80    // speed for left/right turns
#define uTurnSpeed 70    // speed for U-turns (lower = safer)

#define led 13

char path[100] = {};
int pathLength = 0;
int readLength = 0;

// ─── Motor helpers ───────────────────────────────────────

void stopMotors() {
  digitalWrite(leftMotor1, LOW);
  digitalWrite(leftMotor2, LOW);
  digitalWrite(rightMotor1, LOW);
  digitalWrite(rightMotor2, LOW);
}

void moveForward() {
  analogWrite(enableA, botspeed);
  analogWrite(enableB, botspeed);
  digitalWrite(leftMotor1, HIGH);
  digitalWrite(leftMotor2, LOW);
  digitalWrite(rightMotor1, HIGH);
  digitalWrite(rightMotor2, LOW);
}

void spinLeft(int speed) {
  analogWrite(enableA, speed);
  analogWrite(enableB, speed);
  digitalWrite(leftMotor1, LOW);
  digitalWrite(leftMotor2, HIGH);
  digitalWrite(rightMotor1, HIGH);
  digitalWrite(rightMotor2, LOW);
}

void spinRight(int speed) {
  analogWrite(enableA, speed);
  analogWrite(enableB, speed);
  digitalWrite(leftMotor1, HIGH);
  digitalWrite(leftMotor2, LOW);
  digitalWrite(rightMotor1, LOW);
  digitalWrite(rightMotor2, HIGH);
}

void resetSpeed() {
  analogWrite(enableA, botspeed);
  analogWrite(enableB, botspeed);
}

// ─── Path recording helper ──────────────────────────────

void recordMove(char move) {
  if (pathLength < 99) {
    path[pathLength] = move;
    pathLength++;
    if (pathLength >= 3 && path[pathLength - 2] == 'B') {
      shortPath();
    }
  }
}

// ─── Sensor reading ─────────────────────────────────────

void readSensors() {
  CenterReading    = digitalRead(CenterSensor);
  leftNearReading  = digitalRead(leftNearSensor);
  leftFarReading   = digitalRead(leftFarSensor);
  rightNearReading = digitalRead(rightNearSensor);
  rightFarReading  = digitalRead(rightFarSensor);
}

// ─── Path shortening (lookup table) ─────────────────────

void shortPath() {
  if (pathLength < 3) return;

  char a = path[pathLength - 3];
  char b = path[pathLength - 1];
  char result = 0;

  // All rules: X-B-Y → Z
  if      (a == 'L' && b == 'R') result = 'B';
  else if (a == 'L' && b == 'S') result = 'R';
  else if (a == 'R' && b == 'L') result = 'B';
  else if (a == 'S' && b == 'L') result = 'R';
  else if (a == 'S' && b == 'S') result = 'B';
  else if (a == 'L' && b == 'L') result = 'S';
  else if (a == 'R' && b == 'R') result = 'S';

  if (result) {
    pathLength -= 3;
    path[pathLength] = result;
    pathLength++;
  }
}

// ─── Core turns ─────────────────────────────────────────

void turnLeft() {
  while (digitalRead(CenterSensor) == line) {
    spinLeft(turnSpeed);
    delay(2);
    stopMotors();
    delay(1);
  }
  while (digitalRead(CenterSensor) == base) {
    spinLeft(turnSpeed);
    delay(2);
    stopMotors();
    delay(1);
  }

  if (replaystage == 0) {
    recordMove('L');
  }
}

void turnRight() {
  while (digitalRead(CenterSensor) == line) {
    spinRight(turnSpeed);
    delay(2);
    stopMotors();
    delay(1);
  }
  while (digitalRead(CenterSensor) == base) {
    spinRight(turnSpeed);
    delay(2);
    stopMotors();
    delay(1);
  }

  if (replaystage == 0) {
    recordMove('R');
  }
}

void turnAround() {
  moveForward();
  delay(150);

  while (digitalRead(CenterSensor) == base) {
    spinLeft(uTurnSpeed);
  }

  if (pathLength < 99) {
    path[pathLength] = 'B';
    pathLength++;
  }
  straight();
}

// ─── Straight with proportional correction ──────────────

void straight() {
  readSensors();

  if (rightNearReading == line) {
    analogWrite(enableA, baseSpeed);
    analogWrite(enableB, slowSpeed);
  } else if (leftNearReading == line) {
    analogWrite(enableA, slowSpeed);
    analogWrite(enableB, baseSpeed);
  } else {
    analogWrite(enableA, baseSpeed);
    analogWrite(enableB, baseSpeed);
  }

  digitalWrite(leftMotor1, HIGH);
  digitalWrite(leftMotor2, LOW);
  digitalWrite(rightMotor1, HIGH);
  digitalWrite(rightMotor2, LOW);
  delay(5);

  resetSpeed();  // ← FIX: restore PWM so turns aren't affected
}

// ─── Left-hand rule junction handler ────────────────────

void leftHand() {

  // CASE 1: Both far sensors — T/cross/end
  if (leftFarReading == line && rightFarReading == line) {
    moveForward();
    delay(leapTime);
    readSensors();

    if (leftFarReading == line && rightFarReading == line &&
        leftNearReading == line && rightNearReading == line &&
        CenterReading == line) {
      done();
      return;
    }
    // T-junction: prefer left
    turnLeft();
    return;
  }

  // CASE 2: Only left — left turn available
  if (leftFarReading == line) {
    moveForward();
    delay(leapTime);
    readSensors();
    turnLeft();
    return;
  }

  // CASE 3: Only right — could be cross (if left appears) or right-only
  if (rightFarReading == line) {
    moveForward();
    delay(30);
    readSensors();

    if (leftFarReading == line) {
      // Cross intersection emerged — prefer left
      delay(leapTime - 30);
      readSensors();
      if (rightFarReading == line && leftFarReading == line) {
        done();
        return;
      }
      turnLeft();
      return;
    }

    delay(leapTime - 30);
    readSensors();

    if (leftFarReading == base && CenterReading == base && rightFarReading == base) {
      // Dead end ahead after right branch — turn right
      turnRight();
      return;
    }

    // Right + straight available — go straight (left-hand rule)
    if (replaystage == 0) {
      recordMove('S');
    }
    straight();
    return;
  }

  // CASE 4: Dead end — all sensors off
  readSensors();
  if (leftFarReading == base && CenterReading == base &&
      rightFarReading == base && leftNearReading == base &&
      rightNearReading == base) {
    turnAround();
  }
}

// ─── Maze solved ────────────────────────────────────────

void done() {
  stopMotors();
  replaystage = 1;

  if (pathLength < 99) {
    path[pathLength] = 'D';
    pathLength++;
  }

  // Blink until hand removed from left sensor
  while (digitalRead(leftFarSensor) == line) {
    digitalWrite(led, LOW);
    delay(150);
    digitalWrite(led, HIGH);
    delay(150);
  }

  delay(10000);
  replay();
}

// ─── Optimized second run ───────────────────────────────

void replay() {
  while (true) {
    readSensors();

    // Follow line until a junction
    if (leftFarReading == base && rightFarReading == base) {
      straight();
      continue;       // ← don't increment readLength while line-following
    }

    char move = path[readLength];

    if (move == 'D') {
      moveForward();
      delay(100);
      stopMotors();
      endMotion();
    }

    moveForward();
    delay(leapTime);

    if (move == 'L') turnLeft();
    else if (move == 'R') turnRight();
    else if (move == 'S') straight();  // pass through junction

    readLength++;
  }
}

// ─── End blink loop ─────────────────────────────────────

void endMotion() {
  while (true) {
    digitalWrite(led, LOW);
    delay(500);
    digitalWrite(led, HIGH);
    delay(200);
    digitalWrite(led, LOW);
    delay(200);
    digitalWrite(led, HIGH);
    delay(500);
  }
}

// ─── Setup & Loop ───────────────────────────────────────

void setup() {
  pinMode(leftNearSensor, INPUT);
  pinMode(leftFarSensor, INPUT);
  pinMode(CenterSensor, INPUT);
  pinMode(rightNearSensor, INPUT);
  pinMode(rightFarSensor, INPUT);

  pinMode(leftMotor1, OUTPUT);
  pinMode(leftMotor2, OUTPUT);
  pinMode(rightMotor1, OUTPUT);
  pinMode(rightMotor2, OUTPUT);
  pinMode(enableA, OUTPUT);
  pinMode(enableB, OUTPUT);

  analogWrite(enableA, botspeed);
  analogWrite(enableB, botspeed);

  pinMode(led, OUTPUT);
  digitalWrite(led, LOW);
  delay(1000);
}

void loop() {
  readSensors();

  if (leftFarReading == base && rightFarReading == base &&
      (leftNearReading == line || CenterReading == line || rightNearReading == line)) {
    straight();
  } else {
    leftHand();
  }
}
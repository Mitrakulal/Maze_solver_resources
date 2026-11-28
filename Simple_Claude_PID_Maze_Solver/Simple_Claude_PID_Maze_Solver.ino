/*
 * ============================================================================
 *  SIMPLE MAZE SOLVER - CLAUDE PD VERSION
 * ============================================================================
 *  Copied from : CLAUDE_MAZE\claude_pid.ino
 *  Category    : Simple working maze solver (no object sensor, no return)
 *
 *  WHAT IT DOES
 *  - Five digital IR sensors (A1..A5), left-hand-rule maze solving.
 *  - Records L / R / S / B moves and shortens the path with a lookup table.
 *  - Uses PD steering: error = -2/-1/0/+1/+2 from the five sensors,
 *    correction = Kp * error + Kd * derivative (Kp 20, Kd 10).
 *  - Soft-start ramp, smooth continuous turns, and sensor-gated junction
 *    advance instead of blind delay(leapTime) moves.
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
 *  - botspeed 100, maxSpeed 150, turnSpeed 75.
 *  - Kp 20, Kd 10.
 *  - creepStep 5 ms, creepMax 300 ms (junction advance).
 *  - base 0, line 1.
 *
 *  NOTES
 *  - Improved version of the simple sketch: smoother and less dependent on
 *    fixed delays, but still replay-only.
 *  - Tune Kp/Kd on the real track; 20/10 is aggressive for some surfaces.
 *  - path[100] with a 99-entry guard.
 * ============================================================================
 */

// ─── Sensor Pins ─────────────────────────────────────────
#define leftFarSensor     A1
#define leftNearSensor    A2
#define CenterSensor      A3
#define rightNearSensor   A4
#define rightFarSensor    A5

#define base  0
#define line  1

// ─── Sensor Readings ────────────────────────────────────
int CenterReading;
int leftNearReading;
int leftFarReading;
int rightNearReading;
int rightFarReading;

// ─── PD Controller State ────────────────────────────────
int lastError = 0;

// ─── Motor Pins ─────────────────────────────────────────
#define leftMotor1  3
#define leftMotor2  4
#define rightMotor1 6
#define rightMotor2 7

#define enableA 9
#define enableB 10

// ─── Speed Constants ────────────────────────────────────
#define botspeed    100    // default cruise speed
#define maxSpeed    150    // PD max clamp
#define minSpeed     0    // PD min clamp
#define turnSpeed   75    // speed during turns (smooth, no overshoot)
#define rampStep    10    // PWM increment per ramp step
#define rampDelay    5    // ms between ramp steps

// ─── PD Tuning ──────────────────────────────────────────
//  Adjust these on your actual surface/track:
//    Kp too high → oscillation, too low → sluggish correction
//    Kd too high → jittery, too low → overshoot
#define Kp  20
#define Kd  10

// ─── Junction Forward Creep ─────────────────────────────
//  Instead of blind leapTime, we creep forward in small
//  steps and check sensors. These control the creep.
#define creepStep    5    // ms per forward pulse during junction advance
#define creepMax   300    // safety cap (ms) to avoid runaway

// ─── LED ────────────────────────────────────────────────
#define led 13

// ─── Path Storage ───────────────────────────────────────
char path[100] = {};
int pathLength = 0;
int readLength = 0;
int replaystage = 0;

// ═══════════════════════════════════════════════════════════
//  MOTOR HELPERS
// ═══════════════════════════════════════════════════════════

void stopMotors() {
  digitalWrite(leftMotor1, LOW);
  digitalWrite(leftMotor2, LOW);
  digitalWrite(rightMotor1, LOW);
  digitalWrite(rightMotor2, LOW);
}

void setMotors(int leftPWM, int rightPWM, bool leftFwd, bool rightFwd) {
  // Clamp PWM
  leftPWM  = constrain(leftPWM,  0, 255);
  rightPWM = constrain(rightPWM, 0, 255);

  analogWrite(enableA, leftPWM);
  analogWrite(enableB, rightPWM);

  if (leftFwd) {
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
  } else {
    digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, HIGH);
  }

  if (rightFwd) {
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
  } else {
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, HIGH);
  }
}

void moveForward() {
  setMotors(botspeed, botspeed, true, true);
}

void spinLeft() {
  setMotors(turnSpeed, turnSpeed, false, true);
}

void spinRight() {
  setMotors(turnSpeed, turnSpeed, true, false);
}

void resetSpeed() {
  analogWrite(enableA, botspeed);
  analogWrite(enableB, botspeed);
}

// ═══════════════════════════════════════════════════════════
//  IMPROVEMENT 5: SOFT START (ramp from current→target)
//  Prevents wheel slip on resume after a stop.
// ═══════════════════════════════════════════════════════════

void softStart(int targetSpeed) {
  for (int pwm = 0; pwm <= targetSpeed; pwm += rampStep) {
    analogWrite(enableA, pwm);
    analogWrite(enableB, pwm);
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(rampDelay);
  }
  // Ensure we land exactly on target
  analogWrite(enableA, targetSpeed);
  analogWrite(enableB, targetSpeed);
}

// ═══════════════════════════════════════════════════════════
//  SENSOR READING
// ═══════════════════════════════════════════════════════════

void readSensors() {
  CenterReading    = digitalRead(CenterSensor);
  leftNearReading  = digitalRead(leftNearSensor);
  leftFarReading   = digitalRead(leftFarSensor);
  rightNearReading = digitalRead(rightNearSensor);
  rightFarReading  = digitalRead(rightFarSensor);
}

// ═══════════════════════════════════════════════════════════
//  PATH RECORDING & SHORTENING
// ═══════════════════════════════════════════════════════════

void recordMove(char move) {
  if (pathLength < 99) {
    path[pathLength] = move;
    pathLength++;
    if (pathLength >= 3 && path[pathLength - 2] == 'B') {
      shortPath();
    }
  }
}

void shortPath() {
  if (pathLength < 3) return;

  char a = path[pathLength - 3];
  char b = path[pathLength - 1];
  char result = 0;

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

// ═══════════════════════════════════════════════════════════
//  IMPROVEMENT 3: SENSOR-GATED JUNCTION ADVANCE
//  Instead of blind delay(leapTime), creep forward in small
//  steps until the far sensors clear the junction marking.
//  This adapts to actual position regardless of speed/battery.
// ═══════════════════════════════════════════════════════════

void advancePastJunction() {
  int elapsed = 0;

  // Phase 1: Move forward while still ON the junction
  //   (far sensors still see line)
  while (elapsed < creepMax) {
    moveForward();
    delay(creepStep);
    elapsed += creepStep;
    readSensors();
    // Once at least one far sensor goes off, the bot
    // has moved past the junction intersection
    if (leftFarReading == base || rightFarReading == base) {
      break;
    }
  }

  // Phase 2: Tiny extra nudge to center the wheels past
  //   the junction (needed so turns pivot from correct spot)
  moveForward();
  delay(30);
  readSensors();
}

// Same as above but for right-only junctions where we need
// to check if left appears (cross detection)
void advancePastJunctionShort() {
  moveForward();
  delay(30);
  readSensors();
}

void advancePastJunctionRemainder() {
  int elapsed = 30;  // already moved 30ms in the short version

  while (elapsed < creepMax) {
    moveForward();
    delay(creepStep);
    elapsed += creepStep;
    readSensors();
    if (leftFarReading == base && rightFarReading == base) {
      break;
    }
  }

  // Small extra nudge
  moveForward();
  delay(20);
  readSensors();
}

// ═══════════════════════════════════════════════════════════
//  IMPROVEMENT 2: SMOOTH CONTINUOUS TURNS
//  Run motors continuously at reduced turnSpeed instead
//  of pulsing 2ms on / 1ms off. Much smoother rotation.
// ═══════════════════════════════════════════════════════════

void turnLeft() {
  // Phase 1: Spin off the current line
  while (digitalRead(CenterSensor) == line) {
    spinLeft();
    delay(1);
  }
  // Phase 2: Keep spinning until we find the new line
  while (digitalRead(CenterSensor) == base) {
    spinLeft();
    delay(1);
  }
  stopMotors();

  if (replaystage == 0) {
    recordMove('L');
  }
}

void turnRight() {
  // Phase 1: Spin off the current line
  while (digitalRead(CenterSensor) == line) {
    spinRight();
    delay(1);
  }
  // Phase 2: Keep spinning until we find the new line
  while (digitalRead(CenterSensor) == base) {
    spinRight();
    delay(1);
  }
  stopMotors();

  if (replaystage == 0) {
    recordMove('R');
  }
}

void turnAround() {
  moveForward();
  delay(150);

  // Spin left until center sensor finds a line
  while (digitalRead(CenterSensor) == base) {
    spinLeft();
    delay(1);
  }
  stopMotors();

  if (pathLength < 99) {
    path[pathLength] = 'B';
    pathLength++;
  }
  straight();
}

// ═══════════════════════════════════════════════════════════
//  IMPROVEMENT 1: PD LINE FOLLOWING
//  Uses all 5 sensors with weighted error:
//    leftFar=-2, leftNear=-1, center=0, rightNear=+1, rightFar=+2
//  Proportional + Derivative correction for smooth steering.
// ═══════════════════════════════════════════════════════════

void straight() {
  readSensors();

  // Compute weighted error from sensor positions
  //   Negative = bot is right of line (needs to steer left)
  //   Positive = bot is left of line (needs to steer right)
  int error = 0;
  int activeSensors = 0;

  if (leftFarReading == line)   { error += -2; activeSensors++; }
  if (leftNearReading == line)  { error += -1; activeSensors++; }
  if (CenterReading == line)    { error +=  0; activeSensors++; }
  if (rightNearReading == line) { error +=  1; activeSensors++; }
  if (rightFarReading == line)  { error +=  2; activeSensors++; }

  // If no sensors active, keep last error (coast through brief gaps)
  if (activeSensors == 0) {
    error = lastError;
  }

  // PD calculation
  int derivative = error - lastError;
  int correction = (Kp * error) + (Kd * derivative);
  lastError = error;

  // Apply correction to motor speeds
  int leftPWM  = botspeed + correction;
  int rightPWM = botspeed - correction;

  // Clamp to safe range
  leftPWM  = constrain(leftPWM,  minSpeed, maxSpeed);
  rightPWM = constrain(rightPWM, minSpeed, maxSpeed);

  setMotors(leftPWM, rightPWM, true, true);
  delay(5);
}

// ═══════════════════════════════════════════════════════════
//  LEFT-HAND RULE — JUNCTION HANDLER
//  Same logic as original, but uses sensor-gated advance
//  instead of blind delay(leapTime).
// ═══════════════════════════════════════════════════════════

void leftHand() {

  // CASE 1: Both far sensors — T-junction / cross / end
  if (leftFarReading == line && rightFarReading == line) {
    advancePastJunction();

    // Check for maze end (all 5 sensors on line)
    if (leftFarReading == line && rightFarReading == line &&
        leftNearReading == line && rightNearReading == line &&
        CenterReading == line) {
      done();
      return;
    }
    // T-junction → prefer left (left-hand rule)
    turnLeft();
    return;
  }

  // CASE 2: Only left far — left turn available
  if (leftFarReading == line) {
    advancePastJunction();
    turnLeft();
    return;
  }

  // CASE 3: Only right far — could be cross or right-only
  if (rightFarReading == line) {
    // Short advance to check if left also appears (cross)
    advancePastJunctionShort();

    if (leftFarReading == line) {
      // Cross intersection just appeared → prefer left
      advancePastJunctionRemainder();

      if (rightFarReading == line && leftFarReading == line) {
        done();
        return;
      }
      turnLeft();
      return;
    }

    // Continue advancing past junction
    advancePastJunctionRemainder();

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

// ═══════════════════════════════════════════════════════════
//  MAZE SOLVED
// ═══════════════════════════════════════════════════════════

void done() {
  stopMotors();
  replaystage = 1;

  if (pathLength < 99) {
    path[pathLength] = 'D';
    pathLength++;
  }

  // Blink until object removed from left sensor
  while (digitalRead(leftFarSensor) == line) {
    digitalWrite(led, LOW);
    delay(150);
    digitalWrite(led, HIGH);
    delay(150);
  }

  delay(10000);
  replay();
}

// ═══════════════════════════════════════════════════════════
//  OPTIMIZED SECOND RUN (replay stored path)
//  Uses soft start on resume and PD following between junctions.
// ═══════════════════════════════════════════════════════════

void replay() {
  // Soft start from standstill
  softStart(botspeed);

  while (true) {
    readSensors();

    // Follow line until a junction is detected
    if (leftFarReading == base && rightFarReading == base) {
      straight();
      continue;  // don't increment readLength while line-following
    }

    char move = path[readLength];

    if (move == 'D') {
      moveForward();
      delay(100);
      stopMotors();
      endMotion();
      return;  // never reached, endMotion() loops forever
    }

    // Advance past the junction using sensor feedback
    advancePastJunction();

    if (move == 'L')      turnLeft();
    else if (move == 'R') turnRight();
    else if (move == 'S') straight();  // pass through junction

    readLength++;
  }
}

// ═══════════════════════════════════════════════════════════
//  END BLINK
// ═══════════════════════════════════════════════════════════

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

// ═══════════════════════════════════════════════════════════
//  SETUP & LOOP
// ═══════════════════════════════════════════════════════════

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

  // Soft start so the bot doesn't jerk off the start line
  softStart(botspeed);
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

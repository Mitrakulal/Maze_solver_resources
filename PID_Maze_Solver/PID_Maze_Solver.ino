/*
 * ============================================================================
 *  PID MAZE SOLVER
 *  5-channel ANALOG IR array + TB6612FNG + Arduino Nano
 * ============================================================================
 *  NEW FILE. No original sketch in this folder was modified.
 *
 *  WHAT THIS IS
 *  ------------
 *  A merge of two ideas:
 *
 *    RUNNING  <- the line-follower code (Neil_LINE v1/v2)
 *                analog sensors, per-sensor calibration stored in EEPROM,
 *                weighted line position, PID steering at a fixed 200 Hz.
 *
 *    MAZE     <- the maze-solver code (Simple_Maze_Solver / Claude PD)
 *                left-hand rule, L/R/S/B path recording, on-the-fly path
 *                shortening, finish-patch detection, replay of the short path.
 *
 *  BUG FIX CARRIED OVER
 *  --------------------
 *  v1/v2 computed  position = weightedSum / (sum / 8), which made the error
 *  8x too large. Here the position is a true weighted average over the
 *  sensors that actually see the line, so the error stays inside -2..+2
 *  exactly as the maze PD code expects.
 *
 *  HARDWARE (matches the Cirkit diagram)
 *  -------------------------------------
 *    A0 .. A4   5-channel IR array, A0 = LEFT-most sensor
 *    D12        START button, active LOW (to GND)
 *    D11        CALIBRATION button, active LOW (to GND)
 *    D3 / D4    AIN1 / AIN2   left motor direction
 *    D6 / D7    BIN1 / BIN2   right motor direction
 *    D10        PWMA          left motor speed
 *    D9         PWMB          right motor speed
 *    D13        status LED
 *    STBY       hard-wired to VCC on the module - not driven by code
 *
 *  TRACK
 *  -----
 *  White line on a black surface.
 *  LINE_IS_HIGH = true  -> the line gives a HIGHER ADC reading.
 *  If the robot follows the background instead of the line, flip it to false.
 *
 *  FIRST RUN
 *  ---------
 *  1. Hold CALIBRATION, sweep the array over black and white for 5 s.
 *     Calibration is written to EEPROM and survives power cycles.
 *  2. Put the robot on the start line and press START.
 *  3. It explores with the left-hand rule. At the finish patch it stops,
 *     blinks, waits 10 s, then replays the shortened path. Put it back on
 *     the start line during that wait.
 *
 *  TUNING
 *  ------
 *  BASE_SPEED 120, MAX_SPEED 180, TURN_SPEED 90.
 *  Kp 22, Kd 10, Ki 0.
 *  Kd works on the per-tick error change (5 ms), the same convention as the
 *  maze PD code, so 10 is a sensible starting value.
 *  ACTIVE_THRESHOLD 500 (of 1000) decides when a sensor "sees the line".
 *  CREEP_MAX_MS 400 is how long the robot may push into a junction before
 *  the code decides it is standing on the finish patch.
 * ============================================================================
 */

#include <EEPROM.h>

// ------------------------------- Pins --------------------------------------
const uint8_t SENSOR_COUNT = 5;
const uint8_t SENSOR_PINS[SENSOR_COUNT] = {A0, A1, A2, A3, A4};  // A0 = left

const uint8_t START_PIN = 12;  // run button, active LOW
const uint8_t CALIB_PIN = 11;  // calibration button, active LOW
const uint8_t LED_PIN   = 13;

const uint8_t PWMA_PIN = 10;   // left motor speed
const uint8_t AIN1_PIN = 3;
const uint8_t AIN2_PIN = 4;

const uint8_t PWMB_PIN = 9;    // right motor speed
const uint8_t BIN1_PIN = 6;
const uint8_t BIN2_PIN = 7;

// Flip these after a bench test if a wheel spins the wrong way.
const bool INVERT_LEFT_MOTOR  = false;
const bool INVERT_RIGHT_MOTOR = false;

// ---------------------------- Track setup ----------------------------------
// true  : the white line reads HIGHER than the black surface
// false : the white line reads LOWER  than the black surface
const bool LINE_IS_HIGH = true;

// true if the sensor cable is plugged in right-to-left
const bool REVERSE_SENSOR_ORDER = false;

// Error scale: left = negative, right = positive.
const int8_t SENSOR_WEIGHT[SENSOR_COUNT] = {-2, -1, 0, 1, 2};

// ---------------------------- Control setup --------------------------------
const int16_t BASE_SPEED = 120;
const int16_t MAX_SPEED  = 180;
const int16_t TURN_SPEED = 90;

float Kp = 22.0f;
float Ki = 0.0f;
float Kd = 10.0f;
const float INTEGRAL_LIMIT = 5.0f;

const uint32_t CONTROL_PERIOD_MS = 5;    // 200 Hz PID
const uint16_t ACTIVE_THRESHOLD  = 500;  // calibrated 0..1000

// ---------------------------- Maze timing ----------------------------------
const uint32_t CREEP_STEP_MS        = 5;
const uint32_t CREEP_MAX_MS         = 400;
const uint32_t TURN_OFF_TIMEOUT_MS  = 600;
const uint32_t TURN_FIND_TIMEOUT_MS = 1500;
const uint32_t UTURN_TIMEOUT_MS     = 2200;
const uint32_t DEAD_END_CONFIRM_MS  = 25;
const uint32_t CALIBRATION_TIME_MS  = 5000;
const uint32_t FINISH_BLINK_MS      = 3000;
const uint32_t REPLAY_WAIT_MS       = 10000;

// ------------------------------- EEPROM ------------------------------------
// Different magic from the 8-sensor sketch so a shared Nano cannot mix them up.
const uint16_t EEPROM_MAGIC = 0x4D5A;

struct CalibrationData {
  uint16_t magic;
  uint16_t minimum[SENSOR_COUNT];
  uint16_t maximum[SENSOR_COUNT];
};
CalibrationData calibration;
bool calibrationValid = false;

// ---------------------------- Sensor state ---------------------------------
uint16_t rawValue[SENSOR_COUNT];
uint16_t sensorValue[SENSOR_COUNT];   // calibrated 0..1000, logical order
bool sensorActive[SENSOR_COUNT];      // logical order, 0 = leftmost
uint8_t activeCount = 0;
float linePosition = 0.0f;
bool lineDetected = false;

// ----------------------------- PID state -----------------------------------
float lastError = 0.0f;
float integral  = 0.0f;

// ----------------------------- Maze state ----------------------------------
char path[100] = {};
int pathLength = 0;
int readLength = 0;
int replaystage = 0;      // 0 = exploring, 1 = replaying

bool running = false;
uint32_t lastIdlePrint = 0;

// --------------------------- Declarations ----------------------------------
void stopMotors();
void setMotors(int16_t left, int16_t right);
void readSensors();
void pidStep();
void leftHand();
void turnLeft();
void turnRight();
void turnAround();
void advancePastJunction();
void advanceShort();
void advanceRemainder();
void recordMove(char move);
void simplifyPath();
void done();
void replay();
void endMotion();
void handleButtons();
void performCalibration();
void loadCalibration();
void printCalibration();
void printIdleTelemetry();
void resetPid();
void blinkLed(uint8_t times, uint16_t onMs, uint16_t offMs);

// ===========================================================================
//  SETUP / LOOP
// ===========================================================================
void setup() {
  pinMode(START_PIN, INPUT_PULLUP);
  pinMode(CALIB_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);

  pinMode(PWMA_PIN, OUTPUT);
  pinMode(PWMB_PIN, OUTPUT);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);
  pinMode(BIN1_PIN, OUTPUT);
  pinMode(BIN2_PIN, OUTPUT);

  stopMotors();
  loadCalibration();

  Serial.begin(115200);
  delay(300);
  Serial.println(F("PID MAZE SOLVER - 5 analog sensors"));
  Serial.println(F("D12 START, D11 CALIBRATION, D13 LED"));
  Serial.println(F("White line on black surface"));
  printCalibration();

  for (uint8_t i = 0; i < 3; ++i) {
    digitalWrite(LED_PIN, HIGH);
    delay(80);
    digitalWrite(LED_PIN, LOW);
    delay(80);
  }
}

void loop() {
  handleButtons();

  if (!running) {
    stopMotors();
    printIdleTelemetry();
    return;
  }

  readSensors();

  // Straight-ish: only the middle three sensors can see the line.
  if (!sensorActive[0] && !sensorActive[4] &&
      (sensorActive[1] || sensorActive[2] || sensorActive[3])) {
    pidStep();
  } else {
    leftHand();
  }
}

// ===========================================================================
//  SENSORS
// ===========================================================================
uint16_t calibratedValue(uint8_t physical, uint16_t raw) {
  uint16_t low  = calibration.minimum[physical];
  uint16_t high = calibration.maximum[physical];
  if (high <= low + 5) return 0;

  raw = constrain(raw, low, high);
  uint32_t value;
  if (LINE_IS_HIGH) value = (uint32_t)(raw - low) * 1000UL / (high - low);
  else              value = (uint32_t)(high - raw) * 1000UL / (high - low);
  if (value > 1000UL) value = 1000UL;
  return (uint16_t)value;
}

void readSensors() {
  activeCount = 0;

  for (uint8_t physical = 0; physical < SENSOR_COUNT; ++physical) {
    uint8_t logical = REVERSE_SENSOR_ORDER ? (SENSOR_COUNT - 1 - physical) : physical;
    rawValue[physical] = analogRead(SENSOR_PINS[physical]);
    sensorValue[logical] = calibratedValue(physical, rawValue[physical]);
  }

  // Weighted average over the sensors that actually see the line.
  float weightedSum = 0.0f;
  float weightTotal = 0.0f;

  for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
    sensorActive[i] = sensorValue[i] >= ACTIVE_THRESHOLD;
    if (sensorActive[i]) {
      activeCount++;
      float w = (float)sensorValue[i];
      weightedSum += w * (float)SENSOR_WEIGHT[i];
      weightTotal += w;
    }
  }

  lineDetected = activeCount > 0;
  if (weightTotal > 0.0f) linePosition = weightedSum / weightTotal;
}

// ===========================================================================
//  PID FOLLOWING
// ===========================================================================
void resetPid() {
  integral = 0.0f;
  lastError = 0.0f;
}

void pidStep() {
  if (!lineDetected) {
    stopMotors();
    return;
  }

  float error = linePosition;   // -2 .. +2 sensor units

  integral += error * (CONTROL_PERIOD_MS / 1000.0f);
  integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  // Per-tick derivative, same convention as the maze PD code.
  float derivative = error - lastError;
  lastError = error;

  float correction = Kp * error + Ki * integral + Kd * derivative;

  int16_t left  = (int16_t)constrain((float)BASE_SPEED + correction,
                                     (float)-MAX_SPEED, (float)MAX_SPEED);
  int16_t right = (int16_t)constrain((float)BASE_SPEED - correction,
                                     (float)-MAX_SPEED, (float)MAX_SPEED);

  setMotors(left, right);
  delay(CONTROL_PERIOD_MS);
}

// ===========================================================================
//  MOTORS
// ===========================================================================
void setOneMotor(uint8_t pwmPin, uint8_t in1, uint8_t in2,
                 int16_t command, bool invert) {
  command = constrain(command, (int16_t)-MAX_SPEED, MAX_SPEED);
  if (invert) command = -command;

  if (command > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  } else if (command < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }

  analogWrite(pwmPin, (uint8_t)abs((int)command));
}

void setMotors(int16_t left, int16_t right) {
  setOneMotor(PWMA_PIN, AIN1_PIN, AIN2_PIN, left,  INVERT_LEFT_MOTOR);
  setOneMotor(PWMB_PIN, BIN1_PIN, BIN2_PIN, right, INVERT_RIGHT_MOTOR);
}

void stopMotors() {
  setMotors(0, 0);
}

void spinLeft()  { setMotors(-TURN_SPEED,  TURN_SPEED); }
void spinRight() { setMotors( TURN_SPEED, -TURN_SPEED); }

void softStart(int16_t target) {
  for (int16_t p = 0; p <= target; p += 10) {
    setMotors(p, p);
    delay(5);
  }
  setMotors(target, target);
}

// ===========================================================================
//  PATH MEMORY
// ===========================================================================
void simplifyPath() {
  while (pathLength >= 3 && path[pathLength - 2] == 'B') {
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

    if (result == 0) break;

    pathLength -= 3;
    path[pathLength++] = result;
  }
}

void recordMove(char move) {
  if (pathLength >= 99) return;
  path[pathLength++] = move;
  simplifyPath();
}

void printPath() {
  Serial.print(F("path: "));
  for (int i = 0; i < pathLength; ++i) Serial.print(path[i]);
  Serial.print(F("  ("));
  Serial.print(pathLength);
  Serial.println(F(" moves)"));
}

// ===========================================================================
//  JUNCTION HELPERS
// ===========================================================================
bool farLeftActive()  { return sensorActive[0]; }
bool farRightActive() { return sensorActive[4]; }
bool centreActive()   { return sensorActive[2]; }
bool allFiveActive()  { return activeCount == SENSOR_COUNT; }

// Drive forward until the far sensors clear the junction marking.
void advancePastJunction() {
  uint32_t elapsed = 0;

  while (elapsed < CREEP_MAX_MS) {
    setMotors(BASE_SPEED, BASE_SPEED);
    delay(CREEP_STEP_MS);
    elapsed += CREEP_STEP_MS;
    readSensors();
    if (!farLeftActive() || !farRightActive()) break;
  }

  // Small nudge so the pivot starts from the middle of the junction.
  setMotors(BASE_SPEED, BASE_SPEED);
  delay(25);
  readSensors();
}

void advanceShort() {
  setMotors(BASE_SPEED, BASE_SPEED);
  delay(30);
  readSensors();
}

void advanceRemainder() {
  uint32_t elapsed = 30;

  while (elapsed < CREEP_MAX_MS) {
    setMotors(BASE_SPEED, BASE_SPEED);
    delay(CREEP_STEP_MS);
    elapsed += CREEP_STEP_MS;
    readSensors();
    if (!farLeftActive() && !farRightActive()) break;
  }

  setMotors(BASE_SPEED, BASE_SPEED);
  delay(20);
  readSensors();
}

// ===========================================================================
//  TURNS  (sensor-confirmed, with timeouts)
// ===========================================================================
void turnLeft() {
  uint32_t start = millis();
  while (centreActive() && (millis() - start) < TURN_OFF_TIMEOUT_MS) {
    spinLeft();
    delay(1);
    readSensors();
  }

  start = millis();
  while (!centreActive() && (millis() - start) < TURN_FIND_TIMEOUT_MS) {
    spinLeft();
    delay(1);
    readSensors();
  }

  stopMotors();
  resetPid();
  if (replaystage == 0) recordMove('L');
}

void turnRight() {
  uint32_t start = millis();
  while (centreActive() && (millis() - start) < TURN_OFF_TIMEOUT_MS) {
    spinRight();
    delay(1);
    readSensors();
  }

  start = millis();
  while (!centreActive() && (millis() - start) < TURN_FIND_TIMEOUT_MS) {
    spinRight();
    delay(1);
    readSensors();
  }

  stopMotors();
  resetPid();
  if (replaystage == 0) recordMove('R');
}

void turnAround() {
  setMotors(BASE_SPEED, BASE_SPEED);
  delay(150);
  readSensors();

  uint32_t start = millis();
  while (!centreActive() && (millis() - start) < UTURN_TIMEOUT_MS) {
    spinLeft();
    delay(1);
    readSensors();
  }

  stopMotors();
  resetPid();
  if (replaystage == 0) recordMove('B');
  pidStep();
}

// ===========================================================================
//  LEFT-HAND RULE  (same decision order as the maze sketches)
// ===========================================================================
void leftHand() {

  // CASE 1: both far sensors see the line -> crossing, T-junction or finish
  if (farLeftActive() && farRightActive()) {
    advancePastJunction();

    if (allFiveActive()) {
      done();
      return;
    }

    turnLeft();
    return;
  }

  // CASE 2: only the left far sensor -> left branch
  if (farLeftActive()) {
    advancePastJunction();
    turnLeft();
    return;
  }

  // CASE 3: only the right far sensor
  if (farRightActive()) {
    advanceShort();

    if (farLeftActive()) {
      // A left branch appeared while advancing -> it is a crossing
      advanceRemainder();

      if (farLeftActive() && farRightActive()) {
        done();
        return;
      }

      turnLeft();
      return;
    }

    advanceRemainder();

    if (!farLeftActive() && !centreActive() && !farRightActive()) {
      turnRight();
      return;
    }

    // Right branch + straight available: left-hand rule goes straight
    if (replaystage == 0) recordMove('S');
    pidStep();
    return;
  }

  // CASE 4: nothing on the line -> dead end
  if (activeCount == 0) {
    uint32_t start = millis();
    bool stillLost = true;

    while ((millis() - start) < DEAD_END_CONFIRM_MS) {
      readSensors();
      if (activeCount > 0) {
        stillLost = false;
        break;
      }
      delay(1);
    }

    if (stillLost) {
      turnAround();
      return;
    }
  }

  pidStep();
}

// ===========================================================================
//  FINISH
// ===========================================================================
void done() {
  stopMotors();
  replaystage = 1;

  if (pathLength < 99) path[pathLength++] = 'D';
  printPath();

  uint32_t start = millis();
  while ((millis() - start) < FINISH_BLINK_MS) {
    digitalWrite(LED_PIN, HIGH);
    delay(150);
    digitalWrite(LED_PIN, LOW);
    delay(150);
  }

  Serial.println(F("FINISHED - place the robot on the start line"));
  delay(REPLAY_WAIT_MS);
  replay();
}

// ===========================================================================
//  REPLAY
// ===========================================================================
void replay() {
  Serial.println(F("REPLAY"));
  softStart(BASE_SPEED);

  while (true) {
    readSensors();

    // Line completely lost -> dead end or gap.
    if (activeCount == 0) {
      // If the stored path expects a U-turn here, consume it.
      if (readLength < pathLength && path[readLength] == 'B') readLength++;
      turnAround();
      continue;
    }

    // Straight section: follow with PID until a junction shows up.
    if (!farLeftActive() && !farRightActive()) {
      pidStep();
      continue;
    }

    if (readLength >= pathLength) {
      stopMotors();
      endMotion();
    }

    char move = path[readLength];

    if (move == 'D') {
      setMotors(BASE_SPEED, BASE_SPEED);
      delay(100);
      stopMotors();
      endMotion();
    }

    if (move == 'B') {
      // A U-turn in the stored path happens where the line ends.
      turnAround();
    } else {
      advancePastJunction();
      if      (move == 'L') turnLeft();
      else if (move == 'R') turnRight();
      else                  pidStep();   // 'S'
    }

    readLength++;
  }
}

void endMotion() {
  while (true) {
    digitalWrite(LED_PIN, HIGH);
    delay(500);
    digitalWrite(LED_PIN, LOW);
    delay(200);
    digitalWrite(LED_PIN, LOW);
    delay(200);
    digitalWrite(LED_PIN, HIGH);
    delay(500);
  }
}

// ===========================================================================
//  BUTTONS
// ===========================================================================
bool pressed(uint8_t pin) {
  static uint32_t lastStartPress = 0;
  static uint32_t lastCalibPress = 0;

  uint32_t now = millis();
  uint32_t *lastPress = (pin == START_PIN) ? &lastStartPress : &lastCalibPress;

  if (digitalRead(pin) == LOW && (now - *lastPress) > 250) {
    delay(20);
    if (digitalRead(pin) == LOW) {
      *lastPress = now;
      stopMotors();                       // never keep driving while held
      while (digitalRead(pin) == LOW) delay(1);
      return true;
    }
  }
  return false;
}

void handleButtons() {
  if (pressed(CALIB_PIN)) {
    running = false;
    stopMotors();
    performCalibration();
  }

  if (pressed(START_PIN)) {
    if (!calibrationValid) {
      Serial.println(F("PRESS CALIBRATION FIRST - no valid calibration in EEPROM"));
      return;
    }

    running = !running;

    if (running) {
      replaystage = 0;
      pathLength = 0;
      readLength = 0;
      resetPid();
      Serial.println(F("RUNNING"));
    } else {
      Serial.println(F("STOPPED"));
    }

    stopMotors();
  }
}

// ===========================================================================
//  CALIBRATION
// ===========================================================================
void blinkLed(uint8_t times, uint16_t onMs, uint16_t offMs) {
  for (uint8_t i = 0; i < times; ++i) {
    digitalWrite(LED_PIN, HIGH);
    delay(onMs);
    digitalWrite(LED_PIN, LOW);
    delay(offMs);
  }
}

void performCalibration() {
  Serial.println(F("CALIBRATION STARTED - sweep all five sensors over BLACK and WHITE"));

  // Three quick blinks = calibration has started.
  blinkLed(3, 120, 120);

  for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
    calibration.minimum[i] = 1023;
    calibration.maximum[i] = 0;
  }

  uint32_t start = millis();
  uint32_t lastBlink = start;
  bool ledState = false;

  // Blink while sampling, same rhythm as the Neil v1 calibration.
  while ((millis() - start) < CALIBRATION_TIME_MS) {
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
      uint16_t value = analogRead(SENSOR_PINS[i]);
      if (value < calibration.minimum[i]) calibration.minimum[i] = value;
      if (value > calibration.maximum[i]) calibration.maximum[i] = value;
    }

    if ((millis() - lastBlink) >= 150) {
      lastBlink = millis();
      ledState = !ledState;
      digitalWrite(LED_PIN, ledState);
    }
  }

  digitalWrite(LED_PIN, LOW);

  bool valid = true;
  for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
    if (calibration.maximum[i] <= calibration.minimum[i] + 30) valid = false;
  }

  if (valid) {
    calibration.magic = EEPROM_MAGIC;
    EEPROM.put(0, calibration);
    calibrationValid = true;
    Serial.println(F("Calibration saved."));
    printCalibration();
    blinkLed(2, 600, 300);          // two long blinks = saved
  } else {
    Serial.println(F("Calibration FAILED - move every sensor across both surfaces."));
    blinkLed(10, 80, 80);           // rapid burst = failed
  }
}

void loadCalibration() {
  EEPROM.get(0, calibration);

  if (calibration.magic == EEPROM_MAGIC) {
    calibrationValid = true;
  } else {
    calibrationValid = false;
    for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
      calibration.minimum[i] = 0;
      calibration.maximum[i] = 1023;
    }
  }
}

void printCalibration() {
  if (!calibrationValid) {
    Serial.println(F("No calibration in EEPROM - press CALIBRATION."));
    return;
  }

  Serial.println(F("Calibration min / max:"));
  for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
    Serial.print(i);
    Serial.print(F(": "));
    Serial.print(calibration.minimum[i]);
    Serial.print(F(" / "));
    Serial.println(calibration.maximum[i]);
  }
}

void printIdleTelemetry() {
  if ((millis() - lastIdlePrint) < 300) return;
  lastIdlePrint = millis();

  readSensors();

  Serial.print(F("raw:"));
  for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
    Serial.print(' ');
    Serial.print(rawValue[i]);
  }

  Serial.print(F("   cal:"));
  for (uint8_t i = 0; i < SENSOR_COUNT; ++i) {
    Serial.print(' ');
    Serial.print(sensorValue[i]);
  }

  Serial.print(F("   pos="));
  Serial.print(linePosition, 2);
  Serial.print(F(" active="));
  Serial.println(activeCount);
}

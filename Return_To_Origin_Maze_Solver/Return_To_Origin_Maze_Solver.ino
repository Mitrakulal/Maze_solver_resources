/*
 * ============================================================================
 *  MAZE SOLVER - RETURN TO ORIGIN VARIANT
 * ============================================================================
 *  Copied from : Maze_solver_1\The_final_return_to_origin\
 *                The_final_return_to_origin.ino
 *  Category    : Maze solver with return-to-origin behavior
 *
 *  WHAT IT DOES
 *  - Same 5-sensor left-hand-rule maze solver with an HC-SR04 front
 *    obstacle check as the object-sensor version.
 *  - Records and shortens the forward path.
 *  - At the end patch it builds the return path (reverse + mirror L/R),
 *    U-turns, and follows it back toward the start.
 *  - Stops when all five sensors are off the line (start reached), then
 *    blinks the LED forever.
 *
 *  DIFFERENCES FROM THE OBJECT-SENSOR VERSION
 *  - Line polarity is inverted: base = 1, line = 0
 *    (intended for a black line on a white surface; swap both for
 *    white line on a black surface).
 *  - enableA = 9 and enableB = 10 (swapped relative to the previous file).
 *  - End-of-maze indication blinks the LED 13 times instead of waiting for
 *    the left sensor to clear.
 *  - returnToStart() ends when all five sensors read `base` (line ended),
 *    rather than after a fixed forward move.
 *  - The maze-solving algorithm is otherwise the same as the object-sensor
 *    version; this file is the dedicated "return to origin" variant.
 *
 *  HARDWARE
 *  - Line sensors (digital): leftFar A1, leftNear A2, center A3,
 *    rightNear A4, rightFar A5
 *  - HC-SR04: trig 11, echo 12
 *  - Motor driver: leftMotor1 3, leftMotor2 4, rightMotor1 6,
 *    rightMotor2 7, enableA 9, enableB 10
 *  - Status LED: 13
 *
 *  TUNING
 *  - blockDistance = 5 cm, leapTime = 200 ms, botspeed = 110.
 *  - base/line polarity as described above.
 *
 *  NOTES
 *  - path[50] / returnPath[50] writes are not bounds-checked.
 *  - For a more refined return-to-origin implementation (PD steering,
 *    soft start, sensor-gated junction handling), see the CLAUDE_MAZE
 *    versions in the original folders.
 * ============================================================================
 */
#define leftFarSensor     A1
#define leftNearSensor    A2
#define CenterSensor      A3
#define rightNearSensor   A4
#define rightFarSensor    A5

// Ultrasonic sensor pins
#define trigPin  11
#define echoPin  12
#define blockDistance 5  // cm — closer than this = obs+tacle

#define base 1    // For black line on white surface base =1 |   For white line on black suface base=0
#define line 0    //                                 line =0 |                                  line=1

int CenterReading;
int leftNearReading;
int leftFarReading;
int rightNearReading;
int rightFarReading;

int leftNudge;
int replaystage;
int rightNudge;

#define leapTime 200

#define leftMotor1  3                      
#define leftMotor2  4                       
#define rightMotor1 6                       
#define rightMotor2 7                       

#define enableA 9
#define enableB 10

#define botspeed 110

#define led 13

char path[50] = {};
int pathLength;
int readLength;
int loopCount = 0;  

char returnPath[50] = {};
int returnLength = 0;

void setup(){
  
  pinMode(leftNearSensor, INPUT);
  pinMode(leftFarSensor, INPUT);
  pinMode(CenterSensor, INPUT);
  pinMode(rightNearSensor, INPUT);
  pinMode(rightFarSensor, INPUT);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
    
  pinMode(leftMotor1, OUTPUT);
  pinMode(leftMotor2, OUTPUT);
  pinMode(rightMotor1, OUTPUT);
  pinMode(rightMotor2, OUTPUT);
  pinMode(enableA, OUTPUT);
  pinMode(enableB, OUTPUT);

  analogWrite(enableA, botspeed);
  analogWrite(enableB, botspeed);
  
  pinMode(led, OUTPUT);
  Serial.begin(115200);
  digitalWrite(led, LOW);
  delay(1000);
}


// ─── Ultrasonic ─────────────────────────────────────────

long getDistance(){
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  long duration = pulseIn(echoPin, HIGH, 10000);  // 10ms timeout (~170cm max, less jerk)
  if(duration == 0) return 999;
  return duration / 58;
}

bool isBlocked(){
  long dist = getDistance();
  return (dist > 0 && dist < blockDistance);
}


// ─── Main Loop ──────────────────────────────────────────

void loop(){
  
 readSensors();                                                                                     
 
 // Check ultrasonic every 10th loop cycle to keep line following smooth
 loopCount++;
 if(loopCount >= 10){
    loopCount = 0;
    if(isBlocked()){
      turnAround(1);  // obstacle: no forward nudge
      return;
    }
  }

 if(leftFarReading==base && rightFarReading==base && (leftNearReading==line || CenterReading==line || rightNearReading==line)){ 
    straight();                                                                                      
  }
  else{                                                                                              
    leftHand();                                                                                   
  }

}

void readSensors(){
  
  CenterReading      = digitalRead(CenterSensor);
  leftNearReading    = digitalRead(leftNearSensor);
  leftFarReading     = digitalRead(leftFarSensor);
  rightNearReading   = digitalRead(rightNearSensor);
  rightFarReading    = digitalRead(rightFarSensor);  
}


void leftHand(){

  if( leftFarReading==line && rightFarReading==line){
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(leapTime);
    readSensors();
    
    if(leftFarReading==line && rightFarReading==line){
      done();  
    }
    if(leftFarReading==base && rightFarReading==base){ 
      turnLeft();
    }
    
  }
  
  if(leftFarReading==line){
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(leapTime);
    readSensors();
      
      if(leftFarReading==base && rightFarReading==base){
        turnLeft();
      }
      else{
        done();
      }
  }
   
  if(rightFarReading==line){
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(30);
    readSensors();
    
    if(leftFarReading==line){
      delay(leapTime-30);
      readSensors();
      
      if(rightFarReading==line && leftFarReading==line){
        done();
      }
      else{
        turnLeft();
        return;
      }
    }
    delay(leapTime-30);
    readSensors();
    if(leftFarReading==base && CenterReading==base && rightFarReading==base){
      turnRight();
      return;
    }
    path[pathLength]='S';
    Serial.println("s");
    pathLength++;
    Serial.print("Path length: ");
    Serial.println(pathLength);
    if(path[pathLength-2]=='B'){
    Serial.println("shortening path");
    shortPath();
     }
    straight();
  }
  readSensors();
  if(leftFarReading==base && CenterReading==base && rightFarReading==base && leftNearReading==base && rightNearReading==base){
    turnAround(0);  // dead end: forward nudge first
  }

}

void done(){
  digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, LOW);
  replaystage=1;
  path[pathLength]='D';
  pathLength++;
  // Blink LED for 4 seconds, then proceed automatically
  for(int i = 0; i < 13; i++){
    digitalWrite(led, LOW);
    delay(150);
    digitalWrite(led, HIGH);
    delay(150);
  }
  printPath();
  buildReturnPath();
  turnAround(0);
  returnToStart();
}

void turnLeft(){
  
  while(digitalRead(CenterSensor)==line){
     digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, HIGH);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(2);
     digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, LOW);
    delay(1);
  }
    
  while(digitalRead(CenterSensor)==base){
    digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, HIGH);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(2);
    digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, LOW);
    delay(1);
  }
 
  if(replaystage==0){
    path[pathLength]='L';
    Serial.println("l");
    pathLength++;
    Serial.print("Path length: ");
    Serial.println(pathLength);
      if(path[pathLength-2]=='B'){
        Serial.println("shortening path");
        shortPath();
      }
  }
}

void turnRight(){

  while(digitalRead(CenterSensor)==line){
     digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, HIGH);
    delay(2);
     digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, LOW);
    delay(1);
  }
   while(digitalRead(CenterSensor)==base){
     digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, HIGH);
    delay(2);
     digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, LOW);
    delay(1);
  }
  
  if(replaystage==0){
  path[pathLength]='R';
  Serial.println("r");
  pathLength++;
  Serial.print("Path length: ");
  Serial.println(pathLength);
    if(path[pathLength-2]=='B'){
      Serial.println("shortening path");
      shortPath();
    }
  }
 
}

void straight(){
  if( digitalRead(rightNearSensor)==line){
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(1);
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, LOW);
    delay(5);
    return;
  }
  if(digitalRead(leftNearSensor)==line){
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(1);
    digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(5);
    return;
  }
  
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(4);
    digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, LOW);
    delay(1);
  
}

void turnAround(int fromObstacle){
    if(!fromObstacle){
      // Dead end: move forward to center at turn point
      digitalWrite(leftMotor1, HIGH);
      digitalWrite(leftMotor2, LOW);
      digitalWrite(rightMotor1, HIGH);
      digitalWrite(rightMotor2, LOW);
      delay(150);
    }
    // Phase 1: if on a line, spin off it first
    while(digitalRead(CenterSensor)==line){
      digitalWrite(leftMotor1, LOW);
      digitalWrite(leftMotor2, HIGH);
      digitalWrite(rightMotor1, HIGH);
      digitalWrite(rightMotor2, LOW);
      delay(2);
      digitalWrite(leftMotor1, LOW);
      digitalWrite(leftMotor2, LOW);
      digitalWrite(rightMotor1, LOW);
      digitalWrite(rightMotor2, LOW);
      delay(1);
    }
    // Phase 2: keep spinning until center sensor finds the line again
   while(digitalRead(CenterSensor)==base){
     digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, HIGH);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(2);
     digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, LOW);
    delay(1);
  }
  path[pathLength]='B';
  pathLength++;
  straight();
  Serial.println("b");
  Serial.print("Path length: ");
  Serial.println(pathLength);
}

void shortPath(){
 int shortDone=0;
  if(path[pathLength-3]=='L' && path[pathLength-1]=='R'){
    pathLength-=3;
    path[pathLength]='B';
    shortDone=1;
  }
   
  if(path[pathLength-3]=='L' && path[pathLength-1]=='S' && shortDone==0){
    pathLength-=3;
    path[pathLength]='R';
    shortDone=1;
  }
   
  if(path[pathLength-3]=='R' && path[pathLength-1]=='L' && shortDone==0){
    pathLength-=3;
    path[pathLength]='B';
    shortDone=1;
  }
  
   
  if(path[pathLength-3]=='S' && path[pathLength-1]=='L' && shortDone==0){
    pathLength-=3;
    path[pathLength]='R';
    shortDone=1;
  }
     
  if(path[pathLength-3]=='S' && path[pathLength-1]=='S' && shortDone==0){
    pathLength-=3;
    path[pathLength]='B';
    shortDone=1;
  }
    if(path[pathLength-3]=='L' && path[pathLength-1]=='L' && shortDone==0){
    pathLength-=3;
    path[pathLength]='S';
    shortDone=1;
  }
  
  path[pathLength+1]='D';
  path[pathLength+2]='D';
  pathLength++;
  Serial.print("Path length: ");
  Serial.println(pathLength);
  printPath();
}


void printPath(){
  Serial.println("+++++++++++++++++");
  int x = 0;
  while(x<=pathLength){
  Serial.println(path[x]);
  x++;
  }
  Serial.println("+++++++++++++++++");
}


void buildReturnPath(){
  returnLength = 0;
  // Reverse the path (excluding the 'D' at the end), mirror L↔R
  for(int i = pathLength - 2; i >= 0; i--){
    if(path[i] == 'L')      returnPath[returnLength] = 'R';
    else if(path[i] == 'R') returnPath[returnLength] = 'L';
    else                     returnPath[returnLength] = path[i]; // S stays S
    returnLength++;
  }
  Serial.println("Return path:");
  for(int i = 0; i < returnLength; i++){
    Serial.println(returnPath[i]);
  }
}


void returnToStart(){
  int retIdx = 0;
  while(retIdx < returnLength){
    readSensors();
    if(leftFarReading == base && rightFarReading == base){
      straight();  // line follow between junctions
    } else {
      // Junction detected — leap forward then execute move
      digitalWrite(leftMotor1, HIGH);
      digitalWrite(leftMotor2, LOW);
      digitalWrite(rightMotor1, HIGH);
      digitalWrite(rightMotor2, LOW);
      delay(leapTime);

      if(returnPath[retIdx] == 'L'){
        turnLeft();
      } else if(returnPath[retIdx] == 'R'){
        turnRight();
      } else {
        straight();  // S — go straight through
      }
      retIdx++;
    }
  }
  // Line follow after last turn until all sensors off (reached start)
  while(1){
    readSensors();
    if(leftFarReading==base && leftNearReading==base && CenterReading==base && rightNearReading==base && rightFarReading==base){
      // All sensors off — we've reached the start
      digitalWrite(leftMotor1, LOW);
      digitalWrite(leftMotor2, LOW);
      digitalWrite(rightMotor1, LOW);
      digitalWrite(rightMotor2, LOW);
      break;
    }
    straight();
  }
  endMotion();
}


void replay(){
  while(1){
    readSensors();
    if(leftFarReading==base && rightFarReading==base){
      straight();
    }
    else{
      if(path[readLength]=='D'){
        digitalWrite(leftMotor1, HIGH);
        digitalWrite(leftMotor2, LOW);
        digitalWrite(rightMotor1, HIGH);
        digitalWrite(rightMotor2, LOW);
        delay(100);
        digitalWrite(leftMotor1, LOW);
        digitalWrite(leftMotor2, LOW);
        digitalWrite(rightMotor1, LOW);
        digitalWrite(rightMotor2, LOW);
        endMotion();
      }
      if(path[readLength]=='L'){
        digitalWrite(leftMotor1, HIGH);
        digitalWrite(leftMotor2, LOW);
        digitalWrite(rightMotor1, HIGH);
        digitalWrite(rightMotor2, LOW);
        delay(leapTime);
        turnLeft();
      }
      if(path[readLength]=='R'){
        digitalWrite(leftMotor1, HIGH);
        digitalWrite(leftMotor2, LOW);
        digitalWrite(rightMotor1, HIGH);
        digitalWrite(rightMotor2, LOW);
        delay(leapTime);
        turnRight();
      }
      if(path[readLength]=='S'){
        digitalWrite(leftMotor1, HIGH);
        digitalWrite(leftMotor2, LOW);
        digitalWrite(rightMotor1, HIGH);
        digitalWrite(rightMotor2, LOW);
        delay(leapTime);
        straight();
      }
      
      readLength++;
    }
  }
}

void endMotion(){
  while(1){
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

/*
 * ============================================================================
 *  MAZE SOLVER WITH FRONT OBJECT SENSOR - HC-SR04 + Left-Hand Rule
 * ============================================================================
 *  Copied from : Maze_solver\Maze_solver.ino
 *  Category    : Maze solver with front object/obstacle sensor
 *
 *  WHAT IT DOES
 *  - Solves a line maze with five digital IR sensors using the left-hand rule.
 *  - Adds an HC-SR04 ultrasonic sensor (trig 11, echo 12) for obstacles.
 *  - Checks the ultrasonic every 10th loop; if an object is closer than
 *    5 cm, it performs a U-turn and carries on.
 *  - Records and shortens the forward path (L/R/S/B) while exploring.
 *  - At the end patch it builds the return path by reversing the shortened
 *    path and swapping L <-> R, U-turns, and follows it back to the start.
 *
 *  HARDWARE
 *  - Line sensors (digital): leftFar A1, leftNear A2, center A3,
 *    rightNear A4, rightFar A5
 *  - HC-SR04: trig 11, echo 12
 *  - Motor driver: leftMotor1 3, leftMotor2 4, rightMotor1 6,
 *    rightMotor2 7, enableA 10, enableB 9
 *  - Status LED: 13
 *
 *  TUNING
 *  - blockDistance = 5 cm : obstacle threshold.
 *  - leapTime = 200 ms   : forward creep into a junction before turning.
 *  - botspeed = 110      : PWM cruise speed.
 *  - base = 0, line = 1  : sensor polarity.
 *
 *  NOTES
 *  - This is the full original build: it has both the front object sensor
 *    and the return-to-origin feature.
 *  - `HOPE_final_maze.ino` in the original folder is an exact duplicate.
 *  - path[50] writes are not bounds-checked; very long mazes can overflow.
 *  - The obstacle U-turn is a blind spin until the center sensor finds the
 *    line again, so check it on a wide track.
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

#define base 0
#define line 1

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

#define enableA 10
#define enableB 9

#define botspeed 110

#define led 13

char path[50] = {};
int pathLength;
int readLength;
int loopCount = 0;  // counter to check ultrasonic every N cycles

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
 while(digitalRead(leftFarSensor)==line){
   digitalWrite(led, LOW);
   delay(150);
   digitalWrite(led, HIGH);
   delay(150);
 }
 delay(4000);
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
  // All return moves done — drive forward briefly then stop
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

/*
 * ============================================================================
 *  SIMPLE MAZE SOLVER - 5-Sensor Left-Hand Rule + Path Replay
 * ============================================================================
 *  Copied from : sketch_feb16a\sketch_feb16a.ino
 *  Category    : Simple working maze solver (no object sensor, no return)
 *
 *  WHAT IT DOES
 *  - Follows a line maze with five digital IR sensors (A1..A5).
 *  - Uses the left-hand rule: at a junction it tries the left branch first.
 *  - Records each junction move as L (left), R (right), S (straight) or
 *    B (turn around) in path[].
 *  - Shortens the path while exploring:
 *      L + B + R -> B,  L + B + S -> R,  R + B + L -> B,
 *      S + B + L -> R,  S + B + S -> B,  L + B + L -> S,  R + B + R -> S
 *  - When the end patch is reached (all five sensors on the line), it stops,
 *    blinks the LED, waits 10 seconds, then replays the shortened path.
 *
 *  HARDWARE
 *  - Line sensors (digital): leftFar A1, leftNear A2, center A3,
 *    rightNear A4, rightFar A5
 *  - Motor driver: leftMotor1 3, leftMotor2 4, rightMotor1 6,
 *    rightMotor2 7, enableA 9, enableB 10
 *  - Status LED: 13
 *  - No HC-SR04 ultrasonic sensor in this version.
 *
 *  TUNING
 *  - leapTime = 250 ms : forward creep into a junction before turning.
 *  - botspeed = 100    : PWM cruise speed (setup).
 *  - base = 0, line = 1: sensor polarity. Swap both if your sensor board
 *                        reports the line as 0 instead of 1.
 *
 *  NOTES
 *  - This is the simplest version in the collection: it records and replays
 *    a route, but does not return to the starting point.
 *  - delay()-based movement means behavior changes with battery voltage,
 *    surface grip and sensor height; re-tune leapTime on the real track.
 *  - Path storage is a fixed char path[100] with a 99-entry guard.
 * ============================================================================
 */
#define leftFarSensor     A1
#define leftNearSensor    A2
#define CenterSensor      A3
#define rightNearSensor   A4
#define rightFarSensor    A5

#define base  0  //0
#define line   1 //1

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

#define led 13



char path[100] = {};
int pathLength = 0;
int readLength = 0;

void setup(){
  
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


void loop(){
  
  readSensors();                                                                                     
 
  if(leftFarReading==base && rightFarReading==base && (leftNearReading==line || CenterReading==line || rightNearReading==line)){ 
    straight();                                                                                      
  }
  else{                                                                                              
    leftHand();                                                                                   
  }
}

void readSensors(){

  CenterReading    = digitalRead(CenterSensor);    
  leftNearReading  = digitalRead(leftNearSensor);  
  leftFarReading   = digitalRead(leftFarSensor);  
  rightNearReading = digitalRead(rightNearSensor); 
  rightFarReading  = digitalRead(rightFarSensor);  
}


void leftHand(){
  
  if(leftFarReading==line && rightFarReading==line){
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(leapTime);
    readSensors();
    
    if(leftFarReading==line && rightFarReading==line &&
   leftNearReading==line && rightNearReading==line &&
   CenterReading==line){
    done();
    return ;
}
    if(leftFarReading==base && rightFarReading==base){ 
      turnLeft();
      return;
    }
  }
  
  if(leftFarReading==line){
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(leapTime);
    readSensors();
    
    turnLeft();
    return;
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
        return;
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
    
    if(pathLength < 99){
      path[pathLength] = 'S';
      pathLength++;
      if(pathLength >= 2 && path[pathLength-2]=='B'){
        shortPath();
      }
    }
    straight();
    return;
  }
  
  readSensors();
  if(leftFarReading==base && CenterReading==base && rightFarReading==base && leftNearReading==base && rightNearReading==base){
    turnAround();
  }
}

void done(){
  digitalWrite(leftMotor1, LOW);
  digitalWrite(leftMotor2, LOW);
  digitalWrite(rightMotor1, LOW);
  digitalWrite(rightMotor2, LOW);
  
  replaystage = 1;
  
  if(pathLength < 99){
    path[pathLength] = 'D';
    pathLength++;
  }
  
  while(digitalRead(leftFarSensor)==line){
    digitalWrite(led, LOW);
    delay(150);
    digitalWrite(led, HIGH);
    delay(150);
  }
  delay(10000);
  replay();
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
    if(pathLength < 99){
      path[pathLength] = 'L';
      pathLength++;
      if(pathLength >= 2 && path[pathLength-2]=='B'){
        shortPath();
      }
    }
  }
}

void straight(){

  int baseSpeed = 110;
  int slowSpeed = 70;

  readSensors();

  if(rightNearReading == line){
    analogWrite(enableA, baseSpeed);
    analogWrite(enableB, slowSpeed);
  }
  else if(leftNearReading == line){
    analogWrite(enableA, slowSpeed);
    analogWrite(enableB, baseSpeed);
  }
  else{
    analogWrite(enableA, baseSpeed);
    analogWrite(enableB, baseSpeed);
  }

  digitalWrite(leftMotor1, HIGH);
  digitalWrite(leftMotor2, LOW);
  digitalWrite(rightMotor1, HIGH);
  digitalWrite(rightMotor2, LOW);

  delay(5);
}



void turnAround(){
  digitalWrite(leftMotor1, HIGH);
  digitalWrite(leftMotor2, LOW);
  digitalWrite(rightMotor1, HIGH);
  digitalWrite(rightMotor2, LOW);
  delay(150);
  
  while(digitalRead(CenterSensor)==base){
    digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, HIGH);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    // delay(2);
    // digitalWrite(leftMotor1, LOW);
    // digitalWrite(leftMotor2, LOW);
    // digitalWrite(rightMotor1, LOW);
    // digitalWrite(rightMotor2, LOW);
    // delay(1);
  }
  
  if(pathLength < 99){
    path[pathLength] = 'B';
    pathLength++;
  }
  straight();
}

void shortPath(){
  int shortDone = 0;
  
  if(pathLength < 3) return;
  
  if(path[pathLength-3]=='L' && path[pathLength-1]=='R'){
    pathLength -= 3;
    path[pathLength] = 'B';
    shortDone = 1;
  }
   
  if(path[pathLength-3]=='L' && path[pathLength-1]=='S' && shortDone==0){
    pathLength -= 3;
    path[pathLength] = 'R';
    shortDone = 1;
  }
   
  if(path[pathLength-3]=='R' && path[pathLength-1]=='L' && shortDone==0){
    pathLength -= 3;
    path[pathLength] = 'B';
    shortDone = 1;
  }
   
  if(path[pathLength-3]=='S' && path[pathLength-1]=='L' && shortDone==0){
    pathLength -= 3;
    path[pathLength] = 'R';
    shortDone = 1;
  }
     
  if(path[pathLength-3]=='S' && path[pathLength-1]=='S' && shortDone==0){
    pathLength -= 3;
    path[pathLength] = 'B';
    shortDone = 1;
  }
  
  if(path[pathLength-3]=='L' && path[pathLength-1]=='L' && shortDone==0){
    pathLength -= 3;
    path[pathLength] = 'S';
    shortDone = 1;
  }
  
  if(path[pathLength-3]=='R' && path[pathLength-1]=='R' && shortDone==0){
    pathLength -= 3;
    path[pathLength] = 'S';
    shortDone = 1;
  }
  
  pathLength++;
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


void replay(){
  while(true){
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
  while(true){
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
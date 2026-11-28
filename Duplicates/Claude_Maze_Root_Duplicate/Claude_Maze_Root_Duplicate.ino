/*
 * ============================================================================
 *  DUPLICATE - ROOT claude_maze.cpp (SAME AS Return_To_Origin_No_Sensor)
 * ============================================================================
 *  Copied from : claude_maze.cpp (repository root)
 *  Category    : Duplicate archive
 *
 *  IMPORTANT
 *  - This is the same code as CLAUDE_MAZE\Return_to_start\Return_to_start.ino,
 *    which is already included as Return_To_Origin_No_Sensor_Maze_Solver.
 *    Only line endings differ between the two original files.
 *  - The .cpp copy was renamed to .ino so the Arduino IDE can open it.
 *  - Kept for completeness / history; use the main
 *    Return_To_Origin_No_Sensor_Maze_Solver sketch unless you need this copy.
 *
 *  BEHAVIOR (same as Return_To_Origin_No_Sensor_Maze_Solver)
 *  - Five digital IR sensors, left-hand rule, path shortening, U-turn,
 *    return path (reverse + swap L/R), stops when the line ends.
 *  - No HC-SR04 object sensor.
 *  - Pins: line sensors A1..A5, motors 3/4 and 6/7,
 *    enableA 9, enableB 10, LED 13.
 * ============================================================================
 */
#define leftFarSensor     A1
#define leftNearSensor    A2
#define CenterSensor      A3
#define rightNearSensor   A4
#define rightFarSensor    A5

#define base 0
#define line 1

int CenterReading;
int leftNearReading;
int leftFarReading;
int rightNearReading;
int rightFarReading;

int replaystage = 0;

#define leapTime 200

#define leftMotor1  3                      
#define leftMotor2  4                       
#define rightMotor1 6                       
#define rightMotor2 7                       

#define enableA   9
#define enableB    10

#define botspeed 100

#define led 13

char path[50] = {};
int pathLength = 0;
int readLength = 0;

// Return path storage
char returnPath[50] = {};
int returnLength = 0;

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
  Serial.begin(115200);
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
  
  CenterReading      = digitalRead(CenterSensor);
  leftNearReading    = digitalRead(leftNearSensor);
  leftFarReading     = digitalRead(leftFarSensor);
  rightNearReading   = digitalRead(rightNearSensor);
  rightFarReading    = digitalRead(rightFarSensor);  
}


void leftHand(){
  
  // CASE 1: Both far sensors — T/cross/end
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
      return;                     // FIX: was missing
    }
    // T-junction: prefer left (left-hand rule)
    turnLeft();
    return;                       // FIX: was missing
  }
  
  // CASE 2: Only left — left turn available
  if(leftFarReading==line){
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(leapTime);
    readSensors();
    
    // FIX: check all 5 sensors for end detection (was too eager)
    if(leftFarReading==line && rightFarReading==line &&
       leftNearReading==line && rightNearReading==line &&
       CenterReading==line){
      done();
      return;
    }
    turnLeft();
    return;                       // FIX: was missing
  }
   
  // CASE 3: Only right — could be cross or right-only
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
    
    // Right + straight available — go straight (left-hand rule)
    if(pathLength < 49){          // FIX: bounds check
      path[pathLength]='S';
      pathLength++;
      if(pathLength >= 3 && path[pathLength-2]=='B'){   // FIX: bounds check
        shortPath();
      }
    }
    straight();
    return;                       // FIX: was missing, prevented fall-through to CASE 4
  }
  
  // CASE 4: Dead end — all sensors off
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
  
  if(pathLength < 49){
    path[pathLength] = 'D';
    pathLength++;
  }
  
  // Blink to indicate maze solved
  while(digitalRead(leftFarSensor)==line){
    digitalWrite(led, LOW);
    delay(150);
    digitalWrite(led, HIGH);
    delay(150);
  }
  
  // Print the optimized forward path
  Serial.println("=== FORWARD PATH ===");
  printPath();
  
  // Build return path (reverse + mirror L<->R)
  buildReturnPath();
  
  Serial.println("=== RETURN PATH ===");
  for(int i = 0; i < returnLength; i++){
    Serial.print(returnPath[i]);
    Serial.print(" ");
  }
  Serial.println();
  
  // Wait 3 seconds at the end
  delay(3000);
  
  // U-turn to face back toward start
  doUTurn();
  
  // Follow return path back to start
  returnToStart();
}


// ─── Build return path: reverse the optimized path and mirror L<->R ───

void buildReturnPath(){
  returnLength = 0;
  
  // pathLength includes 'D' at the end
  // Actual junction moves are at indices 0 to pathLength-2
  for(int i = pathLength - 2; i >= 0; i--){
    char move = path[i];
    if(move == 'L')       returnPath[returnLength] = 'R';
    else if(move == 'R')  returnPath[returnLength] = 'L';
    else                  returnPath[returnLength] = move;  // 'S' stays 'S'
    returnLength++;
  }
}


// ─── U-turn at maze end (180° spin, no path recording) ───

void doUTurn(){
  // Move forward slightly to clear the end patch
  digitalWrite(leftMotor1, HIGH);
  digitalWrite(leftMotor2, LOW);
  digitalWrite(rightMotor1, HIGH);
  digitalWrite(rightMotor2, LOW);
  delay(200);
  
  // If center is still on line (thick end patch), spin off it first
  while(digitalRead(CenterSensor) == line){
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
  
  // Spin left until finding the return line (~180°)
  while(digitalRead(CenterSensor) == base){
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
}


// ─── Follow return path back to start ───

void returnToStart(){
  int retIdx = 0;
  
  while(true){
    readSensors();
    
    // No junction — follow line
    if(leftFarReading == base && rightFarReading == base){
      if(leftNearReading == line || CenterReading == line || rightNearReading == line){
        straight();
      } else {
        // All sensors off — we've reached the start (line ended)
        digitalWrite(leftMotor1, LOW);
        digitalWrite(leftMotor2, LOW);
        digitalWrite(rightMotor1, LOW);
        digitalWrite(rightMotor2, LOW);
        Serial.println("Reached start!");
        endMotion();
        return;
      }
      continue;
    }
    
    // Junction detected — execute next return move
    if(retIdx >= returnLength){
      // All moves exhausted, stop here
      digitalWrite(leftMotor1, LOW);
      digitalWrite(leftMotor2, LOW);
      digitalWrite(rightMotor1, LOW);
      digitalWrite(rightMotor2, LOW);
      Serial.println("Return complete!");
      endMotion();
      return;
    }
    
    char move = returnPath[retIdx];
    
    // Move past junction
    digitalWrite(leftMotor1, HIGH);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, HIGH);
    digitalWrite(rightMotor2, LOW);
    delay(leapTime);
    
    if(move == 'L') turnLeft();
    else if(move == 'R') turnRight();
    else if(move == 'S') straight();
    
    Serial.print("Return move ");
    Serial.print(retIdx);
    Serial.print(": ");
    Serial.println(move);
    
    retIdx++;
  }
}


// ─── Core turns (same motor pattern as original) ───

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
    if(pathLength < 49){                                 // FIX: bounds check
      path[pathLength]='L';
      pathLength++;
      if(pathLength >= 3 && path[pathLength-2]=='B'){    // FIX: bounds check
        shortPath();
      }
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
    if(pathLength < 49){                                 // FIX: bounds check
      path[pathLength]='R';
      pathLength++;
      if(pathLength >= 3 && path[pathLength-2]=='B'){    // FIX: bounds check
        shortPath();
      }
    }
  }
}


// ─── Straight with correction (same as original) ───

void straight(){
  if(digitalRead(rightNearSensor)==line){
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


// ─── U-turn at dead end (same as original) ───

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
    delay(2);
    digitalWrite(leftMotor1, LOW);
    digitalWrite(leftMotor2, LOW);
    digitalWrite(rightMotor1, LOW);
    digitalWrite(rightMotor2, LOW);
    delay(1);
  }
  
  if(pathLength < 49){             // FIX: bounds check
    path[pathLength]='B';
    pathLength++;
  }
  straight();
}


// ─── Path shortening ───

void shortPath(){
  if(pathLength < 3) return;       // FIX: bounds check
  
  int shortDone = 0;
  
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
  
  // FIX: removed spurious path[pathLength+1]='D'; path[pathLength+2]='D';
  //      that was overwriting valid future path slots
  
  pathLength++;
  printPath();
}


void printPath(){
  Serial.println("+++++++++++++++++");
  int x = 0;                      // FIX: was uninitialized
  while(x < pathLength){          // FIX: was <= (one past end)
    Serial.println(path[x]);
    x++;
  }
  Serial.println("+++++++++++++++++");
}


// ─── End blink (signals bot has stopped) ───

void endMotion(){
  while(true){                     // FIX: was recursive (stack overflow)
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

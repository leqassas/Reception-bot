#include "Wire.h"
#include <MPU6050_light.h>
#include <SoftwareSerial.h> 

// --- Bluetooth Setup ---
SoftwareSerial mySerial(11, 12); // RX, TX

// --- Line Sensor Pins ---
#define S_CENTER_LPIN 4
#define S_CENTER_CPIN 7
#define S_CENTER_RPIN 8
#define S_RIGHT_LPIN 2
#define S_RIGHT_CPIN A6
#define S_RIGHT_RPIN A7
#define S_LEFT_LPIN A0
#define S_LEFT_CPIN A1
#define S_LEFT_RPIN A2

// --- Motor Pins ---
#define M1_PWMR_PIN 5
#define M1_PWML_PIN 6
#define M2_PWMR_PIN 9
#define M2_PWML_PIN 10

#define ULTRA_INT 3
// --- Speeds & Thresholds ---
#define TURN_ADJUST 15
const int BASE_SPEED = 120;
const int SOFT_SPEED = 110;
const int TURN_SPEED = 75;
const int SEARCH_SPEED = 90;
const int ANALOG_BLACK_THRESHOLD = 512;
const int turning_angle = 135;

// --- Sequence Variables ---
int TARGET_POSITION = 0; 
const int START_MARKER_MIN_ACTIVE = 8;
const int DESTINATION_MIN_ACTIVE = 9;
const unsigned long IGNORE_BRANCH_PUSH_MS = 120;
const unsigned long TURN_ENTRY_PUSH_MS = 120;
const unsigned long TURN_TIMEOUT_MS = 1500;
const unsigned long PRINT_INTERVAL_MS = 120;

int lastDirection = 0;
int rawA6 = 0, rawA7 = 0;
unsigned long lastPrintTime = 0;

bool sequenceStarted = false;
bool startMarkerReleased = false;
bool destinationReached = false;
bool branchLatched = false;
int leftBranchesPassed = 0;

// --- MPU6050 & PID Variables ---
MPU6050 mpu(Wire);
float filteredZ = 0;
const float alpha = 0.7;
float offsetAngleZ = 0; 
float currentZ = 0;
float targetAngle = 0;       
float angleTolerance = 2.0;  
float Kp = 10.0;             
float Ki = 0.20;             
float errorIntegral = 0;
int minSpeed = 75;           
int maxSpeed = 130;          

int flag = 0; // 0 = first run, 1 = returning run requiring 180 turn

// --- Extended State Machine ---
enum RobotPhase {
  WAIT_FOR_COMMAND,     
  WAIT_FOR_START,
  LEAVE_START_PAD,
  FOLLOW_MAIN_PATH,
  FOLLOW_BRANCH_TO_DESTINATION,
  SERVE_TABLE,          
  ROTATE_RETURN,        
  FIND_LINE_RETURN,     
  FOLLOW_BRANCH_BACK,   
  FOLLOW_RETURN_PATH,
  ROTATE_AT_END,        // Spin 180 degrees upon receiving new command
  STOPPED
};

// Start by waiting for a command
RobotPhase phase = WAIT_FOR_COMMAND;

void STOP(){

stopMotors();

}
void setup() {
  Serial.begin(115200);
  mySerial.begin(9600); 
  attachInterrupt(digitalPinToInterrupt(ULTRA_INT), STOP, LOW);
  // Line Sensor Pins
  pinMode(S_CENTER_LPIN, INPUT); pinMode(S_CENTER_CPIN, INPUT); pinMode(S_CENTER_RPIN, INPUT);
  pinMode(S_RIGHT_LPIN, INPUT);  pinMode(S_LEFT_LPIN, INPUT);   pinMode(S_LEFT_CPIN, INPUT);
  pinMode(S_LEFT_RPIN, INPUT);

  // Motor Pins
  pinMode(M1_PWMR_PIN, OUTPUT); pinMode(M1_PWML_PIN, OUTPUT);
  pinMode(M2_PWMR_PIN, OUTPUT); pinMode(M2_PWML_PIN, OUTPUT);

  stopMotors();

  // MPU Setup
  Serial.println("Initializing MPU6050...");
  Wire.begin();
  byte status = mpu.begin();
  while(status != 0) { 
    Serial.println("MPU Connection Failed!"); 
    delay(1000); 
  }

  Serial.println("Calibrating IMU... DO NOT MOVE ROBOT");
  delay(1000);
  mpu.calcOffsets(true, true); 
  tareAngles(); 
  Serial.println("Ready. Waiting for Table Command ('2', '3', or '4')...");
}

void loop() {
  bool s[9];
  int activeCount = 0;

  readAllSensors(s);
  int error = getLineError(s, activeCount);
  
  mpu.update(); 
  float rawZ = mpu.getAngleZ();
  filteredZ = (alpha * rawZ) + ((1.0 - alpha) * filteredZ);
  currentZ = filteredZ - offsetAngleZ;

  if (phase == WAIT_FOR_COMMAND) {
    stopMotors();
    if (mySerial.available()) {
      char cmd = mySerial.read();
      if (cmd == '2' || cmd == '3' || cmd == '4') {
        TARGET_POSITION = cmd - '0';
        while(mySerial.available() > 0) mySerial.read();
        
        Serial.print("TARGET SET TO TABLE: "); Serial.println(TARGET_POSITION);

        if (flag == 0) {
          // First time starting: Wait to be placed on start pad
          phase = WAIT_FOR_START;
          Serial.println("WAITING FOR START PAD...");
        } else {
          // Returning mission: Already on pad, execute 180 turn first
          targetAngle = currentZ + 180.0;
          errorIntegral = 0;
          phase = ROTATE_AT_END;
          flag = 0; // Reset flag
          Serial.println("ROTATING 180 DEGREES TO START MISSION...");
        }
      }
    }
    return;
  }

  if (phase == WAIT_FOR_START) {
    if (activeCount >= START_MARKER_MIN_ACTIVE) {
      sequenceStarted = true;
      phase = LEAVE_START_PAD;
      Serial.println("START PAD DETECTED -> GOING TO TABLE");
    }
    stopMotors();
    return;
  }

  if (phase == LEAVE_START_PAD) {
    if (activeCount >= START_MARKER_MIN_ACTIVE) {
      moveForward(BASE_SPEED);
      return;
    }
    startMarkerReleased = true;
    phase = FOLLOW_MAIN_PATH;
    Serial.println("START PAD CLEARED -> FOLLOW MAIN PATH");
  }

  if (phase == FOLLOW_MAIN_PATH) {
    bool leftBranchNow = isLeftBranch(s);
    if ((TARGET_POSITION == 2) || (TARGET_POSITION == 3) || (TARGET_POSITION == 4)) {
      if (leftBranchNow && !branchLatched) {
        branchLatched = true;
        leftBranchesPassed++;
        
        bool needThisBranch = (TARGET_POSITION == 2 && leftBranchesPassed == 1) ||
                              (TARGET_POSITION == 3 && leftBranchesPassed == 2) ||
                              (TARGET_POSITION == 4 && leftBranchesPassed == 3);
        if (needThisBranch) {
          completeLeftTurnToNewLine();
          phase = FOLLOW_BRANCH_TO_DESTINATION;
          return;
        }
        Serial.print("IGNORING LEFT BRANCH #"); Serial.println(leftBranchesPassed);
        moveForward(BASE_SPEED);
        delay(IGNORE_BRANCH_PUSH_MS);
        return;
      }
      if (!leftBranchNow) branchLatched = false;
      followLineByError(error);
      return;
    }
  }

  if (phase == FOLLOW_BRANCH_TO_DESTINATION) {
    if (isAllHighPad(activeCount)) {
      phase = SERVE_TABLE;
      stopMotors();
      Serial.println("TABLE REACHED -> WAITING FOR BLUETOOTH 'R'");
      return;
    }
    followLineByError(error);
    return;
  }
  
  if (phase == SERVE_TABLE) {
    stopMotors();
    if (mySerial.available()) {
      char cmd = mySerial.read();
      if (cmd == 'R' || cmd == 'r') {
        while(mySerial.available() > 0) mySerial.read();
        targetAngle = currentZ + turning_angle; // Rotate to face back
        errorIntegral = 0;
        phase = ROTATE_RETURN;
        Serial.print("COMMAND 'R' RECEIVED -> EXECUTING "); Serial.print(turning_angle); Serial.println(" DEGREE TURN");
      }
    }
    return;
  }

  if (phase == ROTATE_RETURN) {
    bool turnComplete = PID_Rotate_Step(currentZ);
    if (turnComplete) {
      phase = FIND_LINE_RETURN;
      Serial.println("TURN COMPLETE -> FINDING LINE");
    }
    return;
  }

  if (phase == FIND_LINE_RETURN) {
    moveForward(BASE_SPEED);
    if (activeCount >= 2) {
      branchLatched = true; // Pre-latch to prevent immediate false turns
      phase = FOLLOW_BRANCH_BACK;
      Serial.println("LINE FOUND -> FOLLOWING BRANCH BACK TO MAIN");
    }
    return;
  }

  if (phase == FOLLOW_BRANCH_BACK) {
    bool intersectionDetected = (s[6] || s[7] || s[8]) && (s[3] || s[4] || s[5]);
    if (intersectionDetected && !branchLatched) {
      branchLatched = true;
      Serial.println("MAIN LINE INTERSECTION DETECTED -> TURNING RIGHT TO HEAD HOME");
      completeRightTurnToNewLine();
      phase = FOLLOW_RETURN_PATH;
      return;
    }
    
    if (!intersectionDetected) branchLatched = false;
    followLineByError(error);
    return;
  }

  if (phase == FOLLOW_RETURN_PATH) {
    if (isAllHighPad(activeCount)) {
      // Reached start pad: Stop and wait for the NEXT command
      stopMotors();
      Serial.println("RETURNED TO START PAD! WAITING FOR NEXT COMMAND...");
      
      leftBranchesPassed = 0;
      branchLatched = false;
      sequenceStarted = false;
      startMarkerReleased = false;
      
      phase = WAIT_FOR_COMMAND;
      flag = 1; // Signal that the NEXT start needs a 180 turn first
      return;
    }

    bool rightBranchNow = isRightBranch(s);
    if (rightBranchNow && !branchLatched) {
      branchLatched = true;
      Serial.println("IGNORING RIGHT BRANCH ON RETURN");
      moveForward(BASE_SPEED);
      delay(IGNORE_BRANCH_PUSH_MS);
      return;
    }
    if (!rightBranchNow) branchLatched = false;

    followLineByError(error);
    return;
  }

  // --- Spin 180 degrees at the start of a returning mission ---
    if (phase == ROTATE_AT_END) {
    bool turnComplete = PID_Rotate_Step(currentZ);
      if (turnComplete) {
      Serial.println("RESET TURN COMPLETE -> ZEROING IMU AND DEPARTING!");
      
      // Zero the IMU so this physical orientation becomes exactly 0.0 degrees
      tareAngles(); 
      
      // --- NEW: Push forward a little bit to reach Table 2's intersection ---
      moveBackward(BASE_SPEED);
      delay(2000); // TUNE THIS: Increase if it needs to drive further, decrease if it goes too far.
      
      // Push straight into LEAVE_START_PAD to continue the line following process.
      sequenceStarted = true;
      phase = LEAVE_START_PAD;
    }
    return;
  }

  if (phase == STOPPED) {
    stopMotors();
    return;
  }
}

// --- PID Rotation Logic ---
bool PID_Rotate_Step(float currentAngle) {
  float pidError = targetAngle - currentAngle;
  if (abs(pidError) <= angleTolerance) {
    stopMotors();
    errorIntegral = 0; 
    return true;
  }

  if (abs(pidError) < 15) errorIntegral += pidError;
  else errorIntegral = 0; 

  errorIntegral = constrain(errorIntegral, -500, 500);
  float controlSignal = (Kp * pidError) + (Ki * errorIntegral);
  int speed = abs(controlSignal);

  if(speed < minSpeed) speed = minSpeed;
  if(speed > maxSpeed) speed = maxSpeed;

  if (controlSignal > 0) {
    analogWrite(M1_PWMR_PIN, 0); analogWrite(M1_PWML_PIN, speed); 
    analogWrite(M2_PWMR_PIN, 0); analogWrite(M2_PWML_PIN, speed); 
  } else {
    analogWrite(M1_PWMR_PIN, speed); analogWrite(M1_PWML_PIN, 0); 
    analogWrite(M2_PWMR_PIN, speed); analogWrite(M2_PWML_PIN, 0); 
  }
  return false;
}

// --- Line Follower Sensor and Logic Functions ---
void readAllSensors(bool s[9]) {
  s[0] = (digitalRead(S_LEFT_CPIN)   == HIGH) ? HIGH : LOW;
  s[1] = (digitalRead(S_LEFT_LPIN)   == HIGH) ? HIGH : LOW;
  s[2] = (digitalRead(S_LEFT_RPIN)   == HIGH) ? HIGH : LOW;
  s[3] = (digitalRead(S_CENTER_LPIN) == HIGH) ? HIGH : LOW;
  s[4] = (digitalRead(S_CENTER_CPIN) == HIGH) ? HIGH : LOW;
  s[5] = (digitalRead(S_CENTER_RPIN) == HIGH) ? HIGH : LOW;
  s[6] = (digitalRead(S_RIGHT_LPIN)  == HIGH) ? HIGH : LOW;
  rawA7 = analogRead(S_RIGHT_RPIN);
  rawA6 = analogRead(S_RIGHT_CPIN);
  s[7] = (rawA7 > ANALOG_BLACK_THRESHOLD) ? HIGH : LOW;
  s[8] = (rawA6 > ANALOG_BLACK_THRESHOLD) ? HIGH : LOW;
}

int getLineError(bool s[9], int &activeCount) {
  const int weights[9] = {-40, -30, -20, -10, 0, 10, 20, 30, 40};
  long weightedSum = 0;
  activeCount = 0;
  for (int i = 0; i < 9; i++) {
    if (s[i]) {
      weightedSum += weights[i];
      activeCount++;
    }
  }
  if (activeCount == 0) return 999;
  return weightedSum / activeCount;
}

bool isAllHighPad(int activeCount) {
  return activeCount >= DESTINATION_MIN_ACTIVE;
}

bool isRightBranch(bool s[9]) {
  bool leftSide = s[0] || s[1] || s[2];
  bool centerLocked = s[3] || s[4] || s[5];
  bool farRightClear =  !s[7] && !s[8];
  return leftSide && centerLocked && farRightClear;
}

bool isLeftBranch(bool s[9]) {
  bool rightSide = s[7] || s[8];
  bool centerLocked = s[3] || s[4] || s[5];
  bool farLeftClear = !s[0] && !s[1] && !s[2];
  return rightSide && centerLocked && farLeftClear;
}

void followLineByError(int error) {
  if (error == 999) {
    if (lastDirection < 0) turnLeft(SEARCH_SPEED);
    else if (lastDirection > 0) turnRight(SEARCH_SPEED);
    else stopMotors();
    return;
  }
  if (error < 0) lastDirection = -1;
  else if (error > 0) lastDirection = 1;

  if ((error >= -10) && (error <= 10)) moveForward(BASE_SPEED);
  else if (error < -10) turnLeft(TURN_SPEED);
  else if (error > 10) turnRight(TURN_SPEED);
  else moveForward(BASE_SPEED);
}

bool completeRightTurnToNewLine() {
  bool s[9];
  unsigned long t0 = millis();
  moveForward(BASE_SPEED);
  delay(TURN_ENTRY_PUSH_MS);
  while (millis() - t0 < TURN_TIMEOUT_MS) {
    turnRight(TURN_SPEED);
    readAllSensors(s);
    if (s[3] || s[4] || s[5] || s[6]) return true; 
  }
  return false;
}

bool completeLeftTurnToNewLine() {
  bool s[9];
  unsigned long t0 = millis();
  moveForward(BASE_SPEED);
  delay(TURN_ENTRY_PUSH_MS);
  while (millis() - t0 < TURN_TIMEOUT_MS) {
    turnLeft(TURN_SPEED);
    readAllSensors(s);
    if (s[3] || s[4] || s[5] || s[6]) return true;
  }
  return false;
}

void stopMotors() {
  analogWrite(M1_PWMR_PIN, 0); analogWrite(M1_PWML_PIN, 0);
  analogWrite(M2_PWMR_PIN, 0); analogWrite(M2_PWML_PIN, 0);
}

void moveForward(int speed) {
  analogWrite(M1_PWMR_PIN, speed); analogWrite(M1_PWML_PIN, 0);
  analogWrite(M2_PWMR_PIN, 0); analogWrite(M2_PWML_PIN, speed);
}
void moveBackward(int speed) {
  analogWrite(M1_PWMR_PIN, 0); analogWrite(M1_PWML_PIN, speed);
  analogWrite(M2_PWMR_PIN, speed); analogWrite(M2_PWML_PIN, 0);
}
void turnRight(int speed) {
  analogWrite(M1_PWMR_PIN, 0); analogWrite(M1_PWML_PIN, speed + TURN_ADJUST);
  analogWrite(M2_PWMR_PIN, 0); analogWrite(M2_PWML_PIN, speed + TURN_ADJUST);
}

void turnLeft(int speed) {
  analogWrite(M1_PWMR_PIN, speed + TURN_ADJUST); analogWrite(M1_PWML_PIN, 0);
  analogWrite(M2_PWMR_PIN, speed + TURN_ADJUST); analogWrite(M2_PWML_PIN, 0);
}

// --- Helper: Zero Angle ---
void tareAngles() {
  float sumZ = 0;
  int samples = 200;
  for (int i = 0; i < samples; i++) {
    mpu.update(); 
    sumZ += mpu.getAngleZ();
    delay(5);
  }
  offsetAngleZ = sumZ / (float)samples;
}
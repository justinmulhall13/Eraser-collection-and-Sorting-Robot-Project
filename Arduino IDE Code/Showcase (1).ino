#include <Arduino.h>
#include <Wire.h>

// --- MOTOR PINS ---
const int cIN1Pin[] = {26, 16}; 
const int cIN2Pin[] = {27, 17}; 

// --- ULTRASONIC PINS ---
const int trigSide = 32; const int echoSide = 33; 
const int trigFront = 18; const int echoFront = 19; 

// --- MPU6050 (IMU) PINS & VARS ---
const int MPU_addr = 0x68; 
float gyroZ_offset = 0;
float currentAngleZ = 0;
unsigned long lastTime = 0;

// =================================================================
// ==================== MISSION CONTROL CENTER =====================
// =================================================================

// 1. POWER & SPEED
const int driveSpeed = 210;  
const int turnSpeed  = 210;  
const int crawlSpeed = 200;  
const int sweepSpeed = 200;

// 2. DRIFT CORRECTION 
const int leftMotorOffset  = 0;  
const float rightMotorOffset = 10.5;

// 3. IMU CALIBRATION CONSTANTS
const float targetTurnAngle = 71; 
const float swingTurnAngle  = 85;
const bool TURN_RIGHT = true;       
const bool TURN_LEFT = false;       

// --- STRAIGHT-LINE PID ---
const float straightKp = 1.5;     
const int maxCorrection = 20;     
const float noiseGate = 2.5;      
const float deadbandAngle = 2.0;  

// 4. DISTANCE CALIBRATION
const float msPerCm = 33.4;  

// 5. TIMING & PAUSES 
const int pauseAfterDrive = 300; 
const int pauseAfterTurn  = 400; 

// 6. MISSION PARAMETERS
const float legOutCm    = 300;  // Leg 1: full distance out
const float stepOverCm  = 100.0;   // Step-over between legs
const float legBackCm   = 280;  // Leg 2: 10cm short so we stop above sorter
const float postWallCm  = 40.0;   // Drive past wall detection before turning in

// 7. WALL DETECTION PARAMETERS
const float wallDetectMin = 3.0;
const float wallDetectMax = 30.0;
const int wallConfirmReadings = 3;

// 8. SORTER SHAKE PARAMETERS
const float dockDistanceCm   = 5;
const float shakeAngle       = 20.0;
const int   shakesPerCycle    = 4;
const int   totalShakeCycles  = 3;

// =================================================================
// =================================================================

const int cPWMRes  = 8;      
const int cPWMFreq = 20000;  

void setMotor(int dir, int pwm, int in1, int in2);
void stopRobot(int duration);
void driveDistance(float centimeters);
void driveDistanceBackward(float centimeters);
void turnWithIMU(float targetAngle, bool isRightTurn);
void swingTurnLeftWithIMU(float targetAngle);
void setupIMU();
void calibrateIMU();
void pollIMU();
float getDistance(int trig, int echo);
void crawlUntilClose(float targetCm);
void shakeSequence();

void setup() {
  Serial.begin(115200);
  
  for (int k = 0; k < 2; k++) {
    ledcAttach(cIN1Pin[k], cPWMFreq, cPWMRes); 
    ledcAttach(cIN2Pin[k], cPWMFreq, cPWMRes); 
  }
  
  pinMode(trigSide, OUTPUT); pinMode(echoSide, INPUT);
  pinMode(trigFront, OUTPUT); pinMode(echoFront, INPUT);

  pinMode(0, INPUT_PULLUP);

  Wire.begin(22, 21);
  setupIMU();

  Serial.println("SYSTEM ARMED. Press BOOT button to start...");
  
  while (digitalRead(0) == HIGH) { 
    delay(50); 
  }

  Serial.println("Button pressed! Keep robot perfectly still for 5s...");
  delay(5000); 

  // =============================================
  // --- STAGE 1: LEG OUT ---
  // =============================================
  Serial.println("=== LEG 1: Driving out ===");
  calibrateIMU();
  driveDistance(legOutCm);
  stopRobot(pauseAfterDrive);

  // --- TURN RIGHT ---
  calibrateIMU();
  turnWithIMU(targetTurnAngle, TURN_RIGHT);
  stopRobot(pauseAfterTurn);

  // --- STEP OVER ---
  Serial.println("=== STEP OVER ===");
  calibrateIMU();
  driveDistance(stepOverCm);
  stopRobot(pauseAfterDrive);

  // --- TURN RIGHT ---
  calibrateIMU();
  turnWithIMU(targetTurnAngle, TURN_RIGHT);
  stopRobot(pauseAfterTurn);

  // =============================================
  // --- STAGE 2: LEG BACK (10cm short) ---
  // =============================================
  Serial.println("=== LEG 2: Driving back (10cm short) ===");
  calibrateIMU();
  driveDistance(legBackCm);
  stopRobot(pauseAfterDrive);

  // =============================================
  // --- STAGE 3: TURN AND SWEEP FOR SORTER ---
  // =============================================
  Serial.println("=== Turning right to face sorter ===");
  calibrateIMU();
  turnWithIMU(targetTurnAngle - 2, TURN_RIGHT);
  stopRobot(1000);

  Serial.println("Sweeping — looking for wall...");
  calibrateIMU();
  currentAngleZ = 0;
  lastTime = millis();

  bool found = false;
  int wallCount = 0;

  while (!found) {
    pollIMU();
    
    int correction = 0;
    if (fabs(currentAngleZ) > deadbandAngle) {
      correction = currentAngleZ * straightKp;
      correction = constrain(correction, -maxCorrection, maxCorrection);
    }

    int leftPWM = sweepSpeed + leftMotorOffset - correction;
    int rightPWM = sweepSpeed + rightMotorOffset + correction;

    setMotor(1, leftPWM, cIN1Pin[0], cIN2Pin[0]);
    setMotor(1, rightPWM, cIN1Pin[1], cIN2Pin[1]);

    float sDist = getDistance(trigSide, echoSide);
    
    if (sDist >= wallDetectMin && sDist <= wallDetectMax) {
      wallCount++;
      if (wallCount >= wallConfirmReadings) {
        found = true;
        Serial.print("Wall detected at "); Serial.print(sDist); Serial.println("cm");
      }
    } else {
      wallCount = 0;
    }
    delay(5);
  }

  stopRobot(500);

  Serial.println("Driving past wall to align...");
  calibrateIMU();
  driveDistance(postWallCm);
  stopRobot(1000);

  // =============================================
  // --- STAGE 4: SWING TURN INTO SORTER ---
  // =============================================
  Serial.println("=== Swing turning into sorter ===");
  calibrateIMU();
  swingTurnLeftWithIMU(swingTurnAngle);
  stopRobot(1000);

  // =============================================
  // --- STAGE 5: DOCK AND SHAKE ---
  // =============================================
  Serial.println("=== First push in ===");
  driveDistance(30);
  stopRobot(500);

  Serial.println("Backing up...");
  driveDistanceBackward(25.0);
  stopRobot(6000);

  for (int cycle = 0; cycle < totalShakeCycles; cycle++) {
    Serial.print("=== Shake Cycle "); Serial.print(cycle + 1); 
    Serial.print("/"); Serial.print(totalShakeCycles); Serial.println(" ===");

    crawlUntilClose(dockDistanceCm);
    stopRobot(500);

    shakeSequence();
    stopRobot(500);

    if (cycle < totalShakeCycles - 1) {
      Serial.println("Backing up for next cycle...");
      driveDistanceBackward(20);
      stopRobot(2000);
    }
  }

  Serial.println("MISSION COMPLETE.");
  stopRobot(999999);
}

void loop() {}

// ==========================================
// --- SHAKE & DOCK FUNCTIONS ---
// ==========================================

void crawlUntilClose(float targetCm) {
  Serial.print("Crawling until front sensor <= "); Serial.print(targetCm); Serial.println("cm...");
  
  while (true) {
    float fDist = getDistance(trigFront, echoFront);
    if (fDist <= targetCm && fDist > 0.5) {
      Serial.print("Reached "); Serial.print(fDist); Serial.println("cm");
      break;
    }

    setMotor(1, crawlSpeed + leftMotorOffset, cIN1Pin[0], cIN2Pin[0]);
    setMotor(1, crawlSpeed + rightMotorOffset, cIN1Pin[1], cIN2Pin[1]);
    delay(30);
  }
  stopRobot(0);
}

void shakeSequence() {
  Serial.println("Starting shake sequence...");
  
  calibrateIMU();
  turnWithIMU(shakeAngle, TURN_LEFT);
  stopRobot(100);

  for (int i = 0; i < shakesPerCycle; i++) {
    Serial.print("Shake "); Serial.print(i + 1); Serial.print("/"); Serial.println(shakesPerCycle);
    
    calibrateIMU();
    turnWithIMU(shakeAngle * 2, TURN_RIGHT);
    stopRobot(100);

    calibrateIMU();
    turnWithIMU(shakeAngle * 2, TURN_LEFT);
    stopRobot(100);
  }

  calibrateIMU();
  turnWithIMU(shakeAngle, TURN_RIGHT);
  stopRobot(200);

  Serial.println("Shake complete — back to center");
}

// ==========================================
// --- IMU FUNCTIONS ---
// ==========================================

void setupIMU() {
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x6B); 
  Wire.write(0);    
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU_addr);
  Wire.write(0x1B); 
  Wire.write(0x18); 
  Wire.endTransmission(true);

  Wire.beginTransmission(MPU_addr);
  Wire.write(0x1A); 
  Wire.write(0x06); 
  Wire.endTransmission(true);
}

void calibrateIMU() {
  long totalZ = 0;
  int samples = 300;
  
  for (int i = 0; i < samples; i++) {
    Wire.beginTransmission(MPU_addr);
    Wire.write(0x47); 
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_addr, 2, true);
    
    int16_t gz = Wire.read() << 8 | Wire.read();
    totalZ += gz;
    delay(2); 
  }
  gyroZ_offset = (float)totalZ / samples;
}

void pollIMU() {
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x47); 
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_addr, 2, true);

  int16_t gz = Wire.read() << 8 | Wire.read();

  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0; 
  lastTime = currentTime;

  float gz_deg = (gz - gyroZ_offset) / 16.4; 
  
  if (fabs(gz_deg) > noiseGate && fabs(gz_deg) < 1000.0) {
    currentAngleZ += gz_deg * dt; 
  }
}

// --- POINT TURN (both tracks spin opposite) ---
void turnWithIMU(float targetAngle, bool isRightTurn) {
  currentAngleZ = 0;
  lastTime = millis();

  if (isRightTurn) {
    setMotor(-1, turnSpeed, cIN1Pin[0], cIN2Pin[0]);
    setMotor(1, turnSpeed, cIN1Pin[1], cIN2Pin[1]);
  } else {
    setMotor(1, turnSpeed, cIN1Pin[0], cIN2Pin[0]);
    setMotor(-1, turnSpeed, cIN1Pin[1], cIN2Pin[1]);
  }

  while (fabs(currentAngleZ) < targetAngle) {
    pollIMU();
    delay(5); 
  }
  stopRobot(0); 
}

// --- SWING TURN LEFT (left wheels push, right wheels lock) ---
void swingTurnLeftWithIMU(float targetAngle) {
  currentAngleZ = 0;
  lastTime = millis();

  setMotor(1, turnSpeed, cIN1Pin[0], cIN2Pin[0]);
  setMotor(0, 0, cIN1Pin[1], cIN2Pin[1]);

  while (fabs(currentAngleZ) < targetAngle) {
    pollIMU();
    delay(5); 
  }
  stopRobot(0); 
}

// ==========================================
// --- SENSOR & MOTOR FUNCTIONS ---
// ==========================================

float getDistance(int trig, int echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  long duration = pulseIn(echo, HIGH, 30000);
  if (duration == 0) return 400.0;
  return (duration * 0.0343) / 2.0;
}

void driveDistance(float centimeters) {
  currentAngleZ = 0;
  lastTime = millis();
  unsigned long startTime = millis();
  unsigned long duration = centimeters * msPerCm;

  while ((millis() - startTime) < duration) {
    pollIMU();

    int correction = 0;
    if (fabs(currentAngleZ) > deadbandAngle) {
      correction = currentAngleZ * straightKp;
      correction = constrain(correction, -maxCorrection, maxCorrection);
    }

    int leftPWM = driveSpeed + leftMotorOffset - correction;
    int rightPWM = driveSpeed + rightMotorOffset + correction;

    setMotor(1, leftPWM, cIN1Pin[0], cIN2Pin[0]);
    setMotor(1, rightPWM, cIN1Pin[1], cIN2Pin[1]);
    
    delay(5); 
  }
  stopRobot(0);
}

void driveDistanceBackward(float centimeters) {
  currentAngleZ = 0;
  lastTime = millis();
  unsigned long startTime = millis();
  unsigned long duration = centimeters * msPerCm;

  while ((millis() - startTime) < duration) {
    pollIMU();

    int correction = 0;
    if (fabs(currentAngleZ) > deadbandAngle) {
      correction = currentAngleZ * straightKp;
      correction = constrain(correction, -maxCorrection, maxCorrection);
    }

    int leftPWM = driveSpeed + leftMotorOffset - correction;
    int rightPWM = driveSpeed + rightMotorOffset + correction;

    setMotor(-1, leftPWM, cIN1Pin[0], cIN2Pin[0]);
    setMotor(-1, rightPWM, cIN1Pin[1], cIN2Pin[1]);
    
    delay(5); 
  }
  stopRobot(0);
}

void stopRobot(int duration) {
  setMotor(0, 0, cIN1Pin[0], cIN2Pin[0]);
  setMotor(0, 0, cIN1Pin[1], cIN2Pin[1]);
  if (duration > 0) delay(duration);
}

void setMotor(int dir, int pwm, int in1, int in2) { 
  int safePWM = constrain(pwm, 0, 255);
  if (dir == 1) { ledcWrite(in1, safePWM); ledcWrite(in2, 0); }
  else if (dir == -1) { ledcWrite(in1, 0); ledcWrite(in2, safePWM); }
  else { ledcWrite(in1, 0); ledcWrite(in2, 0); }
}
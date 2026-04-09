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

// 2. DRIFT CORRECTION 
const int leftMotorOffset  = 0;  
const float rightMotorOffset = 9.8;  // Bumped to 9.65
// 3. IMU CALIBRATION CONSTANTS
const float targetTurnAngle = 73; 
const bool TURN_RIGHT = true;       
const bool TURN_LEFT = false;       

// --- THE NEUTERED STRAIGHT PID WATCHDOG ---
const float straightKp = 1.0;     
const int maxCorrection = 20;     
const float noiseGate = 2.5;      
const float deadbandAngle = 2.0;  

// 4. DISTANCE CALIBRATION
const float msPerCm = 33.4;  

// 5. TIMING & PAUSES 
const int pauseAfterDrive = 300; 
const int pauseAfterTurn  = 400; 

// 6. MISSION PARAMETERS
const float roomSizeCm = 175;  
const float stepOverCm = 35;   // Increased to 35.0
const int totalLegs    = 4;      

// =================================================================
// =================================================================

const int cPWMRes  = 8;      
const int cPWMFreq = 20000;  

void setMotor(int dir, int pwm, int in1, int in2);
void stopRobot(int duration);
void driveDistance(float centimeters);
void driveDistanceBackward(float centimeters);
void turnWithIMU(float targetAngle, bool isRightTurn);
void setupIMU();
void calibrateIMU();
void pollIMU();
float getDistance(int trig, int echo);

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

  // --- STAGE 1: THE PATROL ---
  for (int leg = 0; leg < totalLegs; leg++) {
    Serial.print("Driving Leg "); Serial.println(leg + 1);
    
    if (leg == (totalLegs - 1)) {
      // Changed to stop 25.0cm early for more turning clearance
      driveDistance(roomSizeCm - 3);
    } else {
      driveDistance(roomSizeCm);
    }
    
    stopRobot(pauseAfterDrive); 

    if (leg < (totalLegs - 1)) {
      if (leg % 2 == 0) { 
        calibrateIMU();
        turnWithIMU(targetTurnAngle, TURN_RIGHT); 
        stopRobot(pauseAfterTurn);
        
        driveDistance(stepOverCm); 
        stopRobot(pauseAfterDrive); 
        
        calibrateIMU();
        turnWithIMU(targetTurnAngle, TURN_RIGHT);
      } else { 
        calibrateIMU();
        turnWithIMU(targetTurnAngle, TURN_LEFT); 
        stopRobot(pauseAfterTurn);
        
        driveDistance(stepOverCm); 
        stopRobot(pauseAfterDrive); 
        
        calibrateIMU();
        turnWithIMU(targetTurnAngle, TURN_LEFT);
      }
      stopRobot(pauseAfterTurn);
    }
  }

  // --- STAGE 2: RETURN TO BASE ---
  Serial.println("Patrol complete. Rotating for sweep pass...");
  stopRobot(1000);
  
  calibrateIMU();
  turnWithIMU(targetTurnAngle - 2, TURN_RIGHT); 
  stopRobot(1000);

  Serial.println("Sweeping for Sorter...");
  
  currentAngleZ = 0;
  lastTime = millis();
  bool found = false;
  
  while (!found) {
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

    float sDist = getDistance(trigSide, echoSide);
    if (sDist <= 20.0 && sDist > 1.0) {
      found = true;
    }
    delay(5);
  }
  
  delay(200); 
  stopRobot(1000);

  Serial.println("Sorter found. Turning in...");
  calibrateIMU();
  turnWithIMU(targetTurnAngle + 8, TURN_LEFT); 
  stopRobot(1000);

  // --- STAGE 3: DRIVE FORWARD 10CM THEN BACK 10CM ---
  Serial.println("Driving forward 10cm...");
  driveDistance(20.0);
  stopRobot(500);

  Serial.println("Driving backward 10cm...");
  driveDistanceBackward(20.0);
  stopRobot(12000);
  
  driveDistance(20.0);
  stopRobot(500);

  Serial.println("Driving backward 10cm...");
  driveDistanceBackward(20.0);

  Serial.println("MISSION COMPLETE.");
  stopRobot(999999);
}

void loop() {}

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

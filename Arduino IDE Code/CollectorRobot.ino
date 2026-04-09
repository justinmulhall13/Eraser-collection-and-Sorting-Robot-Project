#include <Arduino.h>
#include <Wire.h>

// Left and right motor direction pins (index 0 = left, 1 = right)
const int cIN1Pin[] = {26, 16}; 
const int cIN2Pin[] = {27, 17}; 

// Side sensor looks for the sorter
const int trigSide = 32; const int echoSide = 33; 
const int trigFront = 18; const int echoFront = 19; 

const int MPU_addr = 0x68; 
float gyroZ_offset = 0;      // Bias subtracted from every gyro reading after calibration
float currentAngleZ = 0;     // Running total of rotation since last reset
unsigned long lastTime = 0;  // Tracks delta time between IMU polls for integration

const int driveSpeed = 210;  // PWM for straight driving
const int turnSpeed  = 210;  // PWM for turning, kept same so turns are predictable
const int crawlSpeed = 200;  // Reserved, not currently used

const int leftMotorOffset  = 0;    // Left motor runs true, no correction needed
const float rightMotorOffset = 9.8; // Right motor runs slow, this bias levels them out

const float targetTurnAngle = 73;  // Degrees the IMU must register before a turn stops
const bool TURN_RIGHT = true;       
const bool TURN_LEFT = false;       

// PID watchdog that fights drift while driving straight
const float straightKp = 1.0;    // How aggressively to correct direction error
const int maxCorrection = 20;    // Caps correction so it doesn't overcorrect and wobble
const float noiseGate = 2.5;     // Ignores gyro noise below this threshold in deg/s
const float deadbandAngle = 2.0; // Angle error smaller than this is treated as zero

// Tune this if the robot is consistently overshooting or undershooting distances
const float msPerCm = 33.4;  

const int pauseAfterDrive = 300; // Short settle time so momentum doesn't throw off turns
const int pauseAfterTurn  = 400; // Slightly longer pause, gives IMU time to settle

const float roomSizeCm = 175; // Length of one patrol leg across the room
const float stepOverCm = 35;  // Width of the lateral step between parallel sweep legs
const int totalLegs    = 4;   // How many parallel legs the patrol pattern covers

const int cPWMRes  = 8;      // 8-bit PWM = 0-255 range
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

  pinMode(0, INPUT_PULLUP); // BOOT button on ESP32, used as the start trigger

  Wire.begin(22, 21); // SDA=22, SCL=21
  setupIMU();

  Serial.println("SYSTEM ARMED. Press BOOT button to start...");
  
  // Block here until button is pressed so the robot doesn't run on boot
  while (digitalRead(0) == HIGH) { 
    delay(50); 
  }

  Serial.println("Button pressed! Keep robot perfectly still for 5s...");
  delay(5000); // Dead time before calibration so any vibration clears

  for (int leg = 0; leg < totalLegs; leg++) {
    Serial.print("Driving Leg "); Serial.println(leg + 1);
    
    // Last leg drives slightly short to leave room for the final turn
    if (leg == (totalLegs - 1)) {
      driveDistance(roomSizeCm - 3);
    } else {
      driveDistance(roomSizeCm);
    }
    
    stopRobot(pauseAfterDrive); 

    if (leg < (totalLegs - 1)) {
      if (leg % 2 == 0) { 
        // Even legs: turn right, step over, turn right again to face original direction
        calibrateIMU();
        turnWithIMU(targetTurnAngle, TURN_RIGHT); 
        stopRobot(pauseAfterTurn);
        
        driveDistance(stepOverCm); 
        stopRobot(pauseAfterDrive); 
        
        calibrateIMU();
        turnWithIMU(targetTurnAngle, TURN_RIGHT);
      } else { 
        // Odd legs: mirror of above, turns left to snake back the other way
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

  stopRobot(1000);
  
  calibrateIMU();
  turnWithIMU(targetTurnAngle - 2, TURN_RIGHT); 
  stopRobot(1000);

  Serial.println("Sweeping for Sorter...");
  
  // Reset angle tracking so straight-driving PID works from a clean reference
  currentAngleZ = 0;
  lastTime = millis();
  bool found = false;
  
  // Drive forward indefinitely until the side sensor picks up the sorter within 20cm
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
    // Filter out false detections
    if (sDist <= 20.0 && sDist > 1.0) {
      found = true;
    }
    delay(5);
  }
  
  delay(200); // Coast slightly past detection point before stopping
  stopRobot(1000);

  Serial.println("Sorter found. Turning in...");
  // +8 degrees on top of the standard turn to square up directly in front of the sorter
  calibrateIMU();
  turnWithIMU(targetTurnAngle + 8, TURN_LEFT); 
  stopRobot(1000);

  // Push forward into the sorter, then back off, twice
  Serial.println("Driving forward 20cm...");
  driveDistance(20.0);
  stopRobot(500);

  Serial.println("Driving backward 20cm...");
  driveDistanceBackward(20.0);
  stopRobot(12000); 
  
  driveDistance(20.0);
  stopRobot(500);

  driveDistanceBackward(20.0);

  Serial.println("MISSION COMPLETE.");
  stopRobot(999999); // Halt forever
}

void loop() {}

void setupIMU() {
  // Wake the MPU6050 out of sleep mode
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x6B); 
  Wire.write(0);    
  Wire.endTransmission(true);

  // Set gyro to +/- 2000 deg/s range, needed for fast turns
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
  int samples = 300; // 300 samples at 2ms each 
  
  for (int i = 0; i < samples; i++) {
    Wire.beginTransmission(MPU_addr);
    Wire.write(0x47); // Z-axis gyro high byte register
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_addr, 2, true);
    
    int16_t gz = Wire.read() << 8 | Wire.read();
    totalZ += gz;
    delay(2); 
  }
  gyroZ_offset = (float)totalZ / samples; // Store the bias, pollIMU subtracts this every tick
}

void pollIMU() {
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x47);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_addr, 2, true);

  int16_t gz = Wire.read() << 8 | Wire.read();

  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0; // Convert ms to seconds for integration
  lastTime = currentTime;

  float gz_deg = (gz - gyroZ_offset) / 16.4; // 16.4 LSB/deg/s is the sensitivity at +/-2000 range
  
  // Only use if the signal clears the noise gate and isn't a garbage spike
  if (fabs(gz_deg) > noiseGate && fabs(gz_deg) < 1000.0) {
    currentAngleZ += gz_deg * dt; 
  }
}

void turnWithIMU(float targetAngle, bool isRightTurn) {
  currentAngleZ = 0;   // Fresh angle reference for this turn
  lastTime = millis();

  // Counter-rotating wheels give a tighter, more consistent turn radius
  if (isRightTurn) {
    setMotor(-1, turnSpeed, cIN1Pin[0], cIN2Pin[0]);
    setMotor(1, turnSpeed, cIN1Pin[1], cIN2Pin[1]);
  } else {
    setMotor(1, turnSpeed, cIN1Pin[0], cIN2Pin[0]);
    setMotor(-1, turnSpeed, cIN1Pin[1], cIN2Pin[1]);
  }

  // Spin until Target angle hit, then cut motors immediately
  while (fabs(currentAngleZ) < targetAngle) {
    pollIMU();
    delay(5); 
  }
  stopRobot(0); 
}

float getDistance(int trig, int echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  long duration = pulseIn(echo, HIGH, 30000); // 30ms timeout = max ~5m range
  if (duration == 0) return 400.0; // Timeout means nothing in range, return a safe large value
  return (duration * 0.0343) / 2.0; // Speed of sound divided by 2 for round trip
}

void driveDistance(float centimeters) {
  currentAngleZ = 0;
  lastTime = millis();
  unsigned long startTime = millis();
  unsigned long duration = centimeters * msPerCm; // Convert distance to time at current speed

  while ((millis() - startTime) < duration) {
    pollIMU();
    int correction = 0;
    if (fabs(currentAngleZ) > deadbandAngle) {
      correction = currentAngleZ * straightKp; // Positive angle = drifting right, so correction is positive
      correction = constrain(correction, -maxCorrection, maxCorrection); // Hard cap so a big drift doesn't just slam one motor
    }
    // Subtract correction from left, add to right to steer back toward zero heading
    int leftPWM = driveSpeed + leftMotorOffset - correction;
    int rightPWM = driveSpeed + rightMotorOffset + correction;
    setMotor(1, leftPWM, cIN1Pin[0], cIN2Pin[0]);
    setMotor(1, rightPWM, cIN1Pin[1], cIN2Pin[1]);
    
    delay(5); // 5ms loop = ~200Hz, fast enough to catch drift before it compounds
  }
  stopRobot(0);
}

void driveDistanceBackward(float centimeters) {
  currentAngleZ = 0;
  lastTime = millis();
  unsigned long startTime = millis();
  unsigned long duration = centimeters * msPerCm; // Same time-based distance as forward
  while ((millis() - startTime) < duration) {
    pollIMU();
    int correction = 0;
    if (fabs(currentAngleZ) > deadbandAngle) {
      correction = currentAngleZ * straightKp;
      correction = constrain(correction, -maxCorrection, maxCorrection);
    }
    // correction math is identical to forward -- heading error doesn't care which way you're moving
    int leftPWM = driveSpeed + leftMotorOffset - correction;
    int rightPWM = driveSpeed + rightMotorOffset + correction;
    setMotor(-1, leftPWM, cIN1Pin[0], cIN2Pin[0]); // dir = -1 reverses both motors
    setMotor(-1, rightPWM, cIN1Pin[1], cIN2Pin[1]);
    
    delay(5); 
  }
  stopRobot(0);
}

void stopRobot(int duration) {
  setMotor(0, 0, cIN1Pin[0], cIN2Pin[0]); // dir = 0 kills both PWM channels on each motor
  setMotor(0, 0, cIN1Pin[1], cIN2Pin[1]);
  if (duration > 0) delay(duration); // Pass 0 to stop instantly with no blocking
}

void setMotor(int dir, int pwm, int in1, int in2) { 
  int safePWM = constrain(pwm, 0, 255); // Clamp before writing -- correction math can push it over 255
  if (dir == 1)       { ledcWrite(in1, safePWM); ledcWrite(in2, 0); }       // Forward: in1 high, in2 low
  else if (dir == -1) { ledcWrite(in1, 0);       ledcWrite(in2, safePWM); } // Backward: in1 low, in2 high
  else                { ledcWrite(in1, 0);       ledcWrite(in2, 0); }        // Brake: both low, motor coasts to stop
}

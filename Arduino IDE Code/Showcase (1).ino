#include <Arduino.h>
#include <Wire.h>

// Left and right motor direction pins (index 0 = left, 1 = right)
const int cIN1Pin[] = {26, 16}; 
const int cIN2Pin[] = {27, 17}; 

// Side sensor sweeps for the wall, front sensor used for crawl docking
const int trigSide = 32; const int echoSide = 33; 
const int trigFront = 18; const int echoFront = 19; 

const int MPU_addr = 0x68; 
float gyroZ_offset = 0;     // Bias subtracted from every gyro reading after calibration
float currentAngleZ = 0;    // Running total of rotation since last reset
unsigned long lastTime = 0; // Tracks delta time between IMU polls for integration

const int driveSpeed = 210;  // PWM for straight driving
const int turnSpeed  = 210;  // PWM for turns, kept same so IMU angle targets stay consistent
const int crawlSpeed = 200;  // Slower speed used when inching toward the sorter
const int sweepSpeed = 200;  // Speed during the wall-finding sweep pass

const int leftMotorOffset  = 0;     // Left motor runs true, no correction needed
const float rightMotorOffset = 10.5; // Right motor runs slow, this bias levels them out

const float targetTurnAngle = 71;  // Degrees the IMU must register before a standard turn stops
const float swingTurnAngle  = 85;  // Swing turns need more angle since only one side is driving
const bool TURN_RIGHT = true;       
const bool TURN_LEFT = false;       

const float straightKp = 1.5;    // How aggressively to correct heading error, higher than before to fight long-leg drift
const int maxCorrection = 20;    // Caps correction so a big drift doesn't just slam one motor
const float noiseGate = 2.5;     // Ignores gyro noise below this threshold in deg/s
const float deadbandAngle = 2.0; // Angle error smaller than this is treated as zero

// Tune this if the robot consistently over or undershoots distances
const float msPerCm = 33.4;

const int pauseAfterDrive = 300; // Short settle time so momentum doesn't throw off turns
const int pauseAfterTurn  = 400; // Slightly longer, gives IMU time to settle before next move

const float legOutCm    = 300;   // Full length of the outbound leg
const float stepOverCm  = 100.0; // Lateral step between the two parallel legs
const float legBackCm   = 280;   // Return leg runs short so we stop above the sorter zone
const float postWallCm  = 40.0;  // How far to drive past wall detection before turning in

const float wallDetectMin = 3.0;   // Below this is a sensor glitch, not a real wall
const float wallDetectMax = 30.0;  // Above this the wall isn't close enough to count
const int wallConfirmReadings = 3; // Require 3 consecutive hits to confirm wall, filters single-sample noise

const float dockDistanceCm   = 5;    // Front sensor target distance when crawling into the sorter
const float shakeAngle       = 20.0; // Each shake is this many degrees left or right from center
const int   shakesPerCycle    = 4;   // Left-right oscillations per shake cycle
const int   totalShakeCycles  = 3;   // How many full shake cycles to run before mission ends

const int cPWMRes  = 8;     // 8-bit PWM = 0-255 range
const int cPWMFreq = 20000; // 20kHz keeps motor whine above audible range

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

  pinMode(0, INPUT_PULLUP); // BOOT button on ESP32, used as the start trigger

  Wire.begin(22, 21); // SDA=22, SCL=21
  setupIMU();

  Serial.println("SYSTEM ARMED. Press BOOT button to start...");
  
  // Block here until button pressed so the robot doesn't run on boot
  while (digitalRead(0) == HIGH) { 
    delay(50); 
  }

  Serial.println("Button pressed! Keep robot perfectly still for 5s...");
  delay(5000); // Dead time so any hand vibration clears before calibration

  // Drive the full outbound leg
  Serial.println("=== LEG 1: Driving out ===");
  calibrateIMU();
  driveDistance(legOutCm);
  stopRobot(pauseAfterDrive);

  // First right turn to begin the step-over
  calibrateIMU();
  turnWithIMU(targetTurnAngle, TURN_RIGHT);
  stopRobot(pauseAfterTurn);

  // Lateral step to put the robot on the return lane
  Serial.println("=== STEP OVER ===");
  calibrateIMU();
  driveDistance(stepOverCm);
  stopRobot(pauseAfterDrive);

  // Second right turn to face back down the room
  calibrateIMU();
  turnWithIMU(targetTurnAngle, TURN_RIGHT);
  stopRobot(pauseAfterTurn);

  // Return leg runs 20cm short so we stop in the sorter zone, not past it
  Serial.println("=== LEG 2: Driving back (short) ===");
  calibrateIMU();
  driveDistance(legBackCm);
  stopRobot(pauseAfterDrive);

  // Rotate to face toward the sorter wall before sweeping
  Serial.println("=== Turning right to face sorter ===");
  calibrateIMU();
  turnWithIMU(targetTurnAngle - 2, TURN_RIGHT); // -2 degrees to avoid overshooting the approach angle
  stopRobot(1000);

  Serial.println("Sweeping — looking for wall...");
  calibrateIMU();
  currentAngleZ = 0;
  lastTime = millis();

  bool found = false;
  int wallCount = 0; // Consecutive readings counter, resets on any miss

  // Drive forward indefinitely, reading the side sensor until the wall is confirmed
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
      if (wallCount >= wallConfirmReadings) { // Need 3 consecutive hits before trusting it
        found = true;
        Serial.print("Wall detected at "); Serial.print(sDist); Serial.println("cm");
      }
    } else {
      wallCount = 0; // Any miss resets the counter, prevents false positives from single bad readings
    }
    delay(5);
  }

  stopRobot(500);

  // Overshoot the wall slightly so the robot centers in front of the sorter, not beside it
  Serial.println("Driving past wall to align...");
  calibrateIMU();
  driveDistance(postWallCm);
  stopRobot(1000);

  // Swing turn pivots on the left wheel only, tighter arc to fit in front of the sorter
  Serial.println("=== Swing turning into sorter ===");
  calibrateIMU();
  swingTurnLeftWithIMU(swingTurnAngle);
  stopRobot(1000);

  // Initial push to make contact with the sorter
  Serial.println("=== First push in ===");
  driveDistance(30);
  stopRobot(500);

  // Back off and wait for the sorter to process before starting shake cycles
  Serial.println("Backing up...");
  driveDistanceBackward(25.0);
  stopRobot(6000); // Long pause here, sorter mechanism needs time to cycle

  for (int cycle = 0; cycle < totalShakeCycles; cycle++) {
    Serial.print("=== Shake Cycle "); Serial.print(cycle + 1); 
    Serial.print("/"); Serial.print(totalShakeCycles); Serial.println(" ===");

    crawlUntilClose(dockDistanceCm); // Inch forward until front sensor reads within docking distance
    stopRobot(500);

    shakeSequence(); // Oscillate left-right to agitate the sorter
    stopRobot(500);

    if (cycle < totalShakeCycles - 1) {
      Serial.println("Backing up for next cycle...");
      driveDistanceBackward(20);
      stopRobot(2000); // Give sorter time to settle before next approach
    }
  }

  Serial.println("MISSION COMPLETE.");
  stopRobot(999999); // Halt forever
}

void loop() {}

void crawlUntilClose(float targetCm) {
  Serial.print("Crawling until front sensor <= "); Serial.print(targetCm); Serial.println("cm...");
  
  while (true) {
    float fDist = getDistance(trigFront, echoFront);
    if (fDist <= targetCm && fDist > 0.5) { // 0.5cm floor filters out zero returns from sensor timeouts
      Serial.print("Reached "); Serial.print(fDist); Serial.println("cm");
      break;
    }
    // No PID here, just raw crawl speed -- distance is too short for drift to matter
    setMotor(1, crawlSpeed + leftMotorOffset, cIN1Pin[0], cIN2Pin[0]);
    setMotor(1, crawlSpeed + rightMotorOffset, cIN1Pin[1], cIN2Pin[1]);
    delay(30); // Slower loop here so we don't blow past the target distance
  }
  stopRobot(0);
}

void shakeSequence() {
  Serial.println("Starting shake sequence...");
  
  // Start by turning left so the sequence is centered -- ends back at zero after even number of shakes
  calibrateIMU();
  turnWithIMU(shakeAngle, TURN_LEFT);
  stopRobot(100);

  for (int i = 0; i < shakesPerCycle; i++) {
    Serial.print("Shake "); Serial.print(i + 1); Serial.print("/"); Serial.println(shakesPerCycle);
    
    calibrateIMU();
    turnWithIMU(shakeAngle * 2, TURN_RIGHT); // Full 2x swing to cross center and hit the right side
    stopRobot(100);

    calibrateIMU();
    turnWithIMU(shakeAngle * 2, TURN_LEFT); // Back to left side
    stopRobot(100);
  }

  // Final half-turn right to return to center heading
  calibrateIMU();
  turnWithIMU(shakeAngle, TURN_RIGHT);
  stopRobot(200);

  Serial.println("Shake complete — back to center");
}

void setupIMU() {
  // Wake the MPU6050 out of sleep mode
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x6B); 
  Wire.write(0);    
  Wire.endTransmission(true);

  // Set gyro to +/-2000 deg/s range, needed for fast turns
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x1B); 
  Wire.write(0x18); 
  Wire.endTransmission(true);

  // DLPF at ~5Hz, smooths the signal at the cost of a little latency
  Wire.beginTransmission(MPU_addr);
  Wire.write(0x1A); 
  Wire.write(0x06); 
  Wire.endTransmission(true);
}

void calibrateIMU() {
  long totalZ = 0;
  int samples = 300; // 300 samples at 2ms each = ~600ms of still-robot averaging
  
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
  Wire.write(0x47); // Z-axis gyro high byte register
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_addr, 2, true);

  int16_t gz = Wire.read() << 8 | Wire.read();

  unsigned long currentTime = millis();
  float dt = (currentTime - lastTime) / 1000.0; // Convert ms to seconds for integration
  lastTime = currentTime;

  float gz_deg = (gz - gyroZ_offset) / 16.4; // 16.4 LSB/deg/s is the sensitivity at +/-2000 range
  
  // Only integrate if the signal clears the noise gate and isn't a garbage spike
  if (fabs(gz_deg) > noiseGate && fabs(gz_deg) < 1000.0) {
    currentAngleZ += gz_deg * dt; 
  }
}

void turnWithIMU(float targetAngle, bool isRightTurn) {
  currentAngleZ = 0;  // Fresh angle reference for this turn
  lastTime = millis();

  // Counter-rotating wheels give a tighter, more consistent turn radius
  if (isRightTurn) {
    setMotor(-1, turnSpeed, cIN1Pin[0], cIN2Pin[0]);
    setMotor(1, turnSpeed, cIN1Pin[1], cIN2Pin[1]);
  } else {
    setMotor(1, turnSpeed, cIN1Pin[0], cIN2Pin[0]);
    setMotor(-1, turnSpeed, cIN1Pin[1], cIN2Pin[1]);
  }

  // Spin until the integrated angle hits the target, then cut motors immediately
  while (fabs(currentAngleZ) < targetAngle) {
    pollIMU();
    delay(5); 
  }
  stopRobot(0); 
}

void swingTurnLeftWithIMU(float targetAngle) {
  currentAngleZ = 0;  // Fresh angle reference for this turn
  lastTime = millis();

  // Left wheel drives forward, right wheel locked -- pivots around the right side
  setMotor(1, turnSpeed, cIN1Pin[0], cIN2Pin[0]);
  setMotor(0, 0, cIN1Pin[1], cIN2Pin[1]);

  // Same exit condition as point turn, just a wider arc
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
  return (duration * 0.0343) / 2.0; // Speed of sound in cm/us, divided by 2 for round trip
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
      correction = currentAngleZ * straightKp; // Positive angle = drifting right, correction is positive
      correction = constrain(correction, -maxCorrection, maxCorrection); // Hard cap so a big drift doesn't slam one motor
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
  unsigned long duration = centimeters * msPerCm;

  while ((millis() - startTime) < duration) {
    pollIMU();

    int correction = 0;
    if (fabs(currentAngleZ) > deadbandAngle) {
      correction = currentAngleZ * straightKp;
      correction = constrain(correction, -maxCorrection, maxCorrection);
    }

    // Correction math is identical to forward -- heading error doesn't care which way you're moving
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

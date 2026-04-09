#include <Wire.h>
#include "Adafruit_TCS34725.h"
#include <ESP32Servo.h>

// Colour sensor initialisation
Adafruit_TCS34725 tcs = Adafruit_TCS34725(
  TCS34725_INTEGRATIONTIME_50MS,
  TCS34725_GAIN_4X);

// Servo setup
Servo gateServo;
const int servoPin = 14;

// Detection thresholds
const int objectThreshold = 200;
const float greenRatio = 1.15;

// Servo positions
const int gateClosed = 60;
const int gateOpen = 0;

// --- Gate timing ---
bool greenFound = false;
bool gateIsOpening = false;
unsigned long detectedAt = 0;
const unsigned long preOpenDelay = 500;
const unsigned long gateOpenTime = 700;

// Motor & button setup
const int motorA_IN1 = 26;
const int motorA_IN2 = 27;
const int motorB_IN1 = 16;
const int motorB_IN2 = 17;
const int buttonPin = 0;

// Motor settings
const int pwmFreq = 20000;
const int pwmRes = 8;
const int motorASpeed = 200;
const int motorBSpeed = 230;

bool lastButtonState = HIGH;

// --- Cycle settings ---
const int totalCycles           = 8;
const unsigned long startDelay  = 25000;  // 25s wait before starting
const unsigned long forwardTime =  5000;  // 5s forward
const unsigned long reverseTime =   600;  // 0.6s reverse on B only

int cycleCount = 0;

enum MotorState {
  IDLE,
  WAITING,  // 25s countdown
  FORWARD,
  REVERSE,
  DONE
};

MotorState motorState = IDLE;
unsigned long stageStartedAt = 0;

void setMotorsForward() {
  ledcWrite(motorA_IN1, motorASpeed);
  ledcWrite(motorA_IN2, 0);
  ledcWrite(motorB_IN1, motorBSpeed);
  ledcWrite(motorB_IN2, 0);
}

void setMotorsReverse() {
  ledcWrite(motorA_IN1, motorASpeed);  // A keeps going forward
  ledcWrite(motorA_IN2, 0);
  ledcWrite(motorB_IN1, 0);            // B reverses
  ledcWrite(motorB_IN2, motorBSpeed);
}

void setMotorsOff() {
  ledcWrite(motorA_IN1, 0);
  ledcWrite(motorA_IN2, 0);
  ledcWrite(motorB_IN1, 0);
  ledcWrite(motorB_IN2, 0);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  if (!tcs.begin()) {
    Serial.println("TCS34725 not found!");
    while (true);
  }

  ESP32PWM::allocateTimer(0);
  gateServo.setPeriodHertz(50);
  gateServo.attach(servoPin, 500, 2400);
  gateServo.write(gateClosed);

  ledcAttach(motorA_IN1, pwmFreq, pwmRes);
  ledcAttach(motorA_IN2, pwmFreq, pwmRes);
  ledcAttach(motorB_IN1, pwmFreq, pwmRes);
  ledcAttach(motorB_IN2, pwmFreq, pwmRes);
  pinMode(buttonPin, INPUT_PULLUP);

  setMotorsOff();

  Serial.println("Ready. Press button to start 25s countdown.");
}

void loop() {
  unsigned long now = millis();

  // 1. Read colour data
  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);

  bool greenDetectedNow = false;
  if (c > objectThreshold) {
    if (g > r * greenRatio && g > b * greenRatio) {
      greenDetectedNow = true;
    }
  }

  // 2. Gate state machine
  if (greenDetectedNow && !greenFound && !gateIsOpening) {
    greenFound = true;
    detectedAt = now;
    Serial.println("[GREEN detected] → Waiting 0.5s...");
  }

  if (greenFound && !gateIsOpening && (now - detectedAt >= preOpenDelay)) {
    gateIsOpening = true;
    gateServo.write(gateOpen);
    Serial.println("→ Gate OPENING");
  }

  if (gateIsOpening && (now - detectedAt >= (preOpenDelay + gateOpenTime))) {
    gateIsOpening = false;
    greenFound = false;
    gateServo.write(gateClosed);
    Serial.println("→ Gate CLOSED");
  }

  // 3. Button — start or cancel
  bool buttonState = digitalRead(buttonPin);
  if (lastButtonState == HIGH && buttonState == LOW) {
    if (motorState == IDLE || motorState == DONE) {
      cycleCount = 0;
      motorState = WAITING;
      stageStartedAt = now;
      setMotorsOff();
      Serial.println("Button pressed — starting in 25s...");
    } else {
      motorState = IDLE;
      cycleCount = 0;
      setMotorsOff();
      Serial.println("Cancelled.");
    }
    delay(50);
  }
  lastButtonState = buttonState;

  // 4. Motor cycle state machine
  switch (motorState) {

    case WAITING:
      if (now - stageStartedAt >= startDelay) {
        motorState = FORWARD;
        stageStartedAt = now;
        setMotorsForward();
        Serial.println("→ Cycle 1 — FORWARD");
      }
      break;

    case FORWARD:
      if (now - stageStartedAt >= forwardTime) {
        motorState = REVERSE;
        stageStartedAt = now;
        setMotorsReverse();
        Serial.printf("→ Cycle %d — REVERSE\n", cycleCount + 1);
      }
      break;

    case REVERSE:
      if (now - stageStartedAt >= reverseTime) {
        cycleCount++;
        if (cycleCount < totalCycles) {
          motorState = FORWARD;
          stageStartedAt = now;
          setMotorsForward();
          Serial.printf("→ Cycle %d — FORWARD\n", cycleCount + 1);
        } else {
          motorState = DONE;
          setMotorsOff();
          Serial.println("→ All cycles complete.");
        }
      }
      break;

    case IDLE:
    case DONE:
      break;
  }

  delay(10);
}

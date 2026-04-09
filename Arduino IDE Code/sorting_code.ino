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
const int gateClosed = 20;
const int gateOpen = 0;

// Timing control
bool servoOpening = false;
unsigned long servoOpenedAt = 0;
const unsigned long servoOpenTime = 2500;  // gate open time (ms)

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
const int motorBSpeed = 255;

bool motorsRunning = false;
bool lastButtonState = HIGH;

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  if (!tcs.begin()) {
    Serial.println("TCS34725 not found!");
    while (true);
  }

  // Servo configuration
  ESP32PWM::allocateTimer(0);
  gateServo.setPeriodHertz(50);
  gateServo.attach(servoPin, 500, 2400);
  gateServo.write(gateClosed);

  // Motor configuration
  ledcAttach(motorA_IN1, pwmFreq, pwmRes);
  ledcAttach(motorA_IN2, pwmFreq, pwmRes);
  ledcAttach(motorB_IN1, pwmFreq, pwmRes);
  ledcAttach(motorB_IN2, pwmFreq, pwmRes);
  pinMode(buttonPin, INPUT_PULLUP);

  // Motors off initially
  ledcWrite(motorA_IN1, 0);
  ledcWrite(motorA_IN2, 0);
  ledcWrite(motorB_IN1, 0);
  ledcWrite(motorB_IN2, 0);

  Serial.println("Ready. Press PB1 to toggle motors.");
}

void loop() {
  // Read colour data
  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);

  bool greenDetected = false;
  if (c > objectThreshold) {
    if (g > r * greenRatio && g > b * greenRatio) {
      greenDetected = true;
    }
  }

  unsigned long now = millis();

  // Trigger servo when green detected
  if (greenDetected && !servoOpening) {
    servoOpening = true;
    servoOpenedAt = now;
    gateServo.write(gateOpen);
    Serial.println("[GREEN detected] → Gate OPEN");
  }

  // Return servo to closed position
  if (servoOpening && (now - servoOpenedAt >= servoOpenTime)) {
    servoOpening = false;
    gateServo.write(gateClosed);
    Serial.println("→ Gate CLOSED");
  }

  // Button toggles motor state
  bool buttonState = digitalRead(buttonPin);
  if (lastButtonState == HIGH && buttonState == LOW) {
    motorsRunning = !motorsRunning;
    delay(50);
  }
  lastButtonState = buttonState;

  // Motor control
  if (motorsRunning) {
    ledcWrite(motorA_IN1, motorASpeed);
    ledcWrite(motorA_IN2, 0);
    ledcWrite(motorB_IN1, motorBSpeed);
    ledcWrite(motorB_IN2, 0);
  } else {
    ledcWrite(motorA_IN1, 0);
    ledcWrite(motorA_IN2, 0);
    ledcWrite(motorB_IN1, 0);
    ledcWrite(motorB_IN2, 0);
  }

  delay(10);
}

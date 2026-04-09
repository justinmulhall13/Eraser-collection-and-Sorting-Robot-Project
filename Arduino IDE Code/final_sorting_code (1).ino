#include <Wire.h>
#include "Adafruit_TCS34725.h"
#include <ESP32Servo.h>

// 50ms integration and 4x gain -- fast enough to catch objects on the belt without washing out
Adafruit_TCS34725 tcs = Adafruit_TCS34725(
  TCS34725_INTEGRATIONTIME_50MS,
  TCS34725_GAIN_4X);

Servo gateServo;
const int servoPin = 14;

const int objectThreshold = 200;  // Clear channel must exceed this or we ignore the reading entirely
const float greenRatio = 1.15;    // Green has to beat both R and B by 15% to count as green

const int gateClosed = 60;  // Servo angle for closed position
const int gateOpen = 0;     // Servo angle for open position

bool greenFound = false;        // Latches true the moment green is first detected
bool gateIsOpening = false;     // True while the gate is in its open window
unsigned long detectedAt = 0;   // Timestamp of initial green detection, used for all gate timing
const unsigned long preOpenDelay = 500;  // Wait 500ms after detection before opening, lets the object reach the gate
const unsigned long gateOpenTime = 700;  // Gate stays open for 700ms then closes automatically

const int motorA_IN1 = 26;
const int motorA_IN2 = 27;
const int motorB_IN1 = 16;
const int motorB_IN2 = 17;
const int buttonPin = 0;  // BOOT button on ESP32

const int pwmFreq = 20000;   // 20kHz keeps motor whine out of audible range
const int pwmRes = 8;        // 8-bit resolution = 0-255 range
const int motorASpeed = 200; // A runs slower, mechanically balanced against B
const int motorBSpeed = 230; // B needs more juice to match A's output

bool lastButtonState = HIGH;  // Tracks previous button state for edge detection

const int totalCycles           = 8;
const unsigned long startDelay  = 25000;  // 25s countdown after button press before motors run
const unsigned long forwardTime =  5000;  // How long each forward pass runs
const unsigned long reverseTime =   600;  // Short reverse on B only to kick objects loose

int cycleCount = 0;

// State machine drives the motor sequencing so nothing is blocking the colour sensor loop
enum MotorState {
  IDLE,
  WAITING,  // Counting down the 25s before first cycle
  FORWARD,
  REVERSE,
  DONE
};

MotorState motorState = IDLE;
unsigned long stageStartedAt = 0;  // Timestamp of when the current state began

void setMotorsForward() {
  ledcWrite(motorA_IN1, motorASpeed);
  ledcWrite(motorA_IN2, 0);
  ledcWrite(motorB_IN1, motorBSpeed);
  ledcWrite(motorB_IN2, 0);
}

void setMotorsReverse() {
  ledcWrite(motorA_IN1, motorASpeed);  // A stays forward to keep tension on the belt
  ledcWrite(motorA_IN2, 0);
  ledcWrite(motorB_IN1, 0);            // B reverses to create the differential kick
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
  Wire.begin(21, 22);  // SDA=21, SCL=22

  if (!tcs.begin()) {
    Serial.println("TCS34725 not found!");
    while (true);  // Halt here, nothing works without the colour sensor
  }

  ESP32PWM::allocateTimer(0);
  gateServo.setPeriodHertz(50);          // Standard 50Hz servo signal
  gateServo.attach(servoPin, 500, 2400); // 500-2400us pulse range covers full travel
  gateServo.write(gateClosed);           // Make sure gate starts closed on boot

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

  uint16_t r, g, b, c;
  tcs.getRawData(&r, &g, &b, &c);

  // Two-stage check: first confirm something is actually there via clear channel, then check colour
  bool greenDetectedNow = false;
  if (c > objectThreshold) {
    if (g > r * greenRatio && g > b * greenRatio) {
      greenDetectedNow = true;
    }
  }

  // Latch on first green detection, ignore repeats until the gate cycle resets
  if (greenDetectedNow && !greenFound && !gateIsOpening) {
    greenFound = true;
    detectedAt = now;
    Serial.println("[GREEN detected] → Waiting 0.5s...");
  }

  // preOpenDelay has elapsed since detection, time to open
  if (greenFound && !gateIsOpening && (now - detectedAt >= preOpenDelay)) {
    gateIsOpening = true;
    gateServo.write(gateOpen);
    Serial.println("→ Gate OPENING");
  }

  // Full open window has elapsed, close the gate and reset flags for next object
  if (gateIsOpening && (now - detectedAt >= (preOpenDelay + gateOpenTime))) {
    gateIsOpening = false;
    greenFound = false;
    gateServo.write(gateClosed);
    Serial.println("→ Gate CLOSED");
  }

  // Edge detection on button -- only fires on the HIGH->LOW transition, not while held
  bool buttonState = digitalRead(buttonPin);
  if (lastButtonState == HIGH && buttonState == LOW) {
    if (motorState == IDLE || motorState == DONE) {
      cycleCount = 0;
      motorState = WAITING;
      stageStartedAt = now;
      setMotorsOff();
      Serial.println("Button pressed — starting in 25s...");
    } else {
      // Button while running = emergency cancel
      motorState = IDLE;
      cycleCount = 0;
      setMotorsOff();
      Serial.println("Cancelled.");
    }
    delay(50);  // Debounce
  }
  lastButtonState = buttonState;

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
      break;  // Nothing to do, just wait for button
  }

  delay(10);  // 10ms loop = 100Hz, plenty fast for both the sensor and the state machine
}

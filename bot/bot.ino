/**
 * ESP32 PID Line Follower Robot
 * VERSION 10.0 - Multi-Shape Handling
 * Supports: Curves, Circles, Sharp Turns, Junctions (T, V, W, Z)
 */

#include <float.h>

// --- BUTTON PINS ---
const int CALIBRATE_BUTTON_PIN = 26;
const int START_BUTTON_PIN = 12;

// --- MOTOR PINS (TB6612FNG) ---
const int PWMA = 2;
const int AIN1 = 18;
const int AIN2 = 5;

const int PWMB = 23;
const int BIN1 = 21;
const int BIN2 = 22;

const int STBY = 19;

// --- SENSOR PINS ---
const int SENSOR_COUNT = 8;
const int sensorPins[SENSOR_COUNT] = {13, 14, 27, 25, 33, 32, 35, 34};

// --- SENSOR CALIBRATION ---
unsigned int sensorMin[SENSOR_COUNT];
unsigned int sensorMax[SENSOR_COUNT];
unsigned int calibratedSensors[SENSOR_COUNT];

// --- PWM SETTINGS ---
const int PWM_FREQ = 5000;
const int PWM_RES = 8;
const int PWMA_CHANNEL = 0;
const int PWMB_CHANNEL = 1;

// --- PID CONSTANTS ---
double Kp = 0.090;
double Ki = 0.0;
double Kd = 0.03;

// --- PID VARIABLES ---
double error = 0, lastError = 0, integral = 0, derivative = 0, correction = 0;
int setpoint = (SENSOR_COUNT - 1) * 1000 / 2;

// --- SPEED SETTINGS ---
int baseSpeed = 150;

// --- STATE MACHINE ---
enum RobotState { STATE_IDLE, STATE_CALIBRATING, STATE_READY, STATE_RUNNING };
RobotState currentState = STATE_IDLE;

// --- SEARCH VARIABLES ---
unsigned long lineLostStartTime = 0;
int lineSearchPhase = 0;
unsigned long phaseStartTime = 0;

void setup() {
  Serial.begin(115200);

  pinMode(CALIBRATE_BUTTON_PIN, INPUT_PULLUP);
  pinMode(START_BUTTON_PIN, INPUT_PULLUP);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, HIGH);

  for (int i = 0; i < SENSOR_COUNT; i++)
    pinMode(sensorPins[i], INPUT);

  ledcSetup(PWMA_CHANNEL, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWMA, PWMA_CHANNEL);
  ledcSetup(PWMB_CHANNEL, PWM_FREQ, PWM_RES);
  ledcAttachPin(PWMB, PWMB_CHANNEL);

  Serial.println("PID Line Follower V10.0 - Multi-Shape Handling");
  Serial.println("Press CALIBRATE button to begin.");
}

/**
 * @brief Calibrates the sensors.
 */
void runCalibration() {
  Serial.println("Calibration started. Move robot over line...");
  for (int i = 0; i < SENSOR_COUNT; i++) {
    sensorMin[i] = 4095;
    sensorMax[i] = 0;
  }

  long startTime = millis();
  while (millis() - startTime < 5000) {
    for (int i = 0; i < SENSOR_COUNT; i++) {
      int val = analogRead(sensorPins[i]);
      if (val < sensorMin[i]) sensorMin[i] = val;
      if (val > sensorMax[i]) sensorMax[i] = val;
    }
    delay(1);
  }

  Serial.println("Calibration done!");
}

/**
 * @brief Reads and maps sensor values.
 */
void readCalibratedSensors() {
  for (int i = 0; i < SENSOR_COUNT; i++) {
    int val = analogRead(sensorPins[i]);
    val = constrain(val, sensorMin[i], sensorMax[i]);
    calibratedSensors[i] = map(val, sensorMin[i], sensorMax[i], 0, 1000);
  }
}

/**
 * @brief Calculates line position.
 */
float calculateError() {
  readCalibratedSensors();

  unsigned long avg = 0, sum = 0;
  bool onLine = false;

  for (int i = 0; i < SENSOR_COUNT; i++) {
    int val = calibratedSensors[i];
    if (val > 150) {
      onLine = true;
      avg += (unsigned long)val * (i * 1000);
      sum += val;
    }
  }

  if (!onLine) return FLT_MAX;
  return (float)(avg / sum) - setpoint;
}

/**
 * @brief Motor control
 */
void setMotorSpeed(int leftSpeed, int rightSpeed) {
  if (leftSpeed > 0) {
    digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
  } else {
    digitalWrite(AIN1, LOW); digitalWrite(AIN2, HIGH);
  }
  ledcWrite(PWMA_CHANNEL, constrain(abs(leftSpeed), 0, 255));

  if (rightSpeed > 0) {
    digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
  } else {
    digitalWrite(BIN1, LOW); digitalWrite(BIN2, HIGH);
  }
  ledcWrite(PWMB_CHANNEL, constrain(abs(rightSpeed), 0, 255));
}

/**
 * @brief Handles curves, angles, and junctions.
 */
void runPID() {
  error = calculateError();

  // --- JUNCTION / SHAPE DETECTION ---
  int activeSensors = 0;
  bool leftDetected = false, rightDetected = false;
  for (int i = 0; i < SENSOR_COUNT; i++) {
    if (calibratedSensors[i] > 700) activeSensors++;
  }
  if (calibratedSensors[0] > 700 || calibratedSensors[1] > 700) leftDetected = true;
  if (calibratedSensors[6] > 700 || calibratedSensors[7] > 700) rightDetected = true;

  // --- CROSS / T JUNCTION ---
  if (activeSensors >= 5) {
    Serial.println("Junction detected → Go straight");
    setMotorSpeed(baseSpeed, baseSpeed);
    delay(300);
    return;
  }

  // --- LEFT / RIGHT TURN ---
  if (leftDetected && !rightDetected && activeSensors >= 3) {
    Serial.println("Left turn detected");
    setMotorSpeed(-baseSpeed/2, baseSpeed);
    delay(250);
    return;
  }
  if (rightDetected && !leftDetected && activeSensors >= 3) {
    Serial.println("Right turn detected");
    setMotorSpeed(baseSpeed, -baseSpeed/2);
    delay(250);
    return;
  }

  // --- LINE LOST ---
  if (error == FLT_MAX) {
    Serial.println("Line lost! Sweeping...");
    setMotorSpeed(baseSpeed/2, -baseSpeed/2);
    delay(300);
    return;
  }

  // --- SHARP TURN DETECTION ---
  if (abs(error - lastError) > 2000) {
    Serial.println("Sharp turn! Slowing down...");
    baseSpeed = 120; // slow down briefly
  } else {
    baseSpeed = 150;
  }

  // --- PID CONTROL ---
  integral += error;
  derivative = error - lastError;
  correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
  lastError = error;

  int rightSpeed = baseSpeed - correction;
  int leftSpeed = baseSpeed + correction;

  setMotorSpeed(leftSpeed, rightSpeed);
}

/**
 * @brief State machine
 */
void loop() {
  switch (currentState) {
    case STATE_IDLE:
      if (digitalRead(CALIBRATE_BUTTON_PIN) == LOW) {
        delay(50);
        currentState = STATE_CALIBRATING;
      }
      break;

    case STATE_CALIBRATING:
      runCalibration();
      Serial.println("Place robot on line. Press START to begin.");
      currentState = STATE_READY;
      break;

    case STATE_READY:
      if (digitalRead(START_BUTTON_PIN) == LOW) {
        delay(50);
        lastError = 0;
        integral = 0;
        currentState = STATE_RUNNING;
        Serial.println("Robot running...");
      }
      break;

    case STATE_RUNNING:
      runPID();
      if (digitalRead(START_BUTTON_PIN) == LOW) {
        setMotorSpeed(0, 0);
        currentState = STATE_READY;
        Serial.println("Robot paused. Press START to resume.");
        delay(300);
      }
      break;
  }
}
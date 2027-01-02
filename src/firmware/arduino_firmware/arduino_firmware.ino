// ==================================================
// Cheep
// Complete Arduino Firmware
// ==================================================

#include <Wire.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>


// ==================================================
// 1. PIN ASSIGNMENTS
// ==================================================

const int LEFT_ENCODER = 2;
const int RIGHT_ENCODER = 3;

const int STBY = 4;

const int PWMA = 5;
const int PWMB = 6;

const int AIN1 = 7;
const int AIN2 = 8;

const int BIN1 = 9;
const int BIN2 = 10;

const int BUZZER_PIN = 11;
const int STATUS_LED = LED_BUILTIN;

const int VOLTAGE_PIN = A0;


// ==================================================
// 2. CONFIGURATION
// ==================================================

// Wheel configuration
const float WHEEL_DIAMETER = 0.065;
const int TICKS_PER_REV = 20;

const float DISTANCE_PER_TICK =
  PI * WHEEL_DIAMETER / TICKS_PER_REV;

// Motor controller
const float MAX_VELOCITY = 0.30;

const float KP = 100.0;
const float KI = 60.0;

const float FF_OFFSET = 15.0;
const float FF_GAIN = 310.0;

// Timing
const unsigned long CONTROL_INTERVAL = 500;
const unsigned long IMU_INTERVAL = 20;
const unsigned long BATTERY_INTERVAL = 1000;
const unsigned long TELEMETRY_INTERVAL = 100;

const unsigned long WATCHDOG_TIMEOUT = 500;
const unsigned long REVERSAL_DELAY = 500;

// MPU6050
const int MPU = 0x68;

const float GRAVITY = 9.80665;
const float ACCEL_SCALE = GRAVITY / 16384.0;
const float GYRO_SCALE = DEG_TO_RAD / 131.0;

// Battery monitoring
const float ADC_REFERENCE = 5.0;
const float DIVIDER_RATIO = 5.0;
const float CALIBRATION = 0.96007;

const float LOW_BATTERY = 10.5;
const float CRITICAL_BATTERY = 10.0;
const float BATTERY_HYSTERESIS = 0.1;

// Buzzer
const unsigned long LOW_INTERVAL = 60000;
const unsigned long CRITICAL_INTERVAL = 30000;

const unsigned long BUZZ_DURATION = 200;
const unsigned long BUZZ_GAP = 200;


// ==================================================
// 3. GLOBAL VARIABLES
// ==================================================

// Encoder counts
volatile long leftTicks = 0;
volatile long rightTicks = 0;

volatile int8_t leftDirection = 0;
volatile int8_t rightDirection = 0;

long previousLeftTicks = 0;
long previousRightTicks = 0;

// Motor controller
float leftTarget = 0.0;
float rightTarget = 0.0;

float leftVelocity = 0.0;
float rightVelocity = 0.0;

float leftIntegral = 0.0;
float rightIntegral = 0.0;

int leftPWM = 0;
int rightPWM = 0;

bool motorsActive = false;
bool reversalPending = false;

// Timing
unsigned long previousControlTime = 0;
unsigned long previousIMUTime = 0;
unsigned long previousBatteryTime = 0;
unsigned long previousTelemetryTime = 0;

unsigned long lastCommandTime = 0;
unsigned long lastStopTime = 0;

// IMU raw measurements
int16_t ax, ay, az;
int16_t gx, gy, gz;

// IMU calibration offsets
float axBias = 0.0;
float ayBias = 0.0;
float azBias = 0.0;

float gxBias = 0.0;
float gyBias = 0.0;
float gzBias = 0.0;

// IMU measurements in SI units
float accelX = 0.0;
float accelY = 0.0;
float accelZ = 0.0;

float angularX = 0.0;
float angularY = 0.0;
float angularZ = 0.0;

float yaw = 0.0;

bool imuHealthy = false;

// Battery monitoring
float batteryVoltage = 0.0;
int batteryLevel = 0;

// Buzzer
bool buzzerOn = false;
int buzzesRemaining = 0;

unsigned long previousBuzzTime = 0;
unsigned long previousAlertTime = 0;

// Serial receive buffer
const int BUFFER_SIZE = 64;

char buffer[BUFFER_SIZE];
int bufferIndex = 0;

bool overflow = false;


// ==================================================
// 4. WHEEL ENCODERS
// ==================================================

// Left encoder interrupt
void leftEncoderISR() {

  leftTicks += leftDirection;
}


// Right encoder interrupt
void rightEncoderISR() {

  rightTicks += rightDirection;
}


// Safely copy encoder counts
void readEncoders(long &left, long &right) {

  noInterrupts();

  left = leftTicks;
  right = rightTicks;

  interrupts();
}


// ==================================================
// 5. MOTOR CONTROL
// ==================================================

// Determine the sign of a velocity
int8_t directionOf(float velocity) {

  if (velocity > 0.0) return 1;
  if (velocity < 0.0) return -1;

  return 0;
}


// Control one motor
void setMotor(int pwm, int in1, int in2, int speed) {

  speed = constrain(speed, -255, 255);

  if (speed > 0) {

    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
  }
  else if (speed < 0) {

    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
  }
  else {

    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
  }

  analogWrite(pwm, abs(speed));
}


// Control both motors
void drive(int left, int right) {

  setMotor(PWMA, AIN1, AIN2, left);
  setMotor(PWMB, BIN1, BIN2, right);
}


// Calculate feedforward PWM
float feedforward(float target) {

  if (target == 0.0) {
    return 0.0;
  }

  return FF_OFFSET + FF_GAIN * abs(target);
}


// Calculate PI controller output
int calculatePWM(float target,
                 float measured,
                 float &integral,
                 float dt) {

  if (target == 0.0) {

    integral = 0.0;

    return 0;
  }

  float error = abs(target) - abs(measured);

  float proportional = KP * error;

  integral += error * dt;

  // Limit integral accumulation
  integral = constrain(integral, -1.0, 1.0);

  float correction = KI * integral;

  float output =
    feedforward(target) + proportional + correction;

  output = constrain(output, 0.0, 255.0);

  return (int)output * directionOf(target);
}


// Disable motor outputs
void disableDrive() {

  digitalWrite(STBY, LOW);
  digitalWrite(STATUS_LED, LOW);

  drive(0, 0);

  leftPWM = 0;
  rightPWM = 0;

  leftIntegral = 0.0;
  rightIntegral = 0.0;

  motorsActive = false;

  lastStopTime = millis();
}


// Cancel all movement
void stopMotors() {

  if (motorsActive || reversalPending) {
    disableDrive();
  }

  leftTarget = 0.0;
  rightTarget = 0.0;

  reversalPending = false;
}


// Reset velocity measurement interval
void resetControlTiming() {

  readEncoders(previousLeftTicks,
               previousRightTicks);

  previousControlTime = millis();
}


// Start the motors
void startDrive() {

  leftIntegral = 0.0;
  rightIntegral = 0.0;

  // Direction is estimated from the motor command
  if (leftTarget != 0.0) {
    leftDirection = directionOf(leftTarget);
  }

  if (rightTarget != 0.0) {
    rightDirection = directionOf(rightTarget);
  }

  // Initial feedforward output
  leftPWM = (int)feedforward(leftTarget)
            * directionOf(leftTarget);

  rightPWM = (int)feedforward(rightTarget)
             * directionOf(rightTarget);

  resetControlTiming();

  drive(leftPWM, rightPWM);

  digitalWrite(STBY, HIGH);
  digitalWrite(STATUS_LED, HIGH);

  motorsActive = true;
  reversalPending = false;
}


// Set requested wheel velocities
void driveVelocity(float left, float right) {

  if (left == 0.0 && right == 0.0) {

    stopMotors();

    return;
  }

  leftTarget = left;
  rightTarget = right;

  // Detect a requested direction reversal
  bool reversingLeft =
    left != 0.0 &&
    leftDirection != 0 &&
    directionOf(left) != leftDirection;

  bool reversingRight =
    right != 0.0 &&
    rightDirection != 0 &&
    directionOf(right) != rightDirection;

  // Stop before reversing either wheel
  if (motorsActive &&
      (reversingLeft || reversingRight)) {

    disableDrive();

    reversalPending = true;

    return;
  }

  // Wait for the reversal delay
  if (reversalPending) {
    return;
  }

  if (!motorsActive) {

    if ((reversingLeft || reversingRight) &&
        millis() - lastStopTime < REVERSAL_DELAY) {

      reversalPending = true;

      return;
    }

    startDrive();

    return;
  }

  // Immediately remove power from a zero-target wheel
  if (leftTarget == 0.0) {

    leftPWM = 0;
    leftIntegral = 0.0;
  }

  if (rightTarget == 0.0) {

    rightPWM = 0;
    rightIntegral = 0.0;
  }

  // Set direction for a wheel starting from rest
  if (leftTarget != 0.0) {
    leftDirection = directionOf(leftTarget);
  }

  if (rightTarget != 0.0) {
    rightDirection = directionOf(rightTarget);
  }

  drive(leftPWM, rightPWM);
}


// Complete a pending direction reversal
void updateReversal() {

  if (reversalPending &&
      millis() - lastStopTime >= REVERSAL_DELAY) {

    startDrive();
  }
}


// Measure wheel velocities and update PI controllers
void updateMotorControl() {

  unsigned long now = millis();

  if (now - previousControlTime < CONTROL_INTERVAL) {
    return;
  }

  float dt = (now - previousControlTime) / 1000.0;

  previousControlTime = now;

  long currentLeft;
  long currentRight;

  readEncoders(currentLeft, currentRight);

  long deltaLeft = currentLeft - previousLeftTicks;
  long deltaRight = currentRight - previousRightTicks;

  previousLeftTicks = currentLeft;
  previousRightTicks = currentRight;

  // Convert encoder counts into meters per second
  leftVelocity = deltaLeft * DISTANCE_PER_TICK / dt;

  rightVelocity = deltaRight * DISTANCE_PER_TICK / dt;

  // Only apply motor power when movement is enabled
  if (motorsActive) {

    leftPWM = calculatePWM(
      leftTarget, leftVelocity, leftIntegral, dt
    );

    rightPWM = calculatePWM(
      rightTarget, rightVelocity, rightIntegral, dt
    );

    drive(leftPWM, rightPWM);
  }
}


// ==================================================
// 6. MPU6050 IMU
// ==================================================

// Write an MPU6050 register
bool writeRegister(byte reg, byte value) {

  Wire.beginTransmission(MPU);

  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}


// Read a signed 16-bit value
int16_t readValue() {

  uint16_t highByte = Wire.read();
  uint16_t lowByte = Wire.read();

  return (int16_t)((highByte << 8) | lowByte);
}


// Read raw IMU measurements
bool readIMU() {

  Wire.beginTransmission(MPU);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(MPU, 14, true) != 14) {
    return false;
  }

  ax = readValue();
  ay = readValue();
  az = readValue();

  // Skip temperature
  readValue();

  gx = readValue();
  gy = readValue();
  gz = readValue();

  return true;
}


// Calibrate accelerometer and gyroscope
bool calibrateIMU() {

  const int SAMPLES = 500;

  long axSum = 0;
  long aySum = 0;
  long azSum = 0;

  long gxSum = 0;
  long gySum = 0;
  long gzSum = 0;

  Serial.println("CALIBRATING IMU");

  for (int i = 0; i < SAMPLES; i++) {

    if (!readIMU()) {
      return false;
    }

    axSum += ax;
    aySum += ay;
    azSum += az;

    gxSum += gx;
    gySum += gy;
    gzSum += gz;

    delay(5);
  }

  axBias = (float)axSum / SAMPLES;
  ayBias = (float)aySum / SAMPLES;

  // Preserve gravity on the Z-axis
  azBias = (float)azSum / SAMPLES - 16384.0;

  gxBias = (float)gxSum / SAMPLES;
  gyBias = (float)gySum / SAMPLES;
  gzBias = (float)gzSum / SAMPLES;

  return true;
}


// Initialize the MPU6050
bool initializeIMU() {

  Wire.begin();
  Wire.setWireTimeout(3000, true);

  if (!writeRegister(0x6B, 0x00) ||
      !writeRegister(0x1B, 0x00) ||
      !writeRegister(0x1C, 0x00) ||
      !writeRegister(0x1A, 0x03)) {

    return false;
  }

  // Allow sensor to stabilize
  delay(3000);

  return calibrateIMU();
}


// Update IMU measurements
void updateIMU() {

  unsigned long now = millis();

  if (now - previousIMUTime < IMU_INTERVAL) {
    return;
  }

  float dt = (now - previousIMUTime) / 1000.0;

  previousIMUTime = now;

  if (!readIMU()) {

    if (imuHealthy) {

      imuHealthy = false;

      stopMotors();

      Serial.println("ERR IMU");
    }

    return;
  }

  // A failed IMU requires a firmware restart
  if (!imuHealthy) {
    return;
  }

  accelX = (ax - axBias) * ACCEL_SCALE;
  accelY = (ay - ayBias) * ACCEL_SCALE;
  accelZ = (az - azBias) * ACCEL_SCALE;

  angularX = (gx - gxBias) * GYRO_SCALE;
  angularY = (gy - gyBias) * GYRO_SCALE;
  angularZ = (gz - gzBias) * GYRO_SCALE;

  // Integrate relative yaw in radians
  yaw += angularZ * dt;
}


// ==================================================
// 7. BATTERY MONITORING
// ==================================================

// Read calibrated battery voltage
float readBatteryVoltage() {

  const int SAMPLES = 10;

  long total = 0;

  for (int i = 0; i < SAMPLES; i++) {

    total += analogRead(VOLTAGE_PIN);
  }

  float average = (float)total / SAMPLES;

  return average * ADC_REFERENCE / 1023.0
         * DIVIDER_RATIO * CALIBRATION;
}


// ==================================================
// 8. BUZZER CONTROL
// ==================================================

// Start an audible alert
void startAlert(int buzzes) {

  buzzesRemaining = buzzes;

  buzzerOn = true;

  digitalWrite(BUZZER_PIN, HIGH);

  previousBuzzTime = millis();
  previousAlertTime = millis();
}


// Cancel an audible alert
void stopAlert() {

  digitalWrite(BUZZER_PIN, LOW);

  buzzerOn = false;
  buzzesRemaining = 0;
}


// Update the buzzer without blocking
void updateBuzzer() {

  unsigned long now = millis();

  if (buzzesRemaining == 0) {
    return;
  }

  if (buzzerOn) {

    if (now - previousBuzzTime >= BUZZ_DURATION) {

      digitalWrite(BUZZER_PIN, LOW);

      buzzerOn = false;

      buzzesRemaining--;

      previousBuzzTime = now;
    }
  }
  else {

    if (now - previousBuzzTime >= BUZZ_GAP) {

      digitalWrite(BUZZER_PIN, HIGH);

      buzzerOn = true;

      previousBuzzTime = now;
    }
  }
}


// Update battery voltage and alerts
void updateBattery() {

  unsigned long now = millis();

  if (now - previousBatteryTime < BATTERY_INTERVAL) {
    return;
  }

  previousBatteryTime = now;

  batteryVoltage = readBatteryVoltage();

  int newLevel = batteryLevel;

  // Enter warning states at their thresholds
  if (batteryVoltage <= CRITICAL_BATTERY) {

    newLevel = 2;
  }
  else if (batteryLevel == 2 &&
           batteryVoltage <
           CRITICAL_BATTERY + BATTERY_HYSTERESIS) {

    newLevel = 2;
  }
  else if (batteryVoltage <= LOW_BATTERY) {

    newLevel = 1;
  }
  else if (batteryLevel > 0 &&
           batteryVoltage <
           LOW_BATTERY + BATTERY_HYSTERESIS) {

    newLevel = 1;
  }
  else {

    newLevel = 0;
  }

  // Immediate alert when warning level changes
  if (newLevel != batteryLevel) {

    batteryLevel = newLevel;

    if (batteryLevel > 0) {

      startAlert(batteryLevel);
    }
    else {

      stopAlert();
    }
  }
  else if (batteryLevel == 1 &&
           now - previousAlertTime >= LOW_INTERVAL) {

    startAlert(1);
  }
  else if (batteryLevel == 2 &&
           now - previousAlertTime >= CRITICAL_INTERVAL) {

    startAlert(2);
  }

  // Report battery once per second
  Serial.print("BAT ");
  Serial.print(batteryVoltage, 2);
  Serial.print(" ");
  Serial.println(batteryLevel);
}


// ==================================================
// 9. FIRMWARE SAFETY
// ==================================================

// Stop if movement commands are no longer received
void checkWatchdog() {

  if ((motorsActive || reversalPending) &&
      millis() - lastCommandTime >= WATCHDOG_TIMEOUT) {

    stopMotors();

    Serial.println("WATCHDOG STOP");
  }
}


// ==================================================
// 10. SERIAL COMMAND PROTOCOL
// ==================================================

// Validate a velocity value
bool parseVelocity(char *text, float &value) {

  if (text == NULL) {
    return false;
  }

  char *end;

  value = strtod(text, &end);

  if (end == text ||
      *end != '\0' ||
      !isfinite(value)) {

    return false;
  }

  return abs(value) <= MAX_VELOCITY;
}


// Process a complete command
void processCommand(char *message) {

  char *command = strtok(message, " ");

  if (command == NULL) {
    return;
  }

  if (strcmp(command, "PING") == 0) {

    Serial.println("PONG");
  }

  else if (strcmp(command, "STOP") == 0) {

    stopMotors();

    Serial.println("OK STOP");
  }

  else if (strcmp(command, "VEL") == 0) {

    char *left = strtok(NULL, " ");
    char *right = strtok(NULL, " ");
    char *extra = strtok(NULL, " ");

    float newLeft;
    float newRight;

    if (!parseVelocity(left, newLeft) ||
        !parseVelocity(right, newRight) ||
        extra != NULL) {

      stopMotors();

      Serial.println("ERR VALUE");

      return;
    }

    // Do not allow movement after an IMU failure
    if (!imuHealthy) {

      stopMotors();

      Serial.println("ERR IMU");

      return;
    }

    // Refresh communication watchdog
    lastCommandTime = millis();

    driveVelocity(newLeft, newRight);

    Serial.println("OK VEL");
  }

  else {

    stopMotors();

    Serial.println("ERR COMMAND");
  }
}


// Receive serial characters
void readSerial() {

  // Limit processing per loop to keep other tasks running
  int processed = 0;

  while (Serial.available() && processed < 32) {

    char c = Serial.read();

    processed++;

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {

      if (overflow) {

        stopMotors();

        Serial.println("ERR BUFFER");
      }
      else {

        buffer[bufferIndex] = '\0';

        processCommand(buffer);
      }

      bufferIndex = 0;
      overflow = false;
    }

    else if (!overflow) {

      if (bufferIndex < BUFFER_SIZE - 1) {

        buffer[bufferIndex++] = c;
      }
      else {

        overflow = true;
      }
    }
  }
}


// ==================================================
// 11. TELEMETRY
// ==================================================

// Report sensor measurements to the Raspberry Pi
void publishTelemetry() {

  unsigned long now = millis();

  if (now - previousTelemetryTime <
      TELEMETRY_INTERVAL) {

    return;
  }

  previousTelemetryTime = now;

  long currentLeft;
  long currentRight;

  readEncoders(currentLeft, currentRight);

  // Encoder counts
  Serial.print("ENC ");
  Serial.print(currentLeft);
  Serial.print(" ");
  Serial.println(currentRight);

  // Wheel velocities
  Serial.print("WHEEL ");
  Serial.print(leftVelocity, 3);
  Serial.print(" ");
  Serial.println(rightVelocity, 3);

  // IMU measurements
  if (imuHealthy) {

    Serial.print("IMU ");

    Serial.print(accelX, 3);
    Serial.print(" ");

    Serial.print(accelY, 3);
    Serial.print(" ");

    Serial.print(accelZ, 3);
    Serial.print(" ");

    Serial.print(angularX, 4);
    Serial.print(" ");

    Serial.print(angularY, 4);
    Serial.print(" ");

    Serial.print(angularZ, 4);
    Serial.print(" ");

    Serial.println(yaw, 4);
  }
}


// ==================================================
// 12. SETUP
// ==================================================

void setup() {

  // Disable motor driver immediately
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);

  // Motor pins
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STATUS_LED, OUTPUT);

  disableDrive();

  // Buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  // Battery sensor
  pinMode(VOLTAGE_PIN, INPUT);

  // Wheel encoders
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(LEFT_ENCODER),
    leftEncoderISR,
    RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(RIGHT_ENCODER),
    rightEncoderISR,
    RISING
  );

  // Serial communication
  Serial.begin(115200);

  Serial.println("CHEEP STARTING");

  // Initialize and calibrate IMU
  imuHealthy = initializeIMU();

  if (!imuHealthy) {

    Serial.println("ERR IMU INIT");
  }

  // Initialize timing
  unsigned long now = millis();

  previousControlTime = now;
  previousIMUTime = now;
  previousBatteryTime = now;
  previousTelemetryTime = now;

  lastStopTime = now;

  // Announce successful initialization
  if (imuHealthy) {

    Serial.println("READY");
  }
}


// ==================================================
// 13. MAIN LOOP
// ==================================================

void loop() {

  checkWatchdog();

  readSerial();

  checkWatchdog();

  updateIMU();

  checkWatchdog();

  updateReversal();

  updateMotorControl();

  updateBattery();

  updateBuzzer();

  publishTelemetry();
}
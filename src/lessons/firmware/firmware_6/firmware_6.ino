// Cheep - Lesson 6
// MPU6050 accelerometer and gyroscope calibration

#include <Wire.h>

// MPU6050 I2C address
const int MPU = 0x68;

// Motor driver standby pin
const int STBY = 4;

// Sensor conversion factors
const float GRAVITY = 9.80665;
const float ACCEL_SCALE = GRAVITY / 16384.0;
const float GYRO_SCALE = DEG_TO_RAD / 131.0;

// Raw sensor measurements
int16_t ax, ay, az;
int16_t gx, gy, gz;

// Accelerometer calibration offsets
float axBias = 0.0;
float ayBias = 0.0;
float azBias = 0.0;

// Gyroscope calibration offsets
float gxBias = 0.0;
float gyBias = 0.0;
float gzBias = 0.0;

// Estimated yaw in radians
float yaw = 0.0;

// Measurement timing
const unsigned long INTERVAL = 20;
unsigned long previousTime = 0;

// Display timing
const unsigned long PRINT_INTERVAL = 200;
unsigned long previousPrint = 0;


// Write a value to an MPU6050 register
bool writeRegister(byte reg, byte value) {

  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}


// Read a signed 16-bit sensor value
int16_t readValue() {

  uint16_t highByte = Wire.read();
  uint16_t lowByte = Wire.read();

  return (int16_t)((highByte << 8) | lowByte);
}


// Read accelerometer and gyroscope measurements
bool readIMU() {

  Wire.beginTransmission(MPU);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  if (Wire.requestFrom(MPU, 14, true) != 14) {
    return false;
  }

  // Accelerometer
  ax = readValue();
  ay = readValue();
  az = readValue();

  // Skip temperature measurement
  readValue();

  // Gyroscope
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

  Serial.println("Keep Cheep stationary and level");
  Serial.println("Calibrating IMU...");

  // Collect sensor measurements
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

  // Calculate accelerometer offsets
  axBias = (float)axSum / SAMPLES;
  ayBias = (float)aySum / SAMPLES;

  // Preserve 1g on the Z-axis
  azBias = (float)azSum / SAMPLES - 16384.0;

  // Calculate gyroscope offsets
  gxBias = (float)gxSum / SAMPLES;
  gyBias = (float)gySum / SAMPLES;
  gzBias = (float)gzSum / SAMPLES;

  Serial.println("Calibration complete");

  // Display accelerometer offsets
  Serial.println("Accelerometer bias (m/s^2):");

  Serial.print("X: ");
  Serial.println(axBias * ACCEL_SCALE, 3);

  Serial.print("Y: ");
  Serial.println(ayBias * ACCEL_SCALE, 3);

  Serial.print("Z: ");
  Serial.println(azBias * ACCEL_SCALE, 3);

  // Display gyroscope offsets
  Serial.println("Gyroscope bias (rad/s):");

  Serial.print("X: ");
  Serial.println(gxBias * GYRO_SCALE, 4);

  Serial.print("Y: ");
  Serial.println(gyBias * GYRO_SCALE, 4);

  Serial.print("Z: ");
  Serial.println(gzBias * GYRO_SCALE, 4);

  return true;
}


void setup() {

  Serial.begin(115200);

  // Keep motor driver disabled
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);

  // Start I2C communication
  Wire.begin();
  Wire.setWireTimeout(3000, true);

  Serial.println("Cheep MPU6050 Test");

  // Wake up the MPU6050
  if (!writeRegister(0x6B, 0x00)) {

    Serial.println("MPU6050 not detected!");

    while (true) {}
  }

  // Configure sensor ranges and low-pass filter
  if (!writeRegister(0x1B, 0x00) ||
      !writeRegister(0x1C, 0x00) ||
      !writeRegister(0x1A, 0x03)) {

    Serial.println("MPU6050 configuration failed!");

    while (true) {}
  }

  // Allow sensor to stabilize
  delay(3000);

  // Calibrate both sensors
  if (!calibrateIMU()) {

    Serial.println("Calibration failed!");

    while (true) {}
  }

  previousTime = millis();
  previousPrint = millis();
}


void loop() {

  unsigned long currentTime = millis();

  // Read IMU at 50 Hz
  if (currentTime - previousTime < INTERVAL) {
    return;
  }

  float dt = (currentTime - previousTime) / 1000.0;

  previousTime = currentTime;

  if (!readIMU()) {

    Serial.println("IMU read failed");

    return;
  }

  // Remove accelerometer bias and convert to m/s^2
  float accelX = (ax - axBias) * ACCEL_SCALE;
  float accelY = (ay - ayBias) * ACCEL_SCALE;
  float accelZ = (az - azBias) * ACCEL_SCALE;

  // Remove gyroscope bias and convert to rad/s
  float angularX = (gx - gxBias) * GYRO_SCALE;
  float angularY = (gy - gyBias) * GYRO_SCALE;
  float angularZ = (gz - gzBias) * GYRO_SCALE;

  // Estimate yaw
  yaw += angularZ * dt;

  // Reset yaw when '0' is received
  if (Serial.available()) {

    if (Serial.read() == '0') {
      yaw = 0.0;
    }
  }

  // Display measurements at 5 Hz
  if (currentTime - previousPrint >= PRINT_INTERVAL) {

    previousPrint = currentTime;

    Serial.print("ACC: ");
    Serial.print(accelX, 3);
    Serial.print(", ");
    Serial.print(accelY, 3);
    Serial.print(", ");
    Serial.print(accelZ, 3);

    Serial.print(" | GYRO: ");
    Serial.print(angularX, 3);
    Serial.print(", ");
    Serial.print(angularY, 3);
    Serial.print(", ");
    Serial.print(angularZ, 3);

    Serial.print(" | YAW: ");
    Serial.println(yaw * RAD_TO_DEG, 2);
  }
}
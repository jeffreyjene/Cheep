// Cheep - Basic MPU6050 IMU Test
// Reads acceleration and angular velocity

#include <Wire.h>

const int MPU = 0x68;

int16_t ax, ay, az;
int16_t gx, gy, gz;

void setup() {
  Serial.begin(115200);
  Wire.begin();

  // Keep the motor driver disabled
  pinMode(4, OUTPUT);
  digitalWrite(4, LOW);

  // Wake up the MPU6050
  Wire.beginTransmission(MPU);
  Wire.write(0x6B);
  Wire.write(0);

  if (Wire.endTransmission() != 0) {
    Serial.println("MPU6050 not detected!");
    while (true) {}
  }

  Serial.println("Cheep IMU Test");
}

void loop() {
  // Request accelerometer and gyroscope data
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  Wire.endTransmission(false);

  if (Wire.requestFrom(MPU, 14, true) != 14) {
    Serial.println("IMU read failed");
    delay(500);
    return;
  }

  // Read accelerometer values
  ax = readValue();
  ay = readValue();
  az = readValue();

  // Skip temperature data
  readValue();

  // Read gyroscope values
  gx = readValue();
  gy = readValue();
  gz = readValue();

  // Display acceleration in g
  Serial.print("AX: "); Serial.print(ax / 16384.0);
  Serial.print(" AY: "); Serial.print(ay / 16384.0);
  Serial.print(" AZ: "); Serial.print(az / 16384.0);

  // Display rotation in degrees per second
  Serial.print(" | GX: "); Serial.print(gx / 131.0);
  Serial.print(" GY: "); Serial.print(gy / 131.0);
  Serial.print(" GZ: "); Serial.println(gz / 131.0);

  delay(200);
}

// Combine two bytes into one signed value
int16_t readValue() {
  uint8_t highByte = Wire.read();
  uint8_t lowByte = Wire.read();

  return (int16_t)((highByte << 8) | lowByte);
}
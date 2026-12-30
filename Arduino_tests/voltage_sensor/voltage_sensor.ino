// Cheep - Voltage Sensor and Buzzer Test

const int voltagePin = A0;
const int buzzerPin = 11;
const int standbyPin = 4;

// Voltage sensor calibration factor
const float calibration = 0.93305;

// Low battery warning threshold
const float lowVoltage = 10.5;

void setup() {
  Serial.begin(115200);

  // Disable the motor driver
  pinMode(standbyPin, OUTPUT);
  digitalWrite(standbyPin, LOW);

  // Set up the buzzer
  pinMode(buzzerPin, OUTPUT);
  digitalWrite(buzzerPin, LOW);

  Serial.println("Cheep Voltage Sensor Test");
}

void loop() {
  // Read the analog input
  int reading = analogRead(voltagePin);

  // Calculate the sensor voltage
  float sensorVoltage = reading * (5.0 / 1023.0);

  // Calculate the calibrated battery voltage
  float batteryVoltage = sensorVoltage * 5.0 * calibration;

  // Display the readings
  Serial.print("ADC: ");
  Serial.print(reading);

  Serial.print(" | Sensor: ");
  Serial.print(sensorVoltage, 2);
  Serial.print(" V");

  Serial.print(" | Battery: ");
  Serial.print(batteryVoltage, 2);
  Serial.print(" V");

  // Check for low battery voltage
  if (batteryVoltage < lowVoltage) {
    Serial.println(" | LOW BATTERY");

    digitalWrite(buzzerPin, HIGH);
    delay(200);
    digitalWrite(buzzerPin, LOW);
  }
  else {
    Serial.println(" | NORMAL");
    digitalWrite(buzzerPin, LOW);
  }

  delay(1000);
}
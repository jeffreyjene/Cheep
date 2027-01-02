// Cheep - Lesson 7
// Battery monitoring and audible alerts

// Pin assignments
const int VOLTAGE_PIN = A0;
const int BUZZER_PIN = 11;
const int STBY = 4;

// Voltage sensor configuration
const float ADC_REFERENCE = 5.0;
const float DIVIDER_RATIO = 5.0;
const float CALIBRATION = 0.96007;

// Battery warning thresholds
const float LOW_BATTERY = 10.5;
const float CRITICAL_BATTERY = 10.0;

// Alert intervals
const unsigned long LOW_INTERVAL = 60000;
const unsigned long CRITICAL_INTERVAL = 30000;

// Buzzer timing
const unsigned long BUZZ_DURATION = 200;
const unsigned long BUZZ_GAP = 200;

// Battery monitoring
float batteryVoltage = 0.0;
int batteryLevel = 0;

unsigned long previousBatteryTime = 0;
unsigned long previousAlertTime = 0;

// Buzzer state
bool buzzerOn = false;
int buzzesRemaining = 0;
unsigned long previousBuzzTime = 0;


// Read and average battery voltage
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


// Start an audible alert
void startAlert(int buzzes) {

  buzzesRemaining = buzzes;
  buzzerOn = true;

  digitalWrite(BUZZER_PIN, HIGH);

  previousBuzzTime = millis();
  previousAlertTime = millis();
}


// Update the buzzer without blocking
void updateBuzzer() {

  unsigned long now = millis();

  if (buzzesRemaining == 0) {
    return;
  }

  // Finish the current buzz
  if (buzzerOn) {

    if (now - previousBuzzTime >= BUZZ_DURATION) {

      digitalWrite(BUZZER_PIN, LOW);

      buzzerOn = false;
      buzzesRemaining--;

      previousBuzzTime = now;
    }
  }

  // Start the next buzz after a short gap
  else {

    if (now - previousBuzzTime >= BUZZ_GAP) {

      digitalWrite(BUZZER_PIN, HIGH);

      buzzerOn = true;
      previousBuzzTime = now;
    }
  }
}


// Monitor battery voltage and warning level
void updateBattery() {

  unsigned long now = millis();

  // Measure battery voltage once per second
  if (now - previousBatteryTime < 1000) {
    return;
  }

  previousBatteryTime = now;

  batteryVoltage = readBatteryVoltage();

  // Determine battery warning level
  int newLevel = 0;

  if (batteryVoltage <= CRITICAL_BATTERY) {
    newLevel = 2;
  }
  else if (batteryVoltage <= LOW_BATTERY) {
    newLevel = 1;
  }

  // Sound an immediate alert when the level changes
  if (newLevel != batteryLevel) {

    batteryLevel = newLevel;

    if (batteryLevel > 0) {
      startAlert(batteryLevel);
    }
    else {
      digitalWrite(BUZZER_PIN, LOW);
      buzzerOn = false;
      buzzesRemaining = 0;
    }
  }

  // Repeat low-battery alert every 60 seconds
  if (batteryLevel == 1 &&
      now - previousAlertTime >= LOW_INTERVAL) {

    startAlert(1);
  }

  // Repeat critical-battery alert every 30 seconds
  if (batteryLevel == 2 &&
      now - previousAlertTime >= CRITICAL_INTERVAL) {

    startAlert(2);
  }

  // Display battery information
  Serial.print("Battery: ");
  Serial.print(batteryVoltage, 2);
  Serial.print(" V | ");

  if (batteryLevel == 2) {
    Serial.println("CRITICAL");
  }
  else if (batteryLevel == 1) {
    Serial.println("LOW");
  }
  else {
    Serial.println("OK");
  }
}


void setup() {

  Serial.begin(115200);

  // Keep motor driver disabled
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);

  // Configure voltage sensor
  pinMode(VOLTAGE_PIN, INPUT);

  // Configure buzzer
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);

  Serial.println("Cheep Battery Monitor");
}


void loop() {

  updateBattery();
  updateBuzzer();
}
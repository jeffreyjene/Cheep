// Cheep - Basic Motor Test
// Arduino Nano and TB6612FNG motor driver

// Left motor pins
const int PWMA = 5;
const int AIN1 = 7;
const int AIN2 = 8;

// Right motor pins
const int PWMB = 6;
const int BIN1 = 9;
const int BIN2 = 10;

// Motor driver enable pin
const int STBY = 4;

// Motor speed: 0 = stopped, 255 = full speed
const int SPEED = 150;

void setup() {
  // Configure motor control pins as outputs
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(STBY, OUTPUT);

  // Enable the motor driver
  digitalWrite(STBY, HIGH);
}

void loop() {
  // Move both motors forward
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, LOW);

  analogWrite(PWMA, SPEED);
  analogWrite(PWMB, SPEED);

  delay(2000);

  // Stop both motors
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);

  delay(1000);

  // Move both motors backward
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, HIGH);

  analogWrite(PWMA, SPEED);
  analogWrite(PWMB, SPEED);

  delay(2000);

  // Stop both motors
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);

  delay(1000);
}
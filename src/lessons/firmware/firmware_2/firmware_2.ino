// Cheep - Lesson 2
// Motor control with the TB6612FNG

// Motor driver pin assignments
const int STBY = 4;

// Left motor
const int PWMA = 5;
const int AIN1 = 7;
const int AIN2 = 8;

// Right motor
const int PWMB = 6;
const int BIN1 = 9;
const int BIN2 = 10;

// Motor test speed
const int SPEED = 150;


// Control an individual motor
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


// Initialize the hardware
void setup() {

  Serial.begin(115200);

  // Disable the motor driver
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);

  // Configure motor control pins
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  // Set both motors to zero
  drive(0, 0);

  Serial.println("Cheep motor test");

  // Wait before starting the test
  delay(3000);

  // Enable the motor driver
  digitalWrite(STBY, HIGH);

  // Move forward
  Serial.println("Forward");
  drive(SPEED, SPEED);
  delay(2000);

  drive(0, 0);
  delay(1000);

  // Move backward
  Serial.println("Backward");
  drive(-SPEED, -SPEED);
  delay(2000);

  drive(0, 0);
  delay(1000);

  // Rotate left
  Serial.println("Rotate left");
  drive(-SPEED, SPEED);
  delay(2000);

  drive(0, 0);
  delay(1000);

  // Rotate right
  Serial.println("Rotate right");
  drive(SPEED, -SPEED);
  delay(2000);

  // Stop and disable the motors
  drive(0, 0);
  digitalWrite(STBY, LOW);

  Serial.println("Motor test complete");
}


void loop() {
  // Nothing to repeat
}
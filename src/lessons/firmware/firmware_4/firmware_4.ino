// Cheep - Lesson 4
// Measuring wheel velocity

// Motor driver pins
const int STBY = 4;

const int PWMA = 5;
const int AIN1 = 7;
const int AIN2 = 8;

const int PWMB = 6;
const int BIN1 = 9;
const int BIN2 = 10;

// Encoder pins
const int LEFT_ENCODER = 2;
const int RIGHT_ENCODER = 3;

// Wheel parameters
const float WHEEL_DIAMETER = 0.065;
const int TICKS_PER_REV = 20;

const float WHEEL_CIRCUMFERENCE = PI * WHEEL_DIAMETER;
const float DISTANCE_PER_TICK =
  WHEEL_CIRCUMFERENCE / TICKS_PER_REV;

// Encoder counters
volatile long leftTicks = 0;
volatile long rightTicks = 0;

// Estimated wheel directions
volatile int8_t leftDirection = 0;
volatile int8_t rightDirection = 0;

// Previous encoder counts
long previousLeft = 0;
long previousRight = 0;

// Velocity measurement timing
const unsigned long INTERVAL = 500;
unsigned long previousTime = 0;

// Motor test timeout
const unsigned long RUN_TIME = 5000;
unsigned long motorStartTime = 0;
bool motorsRunning = false;


// Encoder interrupts
void leftEncoder() {
  leftTicks += leftDirection;
}

void rightEncoder() {
  rightTicks += rightDirection;
}


// Determine motor direction
int8_t getDirection(int speed) {

  if (speed > 0) return 1;
  if (speed < 0) return -1;

  return 0;
}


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

  leftDirection = getDirection(left);
  rightDirection = getDirection(right);

  setMotor(PWMA, AIN1, AIN2, left);
  setMotor(PWMB, BIN1, BIN2, right);
}


// Stop and disable the motors
void stopMotors() {

  drive(0, 0);
  digitalWrite(STBY, LOW);

  motorsRunning = false;
}


// Start a timed motor test
void startMotors(int left, int right) {

  // Require the previous test to finish first
  if (motorsRunning) {
    Serial.println("Stop motors first");
    return;
  }

  drive(left, right);
  digitalWrite(STBY, HIGH);

  motorStartTime = millis();
  motorsRunning = true;
}


// Read commands from the serial monitor
void readCommands() {

  if (Serial.available() == 0) return;

  char command = Serial.read();

  switch (command) {

    case '1':
      startMotors(100, 100);
      break;

    case '2':
      startMotors(150, 150);
      break;

    case '3':
      startMotors(200, 200);
      break;

    case '4':
      startMotors(-150, -150);
      break;

    case '5':
      startMotors(-150, 150);
      break;

    case '6':
      startMotors(150, -150);
      break;

    case '0':
      stopMotors();
      break;
  }
}


// Calculate and display wheel velocity
void measureVelocity() {

  unsigned long currentTime = millis();

  // Wait until the measurement interval has elapsed
  if (currentTime - previousTime < INTERVAL) return;

  // Convert elapsed time to seconds
  float dt = (currentTime - previousTime) / 1000.0;

  previousTime = currentTime;

  // Safely copy encoder counters
  noInterrupts();

  long left = leftTicks;
  long right = rightTicks;

  interrupts();

  // Calculate new encoder ticks
  long leftDelta = left - previousLeft;
  long rightDelta = right - previousRight;

  previousLeft = left;
  previousRight = right;

  // Calculate RPM
  float leftRPM =
    (float)leftDelta / TICKS_PER_REV / dt * 60.0;

  float rightRPM =
    (float)rightDelta / TICKS_PER_REV / dt * 60.0;

  // Calculate linear wheel velocity in m/s
  float leftVelocity = leftDelta * DISTANCE_PER_TICK / dt;
  float rightVelocity = rightDelta * DISTANCE_PER_TICK / dt;

  // Display measurements
  Serial.print("L RPM: ");
  Serial.print(leftRPM, 1);

  Serial.print(" | R RPM: ");
  Serial.print(rightRPM, 1);

  Serial.print(" | L m/s: ");
  Serial.print(leftVelocity, 3);

  Serial.print(" | R m/s: ");
  Serial.println(rightVelocity, 3);
}


void setup() {

  Serial.begin(115200);

  // Disable motor driver
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);

  // Configure motor pins
  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  stopMotors();

  // Configure encoder inputs
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);

  // Attach encoder interrupts
  attachInterrupt(
    digitalPinToInterrupt(LEFT_ENCODER),
    leftEncoder,
    RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(RIGHT_ENCODER),
    rightEncoder,
    RISING
  );

  previousTime = millis();

  Serial.println("Cheep wheel velocity test");
  Serial.println("1 - Forward PWM 100");
  Serial.println("2 - Forward PWM 150");
  Serial.println("3 - Forward PWM 200");
  Serial.println("4 - Reverse");
  Serial.println("5 - Rotate left");
  Serial.println("6 - Rotate right");
  Serial.println("0 - Stop");
}


void loop() {

  readCommands();

  // Automatically stop after five seconds
  if (motorsRunning &&
      millis() - motorStartTime >= RUN_TIME) {

    stopMotors();
  }

  measureVelocity();
}
// Cheep - Lesson 5
// Closed-loop motor speed control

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

const float DISTANCE_PER_TICK =
  PI * WHEEL_DIAMETER / TICKS_PER_REV;

// Controller parameters
const float KP = 100.0;
const float KI = 60.0;

const float FF_OFFSET = 15.0;
const float FF_GAIN = 310.0;

const float MAX_VELOCITY = 0.30;

// Timing
const unsigned long INTERVAL = 500;
const unsigned long RUN_TIME = 10000;

unsigned long previousTime = 0;
unsigned long motorStartTime = 0;

bool motorsRunning = false;

// Encoder counters
volatile unsigned long leftTicks = 0;
volatile unsigned long rightTicks = 0;

unsigned long previousLeft = 0;
unsigned long previousRight = 0;

// Target wheel velocities
float leftTarget = 0.0;
float rightTarget = 0.0;

// Measured wheel velocities
float leftVelocity = 0.0;
float rightVelocity = 0.0;

// Accumulated controller errors
float leftIntegral = 0.0;
float rightIntegral = 0.0;

// Motor PWM values
int leftPWM = 0;
int rightPWM = 0;


// Encoder interrupts
void leftEncoder() {
  leftTicks++;
}

void rightEncoder() {
  rightTicks++;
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

  setMotor(PWMA, AIN1, AIN2, left);
  setMotor(PWMB, BIN1, BIN2, right);
}


// Estimate the required PWM
float feedforward(float target) {

  if (target == 0.0) return 0.0;

  return FF_OFFSET + FF_GAIN * abs(target);
}


// Calculate PWM using PI control
int calculatePWM(float target, float measured,
                 float &integral, float dt) {

  // Reset the controller when stopped
  if (target == 0.0) {
    integral = 0.0;
    return 0;
  }

  // Calculate speed error
  float error = abs(target) - abs(measured);

  // Proportional correction
  float proportional = KP * error;

  // Accumulate error
  integral += error * dt;

  // Limit accumulated error
  integral = constrain(integral, -1.0, 1.0);

  // Integral correction
  float correction = KI * integral;

  // Combine feedforward and feedback
  float output =
    feedforward(target) + proportional + correction;

  // Limit PWM to the valid range
  output = constrain(output, 0.0, 255.0);

  // Apply the requested direction
  if (target < 0.0) {
    output = -output;
  }

  return (int)output;
}


// Stop and disable the motors
void stopMotors() {

  digitalWrite(STBY, LOW);

  leftTarget = 0.0;
  rightTarget = 0.0;

  leftIntegral = 0.0;
  rightIntegral = 0.0;

  leftPWM = 0;
  rightPWM = 0;

  drive(0, 0);

  motorsRunning = false;
}


// Set the requested wheel velocities
void driveVelocity(float left, float right) {

  // Finish the previous test before starting another
  if (motorsRunning) {
    Serial.println("Stop motors first");
    return;
  }

  leftTarget = constrain(
    left, -MAX_VELOCITY, MAX_VELOCITY
  );

  rightTarget = constrain(
    right, -MAX_VELOCITY, MAX_VELOCITY
  );

  leftIntegral = 0.0;
  rightIntegral = 0.0;

  // Start with estimated PWM
  leftPWM = feedforward(leftTarget);
  rightPWM = feedforward(rightTarget);

  if (leftTarget < 0) leftPWM = -leftPWM;
  if (rightTarget < 0) rightPWM = -rightPWM;

  // Start a fresh encoder measurement
  noInterrupts();

  previousLeft = leftTicks;
  previousRight = rightTicks;

  interrupts();

  previousTime = millis();

  drive(leftPWM, rightPWM);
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
      driveVelocity(0.10, 0.10);
      break;

    case '2':
      driveVelocity(0.20, 0.20);
      break;

    case '3':
      driveVelocity(0.30, 0.30);
      break;

    case '4':
      driveVelocity(-0.20, -0.20);
      break;

    case '5':
      driveVelocity(-0.20, 0.20);
      break;

    case '6':
      driveVelocity(0.20, -0.20);
      break;

    case '0':
      stopMotors();
      break;
  }
}


// Measure velocity and update motor controllers
void updateControl() {

  unsigned long currentTime = millis();

  if (currentTime - previousTime < INTERVAL) return;

  // Calculate elapsed time
  float dt = (currentTime - previousTime) / 1000.0;

  previousTime = currentTime;

  // Safely copy encoder counters
  noInterrupts();

  unsigned long left = leftTicks;
  unsigned long right = rightTicks;

  interrupts();

  // Calculate new encoder ticks
  unsigned long leftDelta = left - previousLeft;
  unsigned long rightDelta = right - previousRight;

  previousLeft = left;
  previousRight = right;

  // Calculate wheel speed in m/s
  leftVelocity = leftDelta * DISTANCE_PER_TICK / dt;
  rightVelocity = rightDelta * DISTANCE_PER_TICK / dt;

  // Estimate direction from the requested movement
  if (leftTarget < 0) leftVelocity = -leftVelocity;
  if (rightTarget < 0) rightVelocity = -rightVelocity;

  // Update the controllers
  if (motorsRunning) {

    leftPWM = calculatePWM(
      leftTarget, leftVelocity, leftIntegral, dt
    );

    rightPWM = calculatePWM(
      rightTarget, rightVelocity, rightIntegral, dt
    );

    drive(leftPWM, rightPWM);
  }

  // Display left motor data
  Serial.print("L Target: ");
  Serial.print(leftTarget, 3);

  Serial.print(" Actual: ");
  Serial.print(leftVelocity, 3);

  Serial.print(" PWM: ");
  Serial.print(leftPWM);

  // Display right motor data
  Serial.print(" | R Target: ");
  Serial.print(rightTarget, 3);

  Serial.print(" Actual: ");
  Serial.print(rightVelocity, 3);

  Serial.print(" PWM: ");
  Serial.println(rightPWM);
}


void setup() {

  Serial.begin(115200);

  // Disable the motor driver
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

  Serial.println("Cheep PI motor controller");
  Serial.println("1 - Forward 0.10 m/s");
  Serial.println("2 - Forward 0.20 m/s");
  Serial.println("3 - Forward 0.30 m/s");
  Serial.println("4 - Reverse 0.20 m/s");
  Serial.println("5 - Rotate left");
  Serial.println("6 - Rotate right");
  Serial.println("0 - Stop");
}


void loop() {

  readCommands();

  // Automatically stop after ten seconds
  if (motorsRunning &&
      millis() - motorStartTime >= RUN_TIME) {

    stopMotors();
  }

  updateControl();
}
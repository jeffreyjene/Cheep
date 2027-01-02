// Cheep - Lesson 3
// Reading the wheel encoders

// Pin assignments
const int STBY = 4;
const int LEFT_ENCODER = 2;
const int RIGHT_ENCODER = 3;

// Encoder counters
volatile unsigned long leftTicks = 0;
volatile unsigned long rightTicks = 0;


// Left encoder interrupt
void leftEncoder() {
  leftTicks++;
}


// Right encoder interrupt
void rightEncoder() {
  rightTicks++;
}


void setup() {

  Serial.begin(115200);

  // Disable the motor driver
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);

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

  Serial.println("Cheep encoder test");
}


void loop() {

  // Safely copy the encoder counters
  noInterrupts();

  unsigned long left = leftTicks;
  unsigned long right = rightTicks;

  interrupts();

  // Display the encoder counts
  Serial.print("Left: ");
  Serial.print(left);

  Serial.print(" | Right: ");
  Serial.println(right);

  delay(500);
}
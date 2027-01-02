// Cheep - Basic Wheel Encoder Test
// Counts pulses from both wheel encoders

const int LEFT_ENCODER = 2;
const int RIGHT_ENCODER = 3;

// Store the number of encoder pulses
volatile unsigned long leftCount = 0;
volatile unsigned long rightCount = 0;

// Called when the left encoder detects a pulse
void leftPulse() {
  leftCount++;
}

// Called when the right encoder detects a pulse
void rightPulse() {
  rightCount++;
}

void setup() {
  Serial.begin(115200);

  // Configure encoder pins as inputs
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);

  // Keep the motor driver disabled
  pinMode(4, OUTPUT);
  digitalWrite(4, LOW);

  // Count pulses using hardware interrupts
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER),
                  leftPulse, RISING);

  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER),
                  rightPulse, RISING);

  Serial.println("Cheep Encoder Test");
}

void loop() {
  // Safely copy the pulse counts
  noInterrupts();
  unsigned long left = leftCount;
  unsigned long right = rightCount;
  interrupts();

  // Display the pulse counts
  Serial.print("Left: ");
  Serial.print(left);

  Serial.print("  Right: ");
  Serial.println(right);

  delay(500);
}
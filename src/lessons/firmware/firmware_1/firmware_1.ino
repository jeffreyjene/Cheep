// Cheep - Lesson 1
// Basic firmware and serial communication

void setup() {
  // Disable the motor driver
  pinMode(4, OUTPUT);
  digitalWrite(4, LOW);

  // Start serial communication
  Serial.begin(115200);

  Serial.println("Cheep firmware started");
}

void loop() {
  // Send a message every second
  Serial.println("Cheep is running");

  delay(1000);
}
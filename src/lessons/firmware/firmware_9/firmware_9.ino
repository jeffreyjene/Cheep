// Cheep - Lesson 9
// Firmware safety and communication watchdog

#include <stdlib.h>
#include <string.h>
#include <math.h>

// Pin assignments
const int STBY = 4;
const int STATUS_LED = LED_BUILTIN;

// Safety configuration
const float MAX_VELOCITY = 0.30;
const unsigned long WATCHDOG_TIMEOUT = 500;

// Requested wheel velocities
float leftTarget = 0.0;
float rightTarget = 0.0;

// Watchdog variables
unsigned long lastCommandTime = 0;
bool motorsActive = false;

// Serial receive buffer
const int BUFFER_SIZE = 64;
char buffer[BUFFER_SIZE];
int bufferIndex = 0;

bool overflow = false;


// Stop the motors
void stopMotors() {

  digitalWrite(STBY, LOW);
  digitalWrite(STATUS_LED, LOW);

  leftTarget = 0.0;
  rightTarget = 0.0;

  motorsActive = false;
}


// Check the communication watchdog
void checkWatchdog() {

  if (motorsActive &&
      millis() - lastCommandTime >= WATCHDOG_TIMEOUT) {

    stopMotors();

    Serial.println("WATCHDOG STOP");
  }
}


// Convert text into a valid wheel velocity
bool parseVelocity(char *text, float &value) {

  if (text == NULL) {
    return false;
  }

  char *end;

  value = strtod(text, &end);

  if (end == text || *end != '\0' || !isfinite(value)) {
    return false;
  }

  return abs(value) <= MAX_VELOCITY;
}


// Process a complete serial command
void processCommand(char *message) {

  char *command = strtok(message, " ");

  if (command == NULL) {
    return;
  }

  // Communication test
  if (strcmp(command, "PING") == 0) {

    Serial.println("PONG");
  }

  // Stop command
  else if (strcmp(command, "STOP") == 0) {

    stopMotors();

    Serial.println("OK STOP");
  }

  // Velocity command
  else if (strcmp(command, "VEL") == 0) {

    char *left = strtok(NULL, " ");
    char *right = strtok(NULL, " ");
    char *extra = strtok(NULL, " ");

    float newLeft;
    float newRight;

    // Stop if the command is invalid
    if (!parseVelocity(left, newLeft) ||
        !parseVelocity(right, newRight) ||
        extra != NULL) {

      stopMotors();

      Serial.println("ERR VALUE");
      return;
    }

    // Stop if both requested velocities are zero
    if (newLeft == 0.0 && newRight == 0.0) {

      stopMotors();

      Serial.println("OK VEL");
      return;
    }

    // Store the requested velocities
    leftTarget = newLeft;
    rightTarget = newRight;

    // Reset the watchdog timer
    lastCommandTime = millis();

    motorsActive = true;

    // Simulate motor activation using the LED
    digitalWrite(STATUS_LED, HIGH);

    Serial.println("OK VEL");
  }

  // Unknown command
  else {

    stopMotors();

    Serial.println("ERR COMMAND");
  }
}


// Receive serial characters
void readSerial() {

  while (Serial.available()) {

    char c = Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {

      if (overflow) {

        stopMotors();

        Serial.println("ERR BUFFER");
      }
      else {

        buffer[bufferIndex] = '\0';

        processCommand(buffer);
      }

      bufferIndex = 0;
      overflow = false;
    }

    else if (!overflow) {

      if (bufferIndex < BUFFER_SIZE - 1) {

        buffer[bufferIndex++] = c;
      }
      else {

        overflow = true;
      }
    }
  }
}


void setup() {

  // Disable motor driver immediately
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);

  pinMode(STATUS_LED, OUTPUT);

  stopMotors();

  Serial.begin(115200);

  Serial.println("READY");
}


void loop() {

  checkWatchdog();
  readSerial();
  checkWatchdog();
}
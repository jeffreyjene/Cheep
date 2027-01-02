// Cheep - Lesson 8
// Serial command protocol

#include <stdlib.h>
#include <string.h>
#include <math.h>

// Motor driver standby pin
const int STBY = 4;

// Maximum permitted wheel velocity (m/s)
const float MAX_VELOCITY = 0.30;

// Requested wheel velocities
float leftTarget = 0.0;
float rightTarget = 0.0;

// Serial receive buffer
const int BUFFER_SIZE = 64;
char buffer[BUFFER_SIZE];
int bufferIndex = 0;

bool overflow = false;


// Convert text into a valid wheel velocity
bool parseVelocity(char *text, float &value) {

  if (text == NULL) {
    return false;
  }

  char *end;

  value = strtod(text, &end);

  // Reject invalid numbers
  if (end == text || *end != '\0' || !isfinite(value)) {
    return false;
  }

  // Check velocity limits
  return abs(value) <= MAX_VELOCITY;
}


// Process a complete command
void processCommand(char *message) {

  // Extract the command name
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

    leftTarget = 0.0;
    rightTarget = 0.0;

    Serial.println("OK STOP");
  }

  // Wheel velocity command
  else if (strcmp(command, "VEL") == 0) {

    // Extract the two velocity values
    char *left = strtok(NULL, " ");
    char *right = strtok(NULL, " ");
    char *extra = strtok(NULL, " ");

    float newLeft;
    float newRight;

    // Validate both values
    if (!parseVelocity(left, newLeft) ||
        !parseVelocity(right, newRight) ||
        extra != NULL) {

      Serial.println("ERR VALUE");
      return;
    }

    // Store the requested velocities
    leftTarget = newLeft;
    rightTarget = newRight;

    Serial.println("OK VEL");

    // Display targets for testing
    Serial.print("TARGET ");
    Serial.print(leftTarget, 3);
    Serial.print(" ");
    Serial.println(rightTarget, 3);
  }

  // Unknown command
  else {

    Serial.println("ERR COMMAND");
  }
}


// Receive serial characters
void readSerial() {

  while (Serial.available()) {

    char c = Serial.read();

    // Ignore carriage return
    if (c == '\r') {
      continue;
    }

    // Newline marks the end of a command
    if (c == '\n') {

      if (overflow) {

        Serial.println("ERR BUFFER");
      }
      else {

        buffer[bufferIndex] = '\0';

        processCommand(buffer);
      }

      // Prepare for the next command
      bufferIndex = 0;
      overflow = false;
    }

    // Store incoming characters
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

  Serial.begin(115200);

  // Keep motor driver disabled during testing
  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);

  Serial.println("READY");
}


void loop() {

  readSerial();
}
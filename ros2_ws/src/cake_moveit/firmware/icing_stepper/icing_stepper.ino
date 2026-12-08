// Serial-controlled adaptation of scripts/StepperMotorCode.
// No movement at boot. Place the plunger at its verified start before powering on.
#include <Arduino.h>
#include <string.h>

const int stepPin = 2, dirPin = 5;
const bool DOWN = LOW;
const float STEPS_PER_MM = 200.0 * 32 / 8.0;
const float TRAVEL_MM = 68.0;
const unsigned long MAX_STEPS = (unsigned long)(TRAVEL_MM * STEPS_PER_MM);
const unsigned long WATCHDOG_MS = 750;
unsigned long steps = 0, lastContact = 0, lastStep = 0;
unsigned long periodUs = (unsigned long)(1000000.0 / (1.5 * STEPS_PER_MM));
bool dispensing = false;
const char *fault = nullptr;
char command[24];
byte used = 0;
bool overflow = false;

void stopMotor() {
  // Disable stepping immediately and force the STEP output low.
  dispensing = false;
  digitalWrite(stepPin, LOW);
}

void fail(const char *reason) {
  // Latch a safety failure and report it to the ROS serial adapter.
  stopMotor();
  fault = reason;
  Serial.print("ERR "); Serial.println(reason);
}

void handleCommand() {
  // Interpret one complete newline-delimited command from the host computer.
  command[used] = '\0';
  // HELLO and OFF are safe because neither command starts motion.
  if (!strcmp(command, "OFF") || !strcmp(command, "HELLO")) {
    stopMotor();
    Serial.print("ACK "); Serial.println(command);
  } else if (!strncmp(command, "RATE ", 5)) {
    // Convert the requested plunger speed into a step-pulse period.
    float rate = atof(command + 5);
    if (rate < 0.05 || rate > 5.0) { fail("COMMAND"); return; }
    periodUs = (unsigned long)(1000000.0 / (rate * STEPS_PER_MM));
    Serial.print("ACK "); Serial.println(command);
  } else if (!strcmp(command, "ON") || !strcmp(command, "PING")) {
    // Reject motion and heartbeat commands after any latched firmware fault.
    if (fault) {
      Serial.print("ERR "); Serial.println(fault);
      return;
    }
    // Start only when travel remains, preserving the previous step count.
    if (!strcmp(command, "ON")) {
      if (steps >= MAX_STEPS) { fail("LIMIT"); return; }
      if (!dispensing) lastStep = micros();
      dispensing = true;
    }
    lastContact = millis();
    Serial.print("ACK "); Serial.println(command);
  } else {
    fail("COMMAND");
  }
}

void setup() {
  // Initialize outputs in the stopped state before opening the serial link.
  pinMode(stepPin, OUTPUT); pinMode(dirPin, OUTPUT);
  stopMotor();
  digitalWrite(dirPin, DOWN);
  Serial.begin(115200);
}

void loop() {
  // Bound serial work so stepping and the watchdog cannot be starved by input.
  for (byte n = 0; n < 16 && Serial.available(); ++n) {
    char c = Serial.read();
    // Ignore carriage returns so Unix and Windows line endings both work.
    if (c == '\r') continue;
    // Execute a command only after receiving its newline terminator.
    if (c == '\n') {
      if (overflow) fail("COMMAND");
      else handleCommand();
      used = 0; overflow = false;
    } else if (used < sizeof(command) - 1) {
      // Accumulate characters while reserving space for a terminating null.
      command[used++] = c;
    } else {
      overflow = true;
    }
  }
  // Avoid all stepping work while extrusion is disabled.
  if (!dispensing) return;
  // Stop independently if ROS stops sending heartbeat commands.
  if ((unsigned long)(millis() - lastContact) >= WATCHDOG_MS) {
    fail("WATCHDOG"); return;
  }
  unsigned long now = micros();
  // Emit at most one pulse per loop iteration at the configured rate.
  if ((unsigned long)(now - lastStep) >= periodUs) {
    lastStep = now;  // Never burst to catch up after delayed processing.
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(3);
    digitalWrite(stepPin, LOW);
    if (++steps >= MAX_STEPS) fail("LIMIT");
  }
}

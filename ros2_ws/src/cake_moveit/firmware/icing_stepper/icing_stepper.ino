// Serial-controlled adaptation of scripts/StepperMotorCode.
// No movement at boot. Place the plunger at its verified start before powering on.
#include <Arduino.h>
#include <string.h>

const int stepPin = 2, dirPin = 5;
const bool DOWN = LOW;
const float STEPS_PER_MM = 200.0 * 32 / 8.0;
const float TRAVEL_MM = 52.0;
const unsigned long MAX_STEPS = (unsigned long)(TRAVEL_MM * STEPS_PER_MM);
const unsigned long WATCHDOG_MS = 750;
unsigned long steps = 0, lastContact = 0, lastStep = 0;
unsigned long periodUs = (unsigned long)(1000000.0 / (0.25 * STEPS_PER_MM));
bool dispensing = false;
const char *fault = nullptr;
char command[24];
byte used = 0;
bool overflow = false;

void stopMotor() {
  dispensing = false;
  digitalWrite(stepPin, LOW);
}

void fail(const char *reason) {
  stopMotor();
  fault = reason;
  Serial.print("ERR "); Serial.println(reason);
}

void handleCommand() {
  command[used] = '\0';
  if (!strcmp(command, "OFF") || !strcmp(command, "HELLO")) {
    stopMotor();
    Serial.print("ACK "); Serial.println(command);
  } else if (!strncmp(command, "RATE ", 5)) {
    float rate = atof(command + 5);
    if (rate < 0.05 || rate > 5.0) { fail("COMMAND"); return; }
    periodUs = (unsigned long)(1000000.0 / (rate * STEPS_PER_MM));
    Serial.print("ACK "); Serial.println(command);
  } else if (!strcmp(command, "ON") || !strcmp(command, "PING")) {
    if (fault) {
      Serial.print("ERR "); Serial.println(fault);
      return;
    }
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
  pinMode(stepPin, OUTPUT); pinMode(dirPin, OUTPUT);
  stopMotor();
  digitalWrite(dirPin, DOWN);
  Serial.begin(115200);
}

void loop() {
  // Bound serial work so stepping and the watchdog cannot be starved by input.
  for (byte n = 0; n < 16 && Serial.available(); ++n) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (overflow) fail("COMMAND");
      else handleCommand();
      used = 0; overflow = false;
    } else if (used < sizeof(command) - 1) {
      command[used++] = c;
    } else {
      overflow = true;
    }
  }
  if (!dispensing) return;
  if ((unsigned long)(millis() - lastContact) >= WATCHDOG_MS) {
    fail("WATCHDOG"); return;
  }
  unsigned long now = micros();
  if ((unsigned long)(now - lastStep) >= periodUs) {
    lastStep = now;  // Never burst to catch up after delayed processing.
    digitalWrite(stepPin, HIGH);
    delayMicroseconds(3);
    digitalWrite(stepPin, LOW);
    if (++steps >= MAX_STEPS) fail("LIMIT");
  }
}

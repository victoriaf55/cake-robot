// Dispense stroke, pause, return to the start position, stop.
const int stepPin = 2, dirPin = 5;
const float STEPS_PER_MM = 200.0 * 32 / 8.0;   // 1/32 step: 800 steps/mm
const float SPEED_MM_S   = 2.0;                 // dispense speed
const float RETURN_MM_S  = 5.0;                 // return speed
const float TRAVEL_MM    = 52.0;
const float RETURN_SHORT = 2;                 // stop 0.5 mm below the collar
const bool  DOWN = LOW;                         // the direction you confirmed

void move(bool dir, float mm, float speed) {
  digitalWrite(dirPin, dir);
  delayMicroseconds(10);                        // let DIR settle before stepping
  long steps = lround(mm * STEPS_PER_MM);
  unsigned long period = 1e6 / (speed * STEPS_PER_MM), t = micros();
  for (long i = 0; i < steps; i++) {
    digitalWrite(stepPin, HIGH); delayMicroseconds(3); digitalWrite(stepPin, LOW);
    t += period; while ((long)(micros() - t) < 0) {}
  }
}

void setup() {
  pinMode(stepPin, OUTPUT); pinMode(dirPin, OUTPUT);
  delay(2000);
  move(DOWN,  TRAVEL_MM, SPEED_MM_S);                  // dispense
  delay(5000);
  move(!DOWN, TRAVEL_MM - RETURN_SHORT, RETURN_MM_S);  // back to the start
}
void loop() {}

// Stand-in for a hobby servo: it only remembers the angle it was sent to.
#pragma once

#include <Arduino.h>

void servoMoved(int pin, int angle);

class Servo {
 public:
  void setPeriodHertz(int) {}
  // Returns the channel, and 0 is a good one. Pins from 34 on can only read.
  int attach(int p, int, int) { if (p < 34) pin = p; return 0; }
  bool attached() { return pin >= 0; }
  void write(int angle) { servoMoved(pin, constrain(angle, 0, 180)); }
 private:
  int pin = -1;
};

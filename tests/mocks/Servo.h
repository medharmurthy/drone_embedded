#ifndef HELIOS_MOCK_SERVO_H
#define HELIOS_MOCK_SERVO_H

#include "Arduino.h"

class Servo {
 public:
  int attachedPin = -1;
  int minUs = 0;
  int maxUs = 0;
  int lastAngle = -1;
  bool attached = false;

  void attach(int pin, int mn, int mx) {
    attachedPin = pin;
    minUs = mn;
    maxUs = mx;
    attached = true;
  }
  void write(int angle) { lastAngle = angle; }
  void reset() {
    attachedPin = -1;
    minUs = 0;
    maxUs = 0;
    lastAngle = -1;
    attached = false;
  }
};

#endif

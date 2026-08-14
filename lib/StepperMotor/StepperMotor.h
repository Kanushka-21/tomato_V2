#pragma once

#include <Arduino.h>

// Non-blocking step/dir driver for a DM542-style stepper driver.
// call update() every loop() iteration -- it does the pulse timing itself,
// so it never blocks like delay()/delayMicroseconds() would.
class StepperMotor {
public:
  // stepPin -> driver PUL+, dirPin -> driver DIR+
  StepperMotor(int stepPin, int dirPin);

  void begin();

  // sign of speed sets direction, magnitude sets steps/sec. 0 stops.
  void run(int speed);

  void stop();

  // must be called every loop() to actually generate step pulses
  void update();

private:
  int _stepPin;
  int _dirPin;
  unsigned long _stepIntervalUs; // 0 = stopped, else time between pin toggles
  unsigned long _lastStepTime;
  bool _stepPinState;
};

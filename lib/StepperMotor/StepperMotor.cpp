#include "StepperMotor.h"

StepperMotor::StepperMotor(int stepPin, int dirPin)
    : _stepPin(stepPin), _dirPin(dirPin), _stepIntervalUs(0),
      _lastStepTime(0), _stepPinState(false) {}

void StepperMotor::begin() {
  pinMode(_stepPin, OUTPUT);
  pinMode(_dirPin, OUTPUT);
  digitalWrite(_stepPin, LOW);
  digitalWrite(_dirPin, LOW);
}

void StepperMotor::run(int speed) {
  if (speed == 0) {
    _stepIntervalUs = 0;
    return;
  }

  digitalWrite(_dirPin, speed >= 0 ? HIGH : LOW);

  // Two pin toggles per step, so the toggle rate is 2x the step rate.
  // Clamp to at least 1us so a very high speed doesn't round down to 0,
  // which update() would treat as "stopped".
  unsigned long interval = (unsigned long)(1000000.0f / (2.0f * abs(speed)));
  _stepIntervalUs = interval == 0 ? 1 : interval;
}

void StepperMotor::stop() { _stepIntervalUs = 0; }

void StepperMotor::update() {
  if (_stepIntervalUs == 0) {
    return;
  }
  unsigned long now = micros();
  if (now - _lastStepTime >= _stepIntervalUs) {
    _lastStepTime = now;
    _stepPinState = !_stepPinState;
    digitalWrite(_stepPin, _stepPinState ? HIGH : LOW);
  }
}

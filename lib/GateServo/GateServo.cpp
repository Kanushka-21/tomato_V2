#include "GateServo.h"

GateServo::GateServo(int pin, int initialAngle, int onAngle,
                      unsigned long onDurationMs)
    : _pin(pin), _initialAngle(initialAngle), _onAngle(onAngle),
      _onDurationMs(onDurationMs), _isOn(false), _onSince(0) {}

void GateServo::begin() {
  _servo.setPeriodHertz(50);
  _servo.attach(_pin, 500, 2400);
  _servo.write(_initialAngle);
}

void GateServo::on() {
  _servo.write(_onAngle);
  _isOn = true;
  _onSince = millis();
}

void GateServo::setAngle(int angle) {
  _isOn = false;
  _servo.write(constrain(angle, 0, 180));
}

void GateServo::update() {
  if (!_isOn) {
    return;
  }
  if (millis() - _onSince >= _onDurationMs) {
    _servo.write(_initialAngle);
    _isOn = false;
  }
}

void GateServo::setInitialAngle(int angle) {
  _initialAngle = angle;
  if (!_isOn) {
    _servo.write(_initialAngle);
  }
}

void GateServo::setOnAngle(int angle) { _onAngle = angle; }

void GateServo::setOnDurationMs(unsigned long durationMs) {
  _onDurationMs = durationMs;
}

#include "Potentiometer.h"

Potentiometer::Potentiometer(int pin, int minSpeed, int maxSpeed)
    : _pin(pin), _minSpeed(minSpeed), _maxSpeed(maxSpeed) {}

void Potentiometer::begin() { pinMode(_pin, INPUT); }

int Potentiometer::read() { return analogRead(_pin); }

int Potentiometer::getStepperSpeed() {
  int raw = read();
  return map(raw, 0, 4095, _minSpeed, _maxSpeed);
}

void Potentiometer::setSpeedRange(int minSpeed, int maxSpeed) {
  _minSpeed = minSpeed;
  _maxSpeed = maxSpeed;
}

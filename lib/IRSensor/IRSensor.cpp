#include "IRSensor.h"

IRSensor::IRSensor(int pin)
    : _pin(pin), _lastState(-1), _pendingState(-1), _pendingSince(0),
      _listener(nullptr) {}

void IRSensor::begin() {
  // INPUT_PULLUP suits open-collector IR modules; harmless for push-pull
  // modules too since they'll just drive over the weak pull-up.
  pinMode(_pin, INPUT_PULLUP);
}

int IRSensor::get() { return _lastState; }

void IRSensor::onChange(Listener listener) { _listener = listener; }

void IRSensor::update() {
  int reading = digitalRead(_pin);

  if (reading != _pendingState) {
    _pendingState = reading;
    _pendingSince = millis();
    return; // just changed -- wait to see if it's real or noise
  }

  if (reading == _lastState) {
    return; // no change from what was last reported
  }

  if (millis() - _pendingSince < DEBOUNCE_MS) {
    return; // hasn't been stable long enough yet
  }

  _lastState = reading;
  if (_listener != nullptr) {
    _listener(reading);
  }
}

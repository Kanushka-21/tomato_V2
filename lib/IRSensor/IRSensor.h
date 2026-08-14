#pragma once

#include <Arduino.h>

// One digital IR sensor, debounced. Call update() every loop() -- once a
// reading has held steady for DEBOUNCE_MS, get() reflects it and the
// onChange() listener (if set) fires with the new value.
class IRSensor {
public:
  typedef void (*Listener)(int value);

  explicit IRSensor(int pin);

  void begin();

  // last debounced, stable reading (0 or 1)
  int get();

  // called with the new value whenever get() actually changes
  void onChange(Listener listener);

  // must be called every loop() to debounce and fire the listener
  void update();

private:
  static const unsigned long DEBOUNCE_MS = 20;

  int _pin;
  int _lastState;
  int _pendingState;
  unsigned long _pendingSince;
  Listener _listener;
};

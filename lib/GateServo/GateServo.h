#pragma once

#include <Arduino.h>
#include <ESP32Servo.h>

// One sorting-gate servo. Sits at initialAngle, and on() swings it to
// onAngle for onDurationMs before it returns to initialAngle by itself.
// Non-blocking -- call update() every loop() to drive the return timing.
class GateServo {
public:
  GateServo(int pin, int initialAngle = 180, int onAngle = 90,
            unsigned long onDurationMs = 1000);

  void begin();

  // moves to onAngle now; it'll swing back to initialAngle on its own
  // after onDurationMs
  void on();

  // moves straight to an arbitrary angle (0-180) and cancels any pending
  // timed return from on() -- for direct positioning, e.g. from a serial command
  void setAngle(int angle);

  // must be called every loop() to handle the timed return to initialAngle
  void update();

  // change the configured angles/duration at runtime (e.g. from a serial
  // "set" command). initialAngle takes effect immediately if currently at rest.
  void setInitialAngle(int angle);
  void setOnAngle(int angle);
  void setOnDurationMs(unsigned long durationMs);

private:
  Servo _servo;
  int _pin;
  int _initialAngle;
  int _onAngle;
  unsigned long _onDurationMs;
  bool _isOn;
  unsigned long _onSince;
};

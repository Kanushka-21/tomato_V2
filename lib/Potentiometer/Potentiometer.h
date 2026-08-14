#pragma once

#include <Arduino.h>

// Reads a potentiometer on an ESP32 ADC pin (e.g. GPIO34) and scales it
// into a stepper speed range.
class Potentiometer {
public:
  // pin must be ADC-capable (e.g. GPIO32-39 on ESP32).
  // minSpeed/maxSpeed are the steps/sec range getStepperSpeed() maps onto.
  Potentiometer(int pin, int minSpeed, int maxSpeed);

  void begin();

  // raw ADC reading, 0-4095
  int read();

  // raw reading mapped onto [minSpeed, maxSpeed] -- steps/sec for StepperMotor::run()
  int getStepperSpeed();

  // change the mapped speed range at runtime (e.g. from a serial "set" command)
  void setSpeedRange(int minSpeed, int maxSpeed);

private:
  int _pin;
  int _minSpeed;
  int _maxSpeed;
};

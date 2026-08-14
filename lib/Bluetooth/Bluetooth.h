#pragma once

#include <Arduino.h>
#include <BluetoothSerial.h>

// Wraps ESP32 classic Bluetooth (SPP) so the same serial command text
// ("ang ...", "on ...", "set ...", "classN"/"noclass", "get motor speed")
// can be sent wirelessly instead of over USB. Once paired, Windows exposes
// this as a normal virtual COM port.
class Bluetooth {
public:
  explicit Bluetooth(const char *deviceName);

  void begin();

  bool available();
  int read();
  void print(const String &text);
  void println(const String &text);

private:
  BluetoothSerial _serial;
  const char *_deviceName;
};

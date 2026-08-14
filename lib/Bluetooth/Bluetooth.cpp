#include "Bluetooth.h"

Bluetooth::Bluetooth(const char *deviceName) : _deviceName(deviceName) {}

void Bluetooth::begin() { _serial.begin(_deviceName); }

bool Bluetooth::available() { return _serial.available(); }

int Bluetooth::read() { return _serial.read(); }

void Bluetooth::print(const String &text) { _serial.print(text); }

void Bluetooth::println(const String &text) { _serial.println(text); }

#include <Arduino.h>
#include <string.h>
#include <stdlib.h>
#include "StepperMotor.h"
#include "Potentiometer.h"
#include "GateServo.h"
#include "IRSensor.h"
#include "Machine.h"
#include "Settings.h"
#include "Bluetooth.h"

// every tunable value in the machine -- see Settings.h. Change these live
// over serial with e.g. "set gateOnAngle 90"
Settings settings;

// DM542 stepper driver:
//   PUL+ -> ESP32 GPIO 25   PUL- -> GND
//   DIR+ -> ESP32 GPIO 26   DIR- -> GND
StepperMotor motor(25, 26);

// Motor does 1000 pulses/rev (0.36 deg/pulse), so 1000 steps/sec = 1 rev/sec.
// Speed control potentiometer -> ESP32 GPIO 34
Potentiometer potentiometer(34, settings.stepperLowestSpeed,
                             settings.stepperHighestSpeed);

// Sorting-gate servos: rest at gateInitialAngle, on() swings to gateOnAngle
// for gateOnDurationMs then returns to gateInitialAngle by itself.
GateServo servo1(13, settings.gateInitialAngle, settings.gateOnAngle,
                  settings.gateOnDurationMs);
GateServo servo2(12, settings.gateInitialAngle, settings.gateOnAngle,
                  settings.gateOnDurationMs);
GateServo servo3(14, settings.gateInitialAngle, settings.gateOnAngle,
                  settings.gateOnDurationMs);
GateServo servo4(27, settings.gateInitialAngle, settings.gateOnAngle,
                  settings.gateOnDurationMs);

GateServo *const GATE_SERVOS[4] = {&servo1, &servo2, &servo3, &servo4};

// IR sensors (digital out): IR1->18  IR2->19  IR3->21  IR4->23
IRSensor ir1(18);
IRSensor ir2(19);
IRSensor ir3(21);
IRSensor ir4(23);

// Sorts tomatoes onto servo1..4's gates based on "classN"/"noclass" serial
// commands, using ir1..4 to know when each classified tomato has actually
// reached its gate.
Machine machine(&ir1, &ir2, &ir3, &ir4, &servo1, &servo2, &servo3, &servo4);

// Lets the same commands ("ang ...", "on ...", "set ...", "classN", etc.) be
// sent wirelessly -- pair with this device name, it shows up as a COM port.
Bluetooth bluetooth("TomatoSorter");

// Machine reports the queue state through this any time it changes --
// shown over USB serial and Bluetooth so it displays in real time either way.
void onQueueChanged(const String &state) {
  Serial.println(state);
  bluetooth.println(state);
}

// Adds gateOpenDelayTrimMs on top of a computed delay and clamps to >= 0.
unsigned long trimGateOpenDelay(unsigned long baseDelayMs) {
  long trimmed = (long)baseDelayMs + settings.gateOpenDelayTrimMs;
  return trimmed < 0 ? 0 : (unsigned long)trimmed;
}

// Pushes the current Settings values out to every component that uses them.
void applySettings() {
  potentiometer.setSpeedRange(settings.stepperLowestSpeed,
                               settings.stepperHighestSpeed);
  for (int i = 0; i < 4; i++) {
    GATE_SERVOS[i]->setInitialAngle(settings.gateInitialAngle);
    GATE_SERVOS[i]->setOnAngle(settings.gateOnAngle);
    GATE_SERVOS[i]->setOnDurationMs(settings.gateOnDurationMs);
  }
  machine.setGateOpenDelay(trimGateOpenDelay(settings.gateOpenDelayMs));
}

// When speedAdaptiveGateTiming is on, scales gateOnDurationMs/gateOpenDelayMs
// (the values configured for full belt speed) against the belt's current
// speed: slower belt -> shorter on-duration, longer open-delay. Must be
// called every loop() since motor speed changes continuously with the pot.
void applySpeedAdaptiveGateTiming() {
  if (!settings.speedAdaptiveGateTiming || settings.stepperHighestSpeed <= 0) {
    return;
  }

  float ratio = (float)potentiometer.getStepperSpeed() /
                (float)settings.stepperHighestSpeed;
  // keep both derived values within a 10x range of their configured
  // full-speed value, so a near-stopped belt doesn't blow the delay up
  // towards "never" or shrink the on-duration down towards "never opens"
  ratio = constrain(ratio, 0.1f, 1.0f);

  unsigned long onDuration = (unsigned long)(settings.gateOnDurationMs * ratio);
  unsigned long openDelay = (unsigned long)(settings.gateOpenDelayMs / ratio);

  for (int i = 0; i < 4; i++) {
    GATE_SERVOS[i]->setOnDurationMs(onDuration);
  }
  machine.setGateOpenDelay(trimGateOpenDelay(openDelay));
}

// Handles "set <name> <value>", e.g: set gateOnAngle 90
void processSetCommand() {
  char *name = strtok(nullptr, " ");
  char *value = strtok(nullptr, " ");
  if (name == nullptr || value == nullptr) {
    return;
  }

  long v = atol(value);

  if (strcmp(name, "stepperMin") == 0) {
    settings.stepperLowestSpeed = v;
  } else if (strcmp(name, "stepperMax") == 0) {
    settings.stepperHighestSpeed = v;
  } else if (strcmp(name, "gateInitialAngle") == 0) {
    settings.gateInitialAngle = v;
  } else if (strcmp(name, "gateOnAngle") == 0) {
    settings.gateOnAngle = v;
  } else if (strcmp(name, "gateOnDuration") == 0) {
    settings.gateOnDurationMs = v;
  } else if (strcmp(name, "gateOpenDelay") == 0) {
    settings.gateOpenDelayMs = v;
  } else if (strcmp(name, "gateOpenDelayTrim") == 0) {
    settings.gateOpenDelayTrimMs = v;
  } else if (strcmp(name, "speedAdaptive") == 0) {
    settings.speedAdaptiveGateTiming = (v != 0);
  } else {
    return; // unknown setting name, ignore
  }

  applySettings();
  Serial.print("[SET] ");
  Serial.print(name);
  Serial.print(" -> ");
  Serial.println(v);
}

// Handles one command line:
//   "ang deg1 deg2 deg3 deg4" -> sets each servo straight to that angle
//   "0 1 2 3"                -> triggers on() (swing + timed return) for
//                                 the listed gate numbers (1-4), any count
//   "set <name> <value>"      -> changes a Settings value at runtime, e.g:
//                                 stepperMin, stepperMax, gateInitialAngle,
//                                 gateOnAngle, gateOnDuration, gateOpenDelay,
//                                 gateOpenDelayTrim (+/-), speedAdaptive (0/1)
//   "get motor speed"         -> prints the current motor speed (steps/sec)
//                                 the potentiometer is driving the motor at
//   "class1".."class4"/"noclass"/"reset" [seq] -> see Machine::handleCommand();
//                                 "reset" empties every stage's queue, for
//                                 clearing backlog between test runs. The
//                                 optional trailing seq number (e.g.
//                                 "class1 42") is how the sender confirms
//                                 delivery over lossy Bluetooth -- see
//                                 Machine::handleCommand()'s comment.
void processServoCommand(char *line) {
  char *token = strtok(line, " ");
  if (token == nullptr) {
    return;
  }

  if (strcmp(token, "ang") == 0) {
    int angle[4];
    for (int i = 0; i < 4; i++) {
      token = strtok(nullptr, " ");
      if (token == nullptr) {
        return; // not enough angles given, ignore malformed command
      }
      angle[i] = atoi(token);
    }
    for (int i = 0; i < 4; i++) {
      GATE_SERVOS[i]->setAngle(angle[i]);
    }
  } else if (strcmp(token, "on") == 0) {
    while ((token = strtok(nullptr, " ")) != nullptr) {
      int gate = atoi(token);
      if (gate >= 1 && gate <= 4) {
        GATE_SERVOS[gate - 1]->on();
      }
    }
  } else if (strcmp(token, "set") == 0) {
    processSetCommand();
  } else if (strcmp(token, "get") == 0) {
    char *what = strtok(nullptr, " ");
    char *field = strtok(nullptr, " ");
    if (what != nullptr && field != nullptr && strcmp(what, "motor") == 0 &&
        strcmp(field, "speed") == 0) {
      Serial.print("motor speed -> ");
      Serial.println(potentiometer.getStepperSpeed());
    }
  } else {
    // "class1".."class4" / "noclass" / "reset" [seq] -- anything else is
    // ignored by handleCommand(). seq is optional (plain-typed commands from
    // a human at a serial terminal won't have one) -- default to -1, meaning
    // "no delivery confirmation requested".
    String command(token);
    char *seqToken = strtok(nullptr, " ");
    long seq = (seqToken != nullptr) ? atol(seqToken) : -1;
    machine.handleCommand(command, seq);
  }
}

// Reads whatever's available from a Serial-like source without blocking,
// and hands each complete line to processServoCommand(). Used for both USB
// serial and Bluetooth so they accept the exact same commands.
template <typename Source>
void readCommand(Source &source, String &line) {
  while (source.available()) {
    char c = source.read();
    if (c == '\n') {
      char buf[64];
      line.toCharArray(buf, sizeof(buf));
      processServoCommand(buf);
      line = "";
    } else if (c != '\r') {
      line += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  bluetooth.begin();
  motor.begin();
  potentiometer.begin();
  servo1.begin();
  servo2.begin();
  servo3.begin();
  servo4.begin();

  ir1.begin();
  ir2.begin();
  ir3.begin();
  ir4.begin();
  machine.begin();
  machine.onQueueChange(onQueueChanged);
  applySettings();
}

void loop() {
  static String serialLine = "";
  static String bluetoothLine = "";
  readCommand(Serial, serialLine);
  readCommand(bluetooth, bluetoothLine);

  motor.run(potentiometer.getStepperSpeed());
  motor.update();

  applySpeedAdaptiveGateTiming();

  servo1.update();
  servo2.update();
  servo3.update();
  servo4.update();

  ir1.update();
  ir2.update();
  ir3.update();
  ir4.update();

  machine.update();
}

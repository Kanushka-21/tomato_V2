#include <Arduino.h>
#include <string.h>
#include <stdlib.h>
#include "StepperMotor.h"
#include "Potentiometer.h"
#include "GateServo.h"
#include "IRSensor.h"
#include "Machine.h"

// DM542 stepper driver:
//   PUL+ -> ESP32 GPIO 25   PUL- -> GND
//   DIR+ -> ESP32 GPIO 26   DIR- -> GND
StepperMotor motor(25, 26);

// Motor does 1000 pulses/rev (0.36 deg/pulse), so 1000 steps/sec = 1 rev/sec.
int stepperLowesSpeed = 0;
int stepperHighestSpeed = 2000;

// Speed control potentiometer -> ESP32 GPIO 34
Potentiometer potentiometer(34, stepperLowesSpeed, stepperHighestSpeed);

// Sorting-gate servos: rest at 180 deg, on() swings to 90 deg for 1000ms
// then returns to 180 deg by itself.
int gateinitialAngle = 180;
int gateOnAngle = 120;
int gateOnDurationMs = 2000;
GateServo servo1(13, gateinitialAngle, gateOnAngle, gateOnDurationMs);
GateServo servo2(12, gateinitialAngle, gateOnAngle, gateOnDurationMs);
GateServo servo3(14, gateinitialAngle, gateOnAngle, gateOnDurationMs);
GateServo servo4(27, gateinitialAngle, gateOnAngle, gateOnDurationMs);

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

// wait this long after a tomato is seen at its matching IR before the gate opens
unsigned long gateOpenDelayMs = 2000;

// Handles one command line:
//   "ang deg1 deg2 deg3 deg4" -> sets each servo straight to that angle
//   "on 1 2 3"                -> triggers on() (swing + timed return) for
//                                 the listed gate numbers (1-4), any count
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
  } else {
    // "class1".."class4" / "noclass" -- anything else is ignored by handleCommand()
    machine.handleCommand(String(token));
  }
}

// Reads a line from Serial without blocking and hands it to processServoCommand().
void readServoCommand() {
  static String line = "";

  while (Serial.available()) {
    char c = Serial.read();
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
  machine.setGateOpenDelay(gateOpenDelayMs);
}

void loop() {
  readServoCommand();

  motor.run(potentiometer.getStepperSpeed());
  motor.update();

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

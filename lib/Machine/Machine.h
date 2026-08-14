#pragma once

#include <Arduino.h>
#include "IRSensor.h"
#include "GateServo.h"

// Ties the tomato classifier to the sorting gates.
//
// Belt layout (detector is upstream of all of these, tomatoes reach them
// in this order): IR4/gate4 first, then IR3/gate3, IR2/gate2, IR1/gate1
// last. Each classified tomato (class 1-4, or 0 = noclass) is queued and
// carried stage by stage: at each IR sensor, if the queued tomato's class
// matches that stage's gate, the gate opens; otherwise it's carried to the
// next stage's queue. noclass tomatoes are dropped immediately (no gate
// ever opens for them). Multiple tomatoes can be in flight at once --
// belt order is preserved end to end, so a plain FIFO per stage is enough.
class Machine {
public:
  typedef void (*QueueListener)(const String &state);

  Machine(IRSensor *ir1, IRSensor *ir2, IRSensor *ir3, IRSensor *ir4,
          GateServo *gate1, GateServo *gate2, GateServo *gate3,
          GateServo *gate4);

  void begin();

  // feeds one detector result into the pipeline: 0 = noclass, 1-4 = class
  void classify(int tomatoClass);

  // parses "class1".."class4" / "noclass" and calls classify()
  void handleCommand(const String &command);

  // how long to wait after a matching tomato is detected before the gate
  // actually opens (gives it time to travel from the IR sensor to the gate)
  void setGateOpenDelay(unsigned long delayMs);

  // called with a one-line description of the queue state (see
  // reportQueueState()) any time it actually changes -- lets the caller
  // display it wherever it wants (USB serial, Bluetooth, etc.)
  void onQueueChange(QueueListener listener);

  // must be called every loop() -- watches the IR sensors and opens gates
  // as queued tomatoes arrive at their matching stage
  void update();

private:
  static const int QUEUE_CAPACITY = 8;

  struct Queue {
    int items[QUEUE_CAPACITY];
    int head = 0;
    int count = 0;

    void push(int value);
    bool pop(int &value);
  };

  // index 0..3 = belt order: IR4/gate4/class4 first .. IR1/gate1/class1 last
  IRSensor *_ir[4];
  GateServo *_gate[4];
  int _classAt[4];
  int _lastIRState[4];
  Queue _queue[4];

  unsigned long _gateOpenDelayMs;
  bool _gatePending[4];
  unsigned long _gateOpenAt[4];

  QueueListener _queueListener;

  void processStage(int stage);
  void checkPendingGates();
  void reportQueueState();
};

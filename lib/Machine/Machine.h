#pragma once

#include <Arduino.h>
#include "IRSensor.h"
#include "GateServo.h"

// Ties the tomato classifier to the sorting gates.
//
// Belt layout (detector is upstream of all of these, tomatoes reach them
// in this order): IR-wire-1/gate4 first, then IR-wire-2/gate3, IR-wire-3/
// gate2, IR-wire-4/gate1 last -- confirmed on the physical rig 2026-08-15.
// The IR wire numbers and the servo/gate numbers are mirrored, not matched
// (wire-1 is mounted next to servo4, not servo1) -- see Machine.cpp's
// constructor for why. Each classified tomato (class 1-4, or 0 = noclass) is
// queued and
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

  // feeds one detector result into the pipeline: 0 = noclass, 1-4 = class.
  // seq (>=0) is an increasing per-command id the caller uses to confirm
  // delivery -- see handleCommand()'s comment for why this exists. Pass -1
  // if the caller doesn't need delivery confirmation.
  void classify(int tomatoClass, long seq = -1);

  // parses "class1".."class4" / "noclass" / "reset" and calls
  // classify()/reset(), passing seq through unchanged. seq is an increasing
  // per-command id the caller (main.cpp) pulls off the same line (e.g.
  // "class1 42" -> command="class1", seq=42) so the sender can confirm
  // delivery. It exists because classic Bluetooth SPP can silently drop or
  // duplicate a line: the caller keeps resending the same "<command> <seq>"
  // until it sees the matching "ACK <seq> ..." reply (see
  // reportQueueState()), and this side recognizes a repeated seq as a
  // resend of something already processed -- re-sends the ACK but does NOT
  // push the tomato a second time. Without this, a dropped command
  // permanently loses a tomato's place in the queue, and a dropped ACK
  // (command actually received, reply lost) would double-queue it --
  // either way desyncing every gate assignment after it.
  void handleCommand(const String &command, long seq = -1);

  // empties every stage's queue and clears any gate waiting to fire -- for
  // clearing out backlog between test runs, not used during normal operation
  void reset(long seq = -1);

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

  // index 0..3 = belt order: IR-wire-1/gate4/class4 first .. IR-wire-4/gate1/class1 last
  IRSensor *_ir[4];
  GateServo *_gate[4];
  int _classAt[4];
  int _lastIRState[4];
  Queue _queue[4];

  unsigned long _gateOpenDelayMs;
  bool _gatePending[4];
  unsigned long _gateOpenAt[4];

  long _lastSeq;  // last classify()/reset() seq actually acted on -- lets a
                   // resent command (seq repeated because its ACK got lost)
                   // be re-acknowledged without being pushed twice

  QueueListener _queueListener;

  void processStage(int stage);
  void checkPendingGates();
  // tag is "ACK" for a reply to a specific command (seq >= 0 to echo it
  // back) or "EVT" for an unsolicited report triggered by an IR sensor pop
  // (seq -1, omitted from the line) -- lets the receiver tell the two apart
  // instead of guessing from timing, which is what made the reply
  // unreliable before.
  void reportQueueState(const char *tag, long seq = -1);
};

#include "Machine.h"

void Machine::Queue::push(int value) {
  if (count >= QUEUE_CAPACITY) {
    return; // full -- drop rather than overwrite/corrupt the belt order
  }
  items[(head + count) % QUEUE_CAPACITY] = value;
  count++;
}

bool Machine::Queue::pop(int &value) {
  if (count == 0) {
    return false;
  }
  value = items[head];
  head = (head + 1) % QUEUE_CAPACITY;
  count--;
  return true;
}

Machine::Machine(IRSensor *ir1, IRSensor *ir2, IRSensor *ir3, IRSensor *ir4,
                  GateServo *gate1, GateServo *gate2, GateServo *gate3,
                  GateServo *gate4) {
  // Belt layout re-confirmed 2026-08-15 on the physical rig, corrected after
  // the first pass got the IR/gate PAIRING wrong (assumed same-numbered IR
  // and servo are mounted together -- they're not). Ground truth:
  //   - Position order (camera -> far end): IR-wire-1, IR-wire-2, IR-wire-3,
  //     IR-wire-4 -- confirmed unchanged from the first pass.
  //   - Physical co-location (which servo sits at each IR's position): wire-1
  //     is mounted next to servo4/gate4, wire-2 next to servo3/gate3, wire-3
  //     next to servo2/gate2, wire-4 next to servo1/gate1 -- mirrored, not
  //     matched by number. Pairing ir1 with gate1 (the first pass's mistake)
  //     fired a servo far from wherever the tomato actually was.
  _ir[0] = ir1;
  _ir[1] = ir2;
  _ir[2] = ir3;
  _ir[3] = ir4;

  _gate[0] = gate4;
  _gate[1] = gate3;
  _gate[2] = gate2;
  _gate[3] = gate1;

  _classAt[0] = 4;
  _classAt[1] = 3;
  _classAt[2] = 2;
  _classAt[3] = 1;

  _gateOpenDelayMs = 200;
  _queueListener = nullptr;
  _lastSeq = -1;

  for (int i = 0; i < 4; i++) {
    _lastIRState[i] = 1; // idle (0 = tomato present)
    _gatePending[i] = false;
    _gateOpenAt[i] = 0;
  }
}

void Machine::begin() {
  for (int i = 0; i < 4; i++) {
    _lastIRState[i] = 1;
    _gatePending[i] = false;
  }
}

void Machine::setGateOpenDelay(unsigned long delayMs) {
  _gateOpenDelayMs = delayMs;
}

void Machine::onQueueChange(QueueListener listener) { _queueListener = listener; }

void Machine::classify(int tomatoClass, long seq) {
  if (seq >= 0 && seq == _lastSeq) {
    // resend of a command we already processed (our ACK got lost, not the
    // original command) -- re-acknowledge but don't push this tomato again
    reportQueueState("ACK", seq);
    return;
  }
  _queue[0].push(tomatoClass);
  if (seq >= 0) {
    _lastSeq = seq;
  }
  reportQueueState("ACK", seq);
}

void Machine::handleCommand(const String &command, long seq) {
  if (command == "class1") {
    classify(1, seq);
  } else if (command == "class2") {
    classify(2, seq);
  } else if (command == "class3") {
    classify(3, seq);
  } else if (command == "class4") {
    classify(4, seq);
  } else if (command == "noclass") {
    classify(0, seq);
  } else if (command == "reset") {
    reset(seq);
  }
}

void Machine::reset(long seq) {
  for (int i = 0; i < 4; i++) {
    _queue[i].head = 0;
    _queue[i].count = 0;
    _gatePending[i] = false;
  }
  reportQueueState("ACK", seq);
}

void Machine::processStage(int stage) {
  int reading = _ir[stage]->get();

  if (reading == 0 && _lastIRState[stage] != 0) {
    // falling edge -- a tomato just arrived at this stage
    int tomatoClass;
    if (_queue[stage].pop(tomatoClass)) {
      if (tomatoClass == _classAt[stage]) {
        // don't open right away -- give the tomato time to travel from
        // the IR sensor to the gate itself
        _gatePending[stage] = true;
        _gateOpenAt[stage] = millis() + _gateOpenDelayMs;
      } else if (tomatoClass != 0 && stage + 1 < 4) {
        _queue[stage + 1].push(tomatoClass);
      }
      // tomatoClass == 0 (noclass), or a mismatch at the last stage: drop it
      reportQueueState("EVT");
    }
  }

  _lastIRState[stage] = reading;
}

void Machine::reportQueueState(const char *tag, long seq) {
  if (_queueListener == nullptr) {
    return;
  }

  String state = String(tag) + " ";
  if (seq >= 0) {
    state += seq;
    state += " ";
  }
  state += "tomato queue -> ";
  for (int stage = 0; stage < 4; stage++) {
    state += "gate";
    state += _classAt[stage];
    state += ":[";
    for (int i = 0; i < _queue[stage].count; i++) {
      int idx = (_queue[stage].head + i) % QUEUE_CAPACITY;
      state += _queue[stage].items[idx];
      if (i < _queue[stage].count - 1) {
        state += ",";
      }
    }
    state += "] ";
  }
  _queueListener(state);
}

void Machine::checkPendingGates() {
  unsigned long now = millis();
  for (int stage = 0; stage < 4; stage++) {
    if (_gatePending[stage] && (long)(now - _gateOpenAt[stage]) >= 0) {
      _gate[stage]->on();
      _gatePending[stage] = false;
    }
  }
}

void Machine::update() {
  for (int stage = 0; stage < 4; stage++) {
    processStage(stage);
  }
  checkPendingGates();
}

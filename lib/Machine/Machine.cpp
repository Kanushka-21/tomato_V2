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
  _ir[0] = ir4;
  _ir[1] = ir3;
  _ir[2] = ir2;
  _ir[3] = ir1;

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

void Machine::classify(int tomatoClass) {
  _queue[0].push(tomatoClass);
  reportQueueState();
}

void Machine::handleCommand(const String &command) {
  if (command == "class1") {
    classify(1);
  } else if (command == "class2") {
    classify(2);
  } else if (command == "class3") {
    classify(3);
  } else if (command == "class4") {
    classify(4);
  } else if (command == "noclass") {
    classify(0);
  }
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
      reportQueueState();
    }
  }

  _lastIRState[stage] = reading;
}

void Machine::reportQueueState() {
  if (_queueListener == nullptr) {
    return;
  }

  String state = "tomato queue -> ";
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

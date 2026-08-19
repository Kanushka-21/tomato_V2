#pragma once

// Every tunable value in the machine, gathered in one place so they can
// all be changed live over serial instead of being scattered through
// main.cpp as separate loose variables.
struct Settings {
  int stepperLowestSpeed = 0;
  int stepperHighestSpeed = 2000;

  int gateInitialAngle = 180;
  int gateOnAngle = 110;

  // gateOnDurationMs/gateOpenDelayMs below are the values used at
  // stepperHighestSpeed (full belt speed). When speedAdaptiveGateTiming is
  // on, the actual values applied to the gates are scaled by how fast the
  // belt is currently running: slower belt -> shorter gateOnDurationMs
  // (tomatoes need less time under the gate) and longer gateOpenDelayMs
  // (they take longer to travel from the IR sensor to the gate).
  bool speedAdaptiveGateTiming = true;
  unsigned long gateOnDurationMs = 2000;
  unsigned long gateOpenDelayMs = 2000;

  // manual fine-tune added on top of the final gateOpenDelayMs (after speed
  // scaling, if that's on) -- negative shortens the delay, positive lengthens
  // it, for correcting cases where the automatic value is a bit off in
  // practice. Result is clamped so the delay never goes below 0.
  long gateOpenDelayTrimMs = -500;
};

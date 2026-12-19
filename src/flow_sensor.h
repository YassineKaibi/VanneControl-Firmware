#pragma once
// ZJ-DN32 Hall-effect flow sensor, single instance (one sensor on this bench).
// Counting logic taken from VanneControl_v3's debitmetre.cpp.

#include <Arduino.h>

namespace FlowSensor {

// Datasheet: F (Hz) = 0.45 x Q (L/min), so 0.45 x 60 = 27 pulses per litre.
// Not yet checked with the bucket test.
const float PULSES_PER_LITRE = 27.0f;

// At 120 L/min (sensor maximum) pulses arrive 18 ms apart, so two edges
// closer than 1 ms are contact bounce or noise, never real water.
const uint32_t DEBOUNCE_US = 1000;

// Arms the falling-edge interrupt on [pin]. Call once, in setup().
void begin(uint8_t pin);

// Returns the pulses counted since the previous call and resets the counter.
// One caller only: every call consumes the pulses it returns.
uint32_t takePulses();

}  // namespace FlowSensor

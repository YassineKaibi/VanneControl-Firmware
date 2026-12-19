#include "flow_sensor.h"

namespace FlowSensor {
namespace {

volatile uint32_t pulses = 0;
volatile uint32_t lastEdgeUs = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// IRAM_ATTR keeps the handler runnable while the flash cache is disabled
// (flash writes), so no pulse is lost during those windows.
void IRAM_ATTR onFallingEdge() {
    const uint32_t now = micros();
    portENTER_CRITICAL_ISR(&mux);
    if (now - lastEdgeUs >= DEBOUNCE_US) {  // unsigned subtraction survives the micros() wrap
        lastEdgeUs = now;
        pulses = pulses + 1;  // `++` on a volatile is deprecated in C++20
    }
    portEXIT_CRITICAL_ISR(&mux);
}

}  // namespace

void begin(uint8_t pin) {
    // Open-collector output: the transistor pulls the line low on each pulse,
    // the pull-up brings it back to 3.3 V.
    pinMode(pin, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(pin), onFallingEdge, FALLING);
    takePulses();

    Serial.printf("[FLOW] GPIO%u, %.1f pulses/L, debounce %lu us\n",
                  (unsigned)pin, PULSES_PER_LITRE, (unsigned long)DEBOUNCE_US);
}

uint32_t takePulses() {
    // The critical section blocks the ISR on both cores, so a pulse lands
    // either before the read (counted now) or after the reset (counted next time).
    portENTER_CRITICAL(&mux);
    const uint32_t n = pulses;
    pulses = 0;
    portEXIT_CRITICAL(&mux);
    return n;
}

}  // namespace FlowSensor

// nucleos_avr.cpp
// The Arduino Mega version of nucleos.h. The ESP32 boards split the work between two
// cores with a hardware timer; the Mega has one core, so everything happens in
// loop(): poll() is called over and over and does, in this order,
//   1. collect the characters that arrived into lines,
//   2. if 5 ms went by, run one tick (the same Scheduler as the ESP32 and the simulator),
//   3. send whatever the telemetry has waiting (telemetry::pump()).
//
// The tick is timed with micros() (extended to 64 bits). If the loop is late by more
// than a tick (a long row being formatted), the missed ticks are not replayed: the
// schedule restarts from "now". Encoder and control periods are measured, not assumed
// (Scheduler uses the real dt), so the PID stays correct; only the period wobbles.

#include "nucleos.h"

#include <Arduino.h>

#include "config.h"
#include "planificador.h"
#include "pruebas.h"
#include "telemetria.h"

namespace cores {

namespace {

constexpr size_t LINE_LENGTH = 96;          // same as the ESP32 boards
constexpr uint8_t PENDING_LINES = 2;
constexpr int64_t TICK_US = static_cast<int64_t>(TICK_PERIOD_MS) * 1000;

Scheduler scheduler;
TestRunner* tests = nullptr;

char line[LINE_LENGTH];
size_t line_length = 0;
char pending[PENDING_LINES][LINE_LENGTH];
uint8_t pending_count = 0;
uint32_t rx_count = 0;

uint32_t last_micros = 0;
uint32_t micros_high = 0;
int64_t next_tick_us = 0;

// micros() wraps every 71 minutes; this keeps counting. It must be called more
// often than that (loop() calls it thousands of times a second).
int64_t micros64() {
  const uint32_t now = micros();
  if (now < last_micros) ++micros_high;
  last_micros = now;
  return (static_cast<int64_t>(micros_high) << 32) | now;
}

void readSerial() {
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    ++rx_count;
    if (c == '\n' || c == '\r') {
      line[line_length] = '\0';
      // If the two slots are full the line is lost, like the ESP32 queue.
      if (pending_count < PENDING_LINES) {
        memcpy(pending[pending_count], line, LINE_LENGTH);
        ++pending_count;
      }
      line_length = 0;
    } else if (line_length < LINE_LENGTH - 1) {
      line[line_length++] = c;
    }
  }
}

}  // namespace

bool init(TestRunner& p) {
  tests = &p;
  const int64_t now = micros64();
  scheduler.init(tests, now);
  next_tick_us = now + TICK_US;
  return true;
}

uint32_t rxCount() { return rx_count; }

void poll() {
  readSerial();

  const int64_t now = micros64();
  if (now >= next_tick_us) {
    next_tick_us += TICK_US;
    if (now >= next_tick_us) next_tick_us = now + TICK_US;   // more than one tick late: restart

    scheduler.beginTick(now);
    for (uint8_t i = 0; i < pending_count; ++i) scheduler.command(pending[i]);
    pending_count = 0;
    scheduler.endTick();
  }

  telemetry::pump();
}

}  // namespace cores

// nucleos_avr.cpp
// The Arduino Mega version of nucleos.h. The ESP32 boards split the work between two
// cores with a hardware timer; the Mega has one core, so everything happens in
// loop(): poll() is called over and over and does, in this order,
//   1. collect the characters that arrived into lines,
//   2. if 1 ms went by, run one tick (the same Scheduler as the ESP32 and the simulator),
//   3. send whatever the telemetry has waiting (telemetry::pump()), but only if there is
//      time before the next tick: formatting a row is cut in pieces (telemetria_avr.cpp)
//      of ~PUMP_GUARD_US each, so a long row can't make the loop miss a 2 ms period.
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
// pump() is only called when at least this long is left before the next tick that has work
// to do. One piece of a row takes less than this (the biggest is ~0.6 ms: three floats with
// printf). Ticks with nothing to do (most of them, at 25 ms) don't count: the telemetry may
// delay those, nobody notices.
constexpr int64_t PUMP_GUARD_US = 900;
constexpr int64_t MAX_CATCHUP_TICKS = 20;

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
int64_t work_deadline_us = 0;   // when the next tick WITH work is due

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
  scheduler.init(tests, now, micros);
  next_tick_us = now + TICK_US;
  work_deadline_us = next_tick_us;
  return true;
}

uint32_t rxCount() { return rx_count; }

void poll() {
  readSerial();

  const int64_t now = micros64();
  if (now >= next_tick_us) {
    // A tick that runs late is followed right away by the ones it missed (they are cheap: most
    // have no work), so the control period stays exact in TIME. Restarting the schedule after
    // every late tick, as before, lost the lateness each time: with a 1.4 ms cycle a 10 ms
    // period became ~11.9 ms (measured on the board). Only a long stall (MAX_CATCHUP_TICKS late,
    // e.g. a long text message) restarts it.
    next_tick_us += TICK_US;
    if (now - next_tick_us > MAX_CATCHUP_TICKS * TICK_US) next_tick_us = now + TICK_US;

    scheduler.beginTick(now);
    for (uint8_t i = 0; i < pending_count; ++i) scheduler.command(pending[i]);
    pending_count = 0;
    scheduler.endTick();
    work_deadline_us = next_tick_us + static_cast<int64_t>(scheduler.ticksToNextWork() - 1) * TICK_US;
  }

  // Telemetry between ticks, only if a piece fits before the next one. (At 25 ms there is
  // always room; at 2 ms the loop is busy most of the time and the rows wait.)
  const int64_t after = micros64();
  const bool room = (work_deadline_us - after) > PUMP_GUARD_US;
  const uint32_t t0 = micros();
  telemetry::pump(room);
  const uint32_t spent = micros() - t0;
  if (room && spent >= 40 && tests->running()) tests->timing().pump_us.add(spent);   // formatting, not idle polls
}

}  // namespace cores

// telemetria.h
// Everything the firmware says over serial goes through here: the "#" messages
// and the CSV rows. The control core (1) never touches Serial. It drops raw
// numbers into a FreeRTOS queue and the communication core (0) turns them into
// text and prints them.
//
// Why: printf with floats and a UART that can block for milliseconds are the
// slowest things in this firmware. If they ran on the control core, the PID's
// period would wobble every time a long line went out.
//
// The queue keeps the order, so "# CONFIG", the header, the rows and "# FIN"
// always come out in the right sequence. If the computer can't keep up and the
// queue fills, I drop rows (never block the control loop) and say how many.

#pragma once
#include <cstddef>
#include <cstdint>

#include "control/rueda.h"

enum class OutputType : uint8_t { Text, SingleRow, OmniRow };

// One row of the single-wheel tests (escalon, zona, pid, vueltas).
// Same columns as before, plus vbat and banderas at the end.
struct SingleRow {
  uint32_t t_ms;
  const char* mode;   // always a string literal, so the pointer is safe across cores
  control::WheelTelemetry r;
  float vbat;
};

// One row of the three-wheel tests (rueda, omni, secuencia).
struct OmniRow {
  uint32_t t_ms;
  const char* mode;
  uint8_t step;
  float ref[3];        // vx, vy, w requested (before scaling)
  float factor;        // saturation factor (1 = no scaling)
  float measured_vel[3];        // vx, vy, w rebuilt from the measured wheel speeds
  float vbat;
  control::WheelTelemetry r[3];
};

constexpr size_t TEXT_MAX = 480;

struct Output {
  OutputType type;
  union {
    char text[TEXT_MAX];
    SingleRow single;
    OmniRow omni;
  };
};

namespace telemetry {

bool init(unsigned queue_length);

// --- Control core side: none of these ever block ---
void text(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
void row(const SingleRow& f);
void row(const OmniRow& f);
const char* singleHeader();
const char* omniHeader();

// --- Communication core side ---
bool receive(Output& s, uint32_t wait_ms);
size_t formatOutput(const Output& s, char* buf, size_t n);

}  // namespace telemetry

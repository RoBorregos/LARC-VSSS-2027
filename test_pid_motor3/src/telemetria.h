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

#ifdef __AVR__
// The Mega never queues an Output (there is no output queue, see telemetria_avr.cpp):
// this only sizes local buffers such as the one of the "cine" command.
constexpr size_t TEXT_MAX = 320;
#else
constexpr size_t TEXT_MAX = 480;
#endif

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

// The same formatting for one row, without an Output (the Mega has no Output queue).
size_t formatSingle(const SingleRow& f, char* buf, size_t n);
size_t formatOmni(const OmniRow& f, char* buf, size_t n);
// An OmniRow in OMNI_PARTS pieces, so the Mega can format it between control ticks instead of
// in one block of ~2.5 ms (printf with floats is slow on an AVR). Part 0 is the head, parts
// 1..3 are the three wheels, part 4 is the tail. Concatenated they are exactly formatOmni().
constexpr uint8_t OMNI_PARTS = 5;
size_t formatOmniPart(const OmniRow& f, uint8_t part, char* buf, size_t n);

// Rows lost because the transport was full, since init() (they were also announced with
// "# AVISO se perdieron ..."). "tiempos" prints it.
uint32_t droppedTotal();

#ifdef __AVR__
// --- Arduino Mega only (telemetria_avr.cpp) ---
// Like text(), but the format string is in flash (PSTR). 8 KB of RAM can't hold ~10 KB
// of message strings, so every call with a literal goes through TELEMETRY_TEXT.
void text_P(const char* fmt_P, ...);
// Sends what is queued, without blocking. Call it from loop() as often as you can. It
// formats at most one piece of a row per call, and only if allow_format is true (the loop
// passes false when the next control tick is too close for even one piece).
void pump(bool allow_format = true);
#endif

// While muted, text() and the rows print nothing (the autonomous test: nobody is reading).
void setMuted(bool muted);

#ifndef __AVR__
// Like text() for a line that was already formatted, but it WAITS for room in the output queue
// instead of dropping it. For "volcar" (thousands of lines from the control task, at the pace
// of the serial port). Never use it from the control cycle of a running test.
void textBlocking(const char* line);
#endif

}  // namespace telemetry

// telemetry::text() for a literal format string. On the ESP32 boards and in the
// simulator it is exactly telemetry::text(); on the Mega the string stays in flash.
// The flash version can't be checked by the compiler (PSTR hides the literal). On an AVR
// int is 16 bits, so a "%d" with a long that was fine on the ESP32 is now wrong. To
// check every format against AVR's real types, compile once with
//   PLATFORMIO_BUILD_FLAGS=-DTELEMETRY_CHECK_FORMATS pio run -e mega
// (it will not link: the strings then take RAM; only read the -Wformat warnings).
#if defined(__AVR__) && !defined(TELEMETRY_CHECK_FORMATS)
#include <avr/pgmspace.h>
#define TELEMETRY_TEXT(fmt, ...) ::telemetry::text_P(PSTR(fmt), ##__VA_ARGS__)
#else
#define TELEMETRY_TEXT(fmt, ...) ::telemetry::text(fmt, ##__VA_ARGS__)
#endif

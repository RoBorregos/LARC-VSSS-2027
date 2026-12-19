// telemetria_avr.cpp
// The Arduino Mega transport of telemetria.h. The ESP32 boards use a FreeRTOS queue
// between two cores (telemetria.cpp); the Mega has one core, 8 KB of RAM and no
// FreeRTOS, so this does the same job with two small buffers:
//
//   * a ring of 256 bytes with TEXT that is already formatted (the "#" lines), and
//   * 3 slots with the raw numbers of CSV rows, formatted later, from pump().
//
// Why rows are not formatted when row() is called: printf with floats is slow on an
// AVR (a three-wheel row is ~2-3 ms), and row() runs inside the control tick. The
// tick only copies the numbers; loop() formats and sends them between ticks.
//
// Order is kept: before any text is added, the rows still waiting are formatted
// first, so "# FIN" never overtakes the last row. If the rows pile up (the computer
// can't keep up) they are dropped and counted, like on the ESP32 boards.
//
// The CSV text itself comes from telemetria_formato.cpp, the same file the ESP32 and
// the simulator use, so a row looks byte for byte the same on every board.

#include <Arduino.h>
#include <avr/pgmspace.h>
#include <stdarg.h>
#include <stdio.h>

#include "telemetria.h"

namespace telemetry {

namespace {

constexpr uint8_t ROW_SLOTS = 3;
constexpr size_t ROW_BUFFER = 288;     // one formatted row (the longest is ~230 characters)
constexpr uint8_t RING_FREE_TO_FORMAT = 128;   // format the next piece when this much is still queued, at most

struct PendingRow {
  OutputType type;
  union {
    SingleRow single;
    OmniRow omni;
  };
};

// Byte ring: head/tail are uint8_t, so the size is exactly 256 and the arithmetic wraps by itself.
uint8_t ring[256];
uint8_t head = 0;
uint8_t tail = 0;

PendingRow rows[ROW_SLOTS];
uint8_t rows_first = 0;
uint8_t rows_count = 0;
uint16_t dropped = 0;
uint32_t dropped_total = 0;
uint8_t part = 0;          // next piece of rows[rows_first] to format (0 = not started)
bool muted = false;

uint8_t queued() { return static_cast<uint8_t>(head - tail); }

// Moves bytes from the ring to Serial. blocking = false: only what fits in the UART
// buffer right now. blocking = true: everything (Serial.write waits for room).
void drain(bool blocking) {
  while (tail != head) {
    if (!blocking && Serial.availableForWrite() <= 0) return;
    Serial.write(ring[tail]);
    ++tail;
  }
}

// Adds one byte. If the ring is full, it sends first (this is the only place that
// can wait, and only when a lot of text comes out at once, like "ayuda").
void put(char c) {
  const uint8_t next = static_cast<uint8_t>(head + 1);
  if (next == tail) drain(true);
  ring[head] = static_cast<uint8_t>(c);
  head = next;
}

void putBytes(const char* data, size_t n) {
  for (size_t i = 0; i < n; ++i) put(data[i]);
}

int streamPut(char c, FILE*) {
  put(c);
  return 0;
}

// Formats ONE PIECE of the oldest waiting row and puts it in the ring. A single-wheel row is
// one piece; a three-wheel row is OMNI_PARTS (head, three wheels, tail), each well under a
// millisecond, so the control loop never waits for a whole row (~2.5 ms on an AVR).
void formatStep() {
  char buf[ROW_BUFFER];
  const PendingRow& r = rows[rows_first];
  size_t n;
  bool last;
  if (r.type == OutputType::SingleRow) {
    n = formatSingle(r.single, buf, sizeof(buf));
    last = true;
  } else {
    n = formatOmniPart(r.omni, part, buf, sizeof(buf));
    ++part;
    last = (part >= OMNI_PARTS);
  }
  if (last) {
    part = 0;
    rows_first = static_cast<uint8_t>((rows_first + 1) % ROW_SLOTS);
    --rows_count;
  }
  putBytes(buf, n);
}

void flushRows() {
  while (rows_count > 0) formatStep();
}

void vprint(const char* fmt, va_list args, bool fmt_in_flash) {
  if (muted) return;
  flushRows();
  FILE stream;
  fdev_setup_stream(&stream, streamPut, nullptr, _FDEV_SETUP_WRITE);
  if (fmt_in_flash) {
    vfprintf_P(&stream, fmt, args);
  } else {
    vfprintf(&stream, fmt, args);
  }
}

void store(const PendingRow& r) {
  if (rows_count >= ROW_SLOTS) {
    if (dropped < 65535) ++dropped;
    ++dropped_total;
    return;
  }
  rows[(rows_first + rows_count) % ROW_SLOTS] = r;
  ++rows_count;
}

}  // namespace

uint32_t droppedTotal() { return dropped_total; }

bool init(unsigned) {
  head = tail = 0;
  rows_first = rows_count = 0;
  dropped = 0;
  dropped_total = 0;
  part = 0;
  return true;
}

void text(const char* fmt, ...) {
  va_list args;
  va_start(args, fmt);
  vprint(fmt, args, false);
  va_end(args);
}

void text_P(const char* fmt_P, ...) {
  va_list args;
  va_start(args, fmt_P);
  vprint(fmt_P, args, true);
  va_end(args);
}

void row(const SingleRow& f) {
  PendingRow r;
  r.type = OutputType::SingleRow;
  r.single = f;
  store(r);
}

void row(const OmniRow& f) {
  PendingRow r;
  r.type = OutputType::OmniRow;
  r.omni = f;
  store(r);
}

void setMuted(bool m) { muted = m; }

void pump(bool allow_format) {
  drain(false);
  if (!allow_format) return;
  // One piece per call, and only when the ring is nearly empty: formatting takes
  // a fraction of a millisecond per piece, so I do it between ticks, never several in a row.
  if (rows_count > 0 && queued() <= RING_FREE_TO_FORMAT) {
    formatStep();
    return;
  }
  // Rows were lost: say so as soon as there is room, like the ESP32 boards do.
  if (dropped > 0 && rows_count == 0 && queued() <= RING_FREE_TO_FORMAT) {
    const unsigned long lost = dropped;
    dropped = 0;
    text_P(PSTR("# AVISO se perdieron %lu renglones: la compu no alcanza a leer "
                "(revisa los baudios o usa 'decimar <n>')\n"),
           lost);
  }
}

}  // namespace telemetry

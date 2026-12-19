// registro.h
// The compact on-EEPROM format of the Arduino Mega's autonomous mode, and nothing else:
// no Arduino, no EEPROM, no TestRunner. Pure functions, so pio test -e native can check
// them. The store side lives in autonomo.h/.cpp (portable), autonomo_avr.cpp (the real
// EEPROM) and autonomo_esp.cpp (a LittleFS file on the ESP32 boards, same map, bigger).
//
// Why a compact format: the Mega has 4096 bytes of EEPROM, and a CSV row is ~160
// characters. Rows are stored as scaled integers (16 bits each) instead of text, and
// volcar turns them back into the usual CSV text. The price is some resolution:
//
//   target, medida, vx/vy/w        x1000   (0.001 RPS or 0.001 m/s)
//   p, i, d                        x10     (0.1 PWM)
//   factor_sat                     x10000
//   t                              u16 ms  (so a stored test lasts at most 65 s)
//   vbat                           once per test, in the header (not per row)
//
// EEPROM map (4096 bytes):
//     0..127   AutoConfig   what to run and with which settings (autonomo.h)
//   128..255   a copy of the AutoConfig used by the last run (so volcar prints its CONFIG)
//   256..287   LogHeader   state of the log
//   288..4095  rows        (3808 bytes)
//
// On the ESP32 boards the same map is a file: rows go from 288 to the end of the file (up to
// AUTO_LOG_BYTES), so "volcar" and "leer-eeprom" read both boards the same way.

#pragma once
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "telemetria.h"

namespace logrec {

constexpr uint16_t EEPROM_SIZE = 4096;
constexpr uint16_t CONFIG_ADDR = 0;
constexpr uint16_t CONFIG_SIZE = 128;
constexpr uint16_t SNAPSHOT_ADDR = 128;
constexpr uint16_t HEADER_ADDR = 256;
constexpr uint16_t HEADER_SIZE = 32;
constexpr uint16_t DATA_ADDR = 288;
constexpr uint16_t DATA_SIZE = EEPROM_SIZE - DATA_ADDR;

constexpr uint8_t ROW_SINGLE = 1;   // escalon, zona, pid, vueltas
constexpr uint8_t ROW_OMNI = 2;     // rueda, omni, secuencia

constexpr uint8_t SINGLE_SIZE = 17;
constexpr uint8_t OMNI_SIZE = 50;

constexpr uint16_t MAGIC_LOG = 0x474C;   // "LG"
constexpr uint8_t VERSION = 1;

constexpr uint8_t STATE_EMPTY = 0;
constexpr uint8_t STATE_RUNNING = 1;    // power was cut (or still running)
constexpr uint8_t STATE_COMPLETE = 2;

// ---------------------------------------------------------------------------
// Little endian helpers
// ---------------------------------------------------------------------------

inline int16_t scaleI16(float v, float k) {
  const float x = v * k;
  if (!(x == x)) return 0;   // NaN
  if (x >= 32767.0f) return 32767;
  if (x <= -32768.0f) return -32768;
  return static_cast<int16_t>(lroundf(x));
}

inline uint16_t clampU16(uint32_t v) { return v > 65535u ? 65535u : static_cast<uint16_t>(v); }

inline void put16(uint8_t*& p, uint16_t v) {
  *p++ = static_cast<uint8_t>(v & 0xFF);
  *p++ = static_cast<uint8_t>(v >> 8);
}
inline void putS16(uint8_t*& p, int16_t v) { put16(p, static_cast<uint16_t>(v)); }

inline uint16_t get16(const uint8_t*& p) {
  const uint16_t v = static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
  p += 2;
  return v;
}
inline int16_t getS16(const uint8_t*& p) { return static_cast<int16_t>(get16(p)); }

// ---------------------------------------------------------------------------
// One row of a single-wheel test: 17 bytes
//   t u16 | target i16 | pulses i16 | measured i16 | pwm i16 | flags u8 | p i16 | i i16 | d i16
// ---------------------------------------------------------------------------

inline uint8_t packSingle(const SingleRow& f, uint8_t* out) {
  uint8_t* p = out;
  put16(p, clampU16(f.t_ms));
  putS16(p, scaleI16(f.r.target, 1000.0f));
  putS16(p, scaleI16(static_cast<float>(f.r.pulses), 1.0f));
  putS16(p, scaleI16(f.r.measured, 1000.0f));
  putS16(p, scaleI16(static_cast<float>(f.r.pwm), 1.0f));
  *p++ = f.r.flags;
  putS16(p, scaleI16(f.r.p, 10.0f));
  putS16(p, scaleI16(f.r.i, 10.0f));
  putS16(p, scaleI16(f.r.d, 10.0f));
  return static_cast<uint8_t>(p - out);
}

inline void unpackSingle(const uint8_t* in, const char* mode, float vbat, SingleRow& f) {
  const uint8_t* p = in;
  f.t_ms = get16(p);
  f.mode = mode;
  f.r.target = getS16(p) / 1000.0f;
  f.r.pulses = getS16(p);
  f.r.measured = getS16(p) / 1000.0f;
  f.r.pwm = getS16(p);
  f.r.flags = *p++;
  f.r.p = getS16(p) / 10.0f;
  f.r.i = getS16(p) / 10.0f;
  f.r.d = getS16(p) / 10.0f;
  f.vbat = vbat;
}

// ---------------------------------------------------------------------------
// One row of a three-wheel test: 50 bytes
//   t u16 | step u8 | ref[3] i16 | factor u16 |
//   3 x (target i16 | measured i16 | pwm i16 | p i16 | i i16) | measured_vel[3] i16 | flags[3] u8
// ---------------------------------------------------------------------------

inline uint8_t packOmni(const OmniRow& f, uint8_t* out) {
  uint8_t* p = out;
  put16(p, clampU16(f.t_ms));
  *p++ = f.step;
  for (int k = 0; k < 3; ++k) putS16(p, scaleI16(f.ref[k], 1000.0f));
  const float factor = f.factor * 10000.0f;
  put16(p, factor <= 0.0f ? 0 : clampU16(static_cast<uint32_t>(factor + 0.5f)));
  for (int k = 0; k < 3; ++k) {
    const control::WheelTelemetry& r = f.r[k];
    putS16(p, scaleI16(r.target, 1000.0f));
    putS16(p, scaleI16(r.measured, 1000.0f));
    putS16(p, scaleI16(static_cast<float>(r.pwm), 1.0f));
    putS16(p, scaleI16(r.p, 10.0f));
    putS16(p, scaleI16(r.i, 10.0f));
  }
  for (int k = 0; k < 3; ++k) putS16(p, scaleI16(f.measured_vel[k], 1000.0f));
  for (int k = 0; k < 3; ++k) *p++ = f.r[k].flags;
  return static_cast<uint8_t>(p - out);
}

inline void unpackOmni(const uint8_t* in, const char* mode, float vbat, OmniRow& f) {
  const uint8_t* p = in;
  f.t_ms = get16(p);
  f.mode = mode;
  f.step = *p++;
  for (int k = 0; k < 3; ++k) f.ref[k] = getS16(p) / 1000.0f;
  f.factor = get16(p) / 10000.0f;
  for (int k = 0; k < 3; ++k) {
    control::WheelTelemetry& r = f.r[k];
    r.target = getS16(p) / 1000.0f;
    r.measured = getS16(p) / 1000.0f;
    r.pwm = getS16(p);
    r.p = getS16(p) / 10.0f;
    r.i = getS16(p) / 10.0f;
    r.d = 0.0f;                // omni rows have no d column
    r.pulses = 0;              // nor pulses
  }
  for (int k = 0; k < 3; ++k) f.measured_vel[k] = getS16(p) / 1000.0f;
  for (int k = 0; k < 3; ++k) f.r[k].flags = *p++;
  f.vbat = vbat;
}

// ---------------------------------------------------------------------------
// The log header (32 bytes at HEADER_ADDR)
// ---------------------------------------------------------------------------

struct LogHeader {
  uint16_t magic;
  uint8_t version;
  uint8_t state;          // STATE_*
  uint8_t row_type;       // ROW_SINGLE / ROW_OMNI
  uint8_t row_size;
  uint8_t mode;           // the Mode enum of pruebas.h
  uint8_t base_decim;     // control rows per stored row at the start
  uint16_t rows;          // rows really in the EEPROM (updated while it runs and at the end)
  uint16_t vbat_x100;
  int32_t pulses_total;   // for "# FIN"
  uint8_t period_ms;
  uint8_t pid_resets;
  char reason[14];        // for "# FIN motivo="
};
static_assert(sizeof(LogHeader) == HEADER_SIZE, "LogHeader must be exactly 32 bytes");

// ---------------------------------------------------------------------------
// How many rows fit, and how often to store them
// ---------------------------------------------------------------------------

inline uint8_t rowSize(uint8_t row_type) { return row_type == ROW_OMNI ? OMNI_SIZE : SINGLE_SIZE; }
// Rows that fit in a store of store_size bytes (the same map: data starts at DATA_ADDR). The
// Mega's EEPROM is 4096 bytes; the ESP32 boards use a file of AUTO_LOG_BYTES in LittleFS.
inline uint16_t capacityRows(uint8_t row_size, uint32_t store_size) {
  if (store_size <= DATA_ADDR) return 0;
  const uint32_t n = (store_size - DATA_ADDR) / row_size;
  return n > 65535u ? 65535u : static_cast<uint16_t>(n);
}
inline uint16_t capacityRows(uint8_t row_size) { return capacityRows(row_size, EEPROM_SIZE); }

// The EEPROM takes ~3.4 ms per byte (datasheet 3.3 ms typical). I plan for 4 ms. A row of
// 17 bytes then needs 68 ms of writing, so storing a row every 25 ms can't work: the
// bytes would pile up in RAM. So the log keeps one row of every `baseDecimation`.
constexpr uint16_t EEPROM_MS_PER_BYTE = 4;

inline uint16_t baseDecimation(uint8_t row_size, uint32_t period_ms) {
  if (period_ms == 0) period_ms = 1;
  const uint32_t need_ms = static_cast<uint32_t>(row_size) * EEPROM_MS_PER_BYTE;
  return static_cast<uint16_t>((need_ms + period_ms - 1) / period_ms);
}

// The log slows down as it fills, so a long test (zona, secuencia) still fits instead of
// stopping when the EEPROM is full: past 1/2, 3/4 and 7/8 of the rows, half as often again.
inline uint16_t decimation(uint16_t base, uint16_t rows_stored, uint16_t capacity) {
  uint16_t d = base;
  const uint32_t n = rows_stored;
  const uint32_t c = capacity;
  if (n * 2 >= c) d = static_cast<uint16_t>(d * 2);
  if (n * 4 >= c * 3) d = static_cast<uint16_t>(d * 2);
  if (n * 8 >= c * 7) d = static_cast<uint16_t>(d * 2);
  return d;
}

// How much test time the EEPROM covers when it is full, in ms, with that slowing down.
inline uint32_t coverageMs(uint8_t row_size, uint32_t period_ms) {
  const uint32_t cap = capacityRows(row_size);
  const uint32_t step = static_cast<uint32_t>(baseDecimation(row_size, period_ms)) * period_ms;
  // 1/2 of the rows at x1, 1/4 at x2, 1/8 at x4, 1/8 at x8  =  2.5 x
  return cap * step * 5 / 2;
}

// A store that writes fast (the ESP32's flash file) keeps every control row, unless that
// would not cover min_ms of test: then one of every N, the smallest N that does.
inline uint16_t baseDecimationFast(uint8_t row_size, uint32_t period_ms, uint32_t store_size,
                                   uint32_t min_ms) {
  if (period_ms == 0) period_ms = 1;
  const uint32_t cap = capacityRows(row_size, store_size);
  if (cap == 0) return 1;
  const uint32_t per_row = cap * period_ms;          // ms covered if every row is kept
  const uint32_t n = (min_ms + per_row - 1) / per_row;
  return static_cast<uint16_t>(n < 1 ? 1 : (n > 255 ? 255 : n));
}

// If every control row were stored (what "25 ms per row" would need), what fits, in ms.
inline uint32_t coverageEveryRowMs(uint8_t row_size, uint32_t period_ms) {
  return static_cast<uint32_t>(capacityRows(row_size)) * period_ms;
}

}  // namespace logrec

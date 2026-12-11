// autonomo.h
// The Arduino Mega's autonomous mode, the part that needs no hardware: it works on any
// "ByteStore" (the real EEPROM on the board, a RAM array in the native tests).
//
// The idea: nobody can have USB and the batteries connected at the same time, and every
// test needs a computer (it starts them and the watchdog stops them without "ping"). So:
//
//   1. With USB:  set up the gains etc. as usual, then  auto <test> [parameters]
//                 -> the test line and the current settings go to the EEPROM.
//   2. Unplug USB, power on with the batteries. After 5 s the Mega runs that test ONCE,
//      with no watchdog (but with the stalled-wheel protection and a total time limit),
//      storing the data in the EEPROM in the compact format of registro.h. Then it stops.
//   3. Power off, connect USB, "volcar": the stored data comes out as the usual CSV.
//
// Boot sequence, LED and the real EEPROM: autonomo_avr.cpp.

#pragma once
#include "config.h"

#if AUTONOMO_DISPONIBLE

#include <stdint.h>
#include <string.h>

#include "pruebas.h"
#include "registro.h"

namespace autonomo {

// A place with bytes in it. The real EEPROM writes a byte in ~3.4 ms and keeps working
// meanwhile, so the log never waits: it checks ready() and writes one byte at a time.
class ByteStore {
 public:
  virtual uint16_t size() const = 0;
  virtual uint8_t read(uint16_t addr) = 0;
  virtual bool ready() = 0;                           // can take a write without waiting
  virtual void write(uint16_t addr, uint8_t value) = 0;   // "update": same value = no write
};

#ifndef ARDUINO
// For the computer: 4096 bytes of RAM, erased (0xFF) like a new EEPROM.
class RamStore : public ByteStore {
 public:
  RamStore() { clear(); }
  void clear() { memset(mem_, 0xFF, sizeof(mem_)); writes_ = 0; }
  uint16_t size() const override { return logrec::EEPROM_SIZE; }
  uint8_t read(uint16_t addr) override { return addr < size() ? mem_[addr] : 0xFF; }
  bool ready() override { return true; }
  void write(uint16_t addr, uint8_t value) override {
    if (addr >= size() || mem_[addr] == value) return;
    mem_[addr] = value;
    ++writes_;
  }
  uint32_t writes() const { return writes_; }   // bytes that really changed

 private:
  uint8_t mem_[logrec::EEPROM_SIZE];
  uint32_t writes_ = 0;
};
#endif

// The EEPROM of this build (autonomo_avr.cpp on the Mega, a RAM store on the computer).
ByteStore& defaultStore();

// ---------------------------------------------------------------------------
// What to run and with which settings (EEPROM 0..127, 120 bytes)
// ---------------------------------------------------------------------------

struct AutoConfig {
  uint16_t magic;
  uint8_t version;
  uint8_t enabled;      // armed: the next boot without a computer runs it
  char test[44];        // the command line, e.g. "pid 6 3 1500 1500"
  float kp[3], ki[3], kd[3];
  float max_output, min_output, error_threshold;
  float ppr, alpha, omni_max_rps;
  int16_t pwm_max;
  uint16_t after_ms;
  uint8_t encoder;      // EncoderMode
  uint8_t test_wheel;
  uint8_t period_ms;
  uint8_t stop_mode;    // StopMode
  uint8_t flags;        // see FLAG_*
  uint8_t motor_inverted;     // bit per wheel
  uint8_t encoder_inverted;
  uint8_t crc;
};
static_assert(sizeof(AutoConfig) <= logrec::CONFIG_SIZE, "AutoConfig must fit in 128 bytes");

constexpr uint16_t MAGIC_CONFIG = 0x4155;   // "AU"

// Reads / writes the arm record. loadConfig() is false if there is none or it is damaged.
bool loadConfig(ByteStore& s, AutoConfig& cfg);
void saveConfig(ByteStore& s, AutoConfig& cfg);

// The current settings of the test runner -> cfg (and the other way round).
void captureConfig(TestRunner& p, const char* test_line, AutoConfig& cfg);
bool applyConfig(TestRunner& p, const AutoConfig& cfg);

// ---------------------------------------------------------------------------
// The log recorder: takes the CSV rows of the test and keeps them in the EEPROM.
// ---------------------------------------------------------------------------

class LogRecorder : public RowSink {
 public:
  // Writes the header ("running"). Blocking, ~0.2 s at most: call it before the test starts.
  void begin(ByteStore& s, uint8_t row_type, uint8_t mode, uint16_t base_decimation,
             uint8_t period_ms, float vbat);

  // From the control cycle: only copies a few bytes into a RAM ring (never waits).
  void onRow(const SingleRow& f) override;
  void onRow(const OmniRow& f) override;

  // From loop(): writes at most one byte, and only if the EEPROM is ready.
  void service();

  // At the end: writes what is left (blocking) and the final header.
  void finish(const char* reason, int32_t pulses, uint8_t pid_resets);

  bool active() const { return store_ != nullptr; }
  uint16_t rows() const { return rows_queued_; }        // rows accepted so far
  uint16_t dropped() const { return dropped_; }         // rows lost because the ring was full
  bool full() const { return full_; }

 private:
  static constexpr uint8_t RING = 128;     // power of two
  static constexpr uint8_t MASK = RING - 1;
  static constexpr uint8_t COMMIT_EVERY = 8;   // rows between updates of the count in the header

  bool accept();
  void push(const uint8_t* bytes, uint8_t n);
  uint8_t used() const { return static_cast<uint8_t>((head_ - tail_) & MASK); }
  void writeHeader();

  ByteStore* store_ = nullptr;
  logrec::LogHeader hdr_;
  uint8_t row_type_ = 0;
  uint8_t row_size_ = 0;
  uint16_t capacity_ = 0;
  uint16_t base_ = 1;
  uint16_t skip_ = 0;

  uint8_t ring_[RING];
  uint8_t head_ = 0;
  uint8_t tail_ = 0;

  uint16_t write_ptr_ = 0;
  uint8_t byte_in_row_ = 0;
  uint16_t rows_done_ = 0;      // rows completely written
  uint16_t rows_queued_ = 0;
  uint16_t committed_ = 0;      // the count already in the header
  uint16_t commit_value_ = 0;
  uint8_t commit_phase_ = 0;
  uint16_t dropped_ = 0;
  bool full_ = false;
};

// Reads the log header; false if there is no valid log.
bool loadHeader(ByteStore& s, logrec::LogHeader& h);

// ---------------------------------------------------------------------------
// The boot sequence's two calls, and the three commands
// ---------------------------------------------------------------------------

enum class StartResult : uint8_t { Started, NoConfig, BadTest, NotRunning };

// Loads the armed test, disarms it (it runs only once, even if the power goes out in the
// middle), applies its settings, opens the log and starts the test.
StartResult start(TestRunner& p, ByteStore& s, LogRecorder& rec);
// When the test is over: closes the log with how it ended.
void finish(TestRunner& p, LogRecorder& rec);

// "auto ..." : tok are the words after "auto".
void commandAuto(TestRunner& p, char* const* tok, int n);
// "volcar": the stored data as the usual CSV, through emit() (the telemetry, on the board).
typedef void (*Emit)(const char* text, void* ctx);
bool dump(TestRunner& p, ByteStore& s, Emit emit, void* ctx);
void commandDump(TestRunner& p);

}  // namespace autonomo

#endif  // AUTONOMO_DISPONIBLE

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
// Boot sequence: the Boot class below; LED, serial and the real store: autonomo_avr.cpp (EEPROM)
// and autonomo_esp.cpp (LittleFS file).

#pragma once
#include "config.h"

#if AUTONOMO_DISPONIBLE

#include <stdint.h>
#include <string.h>

#ifndef ARDUINO
#include <algorithm>
#include <vector>
#endif

#include "pruebas.h"
#include "registro.h"

namespace autonomo {

// A place with bytes in it. The real EEPROM writes a byte in ~3.4 ms and keeps working
// meanwhile, so the log never waits: it checks ready() and writes one byte at a time. The
// ESP32 boards keep the log in a LittleFS file instead (bulk() = true): bigger, and written in
// chunks, so the log keeps every control cycle.
class ByteStore {
 public:
  virtual ~ByteStore() {}
  virtual uint32_t size() const = 0;
  virtual uint8_t read(uint32_t addr) = 0;
  virtual bool ready() = 0;                           // can take a write without waiting
  virtual void write(uint32_t addr, uint8_t value) = 0;   // "update": same value = no write

  // Blocks of bytes (the defaults go byte by byte).
  virtual void readBytes(uint32_t addr, void* out, size_t n) {
    uint8_t* p = static_cast<uint8_t*>(out);
    for (size_t i = 0; i < n; ++i) p[i] = read(static_cast<uint32_t>(addr + i));
  }
  virtual void writeBytes(uint32_t addr, const uint8_t* in, size_t n) {
    for (size_t i = 0; i < n; ++i) write(static_cast<uint32_t>(addr + i), in[i]);
  }

  // --- How this kind of store wants to be used ---
  virtual bool bulk() const { return false; }         // fast, written in chunks (flash file)
  virtual uint32_t msPerByte() const { return 4; }    // EEPROM: ~3.4 ms per byte
  virtual uint16_t ringBytes() const { return 128; }  // RAM the log may use to wait for the store
  virtual uint16_t chunkBytes() const { return 1; }   // bulk: write at least this much at once
  // Bytes in the file, 0 if not known / not a file. After a power cut it tells how many rows
  // are really there.
  virtual uint32_t length() { return 0; }
  virtual void truncate(uint32_t) {}                  // file: cut it to this many bytes
};

#ifndef ARDUINO
// For the computer: RAM, erased (0xFF) like a new EEPROM. RamStore() is the Mega's 4096 bytes;
// RamStore(size, true) behaves like the ESP32's flash file (bulk writes, a length, a big ring).
class RamStore : public ByteStore {
 public:
  explicit RamStore(uint32_t size = logrec::EEPROM_SIZE, bool flash = false)
      : mem_(size, 0xFF), flash_(flash) { clear(); }
  void clear() {
    std::fill(mem_.begin(), mem_.end(), static_cast<uint8_t>(0xFF));
    writes_ = bulk_writes_ = 0;
    len_ = 0;
  }
  uint32_t size() const override { return static_cast<uint32_t>(mem_.size()); }
  uint8_t read(uint32_t addr) override { return addr < size() ? mem_[addr] : 0xFF; }
  bool ready() override { return true; }
  void write(uint32_t addr, uint8_t value) override {
    if (addr >= size()) return;
    if (flash_ && addr + 1 > len_) len_ = addr + 1;
    if (mem_[addr] == value) return;
    mem_[addr] = value;
    ++writes_;
  }
  void writeBytes(uint32_t addr, const uint8_t* in, size_t n) override {
    ++bulk_writes_;
    if (n > biggest_chunk_) biggest_chunk_ = n;
    ByteStore::writeBytes(addr, in, n);
  }
  bool bulk() const override { return flash_; }
  uint32_t msPerByte() const override { return flash_ ? 0 : 4; }
  uint16_t ringBytes() const override { return flash_ ? 16384 : 128; }
  uint16_t chunkBytes() const override { return flash_ ? 4096 : 1; }
  uint32_t length() override { return flash_ ? len_ : 0; }
  void truncate(uint32_t n) override {
    if (flash_ && n < len_) len_ = n;
  }
  uint32_t writes() const { return writes_; }   // bytes that really changed
  uint32_t bulkWrites() const { return bulk_writes_; }
  size_t biggestChunk() const { return biggest_chunk_; }

 private:
  std::vector<uint8_t> mem_;
  bool flash_;
  uint32_t writes_ = 0;
  uint32_t bulk_writes_ = 0;
  size_t biggest_chunk_ = 0;
  uint32_t len_ = 0;
};

// Tests: use this store in place of the board's one (nullptr = back to the default).
void useStore(ByteStore* s);
#endif

// The store of this build: the EEPROM on the Mega (autonomo_avr.cpp), a LittleFS file on the
// ESP32 boards (autonomo_esp.cpp), a RAM array on the computer.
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
  uint16_t window_ms;   // "velocidad ventana <ms>"
  uint16_t stall_ms;    // "trabado <ms>"
  uint8_t encoder;      // EncoderMode
  uint8_t test_wheel;
  uint8_t period_ms;
  uint8_t speed_method;   // control::SpeedMethod ("velocidad conteo|ventana|tiempo")
  uint8_t stop_mode;    // StopMode
  uint8_t stall_action; // StallAction ("trabadoaccion apagar|limitar")
  uint8_t stall_pwm;    // "trabadopwm <v>" (1..255)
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

  // From loop(): writes at most one byte (EEPROM) or one chunk (flash file), and only if the
  // store is ready. On the ESP32 it runs in another task than onRow(): the ring is safe for one
  // writer and one reader.
  void service();

  // At the end: writes what is left (blocking) and the final header.
  void finish(const char* reason, int32_t pulses, uint8_t pid_resets);

  bool active() const { return store_ != nullptr; }
  uint16_t rows() const { return rows_queued_; }        // rows accepted so far
  uint16_t dropped() const { return dropped_; }         // rows lost because the ring was full
  bool full() const { return full_; }
  uint16_t capacity() const { return capacity_; }
  uint16_t baseDecimation() const { return base_; }

 private:
#ifdef __AVR__
  static constexpr uint16_t RING = 128;     // power of two
#else
  static constexpr uint16_t RING = 16384;   // power of two (the ESP32 and the computer)
#endif
  static constexpr uint16_t MASK = RING - 1;
  static constexpr uint8_t COMMIT_EVERY = 8;   // rows between updates of the count in the header

  bool accept();
  void push(const uint8_t* bytes, uint8_t n);
  uint16_t used() const { return static_cast<uint16_t>((head_ - tail_) & MASK); }
  void writeHeader();
  void advance(uint16_t n);       // n bytes of the ring are now in the store
  void drain();                   // bulk store: write the whole ring

  ByteStore* store_ = nullptr;
  logrec::LogHeader hdr_;
  uint8_t row_type_ = 0;
  uint8_t row_size_ = 0;
  uint16_t capacity_ = 0;
  uint16_t base_ = 1;
  uint16_t skip_ = 0;
  uint16_t limit_ = 128;        // ring bytes in use (the store decides, up to RING)
  uint16_t chunk_ = 1;
  bool bulk_ = false;

  uint8_t ring_[RING];
  volatile uint16_t head_ = 0;   // written by the control cycle
  volatile uint16_t tail_ = 0;   // written by service()

  uint32_t write_ptr_ = 0;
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

// ---------------------------------------------------------------------------
// Boot sequence (both boards): wait, run once, stop. It is a state machine with no hardware:
// the board file feeds it the time and the serial bytes, and runs what it asks for.
// ---------------------------------------------------------------------------

// Why this boot looks like it has a computer (nothing to run if so).
enum class Why : uint8_t { None, ExternalReset, UsbOpen };

class Boot {
 public:
  enum class State : uint8_t { Idle, Waiting, Starting, Running, Finishing, Done };
  enum class Todo : uint8_t { Nothing, Start, Finish };

  // End of setup(): reads the armed record; waits 5 s only if there is one and no computer.
  State begin(ByteStore& s, Why computer, uint32_t now_ms);

  // From loop(), every time. Any byte received (rx_count > 0) during the wait cancels it.
  // Returns what the board must do now: Start / Finish are done by startTest() / finishTest(),
  // which touch the TestRunner (the Mega calls them right away; the ESP32 runs them in the
  // control task). While running it also writes the log (service()).
  Todo poll(uint32_t now_ms, uint32_t rx_count, bool test_running);
  void startTest(TestRunner& p);
  void finishTest(TestRunner& p);

  // The LED: slow blink = waiting, on = running, fast blink = finished or failed.
  bool led(uint32_t now_ms, bool test_running) const;

  State state() const { return state_; }
  LogRecorder& recorder() { return rec_; }

  static constexpr uint32_t SLOW_BLINK_MS = 500;
  static constexpr uint32_t FAST_BLINK_MS = 100;

 private:
  ByteStore* store_ = nullptr;
  LogRecorder rec_;
  volatile State state_ = State::Idle;
  uint32_t wait_start_ms_ = 0;
};

Boot& boot();   // the one of this board

}  // namespace autonomo

#endif  // AUTONOMO_DISPONIBLE

// autonomo.cpp
// See autonomo.h. Everything here is portable: it only talks to a ByteStore, so the native
// tests run it against RAM and the Mega runs it against the EEPROM. On the ESP32 boards the
// file is empty (AUTONOMO_DISPONIBLE = 0).

#include "autonomo.h"

#if AUTONOMO_DISPONIBLE

#include <stdio.h>

#include "comandos.h"
#include "telemetria.h"

#ifdef __AVR__
#include <avr/pgmspace.h>
// Format strings of the buffers below stay in flash on the Mega (8 KB of RAM).
#define SNPRINTF(buf, fmt, ...) snprintf_P(buf, sizeof(buf), PSTR(fmt), ##__VA_ARGS__)
#else
#define SNPRINTF(buf, fmt, ...) snprintf(buf, sizeof(buf), fmt, ##__VA_ARGS__)
#endif

using namespace control;
using namespace logrec;

namespace autonomo {

namespace {

constexpr uint8_t VERSION_CONFIG = 1;

constexpr uint8_t FLAG_KEEP_SIGN = 1 << 0;
constexpr uint8_t FLAG_THROUGH_ZERO = 1 << 1;
constexpr uint8_t FLAG_RESET_WITHIN = 1 << 2;
constexpr uint8_t FLAG_ONE_DIRECTION = 1 << 3;
constexpr uint8_t FLAG_FIX_CLAMP = 1 << 4;
constexpr uint8_t FLAG_FIX_RESET = 1 << 5;
constexpr uint8_t FLAG_FIX_ONE_DIR = 1 << 6;

bool streq(const char* a, const char* b) { return a != nullptr && strcmp(a, b) == 0; }

// The tests that can run on their own, and the kind of row each one makes.
struct TestName {
  const char* word;
  Mode mode;
  uint8_t row_type;
};
const TestName TESTS[] = {
    {"escalon", Mode::OpenStep, ROW_SINGLE}, {"zona", Mode::DeadZone, ROW_SINGLE},
    {"pid", Mode::PID, ROW_SINGLE},          {"vueltas", Mode::Turns, ROW_SINGLE},
    {"rueda", Mode::Wheel, ROW_OMNI},        {"omni", Mode::Omni, ROW_OMNI},
    {"secuencia", Mode::Sequence, ROW_OMNI},
};

const TestName* findTest(const char* word) {
  for (const TestName& t : TESTS) {
    if (streq(word, t.word)) return &t;
  }
  return nullptr;
}

// The first word of a command line.
const TestName* testOfLine(const char* line) {
  char word[12];
  size_t n = 0;
  while (line[n] != '\0' && line[n] != ' ' && n < sizeof(word) - 1) {
    word[n] = line[n];
    ++n;
  }
  word[n] = '\0';
  return findTest(word);
}

// One row of every N control cycles. The EEPROM is slow: N makes the bytes fit in its write
// time. A fast file keeps every cycle, unless it wouldn't cover AUTO_MIN_LOG_MS.
uint16_t planDecimation(ByteStore& s, uint8_t row_type, uint32_t period_ms) {
  const uint8_t size = rowSize(row_type);
  if (!s.bulk()) return baseDecimation(size, period_ms);
  return baseDecimationFast(size, period_ms, s.size(), AUTO_MIN_LOG_MS);
}

uint8_t crc8(const uint8_t* d, size_t n) {
  uint8_t c = 0x5A;
  for (size_t i = 0; i < n; ++i) c = static_cast<uint8_t>(((c << 1) | (c >> 7)) ^ d[i]);
  return c;
}

void readBlock(ByteStore& s, uint32_t addr, void* out, size_t n) { s.readBytes(addr, out, n); }

void writeBlock(ByteStore& s, uint32_t addr, const void* in, size_t n) {
  s.writeBytes(addr, static_cast<const uint8_t*>(in), n);
}

bool loadAt(ByteStore& s, uint32_t addr, AutoConfig& cfg) {
  readBlock(s, addr, &cfg, sizeof(cfg));
  if (cfg.magic != MAGIC_CONFIG || cfg.version != VERSION_CONFIG) return false;
  if (cfg.crc != crc8(reinterpret_cast<const uint8_t*>(&cfg), offsetof(AutoConfig, crc))) return false;
  cfg.test[sizeof(cfg.test) - 1] = '\0';
  return true;
}

const char* stateName(uint8_t state) {
  if (state == STATE_COMPLETE) return "completo";
  if (state == STATE_RUNNING) return "incompleto";
  return "vacio";
}

// volcar on the ESP32 sends thousands of lines from the control task: they must wait for room
// in the serial queue (a plain text() would drop them when it is full).
void emitTelemetry(const char* text, void*) {
#if defined(ARDUINO) && !defined(__AVR__)
  telemetry::textBlocking(text);
#else
  TELEMETRY_TEXT("%s", text);
#endif
}

}  // namespace

// ============================================================================
// The arm record
// ============================================================================

bool loadConfig(ByteStore& s, AutoConfig& cfg) { return loadAt(s, CONFIG_ADDR, cfg); }

void saveConfig(ByteStore& s, AutoConfig& cfg) {
  cfg.magic = MAGIC_CONFIG;
  cfg.version = VERSION_CONFIG;
  cfg.crc = crc8(reinterpret_cast<const uint8_t*>(&cfg), offsetof(AutoConfig, crc));
  writeBlock(s, CONFIG_ADDR, &cfg, sizeof(cfg));
}

void captureConfig(TestRunner& p, const char* test_line, AutoConfig& cfg) {
  memset(&cfg, 0, sizeof(cfg));
  strncpy(cfg.test, test_line, sizeof(cfg.test) - 1);
  const Settings& st = p.settings();
  for (int i = 0; i < NUM_WHEELS; ++i) {
    const PIDParams& q = p.wheel(i).pid.params;
    cfg.kp[i] = q.kp;
    cfg.ki[i] = q.ki;
    cfg.kd[i] = q.kd;
    if (p.wheel(i).motorInverted()) cfg.motor_inverted |= static_cast<uint8_t>(1 << i);
    if (p.wheel(i).encoderInverted()) cfg.encoder_inverted |= static_cast<uint8_t>(1 << i);
  }
  // The stuck-wheel settings also apply to the three wheels at once.
  const StallConfig& sc = p.wheel(0).stall.cfg;
  cfg.stall_ms = static_cast<uint16_t>(lroundf(sc.time_s * 1000.0f));
  cfg.stall_action = static_cast<uint8_t>(sc.action);
  cfg.stall_pwm = static_cast<uint8_t>(sc.pwm_limit < 1 ? 1 : (sc.pwm_limit > 255 ? 255 : sc.pwm_limit));
  const PIDParams& q = p.wheel(0).pid.params;   // these apply to the three wheels at once
  cfg.max_output = q.max_output;
  cfg.min_output = q.min_output;
  cfg.error_threshold = q.error_threshold;
  if (q.reset_within_threshold) cfg.flags |= FLAG_RESET_WITHIN;
  if (q.one_direction_only) cfg.flags |= FLAG_ONE_DIRECTION;
  if (q.fix_clamp) cfg.flags |= FLAG_FIX_CLAMP;
  if (q.fix_reset) cfg.flags |= FLAG_FIX_RESET;
  if (q.fix_one_dir) cfg.flags |= FLAG_FIX_ONE_DIR;
  if (st.keep_sign) cfg.flags |= FLAG_KEEP_SIGN;
  if (st.through_zero) cfg.flags |= FLAG_THROUGH_ZERO;
  cfg.ppr = st.ppr;
  cfg.alpha = st.alpha;
  cfg.omni_max_rps = st.omni_max_rps;
  cfg.pwm_max = static_cast<int16_t>(st.pwm_max);
  cfg.after_ms = static_cast<uint16_t>(st.after_ms > 65535 ? 65535 : st.after_ms);
  cfg.encoder = static_cast<uint8_t>(st.encoder_mode);
  cfg.test_wheel = static_cast<uint8_t>(st.test_wheel);
  cfg.period_ms = static_cast<uint8_t>(st.period_ms);
  cfg.speed_method = static_cast<uint8_t>(st.speed_method);
  cfg.window_ms = static_cast<uint16_t>(st.window_ms > 65535 ? 65535 : st.window_ms);
  cfg.stop_mode = static_cast<uint8_t>(st.stop_mode);
  cfg.enabled = 1;
}

bool applyConfig(TestRunner& p, const AutoConfig& cfg) {
  p.loadDefaults();   // a known base: anything the record doesn't say stays as in config.h
  Settings& st = p.settings();
  st.pwm_max = cfg.pwm_max;
  st.ppr = cfg.ppr;
  st.alpha = cfg.alpha;
  st.omni_max_rps = cfg.omni_max_rps;
  st.after_ms = cfg.after_ms;
  st.test_wheel = (cfg.test_wheel < NUM_WHEELS) ? cfg.test_wheel : 0;
  st.period_ms = cfg.period_ms;
  st.speed_method = (cfg.speed_method <= static_cast<uint8_t>(SpeedMethod::Time))
                        ? static_cast<SpeedMethod>(cfg.speed_method) : SpeedMethod::Count;
  st.window_ms = cfg.window_ms >= 1 ? cfg.window_ms : Encoder::DEFAULT_WINDOW_MS;
  st.stop_mode = static_cast<StopMode>(cfg.stop_mode);
  st.keep_sign = (cfg.flags & FLAG_KEEP_SIGN) != 0;
  st.through_zero = (cfg.flags & FLAG_THROUGH_ZERO) != 0;
  for (int i = 0; i < NUM_WHEELS; ++i) {
    Wheel& w = p.wheel(i);
    PIDParams& q = w.pid.params;
    q.kp = cfg.kp[i];
    q.ki = cfg.ki[i];
    q.kd = cfg.kd[i];
    q.max_output = cfg.max_output;
    q.min_output = cfg.min_output;
    q.error_threshold = cfg.error_threshold;
    q.reset_within_threshold = (cfg.flags & FLAG_RESET_WITHIN) != 0;
    q.one_direction_only = (cfg.flags & FLAG_ONE_DIRECTION) != 0;
    q.fix_clamp = (cfg.flags & FLAG_FIX_CLAMP) != 0;
    q.fix_reset = (cfg.flags & FLAG_FIX_RESET) != 0;
    q.fix_one_dir = (cfg.flags & FLAG_FIX_ONE_DIR) != 0;
    w.setInversion((cfg.motor_inverted >> i) & 1, (cfg.encoder_inverted >> i) & 1);
    // A record with a nonsense value keeps the factory setting (loadDefaults() above).
    if (cfg.stall_ms >= 50 && cfg.stall_ms <= 5000) w.stall.cfg.time_s = cfg.stall_ms / 1000.0f;
    if (cfg.stall_action <= static_cast<uint8_t>(StallAction::Limit)) {
      w.stall.cfg.action = static_cast<StallAction>(cfg.stall_action);
    }
    if (cfg.stall_pwm >= 1) w.stall.cfg.pwm_limit = cfg.stall_pwm;
  }
  const bool ok = p.setEncoderMode(static_cast<EncoderMode>(cfg.encoder));
  p.applySettings();
  return ok;
}

// ============================================================================
// The log recorder
// ============================================================================

void LogRecorder::begin(ByteStore& s, uint8_t row_type, uint8_t mode, uint16_t base_decimation,
                        uint8_t period_ms, float vbat) {
  store_ = &s;
  row_type_ = row_type;
  row_size_ = rowSize(row_type);
  capacity_ = capacityRows(row_size_, s.size());
  base_ = base_decimation < 1 ? 1 : base_decimation;
  skip_ = 0;
  bulk_ = s.bulk();
  limit_ = s.ringBytes() < RING ? s.ringBytes() : RING;
  chunk_ = s.chunkBytes() < 1 ? 1 : s.chunkBytes();
  head_ = 0;
  tail_ = 0;
  write_ptr_ = DATA_ADDR;
  byte_in_row_ = 0;
  rows_done_ = rows_queued_ = committed_ = commit_value_ = 0;
  commit_phase_ = 0;
  dropped_ = 0;
  full_ = false;

  memset(&hdr_, 0, sizeof(hdr_));
  hdr_.magic = MAGIC_LOG;
  hdr_.version = VERSION;
  hdr_.state = STATE_RUNNING;
  hdr_.row_type = row_type_;
  hdr_.row_size = row_size_;
  hdr_.mode = mode;
  hdr_.base_decim = static_cast<uint8_t>(base_ > 255 ? 255 : base_);
  hdr_.period_ms = period_ms;
  const float centi = vbat * 100.0f;
  hdr_.vbat_x100 = (centi <= 0.0f) ? 0 : clampU16(static_cast<uint32_t>(centi + 0.5f));
  writeHeader();
  // A file: forget the rows of the previous run, so its length says how many rows are really
  // there if the power goes out (loadHeader()).
  s.truncate(DATA_ADDR);
}

void LogRecorder::writeHeader() {
  if (store_ != nullptr) writeBlock(*store_, HEADER_ADDR, &hdr_, sizeof(hdr_));
}

// Decides whether this control row is stored: one of every `decimation()`, while there is
// room in the EEPROM and in the ring.
bool LogRecorder::accept() {
  if (store_ == nullptr || full_) return false;
  if (skip_ > 0) {
    --skip_;
    return false;
  }
  if (rows_queued_ >= capacity_) {
    full_ = true;
    return false;
  }
  if (limit_ - 1 - used() < row_size_) {   // the store can't keep up: lose this row, not the test
    if (dropped_ < 65535) ++dropped_;
    return false;
  }
  ++rows_queued_;
  // The EEPROM slows down as it fills; a big file keeps the same rate to the end.
  skip_ = static_cast<uint16_t>((bulk_ ? base_ : decimation(base_, rows_queued_, capacity_)) - 1);
  return true;
}

void LogRecorder::push(const uint8_t* bytes, uint8_t n) {
  uint16_t h = head_;
  for (uint8_t i = 0; i < n; ++i) {
    ring_[h] = bytes[i];
    h = static_cast<uint16_t>((h + 1) & MASK);
  }
  __atomic_thread_fence(__ATOMIC_SEQ_CST);   // the bytes first, then the index the reader looks at
  head_ = h;
}

// n bytes of the ring just went into the store.
void LogRecorder::advance(uint16_t n) {
  write_ptr_ += n;
  tail_ = static_cast<uint16_t>((tail_ + n) & MASK);
  const uint32_t in_row = byte_in_row_ + n;
  rows_done_ = static_cast<uint16_t>(rows_done_ + in_row / row_size_);
  byte_in_row_ = static_cast<uint8_t>(in_row % row_size_);
}

// Bulk store: the whole ring, in pieces that don't wrap around the end of the array.
void LogRecorder::drain() {
  while (head_ != tail_) {
    const uint16_t until_end = static_cast<uint16_t>(RING - tail_);
    const uint16_t n = used() < until_end ? used() : until_end;
    store_->writeBytes(write_ptr_, &ring_[tail_], n);
    advance(n);
  }
}

void LogRecorder::onRow(const SingleRow& f) {
  if (row_type_ != ROW_SINGLE || !accept()) return;
  uint8_t buf[SINGLE_SIZE];
  push(buf, packSingle(f, buf));
}

void LogRecorder::onRow(const OmniRow& f) {
  if (row_type_ != ROW_OMNI || !accept()) return;
  uint8_t buf[OMNI_SIZE];
  push(buf, packOmni(f, buf));
}

void LogRecorder::service() {
  if (store_ == nullptr) return;
  if (bulk_) {
    // One chunk at a time, only when a whole chunk is waiting: flash erases whole blocks, so a
    // few big writes stall less than many small ones. finish() writes what is left.
    const uint16_t n = used();
    if (n < chunk_ || !store_->ready()) return;
    const uint16_t until_end = static_cast<uint16_t>(RING - tail_);
    const uint16_t take = until_end < chunk_ ? until_end : chunk_;
    store_->writeBytes(write_ptr_, &ring_[tail_], take);
    advance(take);
    return;
  }
  if (head_ != tail_) {
    if (!store_->ready()) return;
    store_->write(write_ptr_, ring_[tail_]);
    advance(1);
    return;
  }
  // Nothing to write: from time to time, tell the header how many rows are really there, so
  // a test cut by a power failure can still be read.
  if (commit_phase_ == 0) {
    if (static_cast<uint16_t>(rows_done_ - committed_) >= COMMIT_EVERY) {
      commit_value_ = rows_done_;
      commit_phase_ = 1;
    }
    return;
  }
  if (!store_->ready()) return;
  const uint16_t addr = HEADER_ADDR + static_cast<uint16_t>(offsetof(LogHeader, rows));
  if (commit_phase_ == 1) {
    store_->write(addr, static_cast<uint8_t>(commit_value_ & 0xFF));
    commit_phase_ = 2;
  } else {
    store_->write(static_cast<uint16_t>(addr + 1), static_cast<uint8_t>(commit_value_ >> 8));
    committed_ = commit_value_;
    commit_phase_ = 0;
  }
}

void LogRecorder::finish(const char* reason, int32_t pulses, uint8_t pid_resets) {
  if (store_ == nullptr) return;
  if (bulk_) {
    drain();
  } else {
    while (head_ != tail_) {   // the test is over: it is fine to wait for the EEPROM now
      store_->write(write_ptr_, ring_[tail_]);
      advance(1);
    }
  }
  hdr_.rows = rows_queued_;
  hdr_.state = STATE_COMPLETE;
  hdr_.pulses_total = pulses;
  hdr_.pid_resets = pid_resets;
  strncpy(hdr_.reason, reason, sizeof(hdr_.reason) - 1);
  hdr_.reason[sizeof(hdr_.reason) - 1] = '\0';
  writeHeader();
  store_ = nullptr;
}

bool loadHeader(ByteStore& s, LogHeader& h) {
  readBlock(s, HEADER_ADDR, &h, sizeof(h));
  if (h.magic != MAGIC_LOG || h.version != VERSION) return false;
  if (h.state > STATE_COMPLETE) return false;
  if (h.row_type != ROW_SINGLE && h.row_type != ROW_OMNI) return false;
  if (h.row_size != rowSize(h.row_type)) return false;
  if (h.rows > capacityRows(h.row_size, s.size())) return false;
  if (h.mode > static_cast<uint8_t>(Mode::Sequence)) return false;
  h.reason[sizeof(h.reason) - 1] = '\0';
  // A file the power cut off in the middle (state "running"): the header's count is only the
  // one of the start, but the file's length says what really got there.
  if (h.state == STATE_RUNNING) {
    const uint32_t len = s.length();
    if (len > DATA_ADDR) {
      const uint32_t real = (len - DATA_ADDR) / h.row_size;
      if (real > h.rows) h.rows = static_cast<uint16_t>(real > capacityRows(h.row_size, s.size()) ? capacityRows(h.row_size, s.size()) : real);
    }
  }
  return true;
}

// ============================================================================
// Boot: start and finish the autonomous test
// ============================================================================

StartResult start(TestRunner& p, ByteStore& s, LogRecorder& rec) {
  AutoConfig cfg;
  if (!loadConfig(s, cfg) || !cfg.enabled) return StartResult::NoConfig;
  const TestName* t = testOfLine(cfg.test);
  if (t == nullptr) return StartResult::BadTest;

  // Run once: disarm BEFORE the test, so a power cut in the middle (or a second power-on)
  // doesn't start it again. The copy of the record is what "volcar" uses for "# CONFIG".
  cfg.enabled = 0;
  saveConfig(s, cfg);
  writeBlock(s, SNAPSHOT_ADDR, &cfg, sizeof(cfg));

  if (!applyConfig(p, cfg)) return StartResult::BadTest;
  const uint8_t period = static_cast<uint8_t>(p.settings().period_ms);
  rec.begin(s, t->row_type, static_cast<uint8_t>(t->mode), planDecimation(s, t->row_type, period),
            period, p.battery().voltage());
  p.setRowSink(&rec);
  p.setAutonomous(true, AUTO_MAX_MS);

  char line[sizeof(cfg.test)];
  strncpy(line, cfg.test, sizeof(line));
  commands::process(line, p);   // the same path as typing it
  if (!p.running()) {
    rec.finish("no_arranco", 0, 0);
    p.setRowSink(nullptr);
    p.setAutonomous(false, 0);
    return StartResult::NotRunning;
  }
  return StartResult::Started;
}

void finish(TestRunner& p, LogRecorder& rec) {
  const TestSummary& sm = p.lastSummary();
  rec.finish(sm.reason, sm.pulses, sm.pid_resets);
  p.setRowSink(nullptr);
  p.setAutonomous(false, 0);
}

// ============================================================================
// Boot sequence
// ============================================================================

Boot::State Boot::begin(ByteStore& s, Why computer, uint32_t now_ms) {
  store_ = &s;
  state_ = State::Idle;
  AutoConfig cfg;
  if (!loadConfig(s, cfg) || !cfg.enabled) return state_;

  if (computer == Why::ExternalReset) {
    TELEMETRY_TEXT("# AUTO hay una prueba armada ('%s') pero este arranque fue un reset externo "
                      "(computadora o boton): no la corro. Enciende con las baterias, o 'auto off'\n",
                      cfg.test);
    return state_;
  }
  if (computer == Why::UsbOpen) {
    TELEMETRY_TEXT("# AUTO hay una prueba armada ('%s') pero el USB esta abierto desde una "
                      "computadora: no la corro. Enciende con las baterias, o 'auto off'\n", cfg.test);
    return state_;
  }
  TELEMETRY_TEXT("# AUTO prueba armada: '%s' en %lu s. Cualquier cosa que llegue por serie la "
                    "cancela\n", cfg.test, static_cast<unsigned long>(AUTO_WAIT_MS / 1000));
  state_ = State::Waiting;
  wait_start_ms_ = now_ms;
  return state_;
}

Boot::Todo Boot::poll(uint32_t now_ms, uint32_t rx_count, bool test_running) {
  switch (state_) {
    case State::Waiting:
      if (rx_count > 0) {
        state_ = State::Idle;
        TELEMETRY_TEXT("# AUTO cancelada: llego algo por serie (hay computadora). Sigue armada; "
                          "'auto off' la quita\n");
      } else if (now_ms - wait_start_ms_ >= AUTO_WAIT_MS) {
        state_ = State::Starting;
        return Todo::Start;
      }
      break;
    case State::Running:
      rec_.service();
      if (!test_running) {
        state_ = State::Finishing;
        return Todo::Finish;
      }
      break;
    default:
      break;
  }
  return Todo::Nothing;
}

void Boot::startTest(TestRunner& p) {
  if (state_ != State::Starting || store_ == nullptr) return;
  // The test prints nothing on its own: nobody is reading, and formatting costs time.
  telemetry::setMuted(true);
  const StartResult r = start(p, *store_, rec_);
  if (r == StartResult::Started) {
    state_ = State::Running;
    return;
  }
  telemetry::setMuted(false);
  state_ = State::Done;   // fast blink = failure
  if (r == StartResult::NotRunning) {
    TELEMETRY_TEXT("# AVISO la prueba autonoma no arranco (revisa 'auto estado')\n");
  } else {
    TELEMETRY_TEXT("# AVISO no pude leer la prueba guardada en la EEPROM\n");
  }
}

void Boot::finishTest(TestRunner& p) {
  if (state_ != State::Finishing) return;
  finish(p, rec_);
  telemetry::setMuted(false);
  state_ = State::Done;
  TELEMETRY_TEXT("# AUTO termino: %s, %u filas guardadas. Apaga, conecta el USB y manda 'volcar'\n",
                    p.lastSummary().reason, rec_.rows());
}

bool Boot::led(uint32_t now_ms, bool test_running) const {
  switch (state_) {
    case State::Idle: return test_running;
    case State::Waiting: return ((now_ms / SLOW_BLINK_MS) & 1) != 0;
    case State::Done: return ((now_ms / FAST_BLINK_MS) & 1) != 0;
    default: return true;   // starting, running, finishing
  }
}

Boot& boot() {
  static Boot b;
  return b;
}

// ============================================================================
// Commands
// ============================================================================

namespace {

void printCapacity(ByteStore& s, uint8_t row_type, uint32_t period_ms) {
  const uint8_t size = rowSize(row_type);
  const uint16_t cap = capacityRows(size, s.size());
  if (s.bulk()) {
    const uint16_t every = planDecimation(s, row_type, period_ms);
    TELEMETRY_TEXT("# AUTO registro %s: %u filas de %u bytes; guarda 1 de cada %u cada %lu ms "
                      "(cubre ~%lu s)\n",
                      row_type == ROW_OMNI ? "tres ruedas" : "una rueda", cap, size, every,
                      static_cast<unsigned long>(period_ms),
                      static_cast<unsigned long>(static_cast<uint32_t>(cap) * every * period_ms / 1000));
    return;
  }
  TELEMETRY_TEXT("# AUTO registro %s: %u filas de %u bytes; guarda 1 de cada %u cada %lu ms "
                    "(cubre ~%lu s; a todas las filas serian %lu s)\n",
                    row_type == ROW_OMNI ? "tres ruedas" : "una rueda", cap, size,
                    baseDecimation(size, period_ms), static_cast<unsigned long>(period_ms),
                    static_cast<unsigned long>(coverageMs(size, period_ms) / 1000),
                    static_cast<unsigned long>(coverageEveryRowMs(size, period_ms) / 1000));
}

void printStatus(ByteStore& s) {
  AutoConfig cfg;
  if (loadConfig(s, cfg) && cfg.enabled) {
    TELEMETRY_TEXT("# AUTO armada: '%s' (corre %lu s despues de encender, sin USB)\n", cfg.test,
                      static_cast<unsigned long>(AUTO_WAIT_MS / 1000));
  } else {
    TELEMETRY_TEXT("# AUTO desarmada\n");
  }
  if (loadConfig(s, cfg)) {
    TELEMETRY_TEXT("# AUTO ajustes guardados: trabado_ms=%u trabado_accion=%s trabado_pwm=%u\n",
                      cfg.stall_ms, actionName(static_cast<StallAction>(cfg.stall_action <= 1 ? cfg.stall_action : 0)),
                      cfg.stall_pwm);
  }
  LogHeader h;
  if (loadHeader(s, h) && h.state != STATE_EMPTY) {
    TELEMETRY_TEXT("# AUTO registro: estado=%s filas=%u tipo=%s modo=%s motivo=%s\n",
                      stateName(h.state), h.rows, h.row_type == ROW_OMNI ? "tres_ruedas" : "una_rueda",
                      modeName(static_cast<Mode>(h.mode)), h.reason);
  } else {
    TELEMETRY_TEXT("# AUTO registro vacio\n");
  }
}

}  // namespace

void commandAuto(TestRunner& p, char* const* tok, int n) {
  ByteStore& s = defaultStore();
  if (s.size() == 0) {
    TELEMETRY_TEXT("# ERROR no puedo abrir el almacenamiento del modo autonomo (LittleFS)\n");
    return;
  }
  if (n == 0 || streq(tok[0], "estado")) {
    printStatus(s);
    return;
  }
  if (streq(tok[0], "off")) {
    AutoConfig cfg;
    if (loadConfig(s, cfg) && cfg.enabled) {
      cfg.enabled = 0;
      saveConfig(s, cfg);
      TELEMETRY_TEXT("# OK auto desactivada\n");
    } else {
      TELEMETRY_TEXT("# OK auto ya estaba desactivada\n");
    }
    return;
  }

  const TestName* t = findTest(tok[0]);
  if (t == nullptr) {
    TELEMETRY_TEXT("# ERROR uso: auto <escalon|zona|pid|vueltas|rueda|omni|secuencia> [parametros] "
                      "| auto off | auto estado\n");
    return;
  }
  char line[sizeof(AutoConfig::test)];
  size_t len = 0;
  for (int i = 0; i < n; ++i) {
    const size_t w = strlen(tok[i]);
    if (len + w + 1 >= sizeof(line)) {
      TELEMETRY_TEXT("# ERROR la prueba es muy larga (maximo %u caracteres)\n",
                        static_cast<unsigned>(sizeof(line) - 1));
      return;
    }
    if (i > 0) line[len++] = ' ';
    memcpy(line + len, tok[i], w);
    len += w;
  }
  line[len] = '\0';

  // Is it a valid test? Run the command in "dry" mode: it checks its arguments (and says
  // what is wrong) and starts nothing.
  char tmp[sizeof(line)];
  memcpy(tmp, line, sizeof(tmp));
  p.setDryRun(true);
  commands::process(tmp, p);
  const bool ok = p.running();
  p.stop("");
  p.setDryRun(false);
  if (!ok) {
    TELEMETRY_TEXT("# ERROR auto: esa prueba no es valida (arriba dice por que)\n");
    return;
  }

  AutoConfig cfg;
  captureConfig(p, line, cfg);
  saveConfig(s, cfg);
  TELEMETRY_TEXT("# OK auto armada: '%s'\n", line);
  printCapacity(s, t->row_type, p.settings().period_ms);
  TELEMETRY_TEXT("# AUTO ahora desconecta el USB y enciende con las baterias: espera %lu s, corre "
                    "una vez y se apaga. Despues, con USB: volcar\n",
                    static_cast<unsigned long>(AUTO_WAIT_MS / 1000));
  LogHeader h;
  if (loadHeader(s, h) && h.state != STATE_EMPTY && h.rows > 0) {
    TELEMETRY_TEXT("# AVISO el registro de la prueba anterior (%u filas) se borra cuando corra esta; "
                      "si lo quieres, usa 'volcar' antes\n", h.rows);
  }
}

bool dump(TestRunner& p, ByteStore& s, Emit emit, void* ctx) {
  char buf[288];
  LogHeader h;
  if (s.size() == 0 || !loadHeader(s, h) || h.state == STATE_EMPTY || h.rows == 0) {
    SNPRINTF(buf, "# ERROR no hay datos guardados en la EEPROM (haz 'auto ...' y enciende con baterias)\n");
    emit(buf, ctx);
    return false;
  }
  SNPRINTF(buf, "# EEPROM filas=%u estado=%s tipo=%s\n", h.rows, stateName(h.state),
           h.row_type == ROW_OMNI ? "tres_ruedas" : "una_rueda");
  emit(buf, ctx);
  if (h.state != STATE_COMPLETE) {
    SNPRINTF(buf, "# AVISO la prueba no termino (se corto la energia?): solo estan las primeras "
                  "%u filas confirmadas\n", h.rows);
    emit(buf, ctx);
  }

  // The settings the test ran with, so "# CONFIG" and the analysis match that run.
  AutoConfig cfg;
  if (loadAt(s, SNAPSHOT_ADDR, cfg)) {
    applyConfig(p, cfg);
  } else {
    SNPRINTF(buf, "# AVISO no encuentro la configuracion de esa prueba: el CONFIG es la actual\n");
    emit(buf, ctx);
  }
  p.printConfig();

  const char* mode = modeName(static_cast<Mode>(h.mode));
  const float vbat = h.vbat_x100 / 100.0f;
  SNPRINTF(buf, "# INICIO modo=%s\n", mode);
  emit(buf, ctx);
  emit(h.row_type == ROW_OMNI ? telemetry::omniHeader() : telemetry::singleHeader(), ctx);

  uint8_t raw[OMNI_SIZE];
  for (uint16_t i = 0; i < h.rows; ++i) {
    readBlock(s, static_cast<uint32_t>(DATA_ADDR) + static_cast<uint32_t>(i) * h.row_size, raw, h.row_size);
    size_t len;
    if (h.row_type == ROW_OMNI) {
      OmniRow row;
      unpackOmni(raw, mode, vbat, row);
      len = telemetry::formatOmni(row, buf, sizeof(buf));
    } else {
      SingleRow row;
      unpackSingle(raw, mode, vbat, row);
      len = telemetry::formatSingle(row, buf, sizeof(buf));
    }
    buf[len] = '\0';
    emit(buf, ctx);
  }
  SNPRINTF(buf, "# FIN modo=%s motivo=%s pulsos_totales=%ld resets_pid=%d\n", mode, h.reason,
           static_cast<long>(h.pulses_total), static_cast<int>(h.pid_resets));
  emit(buf, ctx);
  return true;
}

void commandDump(TestRunner& p) { dump(p, defaultStore(), emitTelemetry, nullptr); }

#ifndef ARDUINO
namespace {
ByteStore* override_store = nullptr;
}
void useStore(ByteStore* s) { override_store = s; }
ByteStore& defaultStore() {
  static RamStore store;
  return override_store != nullptr ? *override_store : static_cast<ByteStore&>(store);
}
#endif

}  // namespace autonomo

#endif  // AUTONOMO_DISPONIBLE

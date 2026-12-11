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

uint8_t crc8(const uint8_t* d, size_t n) {
  uint8_t c = 0x5A;
  for (size_t i = 0; i < n; ++i) c = static_cast<uint8_t>(((c << 1) | (c >> 7)) ^ d[i]);
  return c;
}

void readBlock(ByteStore& s, uint16_t addr, void* out, size_t n) {
  uint8_t* p = static_cast<uint8_t*>(out);
  for (size_t i = 0; i < n; ++i) p[i] = s.read(static_cast<uint16_t>(addr + i));
}

void writeBlock(ByteStore& s, uint16_t addr, const void* in, size_t n) {
  const uint8_t* p = static_cast<const uint8_t*>(in);
  for (size_t i = 0; i < n; ++i) s.write(static_cast<uint16_t>(addr + i), p[i]);
}

bool loadAt(ByteStore& s, uint16_t addr, AutoConfig& cfg) {
  readBlock(s, addr, &cfg, sizeof(cfg));
  if (cfg.magic != MAGIC_CONFIG || cfg.version != VERSION_CONFIG) return false;
  if (cfg.crc != crc8(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1)) return false;
  cfg.test[sizeof(cfg.test) - 1] = '\0';
  return true;
}

const char* stateName(uint8_t state) {
  if (state == STATE_COMPLETE) return "completo";
  if (state == STATE_RUNNING) return "incompleto";
  return "vacio";
}

void emitTelemetry(const char* text, void*) { TELEMETRY_TEXT("%s", text); }

}  // namespace

// ============================================================================
// The arm record
// ============================================================================

bool loadConfig(ByteStore& s, AutoConfig& cfg) { return loadAt(s, CONFIG_ADDR, cfg); }

void saveConfig(ByteStore& s, AutoConfig& cfg) {
  cfg.magic = MAGIC_CONFIG;
  cfg.version = VERSION_CONFIG;
  cfg.crc = crc8(reinterpret_cast<const uint8_t*>(&cfg), sizeof(cfg) - 1);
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
  capacity_ = capacityRows(row_size_);
  base_ = base_decimation < 1 ? 1 : base_decimation;
  skip_ = 0;
  head_ = tail_ = 0;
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
  if (RING - 1 - used() < row_size_) {   // the EEPROM can't keep up: lose this row, not the test
    if (dropped_ < 65535) ++dropped_;
    return false;
  }
  ++rows_queued_;
  skip_ = static_cast<uint16_t>(decimation(base_, rows_queued_, capacity_) - 1);
  return true;
}

void LogRecorder::push(const uint8_t* bytes, uint8_t n) {
  for (uint8_t i = 0; i < n; ++i) {
    ring_[head_] = bytes[i];
    head_ = static_cast<uint8_t>((head_ + 1) & MASK);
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
  if (head_ != tail_) {
    if (!store_->ready()) return;
    store_->write(write_ptr_, ring_[tail_]);
    ++write_ptr_;
    tail_ = static_cast<uint8_t>((tail_ + 1) & MASK);
    if (++byte_in_row_ == row_size_) {
      byte_in_row_ = 0;
      ++rows_done_;
    }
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
  while (head_ != tail_) {   // the test is over: it is fine to wait for the EEPROM now
    store_->write(write_ptr_, ring_[tail_]);
    ++write_ptr_;
    tail_ = static_cast<uint8_t>((tail_ + 1) & MASK);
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
  if (h.rows > capacityRows(h.row_size)) return false;
  if (h.mode > static_cast<uint8_t>(Mode::Sequence)) return false;
  h.reason[sizeof(h.reason) - 1] = '\0';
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
  rec.begin(s, t->row_type, static_cast<uint8_t>(t->mode),
            baseDecimation(rowSize(t->row_type), period), period, p.battery().voltage());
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
// Commands
// ============================================================================

namespace {

void printCapacity(uint8_t row_type, uint32_t period_ms) {
  const uint8_t size = rowSize(row_type);
  TELEMETRY_TEXT("# AUTO registro %s: %u filas de %u bytes; guarda 1 de cada %u cada %lu ms "
                    "(cubre ~%lu s; a todas las filas serian %lu s)\n",
                    row_type == ROW_OMNI ? "tres ruedas" : "una rueda", capacityRows(size), size,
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
  printCapacity(t->row_type, p.settings().period_ms);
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
  if (!loadHeader(s, h) || h.state == STATE_EMPTY || h.rows == 0) {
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
    readBlock(s, static_cast<uint16_t>(DATA_ADDR + i * h.row_size), raw, h.row_size);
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
ByteStore& defaultStore() {
  static RamStore store;
  return store;
}
#endif

}  // namespace autonomo

#endif  // AUTONOMO_DISPONIBLE

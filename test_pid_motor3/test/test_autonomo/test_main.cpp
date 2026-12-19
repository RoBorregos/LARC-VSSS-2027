// test_autonomo/test_main.cpp
// The Arduino Mega's autonomous mode, checked on the computer against a RAM stand-in for
// the EEPROM (the logic is the same code the board runs):
//   * the compact row format (round trip, saturation, sizes),
//   * how many rows fit and how often they are stored,
//   * the recorder (decimation, full EEPROM, a ring that overflows, count updates),
//   * "auto" / "volcar", and a whole autonomous test against the simulated board.
//   pio test -e native -f test_autonomo

#include <unity.h>

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>

#include "autonomo.h"
#include "config.h"
#include "registro.h"
#include "sim/placa_simulada.h"

using namespace logrec;
using autonomo::LogRecorder;
using autonomo::RamStore;
using sim::SimOptions;
using sim::SimulatedBoard;

void setUp() {}
void tearDown() {}

namespace {

RamStore& eeprom() { return static_cast<RamStore&>(autonomo::defaultStore()); }

SingleRow sampleSingle(uint32_t t) {
  SingleRow f{};
  f.t_ms = t;
  f.mode = "pid";
  f.r.target = 6.0f;
  f.r.measured = 5.8765f;
  f.r.pwm = -123;
  f.r.pulses = 17;
  f.r.p = 12.34f;
  f.r.i = -45.67f;
  f.r.d = 0.0f;
  f.r.flags = 5;
  f.vbat = 7.41f;
  return f;
}

OmniRow sampleOmni(uint32_t t) {
  OmniRow f{};
  f.t_ms = t;
  f.mode = "omni";
  f.step = 3;
  f.ref[0] = 0.25f;
  f.ref[1] = -0.1f;
  f.ref[2] = 2.5f;
  f.factor = 0.8765f;
  for (int k = 0; k < 3; ++k) {
    f.r[k].target = 3.0f + k;
    f.r[k].measured = 2.9f + k;
    f.r[k].pwm = 100 + k;
    f.r[k].p = 10.0f + k;
    f.r[k].i = 20.5f + k;
    f.r[k].flags = static_cast<uint8_t>(k);
    f.measured_vel[k] = 0.1f * (k + 1);
  }
  f.vbat = 7.4f;
  return f;
}

std::vector<std::string> lines(const std::string& text) {
  std::vector<std::string> out;
  std::stringstream ss(text);
  std::string l;
  while (std::getline(ss, l)) out.push_back(l);
  return out;
}

std::vector<std::string> fields(const std::string& line) {
  std::vector<std::string> out;
  std::stringstream ss(line);
  std::string f;
  while (std::getline(ss, f, ',')) out.push_back(f);
  return out;
}

// What volcar sends (rows, "# INICIO", header, "# FIN"), collected into a string.
void collect(const char* text, void* ctx) { static_cast<std::string*>(ctx)->append(text); }

}  // namespace

// ---------------------------------------------------------------------------
// Format
// ---------------------------------------------------------------------------

void test_sizes_match_the_constants() {
  uint8_t buf[64];
  TEST_ASSERT_EQUAL(SINGLE_SIZE, packSingle(sampleSingle(1), buf));
  TEST_ASSERT_EQUAL(OMNI_SIZE, packOmni(sampleOmni(1), buf));
  TEST_ASSERT_EQUAL(32, sizeof(LogHeader));
  TEST_ASSERT_TRUE(sizeof(autonomo::AutoConfig) <= CONFIG_SIZE);
  // The map does not overlap and ends exactly at the end of the 4 KB.
  TEST_ASSERT_EQUAL(4096, DATA_ADDR + DATA_SIZE);
  TEST_ASSERT_TRUE(SNAPSHOT_ADDR >= CONFIG_ADDR + CONFIG_SIZE);
  TEST_ASSERT_TRUE(HEADER_ADDR >= SNAPSHOT_ADDR + CONFIG_SIZE);
  TEST_ASSERT_TRUE(DATA_ADDR >= HEADER_ADDR + HEADER_SIZE);
}

void test_single_round_trip() {
  uint8_t buf[SINGLE_SIZE];
  const SingleRow in = sampleSingle(1275);
  packSingle(in, buf);
  SingleRow out{};
  unpackSingle(buf, "pid", 7.41f, out);
  TEST_ASSERT_EQUAL_UINT32(1275, out.t_ms);
  TEST_ASSERT_FLOAT_WITHIN(0.0005f, 6.0f, out.r.target);
  TEST_ASSERT_FLOAT_WITHIN(0.0005f, 5.8765f, out.r.measured);    // x1000: 0.001 RPS
  TEST_ASSERT_EQUAL(-123, out.r.pwm);
  TEST_ASSERT_EQUAL(17, out.r.pulses);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 12.34f, out.r.p);               // x10: 0.1 PWM
  TEST_ASSERT_FLOAT_WITHIN(0.05f, -45.67f, out.r.i);
  TEST_ASSERT_EQUAL(5, out.r.flags);
  TEST_ASSERT_EQUAL_STRING("pid", out.mode);
}

void test_omni_round_trip() {
  uint8_t buf[OMNI_SIZE];
  const OmniRow in = sampleOmni(2000);
  packOmni(in, buf);
  OmniRow out{};
  unpackOmni(buf, "omni", 7.4f, out);
  TEST_ASSERT_EQUAL_UINT32(2000, out.t_ms);
  TEST_ASSERT_EQUAL(3, out.step);
  TEST_ASSERT_FLOAT_WITHIN(0.0005f, 0.25f, out.ref[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.0005f, -0.1f, out.ref[1]);
  TEST_ASSERT_FLOAT_WITHIN(0.0005f, 2.5f, out.ref[2]);
  TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.8765f, out.factor);
  for (int k = 0; k < 3; ++k) {
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, 3.0f + k, out.r[k].target);
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, 2.9f + k, out.r[k].measured);
    TEST_ASSERT_EQUAL(100 + k, out.r[k].pwm);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 20.5f + k, out.r[k].i);
    TEST_ASSERT_EQUAL(k, out.r[k].flags);
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, 0.1f * (k + 1), out.measured_vel[k]);
  }
}

void test_values_saturate_instead_of_wrapping() {
  SingleRow f = sampleSingle(70000);          // > 65 s
  f.r.target = 100.0f;                        // x1000 = 100000 > i16
  f.r.measured = NAN;
  f.r.i = -1.0e9f;
  uint8_t buf[SINGLE_SIZE];
  packSingle(f, buf);
  SingleRow out{};
  unpackSingle(buf, "pid", 0.0f, out);
  TEST_ASSERT_EQUAL_UINT32(65535, out.t_ms);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 32.767f, out.r.target);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, out.r.measured);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, -3276.8f, out.r.i);
}

// ---------------------------------------------------------------------------
// How many rows fit and how often
// ---------------------------------------------------------------------------

void test_capacity_and_coverage_numbers() {
  TEST_ASSERT_EQUAL(224, capacityRows(SINGLE_SIZE));
  TEST_ASSERT_EQUAL(76, capacityRows(OMNI_SIZE));
  // One row per 25 ms control cycle (what the question was): 5.6 s and 1.9 s.
  TEST_ASSERT_EQUAL_UINT32(5600, coverageEveryRowMs(SINGLE_SIZE, 25));
  TEST_ASSERT_EQUAL_UINT32(1900, coverageEveryRowMs(OMNI_SIZE, 25));
  // The EEPROM can't take that (4 ms/byte): store one of every 3 (single) or 8 (omni)...
  TEST_ASSERT_EQUAL(3, baseDecimation(SINGLE_SIZE, 25));
  TEST_ASSERT_EQUAL(8, baseDecimation(OMNI_SIZE, 25));
  TEST_ASSERT_EQUAL(7, baseDecimation(SINGLE_SIZE, 10));
  TEST_ASSERT_EQUAL(20, baseDecimation(OMNI_SIZE, 10));
  // ...and slow down as it fills: 42 s and 38 s of test fit.
  TEST_ASSERT_EQUAL_UINT32(42000, coverageMs(SINGLE_SIZE, 25));
  TEST_ASSERT_EQUAL_UINT32(38000, coverageMs(OMNI_SIZE, 25));
  // The EEPROM never has to be written faster than it can: bytes per second <= 250.
  TEST_ASSERT_TRUE(SINGLE_SIZE * 1000UL / (baseDecimation(SINGLE_SIZE, 25) * 25UL) <= 250);
  TEST_ASSERT_TRUE(OMNI_SIZE * 1000UL / (baseDecimation(OMNI_SIZE, 25) * 25UL) <= 250);
}

void test_decimation_doubles_as_it_fills() {
  const uint16_t cap = 224;
  TEST_ASSERT_EQUAL(3, decimation(3, 0, cap));
  TEST_ASSERT_EQUAL(3, decimation(3, 111, cap));
  TEST_ASSERT_EQUAL(6, decimation(3, 112, cap));      // 1/2
  TEST_ASSERT_EQUAL(12, decimation(3, 168, cap));     // 3/4
  TEST_ASSERT_EQUAL(24, decimation(3, 196, cap));     // 7/8
  TEST_ASSERT_EQUAL(24, decimation(3, 224, cap));
}

// ---------------------------------------------------------------------------
// The recorder
// ---------------------------------------------------------------------------

void test_recorder_stores_one_of_every_n_rows() {
  eeprom().clear();
  LogRecorder rec;
  rec.begin(eeprom(), ROW_SINGLE, static_cast<uint8_t>(Mode::PID), 3, 25, 7.4f);
  for (uint32_t i = 0; i < 90; ++i) {
    rec.onRow(sampleSingle(i * 25));
    for (int k = 0; k < 40; ++k) rec.service();
  }
  rec.finish("fin", 1234, 2);
  LogHeader h;
  TEST_ASSERT_TRUE(autonomo::loadHeader(eeprom(), h));
  TEST_ASSERT_EQUAL(STATE_COMPLETE, h.state);
  TEST_ASSERT_EQUAL(30, h.rows);                      // 90 rows / 3
  TEST_ASSERT_EQUAL_STRING("fin", h.reason);
  TEST_ASSERT_EQUAL(1234, h.pulses_total);
  TEST_ASSERT_EQUAL(740, h.vbat_x100);
  // Every stored row is the 1st, 4th, 7th...: t = 0, 75, 150...
  for (uint16_t i = 0; i < h.rows; ++i) {
    uint8_t raw[SINGLE_SIZE];
    for (int b = 0; b < SINGLE_SIZE; ++b) raw[b] = eeprom().read(DATA_ADDR + i * SINGLE_SIZE + b);
    SingleRow out{};
    unpackSingle(raw, "pid", 7.4f, out);
    TEST_ASSERT_EQUAL_UINT32(i * 75, out.t_ms);
  }
}

void test_recorder_stops_when_full_and_never_writes_past_the_end() {
  eeprom().clear();
  LogRecorder rec;
  rec.begin(eeprom(), ROW_OMNI, static_cast<uint8_t>(Mode::Omni), 1, 25, 7.4f);
  for (uint32_t i = 0; i < 400; ++i) {
    rec.onRow(sampleOmni(i));
    for (int k = 0; k < 100; ++k) rec.service();
  }
  rec.finish("fin", 0, 0);
  TEST_ASSERT_EQUAL(capacityRows(OMNI_SIZE), rec.rows());
  TEST_ASSERT_TRUE(rec.full());
  LogHeader h;
  TEST_ASSERT_TRUE(autonomo::loadHeader(eeprom(), h));
  TEST_ASSERT_EQUAL(capacityRows(OMNI_SIZE), h.rows);
  // The bytes after the last whole row (4096 - 288 = 3808 = 76 * 50 + 8) stay erased.
  const uint16_t end = DATA_ADDR + capacityRows(OMNI_SIZE) * OMNI_SIZE;
  for (uint16_t a = end; a < EEPROM_SIZE; ++a) TEST_ASSERT_EQUAL_HEX8(0xFF, eeprom().read(a));
}

void test_recorder_loses_rows_not_data_when_the_eeprom_cant_keep_up() {
  eeprom().clear();
  LogRecorder rec;
  rec.begin(eeprom(), ROW_OMNI, static_cast<uint8_t>(Mode::Omni), 1, 25, 7.4f);
  // No service() at all: the 127-byte ring takes 2 omni rows (100 bytes), the rest is dropped.
  for (uint32_t i = 0; i < 10; ++i) rec.onRow(sampleOmni(i * 25));
  TEST_ASSERT_EQUAL(2, rec.rows());
  TEST_ASSERT_EQUAL(8, rec.dropped());
  for (int k = 0; k < 1000; ++k) rec.service();
  rec.finish("fin", 0, 0);
  uint8_t raw[OMNI_SIZE];
  for (int b = 0; b < OMNI_SIZE; ++b) raw[b] = eeprom().read(DATA_ADDR + OMNI_SIZE + b);
  OmniRow out{};
  unpackOmni(raw, "omni", 7.4f, out);
  TEST_ASSERT_EQUAL_UINT32(25, out.t_ms);   // the second row is intact
}

void test_header_count_is_updated_while_running() {
  // A power cut leaves state "running": the count in the header must still be right.
  eeprom().clear();
  LogRecorder rec;
  rec.begin(eeprom(), ROW_SINGLE, static_cast<uint8_t>(Mode::PID), 1, 25, 7.4f);
  for (uint32_t i = 0; i < 20; ++i) {
    rec.onRow(sampleSingle(i * 25));
    for (int k = 0; k < 40; ++k) rec.service();
  }
  for (int k = 0; k < 40; ++k) rec.service();   // idle: the count goes to the header
  LogHeader h;
  TEST_ASSERT_TRUE(autonomo::loadHeader(eeprom(), h));
  TEST_ASSERT_EQUAL(STATE_RUNNING, h.state);
  TEST_ASSERT_EQUAL(16, h.rows);                // updated in steps of 8 rows
}

void test_service_writes_only_when_the_eeprom_is_ready() {
  // A store that is "busy" for 3 calls after each write, like the real one.
  class SlowStore : public RamStore {
   public:
    bool ready() override { return wait_ == 0; }
    void write(uint32_t a, uint8_t v) override {
      RamStore::write(a, v);
      wait_ = 3;
      ++attempts_;
    }
    void tick() { if (wait_ > 0) --wait_; }
    int wait_ = 0;
    int attempts_ = 0;
  } slow;
  LogRecorder rec;
  rec.begin(slow, ROW_SINGLE, static_cast<uint8_t>(Mode::PID), 1, 25, 7.4f);
  slow.wait_ = 0;
  rec.onRow(sampleSingle(0));
  int calls = 0;
  const int before = slow.attempts_;
  while (slow.attempts_ < before + SINGLE_SIZE && calls < 1000) {
    rec.service();
    slow.tick();
    ++calls;
  }
  // Busy for 2 calls after each write, so one byte every 3 calls: 17 bytes = 49 calls. It waited.
  TEST_ASSERT_EQUAL(SINGLE_SIZE * 3 - 2, calls);
  TEST_ASSERT_TRUE(calls < 1000);
}

// ---------------------------------------------------------------------------
// auto / volcar / the whole autonomous test
// ---------------------------------------------------------------------------

namespace {

std::string cmd(SimulatedBoard& p, const std::string& c) {
  p.send(c);
  p.tick();
  return p.takeOutput();
}

bool contains(const std::string& s, const std::string& x) { return s.find(x) != std::string::npos; }

// Runs the armed test the way the board does (start, then loop() servicing the EEPROM).
// Returns how many ms it ran.
uint32_t runAutonomous(SimulatedBoard& p, LogRecorder& rec, uint32_t max_ms) {
  TEST_ASSERT_EQUAL(static_cast<int>(autonomo::StartResult::Started),
                    static_cast<int>(autonomo::start(p.tests(), eeprom(), rec)));
  const uint32_t t0 = p.timeMs();
  while (p.tests().running() && p.timeMs() - t0 < max_ms) {
    p.tick();                                    // no "ping" ever arrives
    for (int k = 0; k < 40; ++k) rec.service();
  }
  autonomo::finish(p.tests(), rec);
  return p.timeMs() - t0;
}

}  // namespace

void test_auto_arms_a_valid_test_and_rejects_bad_ones() {
  eeprom().clear();
  SimulatedBoard p;
  p.start();
  p.takeOutput();
  cmd(p, "ganancias 7 120 0");
  cmd(p, "encoder x2");
  cmd(p, "pwmmax 200");
  cmd(p, "ruedaprueba 1");
  const std::string ok = cmd(p, "auto pid 6 3 1500 1500");
  TEST_ASSERT_TRUE(contains(ok, "# OK auto armada: 'pid 6 3 1500 1500'"));
  TEST_ASSERT_TRUE(contains(ok, "filas de 17 bytes"));
  TEST_ASSERT_FALSE(p.tests().running());            // validating moves nothing

  autonomo::AutoConfig cfg;
  TEST_ASSERT_TRUE(autonomo::loadConfig(eeprom(), cfg));
  TEST_ASSERT_EQUAL(1, cfg.enabled);
  TEST_ASSERT_EQUAL_STRING("pid 6 3 1500 1500", cfg.test);
  TEST_ASSERT_EQUAL_FLOAT(7.0f, cfg.kp[0]);
  TEST_ASSERT_EQUAL_FLOAT(120.0f, cfg.ki[2]);
  TEST_ASSERT_EQUAL(200, cfg.pwm_max);
  TEST_ASSERT_EQUAL(1, cfg.test_wheel);
  TEST_ASSERT_EQUAL(static_cast<int>(control::EncoderMode::X2), cfg.encoder);

  // Not a test, and a test with a bad argument: nothing is armed over the good one.
  TEST_ASSERT_TRUE(contains(cmd(p, "auto kp 5"), "# ERROR uso: auto"));
  const std::string bad = cmd(p, "auto pid 99");
  TEST_ASSERT_TRUE(contains(bad, "# ERROR"));
  TEST_ASSERT_TRUE(contains(bad, "no es valida"));
  TEST_ASSERT_TRUE(autonomo::loadConfig(eeprom(), cfg));
  TEST_ASSERT_EQUAL_STRING("pid 6 3 1500 1500", cfg.test);

  TEST_ASSERT_TRUE(contains(cmd(p, "auto estado"), "armada: 'pid 6 3 1500 1500'"));
  TEST_ASSERT_TRUE(contains(cmd(p, "auto off"), "desactivada"));
  TEST_ASSERT_TRUE(contains(cmd(p, "auto estado"), "desarmada"));
}

void test_config_round_trips_into_a_fresh_board() {
  eeprom().clear();
  SimulatedBoard a;
  a.start();
  cmd(a, "ganancias 7 120 0");
  cmd(a, "encoder x2");
  cmd(a, "pwmmax 200");
  cmd(a, "ppr 300");
  cmd(a, "ruedaprueba 2");
  cmd(a, "invertir 1 1");
  cmd(a, "auto escalon 150 1500");

  SimulatedBoard b;                            // power-on: factory settings
  b.start();
  autonomo::AutoConfig cfg;
  TEST_ASSERT_TRUE(autonomo::loadConfig(eeprom(), cfg));
  TEST_ASSERT_TRUE(autonomo::applyConfig(b.tests(), cfg));
  const Settings& s = b.tests().settings();
  TEST_ASSERT_EQUAL(200, s.pwm_max);
  TEST_ASSERT_EQUAL_FLOAT(300.0f, s.ppr);
  TEST_ASSERT_EQUAL(2, s.test_wheel);
  TEST_ASSERT_EQUAL(static_cast<int>(control::EncoderMode::X2), static_cast<int>(s.encoder_mode));
  TEST_ASSERT_EQUAL_FLOAT(7.0f, b.tests().wheel(0).pid.params.kp);
  TEST_ASSERT_EQUAL_FLOAT(120.0f, b.tests().wheel(1).pid.params.ki);
  TEST_ASSERT_TRUE(b.tests().wheel(1).motorInverted());
  TEST_ASSERT_FALSE(b.tests().wheel(0).motorInverted());
}

void test_autonomous_pid_runs_once_without_ping_and_volcar_gives_the_csv() {
  eeprom().clear();
  SimulatedBoard p;
  p.start();
  cmd(p, "ganancias 10 360 0");
  cmd(p, "auto pid 6 3 1500 1500");
  p.takeOutput();

  LogRecorder rec;
  const uint32_t ran_ms = runAutonomous(p, rec, 20000);
  // BEFORE 300 + 1500 + 1500 + AFTER 500, with no ping for longer than the 2 s watchdog.
  TEST_ASSERT_TRUE(ran_ms > 3500 && ran_ms < 4200);
  TEST_ASSERT_FALSE(contains(p.takeOutput(), "AVISO watchdog"));
  TEST_ASSERT_FALSE(p.stby());                      // motors off at the end

  // It ran once: a second start has nothing armed.
  LogRecorder again;
  TEST_ASSERT_EQUAL(static_cast<int>(autonomo::StartResult::NoConfig),
                    static_cast<int>(autonomo::start(p.tests(), eeprom(), again)));

  std::string out;
  TEST_ASSERT_TRUE(autonomo::dump(p.tests(), eeprom(), collect, &out));
  const std::vector<std::string> ls = lines(out);
  TEST_ASSERT_TRUE(contains(out, "# EEPROM filas="));
  TEST_ASSERT_TRUE(contains(out, "# INICIO modo=pid"));
  TEST_ASSERT_TRUE(contains(out, "# FIN modo=pid motivo=fin"));
  // The same header and the same number of columns as a normal run.
  size_t header = 0;
  while (header < ls.size() && ls[header].rfind("tiempo_ms", 0) != 0) ++header;
  TEST_ASSERT_TRUE(header < ls.size());
  TEST_ASSERT_EQUAL_STRING(telemetry::singleHeader(), (ls[header] + "\n").c_str());
  const size_t columns = fields(ls[header]).size();
  size_t rows = 0;
  double at_1400 = -1.0;
  for (size_t i = header + 1; i < ls.size(); ++i) {
    if (ls[i][0] == '#') continue;
    const std::vector<std::string> f = fields(ls[i]);
    TEST_ASSERT_EQUAL(columns, f.size());
    if (std::atof(f[0].c_str()) <= 1400) at_1400 = std::atof(f[4].c_str());   // rps_medida
    ++rows;
  }
  // 3.8 s at one of every 3 control rows (75 ms) is ~50 rows.
  TEST_ASSERT_TRUE(rows > 40 && rows < 60);
  TEST_ASSERT_TRUE(at_1400 > 3.5);                  // by 1.4 s the wheel is near its 6 RPS target
}

void test_autonomous_omni_sequence_is_recorded_with_three_wheels() {
  eeprom().clear();
  SimulatedBoard p;
  p.start();
  cmd(p, "ganancias 10 360 0");
  cmd(p, "auto omni 0.2 0 0 2000");
  LogRecorder rec;
  runAutonomous(p, rec, 20000);
  std::string out;
  TEST_ASSERT_TRUE(autonomo::dump(p.tests(), eeprom(), collect, &out));
  TEST_ASSERT_TRUE(contains(out, "# INICIO modo=omni"));
  TEST_ASSERT_TRUE(contains(out, telemetry::omniHeader()));
  const std::vector<std::string> ls = lines(out);
  size_t header = 0;
  while (header < ls.size() && ls[header].rfind("tiempo_ms", 0) != 0) ++header;
  const size_t columns = fields(ls[header]).size();
  TEST_ASSERT_EQUAL(29, columns);
  TEST_ASSERT_TRUE(fields(ls[header + 1]).size() == columns);
}

void test_autonomous_keeps_the_stalled_wheel_protection() {
  eeprom().clear();
  SimOptions o;
  o.stall_wheel = TEST_WHEEL;
  o.stall_from_ms = 600;
  o.stall_until_ms = 60000;
  SimulatedBoard p(o);
  p.start();
  cmd(p, "auto escalon 150 3000");
  LogRecorder rec;
  const uint32_t ran_ms = runAutonomous(p, rec, 20000);
  TEST_ASSERT_TRUE(ran_ms < 2500);                  // cut well before the 3.8 s of the test
  std::string out;
  TEST_ASSERT_TRUE(autonomo::dump(p.tests(), eeprom(), collect, &out));
  TEST_ASSERT_TRUE(contains(out, "motivo=trabado"));
}

void test_autonomous_has_a_total_time_limit() {
  eeprom().clear();
  SimulatedBoard p;
  p.start();
  cmd(p, "auto escalon 150 10000");
  LogRecorder rec;
  TEST_ASSERT_EQUAL(static_cast<int>(autonomo::StartResult::Started),
                    static_cast<int>(autonomo::start(p.tests(), eeprom(), rec)));
  p.tests().setAutonomous(true, 2000);              // a shorter ceiling than AUTO_MAX_MS
  const uint32_t t0 = p.timeMs();
  while (p.tests().running() && p.timeMs() - t0 < 20000) {
    p.tick();
    for (int k = 0; k < 40; ++k) rec.service();
  }
  autonomo::finish(p.tests(), rec);
  TEST_ASSERT_TRUE(p.timeMs() - t0 < 2300);
  TEST_ASSERT_EQUAL_STRING("tiempo_maximo", p.tests().lastSummary().reason);
}

void test_volcar_without_data_says_so() {
  eeprom().clear();
  SimulatedBoard p;
  p.start();
  std::string out;
  TEST_ASSERT_FALSE(autonomo::dump(p.tests(), eeprom(), collect, &out));
  TEST_ASSERT_TRUE(contains(out, "# ERROR no hay datos"));
}

void test_a_cut_test_is_dumped_with_a_warning() {
  eeprom().clear();
  SimulatedBoard p;
  p.start();
  cmd(p, "auto pid 6 3 1500 1500");
  LogRecorder rec;
  TEST_ASSERT_EQUAL(static_cast<int>(autonomo::StartResult::Started),
                    static_cast<int>(autonomo::start(p.tests(), eeprom(), rec)));
  for (int i = 0; i < 2000; ++i) {                  // 2 s of 1 ms ticks, then "the batteries die"
    p.tick();
    for (int k = 0; k < 40; ++k) rec.service();
  }
  std::string out;
  TEST_ASSERT_TRUE(autonomo::dump(p.tests(), eeprom(), collect, &out));
  TEST_ASSERT_TRUE(contains(out, "estado=incompleto"));
  TEST_ASSERT_TRUE(contains(out, "# AVISO la prueba no termino"));
}

// Short periods: the log keeps up with an EEPROM that takes 4 ms per byte, never loses a row and
// never makes the control loop wait (service() writes one byte at most and the control cycle only
// copies bytes into a ring). At period P a row of N bytes is stored one in every ceil(4N/P).
void test_autonomous_at_short_periods_keeps_up_with_a_slow_eeprom() {
  for (int period : {2, 5, 10}) {
    eeprom().clear();
    SimulatedBoard p;
    p.start();
    cmd(p, "periodo " + std::to_string(period));
    cmd(p, "auto pid 6 3 1000 1000");
    p.takeOutput();
    LogRecorder rec;
    TEST_ASSERT_EQUAL(static_cast<int>(autonomo::StartResult::Started),
                      static_cast<int>(autonomo::start(p.tests(), eeprom(), rec)));
    const uint32_t t0 = p.timeMs();
    int writes_per_tick_max = 0;
    while (p.tests().running() && p.timeMs() - t0 < 20000) {
      p.tick();                                     // 1 ms
      // The EEPROM is ready once every 4 ms: at most one byte per 4 ticks.
      if ((p.timeMs() & 3) == 0) {
        const uint32_t before = eeprom().writes();
        rec.service();
        const int w = static_cast<int>(eeprom().writes() - before);
        if (w > writes_per_tick_max) writes_per_tick_max = w;
      }
    }
    autonomo::finish(p.tests(), rec);
    char msg[100];
    std::snprintf(msg, sizeof(msg), "periodo %d ms", period);
    TEST_ASSERT_EQUAL_MESSAGE(0, rec.dropped(), msg);
    TEST_ASSERT_TRUE_MESSAGE(rec.rows() > 10, msg);
    TEST_ASSERT_TRUE_MESSAGE(writes_per_tick_max <= 1, msg);
    // Stored rows are spaced by the base decimation of this period.
    std::string out;
    TEST_ASSERT_TRUE(autonomo::dump(p.tests(), eeprom(), collect, &out));
    const std::vector<std::string> ls = lines(out);
    std::vector<double> times;
    for (const std::string& l : ls) {
      if (!l.empty() && std::isdigit(static_cast<unsigned char>(l[0]))) times.push_back(std::atof(fields(l)[0].c_str()));
    }
    TEST_ASSERT_TRUE_MESSAGE(times.size() > 10, msg);
    const double step = times[2] - times[1];
    const double expect = baseDecimation(SINGLE_SIZE, static_cast<uint32_t>(period)) * period;
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(static_cast<float>(period), static_cast<float>(expect),
                                     static_cast<float>(step), msg);
  }
}

// What the log stores per second is set by the EEPROM, not by the period: at 2 ms a 17-byte row
// is stored one in 34 (every 68 ms), the same ~68 ms as at 25 ms (one in 3, 75 ms).
void test_log_rate_is_set_by_the_eeprom_not_by_the_period() {
  TEST_ASSERT_EQUAL(34, baseDecimation(SINGLE_SIZE, 2));
  TEST_ASSERT_EQUAL(14, baseDecimation(SINGLE_SIZE, 5));
  TEST_ASSERT_EQUAL(7, baseDecimation(SINGLE_SIZE, 10));
  TEST_ASSERT_EQUAL(3, baseDecimation(SINGLE_SIZE, 25));
  TEST_ASSERT_EQUAL(100, baseDecimation(OMNI_SIZE, 2));
  for (uint32_t period = 2; period <= 50; ++period) {
    const uint32_t step_ms = baseDecimation(SINGLE_SIZE, period) * period;
    TEST_ASSERT_TRUE(step_ms >= SINGLE_SIZE * EEPROM_MS_PER_BYTE);            // never faster than the EEPROM
    TEST_ASSERT_TRUE(step_ms < SINGLE_SIZE * EEPROM_MS_PER_BYTE + period);    // and no slower than needed
    TEST_ASSERT_TRUE(baseDecimation(OMNI_SIZE, period) <= 255);   // fits the header's 8 bits
  }
}

// The speed method and its window travel in the EEPROM record to the autonomous run.
void test_auto_config_keeps_period_and_speed_method() {
  eeprom().clear();
  SimulatedBoard p;
  p.start();
  cmd(p, "periodo 7");
  cmd(p, "velocidad ventana 35");
  cmd(p, "auto pid 6 3 500 500");
  SimulatedBoard q;
  q.start();
  autonomo::AutoConfig cfg;
  TEST_ASSERT_TRUE(autonomo::loadConfig(eeprom(), cfg));
  TEST_ASSERT_TRUE(autonomo::applyConfig(q.tests(), cfg));
  TEST_ASSERT_EQUAL(7, q.tests().settings().period_ms);
  TEST_ASSERT_EQUAL(static_cast<int>(control::SpeedMethod::Window),
                    static_cast<int>(q.tests().settings().speed_method));
  TEST_ASSERT_EQUAL(35, q.tests().settings().window_ms);
  TEST_ASSERT_EQUAL(7, q.tests().encoderPeriodMs());
}

// "trabado", "trabadoaccion" and "trabadopwm" travel in the record: the autonomous run uses them
// instead of the factory 300 ms / apagar / 80, and "auto estado" shows them.
void test_auto_config_keeps_the_stuck_wheel_settings() {
  eeprom().clear();
  SimulatedBoard a;
  a.start();
  cmd(a, "trabado 1200");
  cmd(a, "trabadoaccion limitar");
  cmd(a, "trabadopwm 65");
  cmd(a, "auto pid 6 3 500 500");
  const std::string estado = cmd(a, "auto estado");
  TEST_ASSERT_TRUE(contains(estado, "trabado_ms=1200 trabado_accion=limitar trabado_pwm=65"));

  SimulatedBoard b;                              // power-on: 300 ms / apagar / 80
  b.start();
  TEST_ASSERT_EQUAL_FLOAT(0.3f, b.tests().wheel(0).stall.cfg.time_s);
  autonomo::AutoConfig cfg;
  TEST_ASSERT_TRUE(autonomo::loadConfig(eeprom(), cfg));
  TEST_ASSERT_TRUE(autonomo::applyConfig(b.tests(), cfg));
  for (int i = 0; i < NUM_WHEELS; ++i) {
    const control::StallConfig& sc = b.tests().wheel(i).stall.cfg;
    TEST_ASSERT_EQUAL_FLOAT(1.2f, sc.time_s);
    TEST_ASSERT_EQUAL(static_cast<int>(control::StallAction::Limit), static_cast<int>(sc.action));
    TEST_ASSERT_EQUAL(65, sc.pwm_limit);
  }

  // Damaged values in the record fall back to the factory ones instead of breaking the run.
  cfg.stall_ms = 7;
  cfg.stall_action = 9;
  cfg.stall_pwm = 0;
  SimulatedBoard c;
  c.start();
  TEST_ASSERT_TRUE(autonomo::applyConfig(c.tests(), cfg));
  const control::StallConfig& f = c.tests().wheel(0).stall.cfg;
  TEST_ASSERT_EQUAL_FLOAT(0.3f, f.time_s);
  TEST_ASSERT_EQUAL(static_cast<int>(control::StallAction::Shutdown), static_cast<int>(f.action));
  TEST_ASSERT_EQUAL(STALL_PWM_LIMIT, f.pwm_limit);
}

// And it matters: with the wheel held 600 ms, the factory 300 ms / apagar stops the test, but
// "trabado 2000" saved with auto lets the autonomous run get through the same stall.
void test_autonomous_run_uses_the_saved_stall_time() {
  auto run = [](const char* extra) {
    eeprom().clear();
    SimOptions o;
    o.stall_wheel = 0;
    o.stall_from_ms = 600;
    o.stall_until_ms = 1200;
    SimulatedBoard p(o);
    p.start();
    cmd(p, "ganancias 10 360 0");
    if (extra) cmd(p, extra);
    cmd(p, "auto pid 6 3 1500 1500");
    LogRecorder rec;
    runAutonomous(p, rec, 20000);
    return std::string(p.tests().lastSummary().reason);
  };
  TEST_ASSERT_EQUAL_STRING("trabado", run(nullptr).c_str());
  TEST_ASSERT_EQUAL_STRING("fin", run("trabado 2000").c_str());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_sizes_match_the_constants);
  RUN_TEST(test_single_round_trip);
  RUN_TEST(test_omni_round_trip);
  RUN_TEST(test_values_saturate_instead_of_wrapping);
  RUN_TEST(test_capacity_and_coverage_numbers);
  RUN_TEST(test_decimation_doubles_as_it_fills);
  RUN_TEST(test_recorder_stores_one_of_every_n_rows);
  RUN_TEST(test_recorder_stops_when_full_and_never_writes_past_the_end);
  RUN_TEST(test_recorder_loses_rows_not_data_when_the_eeprom_cant_keep_up);
  RUN_TEST(test_header_count_is_updated_while_running);
  RUN_TEST(test_service_writes_only_when_the_eeprom_is_ready);
  RUN_TEST(test_auto_arms_a_valid_test_and_rejects_bad_ones);
  RUN_TEST(test_config_round_trips_into_a_fresh_board);
  RUN_TEST(test_autonomous_pid_runs_once_without_ping_and_volcar_gives_the_csv);
  RUN_TEST(test_autonomous_omni_sequence_is_recorded_with_three_wheels);
  RUN_TEST(test_autonomous_keeps_the_stalled_wheel_protection);
  RUN_TEST(test_autonomous_has_a_total_time_limit);
  RUN_TEST(test_volcar_without_data_says_so);
  RUN_TEST(test_a_cut_test_is_dumped_with_a_warning);
  RUN_TEST(test_autonomous_at_short_periods_keeps_up_with_a_slow_eeprom);
  RUN_TEST(test_log_rate_is_set_by_the_eeprom_not_by_the_period);
  RUN_TEST(test_auto_config_keeps_period_and_speed_method);
  RUN_TEST(test_auto_config_keeps_the_stuck_wheel_settings);
  RUN_TEST(test_autonomous_run_uses_the_saved_stall_time);
  return UNITY_END();
}

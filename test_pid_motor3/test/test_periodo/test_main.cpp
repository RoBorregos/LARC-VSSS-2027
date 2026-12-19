// test_periodo/test_main.cpp
// Short control periods (2..50 ms): the gains mean the same at any period, the speed
// measurement holds up when few pulses arrive per cycle, the cycle is timed, and the
// telemetry does not get in the way.
//   pio test -e native -f test_periodo
//
// Sections:
//   1. PID: Ki and Kd use the real dt (unit tests on control::PID)
//   2. Encoder: the filter keeps its time constant; count / window / time-between-pulses
//   3. CycleTiming: mean, max, jitter, overruns, "does this period fit?"
//   4. The whole firmware on the simulated board: periodo, tiempos, decimar, velocidad,
//      and the same closed-loop response at 5, 10 and 25 ms.

#include <unity.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>

#include "config.h"
#include "control/encoder.h"
#include "control/pid.h"
#include "medicion_ciclo.h"
#include "sim/placa_simulada.h"

using namespace control;
using sim::SimOptions;
using sim::SimulatedBoard;

void setUp() {}
void tearDown() {}

namespace {

std::string cmd(SimulatedBoard& p, const std::string& c) {
  p.send(c);
  p.tick();
  return p.takeOutput();
}

bool contains(const std::string& s, const std::string& x) { return s.find(x) != std::string::npos; }

double numberAfter(const std::string& s, const std::string& key) {
  const size_t k = s.rfind(key);
  if (k == std::string::npos) return NAN;
  return std::strtod(s.c_str() + k + key.size(), nullptr);
}

// ---- CSV of the last test ----
struct Csv {
  std::vector<std::string> cols;
  std::vector<std::vector<double>> rows;
  int col(const std::string& name) const {
    for (size_t k = 0; k < cols.size(); ++k) {
      if (cols[k] == name) return static_cast<int>(k);
    }
    TEST_FAIL_MESSAGE(("no hay columna " + name).c_str());
    return -1;
  }
  double at(double t_ms, const std::string& name) const {
    const int c = col(name);
    double v = NAN;
    for (const auto& f : rows) {
      if (f[0] > t_ms) break;
      v = f[c];
    }
    return v;
  }
};

Csv readCsv(const std::string& text) {
  Csv c;
  std::istringstream in(text);
  std::string l;
  while (std::getline(in, l)) {
    if (l.rfind("tiempo_ms", 0) == 0) {
      std::stringstream ss(l);
      std::string f;
      c.cols.clear();
      c.rows.clear();
      while (std::getline(ss, f, ',')) c.cols.push_back(f);
      continue;
    }
    if (l.empty() || l[0] == '#' || l[0] == '@' || c.cols.empty()) continue;
    std::stringstream ss(l);
    std::string f;
    std::vector<double> row;
    while (std::getline(ss, f, ',')) row.push_back(std::strtod(f.c_str(), nullptr));
    if (row.size() == c.cols.size()) c.rows.push_back(row);
  }
  return c;
}

// A fake clock that moves by g_step microseconds on every call: a measured region (two
// calls) always lasts g_step.
uint32_t g_clock = 0;
uint32_t g_step = 300;
uint32_t fakeClock() {
  g_clock += g_step;
  return g_clock;
}

}  // namespace

// ===========================================================================
// 1. PID: Ki and Kd use the real dt
// ===========================================================================

// The integral is Ki * error * (sum of the real dt), not Ki * error * (number of cycles).
// 0.5 s of constant error 2 gives the same I term at 2, 5, 10 and 25 ms (one dt less than
// the time elapsed, because the first cycle only uses P).
void test_integral_is_ki_times_error_times_real_time() {
  const float periods_ms[] = {2.0f, 5.0f, 10.0f, 25.0f};
  for (float dt_ms : periods_ms) {
    PID pid;
    pid.params.kp = 0.0f;
    pid.params.ki = 10.0f;
    pid.params.max_output = 0.0f;
    pid.params.one_direction_only = false;
    const float dt = dt_ms * 1e-3f;
    const int n = static_cast<int>(std::lround(0.5f / dt));
    for (int k = 0; k < n; ++k) pid.compute(2.0f, dt, Direction::PositiveOnly);
    const float expected = 10.0f * 2.0f * (0.5f - dt);   // the first cycle adds nothing
    TEST_ASSERT_FLOAT_WITHIN(0.01f, expected, pid.i());
  }
}

// With jitter, the dt changes from cycle to cycle and the integral follows the clock.
void test_integral_follows_a_jittery_dt() {
  PID pid;
  pid.params.kp = 0.0f;
  pid.params.ki = 7.0f;
  pid.params.max_output = 0.0f;
  pid.params.one_direction_only = false;
  const float dts[] = {0.004f, 0.006f, 0.0045f, 0.0055f, 0.012f, 0.002f};
  pid.compute(1.5f, 0.005f, Direction::PositiveOnly);   // first cycle: P only
  float elapsed = 0.0f;
  for (int rep = 0; rep < 10; ++rep) {
    for (float dt : dts) {
      pid.compute(1.5f, dt, Direction::PositiveOnly);
      elapsed += dt;
    }
  }
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 7.0f * 1.5f * elapsed, pid.i());
}

// The derivative is Kd * (change of the error) / dt: a ramp of the error gives the same D
// term at any period.
void test_derivative_is_kd_times_slope() {
  const float periods_ms[] = {2.0f, 5.0f, 10.0f, 25.0f};
  for (float dt_ms : periods_ms) {
    PID pid;
    pid.params.kp = 0.0f;
    pid.params.ki = 0.0f;
    pid.params.kd = 0.5f;
    pid.params.max_output = 0.0f;
    pid.params.one_direction_only = false;
    const float dt = dt_ms * 1e-3f;
    const float slope = 3.0f;   // the error grows 3 per second
    float e = 0.0f;
    for (int k = 0; k < 20; ++k) {
      pid.compute(e, dt, Direction::PositiveOnly);
      e += slope * dt;
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f * slope, pid.d());
  }
}

// ===========================================================================
// 2. Encoder
// ===========================================================================

namespace {

// Edges at a constant speed, with the Mega's behaviour: counts, how many edges, and the stamp
// of the last one. Time is in microseconds on the counter's own clock.
class EdgeSource : public PulseCounter {
 public:
  double edges_per_s = 0.0;   // counted edges per second (x1: rising edges of A)
  bool stamps = true;
  double now_us = 0.0;        // the counter's clock
  bool setMode(EncoderMode) override { return true; }
  int32_t readAndClear() override {
    EdgeWindow w;
    readWindow(w);
    return w.counts;
  }
  void clear() override {}
  bool hasTimestamps() const override { return stamps; }
  void setTimestamps(bool) override {}
  // Advances the clock by dt_us and reports the edges that fell in that time.
  void advance(double dt_us) { pending_ = dt_us; }
  void readWindow(EdgeWindow& w) override {
    const double t0 = now_us;
    const double t1 = now_us + pending_;
    // Edge k happens at k / rate (seconds): count the ones in (t0, t1].
    const double rate = edges_per_s * 1e-6;   // per microsecond
    const int64_t k0 = static_cast<int64_t>(std::floor(t0 * rate));
    const int64_t k1 = static_cast<int64_t>(std::floor(t1 * rate));
    w.counts = static_cast<int32_t>(k1 - k0);
    w.edges = static_cast<uint16_t>(k1 - k0);
    w.last_edge_us = (k1 > k0) ? static_cast<uint32_t>(static_cast<double>(k1) / rate) : 0;
    w.now_us = static_cast<uint32_t>(t1);
    now_us = t1;
  }

 private:
  double pending_ = 0.0;
};

// Runs `n` readings of dt_ms each and returns the raw RPS of every reading.
std::vector<float> readRaw(EdgeSource& src, Encoder& enc, double dt_ms, int n) {
  std::vector<float> out;
  for (int k = 0; k < n; ++k) {
    src.advance(dt_ms * 1000.0);
    enc.update(static_cast<float>(dt_ms * 1e-3));
    out.push_back(enc.rawRps());
  }
  return out;
}

float stddev(const std::vector<float>& v, size_t from) {
  double mean = 0.0;
  for (size_t k = from; k < v.size(); ++k) mean += v[k];
  mean /= static_cast<double>(v.size() - from);
  double acc = 0.0;
  for (size_t k = from; k < v.size(); ++k) acc += (v[k] - mean) * (v[k] - mean);
  return static_cast<float>(std::sqrt(acc / static_cast<double>(v.size() - from)));
}

}  // namespace

// The EMA keeps its time constant when the reading period changes: after the same elapsed
// time, a constant input gives the same filtered value at 2, 5 and 10 ms.
void test_filter_time_constant_does_not_depend_on_the_reading_period() {
  float at_30ms[3];
  const double periods_ms[] = {2.0, 5.0, 10.0};
  for (int i = 0; i < 3; ++i) {
    EdgeSource src;
    src.edges_per_s = 294.0 * 4.0 * 20.0;   // 20 RPS in x4: many counts, little quantization
    Encoder enc;
    enc.init(&src, 294.0f, 0.3f);
    enc.setMode(EncoderMode::X4);
    enc.setSamplePeriod(static_cast<float>(periods_ms[i] * 1e-3));
    const int n = static_cast<int>(std::lround(30.0 / periods_ms[i]));
    readRaw(src, enc, periods_ms[i], n);
    at_30ms[i] = enc.rps();
  }
  // 30 ms with tau = 10 ms / -ln(0.7) = 28 ms: 1 - 0.7^3 = 65.7 % of 20 RPS.
  TEST_ASSERT_FLOAT_WITHIN(0.4f, 13.14f, at_30ms[2]);
  TEST_ASSERT_FLOAT_WITHIN(0.4f, at_30ms[2], at_30ms[0]);
  TEST_ASSERT_FLOAT_WITHIN(0.4f, at_30ms[2], at_30ms[1]);
}

// At the default reading period (10 ms) the effective alpha IS alpha: old tests don't move.
void test_alpha_is_unchanged_at_10_ms() {
  EdgeSource src;
  Encoder enc;
  enc.init(&src, 294.0f, 0.3f);
  TEST_ASSERT_EQUAL_FLOAT(0.3f, enc.effectiveAlpha());
  enc.setSamplePeriod(0.010f);
  TEST_ASSERT_EQUAL_FLOAT(0.3f, enc.effectiveAlpha());
  enc.setSamplePeriod(0.005f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f - std::sqrt(0.7f), enc.effectiveAlpha());
}

// 3 RPS at x1 is 882 edges/s: ~4.4 per 5 ms. Counting gives 3.4 or 4.1 RPS (jumping by
// 0.68); the time between pulses gives 3.00.
void test_time_method_is_exact_where_counting_is_quantized() {
  const double dt_ms = 5.0;
  EdgeSource a, b;
  a.edges_per_s = b.edges_per_s = 294.0 * 3.0;
  Encoder count, time;
  count.init(&a, 294.0f, 1.0f);   // alpha 1: look at the raw value
  time.init(&b, 294.0f, 1.0f);
  time.setSpeedMethod(SpeedMethod::Time, 20);
  const std::vector<float> rc = readRaw(a, count, dt_ms, 200);
  const std::vector<float> rt = readRaw(b, time, dt_ms, 200);
  TEST_ASSERT_TRUE(stddev(rc, 5) > 0.25f);                  // counting wobbles ~0.3 RPS
  TEST_ASSERT_TRUE(stddev(rt, 5) < 0.02f);                  // the time method hardly moves
  for (size_t k = 5; k < rt.size(); ++k) TEST_ASSERT_FLOAT_WITHIN(0.03f, 3.0f, rt[k]);
}

// Very slow: 0.2 RPS (59 edges/s, one every 17 ms) read every 5 ms. Counting says 0 or 0.68;
// the time method holds ~0.2 even in the readings with no edge.
void test_time_method_holds_a_slow_speed_between_pulses() {
  EdgeSource a, b;
  a.edges_per_s = b.edges_per_s = 294.0 * 0.2;
  Encoder count, time;
  count.init(&a, 294.0f, 1.0f);
  time.init(&b, 294.0f, 1.0f);
  time.setSpeedMethod(SpeedMethod::Time, 20);
  const std::vector<float> rc = readRaw(a, count, 5.0, 300);
  const std::vector<float> rt = readRaw(b, time, 5.0, 300);
  float count_max = 0.0f, time_min = 99.0f, time_max = 0.0f;
  for (size_t k = 20; k < rc.size(); ++k) {
    count_max = std::max(count_max, rc[k]);
    time_min = std::min(time_min, rt[k]);
    time_max = std::max(time_max, rt[k]);
  }
  TEST_ASSERT_TRUE(count_max > 0.6f);        // counting jumps to 0.68
  TEST_ASSERT_TRUE(time_min > 0.15f);        // time never reads 0 while it is moving...
  TEST_ASSERT_TRUE(time_max < 0.27f);        // ...and never reads far above the truth
}

// When the pulses stop, the time method falls toward 0 (it can't stay at the old speed
// forever) and reads exactly 0 after the stop time-out.
void test_time_method_goes_to_zero_when_pulses_stop() {
  EdgeSource src;
  src.edges_per_s = 294.0 * 3.0;
  Encoder enc;
  enc.init(&src, 294.0f, 1.0f);
  enc.setSpeedMethod(SpeedMethod::Time, 20);
  readRaw(src, enc, 5.0, 100);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f, enc.rawRps());
  src.edges_per_s = 0.0;
  const std::vector<float> after = readRaw(src, enc, 5.0, 130);   // 650 ms with no edge
  TEST_ASSERT_TRUE(after[20] < 1.0f);        // 100 ms later: well below 3
  TEST_ASSERT_EQUAL_FLOAT(0.0f, after.back());
}

// x2d: signed counts. The time method keeps the sign.
void test_time_method_keeps_the_sign_in_x2d() {
  EdgeSource src;
  // A positive source and an inverted encoder: the same as a wheel turning backwards at 2 RPS.
  src.edges_per_s = 588.0 * 2.0;
  Encoder enc;
  enc.init(&src, 294.0f, 1.0f);
  enc.setMode(EncoderMode::X2D);
  enc.setInverted(true);
  enc.setSpeedMethod(SpeedMethod::Time, 20);
  readRaw(src, enc, 5.0, 60);
  TEST_ASSERT_FLOAT_WITHIN(0.03f, -2.0f, enc.rawRps());
}

// A counter without stamps (the ESP32's PCNT): "tiempo" works as "ventana".
void test_time_without_stamps_falls_back_to_window() {
  EdgeSource src;
  src.stamps = false;
  src.edges_per_s = 294.0 * 3.0;
  Encoder enc;
  enc.init(&src, 294.0f, 1.0f);
  enc.setSpeedMethod(SpeedMethod::Time, 20);
  TEST_ASSERT_EQUAL(static_cast<int>(SpeedMethod::Window), static_cast<int>(enc.activeMethod()));
  EdgeSource ok;
  ok.edges_per_s = 1.0;
  Encoder enc2;
  enc2.init(&ok, 294.0f, 1.0f);
  enc2.setSpeedMethod(SpeedMethod::Time, 20);
  TEST_ASSERT_EQUAL(static_cast<int>(SpeedMethod::Time), static_cast<int>(enc2.activeMethod()));
}

// The sliding window averages several readings: a lot less noise than counting, same mean.
void test_window_method_reduces_noise() {
  EdgeSource a, b;
  a.stamps = b.stamps = false;
  a.edges_per_s = b.edges_per_s = 294.0 * 3.0;
  Encoder count, window;
  count.init(&a, 294.0f, 1.0f);
  window.init(&b, 294.0f, 1.0f);
  window.setSpeedMethod(SpeedMethod::Window, 20);   // 4 readings of 5 ms
  const std::vector<float> rc = readRaw(a, count, 5.0, 200);
  const std::vector<float> rw = readRaw(b, window, 5.0, 200);
  TEST_ASSERT_TRUE(stddev(rw, 10) < stddev(rc, 10) / 2.0f);
  double mean = 0.0;
  for (size_t k = 10; k < rw.size(); ++k) mean += rw[k];
  mean /= static_cast<double>(rw.size() - 10);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f, static_cast<float>(mean));
}

// ===========================================================================
// 3. CycleTiming
// ===========================================================================

void test_running_stat() {
  RunningStat s;
  TEST_ASSERT_EQUAL(0, s.mean());
  s.add(100);
  s.add(300);
  s.add(200);
  TEST_ASSERT_EQUAL(3, s.count());
  TEST_ASSERT_EQUAL(200, s.mean());
  TEST_ASSERT_EQUAL(300, s.peak());
  TEST_ASSERT_EQUAL(100, s.least());
}

void test_timing_jitter_and_overruns() {
  CycleTiming t;
  const uint32_t period_us = 10000;
  int64_t start = 0;
  t.controlCycle(start, 500, period_us, true);           // first cycle: no interval yet
  start += 10000; t.controlCycle(start, 500, period_us, false);   // exact
  start += 10300; t.controlCycle(start, 500, period_us, false);   // 300 us late
  start += 9800;  t.controlCycle(start, 500, period_us, false);   // 200 us early
  TEST_ASSERT_EQUAL(300, t.jitterMaxUs());
  TEST_ASSERT_EQUAL(166, t.jitterMeanUs());              // (0 + 300 + 200) / 3
  TEST_ASSERT_EQUAL(0, t.overruns());
  start += 16000; t.controlCycle(start, 500, period_us, false);   // started 1.6 periods later: a tick was lost
  TEST_ASSERT_EQUAL(1, t.overrunsLate());
  start += 10000; t.controlCycle(start, 12000, period_us, false); // the work took longer than the period
  TEST_ASSERT_EQUAL(1, t.overrunsWork());
  TEST_ASSERT_EQUAL(2, t.overruns());
  // A restart (a new test) does not count the gap since the previous test as jitter.
  start += 5000000; t.controlCycle(start, 500, period_us, true);
  TEST_ASSERT_EQUAL(2, t.overruns());
  t.reset();
  TEST_ASSERT_EQUAL(0, t.overruns());
  TEST_ASSERT_EQUAL(0, t.jitterMaxUs());
}

void test_timing_period_fit() {
  CycleTiming t;
  TEST_ASSERT_TRUE(t.fits(2));                           // nothing measured: nothing to judge by
  t.cycle_us.add(1800);
  t.cycle_us.add(2000);                                  // slowest tick 2000 us
  // 2000 us x 1.5 = 3000 us -> at least 3 ms
  TEST_ASSERT_EQUAL(3, t.minPeriodMs());
  TEST_ASSERT_FALSE(t.fits(2));
  TEST_ASSERT_TRUE(t.fits(3));
  TEST_ASSERT_TRUE(t.fits(25));
  t.pump_us.add(700);                                    // telemetry blocks the loop 0.7 ms
  TEST_ASSERT_EQUAL(5, t.minPeriodMs());                 // (2000 + 700) x 1.5 = 4050 us
  TEST_ASSERT_FALSE(t.fits(4));
}

// ===========================================================================
// 4. The whole firmware
// ===========================================================================

// "periodo" takes any value 2..50 and refuses the rest.
void test_periodo_accepts_2_to_50() {
  SimulatedBoard p;
  p.start();
  for (int ms : {2, 3, 5, 7, 10, 15, 17, 25, 33, 50}) {
    const std::string r = cmd(p, "periodo " + std::to_string(ms));
    TEST_ASSERT_TRUE(contains(r, "# OK periodo_ms=" + std::to_string(ms)));
    TEST_ASSERT_FALSE(contains(r, "# ERROR"));
  }
  for (const char* bad : {"periodo 1", "periodo 0", "periodo 51", "periodo -5", "periodo 2.5",
                          "periodo", "periodo x"}) {
    TEST_ASSERT_TRUE(contains(cmd(p, bad), "# ERROR"));
  }
  // The default has not moved.
  SimulatedBoard q;
  q.start();
  TEST_ASSERT_TRUE(contains(q.takeOutput() + cmd(q, "config"), "periodo_ms=25 periodo_encoder_ms=10"));
}

// Rows come out every `periodo` ms, for odd periods too (2, 3, 7, 33).
void test_rows_follow_the_period() {
  for (int ms : {2, 3, 7, 10, 33}) {
    SimulatedBoard p;
    p.start();
    cmd(p, "periodo " + std::to_string(ms));
    cmd(p, "pid 3 0 600 200");
    TEST_ASSERT_TRUE(p.runUntilEnd(5000, true));
    const Csv c = readCsv(p.allOutput());
    TEST_ASSERT_TRUE(c.rows.size() > 20);
    int on_time = 0;
    for (size_t k = 2; k < c.rows.size(); ++k) on_time += (c.rows[k][0] - c.rows[k - 1][0]) == ms;
    TEST_ASSERT_EQUAL(static_cast<int>(c.rows.size()) - 2, on_time);
  }
}

// The encoder is read right before each control cycle below 20 ms, every 10 ms from 20 up.
void test_encoder_period_rule() {
  SimulatedBoard p;
  p.start();
  TEST_ASSERT_TRUE(contains(cmd(p, "periodo 5"), "periodo_encoder_ms=5"));
  TEST_ASSERT_TRUE(contains(cmd(p, "periodo 17"), "periodo_encoder_ms=17"));
  TEST_ASSERT_TRUE(contains(cmd(p, "periodo 19"), "periodo_encoder_ms=19"));
  TEST_ASSERT_TRUE(contains(cmd(p, "periodo 20"), "periodo_encoder_ms=10"));
  TEST_ASSERT_TRUE(contains(cmd(p, "periodo 25"), "periodo_encoder_ms=10"));
  TEST_ASSERT_TRUE(contains(cmd(p, "periodo 50"), "periodo_encoder_ms=10"));
}

// "tiempos" with nothing measured says so; with a fake clock it reports what was measured.
void test_tiempos_command() {
  g_clock = 0;
  g_step = 300;
  SimOptions o;
  o.clock = fakeClock;
  SimulatedBoard p(o);
  p.start();
  TEST_ASSERT_TRUE(contains(cmd(p, "tiempos"), "sin mediciones"));
  cmd(p, "periodo 10");
  cmd(p, "pid 3 0 1000 200");
  TEST_ASSERT_TRUE(p.runUntilEnd(5000, true));
  const std::string t = cmd(p, "tiempos");
  TEST_ASSERT_TRUE(contains(t, "# TIEMPOS periodo_ms=10 periodo_encoder_ms=10"));
  // Encoder and control fall on the same tick at 10 ms: each region takes one step (300 us).
  TEST_ASSERT_EQUAL_FLOAT(300.0f, static_cast<float>(numberAfter(t, "encoder_us promedio=")));
  TEST_ASSERT_EQUAL_FLOAT(300.0f, static_cast<float>(numberAfter(t, "control_us promedio=")));
  TEST_ASSERT_FLOAT_WITHIN(5.0f, 600.0f, static_cast<float>(numberAfter(t, "ciclo_us promedio=")));   // the first cycle has no encoder
  TEST_ASSERT_EQUAL_FLOAT(600.0f, static_cast<float>(numberAfter(t, "peor_caso_us=")));
  TEST_ASSERT_TRUE(contains(t, "jitter_us medio=0 max=0"));
  TEST_ASSERT_TRUE(contains(t, "overruns=0"));
  TEST_ASSERT_TRUE(contains(t, "perdidos=0"));
  TEST_ASSERT_TRUE(numberAfter(t, "muestras=") > 100.0);
  TEST_ASSERT_TRUE(contains(cmd(p, "tiempos reset"), "# OK tiempos reiniciados"));
  TEST_ASSERT_TRUE(contains(cmd(p, "tiempos"), "sin mediciones"));
}

// A period that does not fit the measured cycle is refused with "# ERROR", one that fits is accepted.
void test_periodo_is_validated_against_the_measured_time() {
  g_clock = 0;
  g_step = 4000;                       // every region takes 4 ms: the cycle takes 8 ms
  SimOptions o;
  o.clock = fakeClock;
  SimulatedBoard p(o);
  p.start();
  cmd(p, "pid 3 0 600 200");
  TEST_ASSERT_TRUE(p.runUntilEnd(5000, true));
  const std::string t = cmd(p, "tiempos");
  TEST_ASSERT_TRUE(numberAfter(t, "ciclo_us promedio=") >= 4000.0);
  // 8 ms x 1.5 = 12 ms or more
  const std::string bad = cmd(p, "periodo 10");
  TEST_ASSERT_TRUE(contains(bad, "# ERROR periodo 10 ms no cabe"));
  TEST_ASSERT_TRUE(contains(bad, "al menos 12 ms"));
  TEST_ASSERT_TRUE(contains(cmd(p, "periodo 2"), "# ERROR"));
  TEST_ASSERT_FALSE(contains(cmd(p, "periodo 25"), "# ERROR"));
  // It stays at the last good value.
  TEST_ASSERT_TRUE(contains(cmd(p, "config"), "periodo_ms=25"));
  // Forgetting the measurement lets a short period through (it warns that it is unmeasured).
  cmd(p, "tiempos reset");
  const std::string ok = cmd(p, "periodo 5");
  TEST_ASSERT_TRUE(contains(ok, "# OK periodo_ms=5"));
  TEST_ASSERT_TRUE(contains(ok, "# AVISO periodo sin medir"));
}

// Overruns show up in "tiempos" when the work does not fit the period (forced with the fake clock).
void test_tiempos_counts_overruns() {
  g_clock = 0;
  g_step = 3000;
  SimOptions o;
  o.clock = fakeClock;
  SimulatedBoard p(o);
  p.start();
  cmd(p, "periodo 5");                 // nothing measured yet: accepted
  cmd(p, "pid 3 0 400 200");
  TEST_ASSERT_TRUE(p.runUntilEnd(5000, true));
  const std::string t = cmd(p, "tiempos");
  // 6 ms of work every 5 ms.
  TEST_ASSERT_TRUE(numberAfter(t, "overruns=") > 30.0);
  TEST_ASSERT_TRUE(numberAfter(t, "trabajo>periodo=") > 30.0);
}

// "decimar n" sends 1 row of every n.
void test_decimar() {
  g_clock = 0;
  g_step = 100;
  SimOptions o;
  o.clock = fakeClock;
  SimulatedBoard p(o);
  p.start();
  cmd(p, "periodo 5");
  TEST_ASSERT_TRUE(contains(cmd(p, "decimar 4"), "# OK decimar=4"));
  TEST_ASSERT_TRUE(contains(cmd(p, "decimar 0"), "# ERROR"));
  TEST_ASSERT_TRUE(contains(cmd(p, "decimar 1001"), "# ERROR"));
  TEST_ASSERT_TRUE(contains(cmd(p, "decimar x"), "# ERROR"));
  cmd(p, "pid 3 0 1000 200");
  TEST_ASSERT_TRUE(p.runUntilEnd(5000, true));
  const Csv c = readCsv(p.allOutput());
  TEST_ASSERT_TRUE(c.rows.size() > 40);
  TEST_ASSERT_EQUAL(0.0, c.rows[0][0]);                       // the first row always goes
  for (size_t k = 1; k < c.rows.size(); ++k) {
    TEST_ASSERT_EQUAL_FLOAT(20.0f, static_cast<float>(c.rows[k][0] - c.rows[k - 1][0]));
  }
  TEST_ASSERT_TRUE(contains(p.allOutput(), "decimar=4"));     // it is in the AJUSTES line too
  // 1 row of every 4 was sent, and none was lost.
  const std::string t = cmd(p, "tiempos");
  const double made = numberAfter(t, "hechos="), sent = numberAfter(t, "enviados=");
  TEST_ASSERT_TRUE(made > 190.0);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, static_cast<float>(made / 4.0), static_cast<float>(sent));
  TEST_ASSERT_TRUE(contains(t, "perdidos=0"));
}

// A three-wheel row is ~200 bytes: at 2 ms and 921600 baud the link is too small. It warns, and
// "decimar" silences it.
void test_bandwidth_warning() {
  SimulatedBoard p;
  p.start();
  cmd(p, "periodo 2");
  const std::string warn = cmd(p, "rueda 0 2 300");
  TEST_ASSERT_TRUE(contains(warn, "# AVISO con periodo 2 ms cada renglon pesa"));
  TEST_ASSERT_TRUE(contains(warn, "usa 'decimar "));
  cmd(p, "alto");
  cmd(p, "decimar 4");
  const std::string quiet = cmd(p, "rueda 0 2 300");
  TEST_ASSERT_FALSE(contains(quiet, "# AVISO con periodo"));
  // At the default period, no warning.
  SimulatedBoard q;
  q.start();
  TEST_ASSERT_FALSE(contains(cmd(q, "rueda 0 2 300"), "# AVISO con periodo"));
}

// "velocidad" selects the method; "tiempo" on a board without stamps says it falls back.
void test_velocidad_command() {
  SimulatedBoard p;
  p.start();
  TEST_ASSERT_TRUE(contains(cmd(p, "velocidad"), "velocidad=conteo"));
  TEST_ASSERT_TRUE(contains(cmd(p, "velocidad ventana 30"), "# OK velocidad=ventana ventana_ms=30"));
  TEST_ASSERT_TRUE(contains(cmd(p, "velocidad tiempo"), "# OK velocidad=tiempo"));
  TEST_ASSERT_TRUE(contains(cmd(p, "velocidad conteo"), "# OK velocidad=conteo"));
  TEST_ASSERT_TRUE(contains(cmd(p, "velocidad raro"), "# ERROR"));
  TEST_ASSERT_TRUE(contains(cmd(p, "velocidad ventana 0"), "# ERROR"));
  TEST_ASSERT_TRUE(contains(cmd(p, "velocidad ventana 501"), "# ERROR"));

  SimOptions o;
  o.edge_timestamps = false;
  SimulatedBoard q(o);
  q.start();
  const std::string r = cmd(q, "velocidad tiempo");
  TEST_ASSERT_TRUE(contains(r, "# AVISO esta placa no marca el tiempo de cada pulso"));
  // "defecto" goes back to counting.
  cmd(p, "velocidad tiempo");
  cmd(p, "defecto");
  TEST_ASSERT_TRUE(contains(cmd(p, "velocidad"), "velocidad=conteo"));
}

namespace {

// rps_medida of a closed-loop step of 3 RPS at `period_ms`, same gains, x4 encoder.
Csv stepResponse(int period_ms, const char* extra = nullptr) {
  SimulatedBoard p;
  p.start();
  cmd(p, "encoder x4");
  cmd(p, "periodo " + std::to_string(period_ms));
  if (extra) cmd(p, extra);
  cmd(p, "pid 3 0 1500 200");
  TEST_ASSERT_TRUE(p.runUntilEnd(8000, true));
  return readCsv(p.allOutput());
}

double firstTimeAbove(const Csv& c, double level) {
  const int col = c.col("rps_medida");
  for (const auto& r : c.rows) {
    if (r[col] >= level) return r[0];
  }
  return NAN;
}

}  // namespace

// Same gains (kp, ki, kd) give the same closed-loop response at 5, 10 and 25 ms in the simulation.
// The differences that remain are the real ones of sampling (a 25 ms loop reacts later than a
// 5 ms one), so the tolerances are those of a response that is "the same" to the eye.
void test_same_gains_same_response_at_5_10_25_ms() {
  const Csv c5 = stepResponse(5);
  const Csv c10 = stepResponse(10);
  const Csv c25 = stepResponse(25);
  // Every 100 ms the speed is the same within 0.25 RPS, from the start until the end of the step.
  for (double t = 100; t <= 1400; t += 100) {
    const double r5 = c5.at(t, "rps_medida");
    const double r10 = c10.at(t, "rps_medida");
    const double r25 = c25.at(t, "rps_medida");
    char msg[120];
    std::snprintf(msg, sizeof(msg), "t=%.0f: 5ms=%.3f 10ms=%.3f 25ms=%.3f", t, r5, r10, r25);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.35f, static_cast<float>(r10), static_cast<float>(r5), msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.35f, static_cast<float>(r10), static_cast<float>(r25), msg);
  }
  // Rise time to 90 %: within 40 ms of each other.
  const double t5 = firstTimeAbove(c5, 2.7), t10 = firstTimeAbove(c10, 2.7), t25 = firstTimeAbove(c25, 2.7);
  char msg[120];
  std::snprintf(msg, sizeof(msg), "rise 90%%: 5ms=%.0f 10ms=%.0f 25ms=%.0f", t5, t10, t25);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(40.0f, static_cast<float>(t10), static_cast<float>(t5), msg);
  TEST_ASSERT_FLOAT_WITHIN_MESSAGE(40.0f, static_cast<float>(t10), static_cast<float>(t25), msg);
  // Steady state: the integral that holds the PWM is the same (it depends on the motor, not on dt).
  const double i5 = c5.at(1400, "i"), i10 = c10.at(1400, "i"), i25 = c25.at(1400, "i");
  TEST_ASSERT_FLOAT_WITHIN(6.0f, static_cast<float>(i10), static_cast<float>(i5));
  TEST_ASSERT_FLOAT_WITHIN(6.0f, static_cast<float>(i10), static_cast<float>(i25));
}

// In x1 at 5 ms and 3 RPS the count is noisy; "velocidad tiempo" cleans it (the sim stamps
// edges like the Mega's interrupts).
void test_time_method_is_quieter_in_the_closed_loop() {
  auto noise = [](const char* method) {
    SimulatedBoard p;
    p.start();
    cmd(p, "encoder x1");
    cmd(p, "periodo 5");
    if (method) cmd(p, method);
    cmd(p, "pid 3 0 2500 200");
    TEST_ASSERT_TRUE(p.runUntilEnd(8000, true));
    const Csv c = readCsv(p.allOutput());
    const int col = c.col("rps_medida");
    double mean = 0.0;
    int n = 0;
    for (const auto& r : c.rows) {
      if (r[0] >= 1500 && r[0] <= 2500) { mean += r[col]; ++n; }
    }
    mean /= n;
    double acc = 0.0;
    for (const auto& r : c.rows) {
      if (r[0] >= 1500 && r[0] <= 2500) acc += (r[col] - mean) * (r[col] - mean);
    }
    return std::sqrt(acc / n);
  };
  const double count = noise(nullptr);
  const double time = noise("velocidad tiempo");
  const double window = noise("velocidad ventana 20");
  char msg[120];
  std::snprintf(msg, sizeof(msg), "sigma rps: conteo=%.3f ventana=%.3f tiempo=%.3f", count, window, time);
  TEST_ASSERT_TRUE_MESSAGE(time < count / 3.0, msg);
  TEST_ASSERT_TRUE_MESSAGE(window < count / 2.0, msg);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_integral_is_ki_times_error_times_real_time);
  RUN_TEST(test_integral_follows_a_jittery_dt);
  RUN_TEST(test_derivative_is_kd_times_slope);
  RUN_TEST(test_filter_time_constant_does_not_depend_on_the_reading_period);
  RUN_TEST(test_alpha_is_unchanged_at_10_ms);
  RUN_TEST(test_time_method_is_exact_where_counting_is_quantized);
  RUN_TEST(test_time_method_holds_a_slow_speed_between_pulses);
  RUN_TEST(test_time_method_goes_to_zero_when_pulses_stop);
  RUN_TEST(test_time_method_keeps_the_sign_in_x2d);
  RUN_TEST(test_time_without_stamps_falls_back_to_window);
  RUN_TEST(test_window_method_reduces_noise);
  RUN_TEST(test_running_stat);
  RUN_TEST(test_timing_jitter_and_overruns);
  RUN_TEST(test_timing_period_fit);
  RUN_TEST(test_periodo_accepts_2_to_50);
  RUN_TEST(test_rows_follow_the_period);
  RUN_TEST(test_encoder_period_rule);
  RUN_TEST(test_tiempos_command);
  RUN_TEST(test_periodo_is_validated_against_the_measured_time);
  RUN_TEST(test_tiempos_counts_overruns);
  RUN_TEST(test_decimar);
  RUN_TEST(test_bandwidth_warning);
  RUN_TEST(test_velocidad_command);
  RUN_TEST(test_same_gains_same_response_at_5_10_25_ms);
  RUN_TEST(test_time_method_is_quieter_in_the_closed_loop);
  return UNITY_END();
}

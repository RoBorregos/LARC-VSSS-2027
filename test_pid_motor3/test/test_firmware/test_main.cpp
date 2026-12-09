// test_firmware/test_main.cpp
// End-to-end tests: the whole test firmware (commands, test sequences, CSV,
// safety) running against the simulated board in lib/sim. These are the checks I
// couldn't do before without a board:
//   pio test -e native -f test_firmware
//
// Each test talks to the firmware the way you do from the serial monitor: it
// types commands, lets time pass, and reads what comes back. The motors are
// simulated (lib/sim/src/sim/motor.h), so the numbers are only roughly the real
// ones; what these tests pin down is the BEHAVIOUR (what answers, what stops,
// what goes in the CSV).

#include <unity.h>

#include <cmath>
#include <cstdlib>
#include <sstream>
#include <string>
#include <vector>

#include "config.h"
#include "sim/placa_simulada.h"

using sim::SimOptions;
using sim::SimulatedBoard;

namespace {

std::string cmd(SimulatedBoard& p, const std::string& c) {
  p.send(c);
  p.tick();
  return p.takeOutput();
}

bool contains(const std::string& s, const std::string& x) { return s.find(x) != std::string::npos; }

int count(const std::string& s, const std::string& x) {
  int n = 0;
  for (size_t k = s.find(x); k != std::string::npos; k = s.find(x, k + 1)) ++n;
  return n;
}

std::vector<std::string> splitCsv(const std::string& line) {
  std::vector<std::string> out;
  std::stringstream ss(line);
  std::string field;
  while (std::getline(ss, field, ',')) out.push_back(field);
  return out;
}

// The CSV of the LAST test in the text: header + data rows (the "modo" column reads as 0).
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
  // Value of a column in the last row with tiempo_ms <= t_ms.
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
      c.cols = splitCsv(l);
      c.rows.clear();
      continue;
    }
    if (l.empty() || l[0] == '#' || l[0] == '@' || c.cols.empty()) continue;
    const auto parts = splitCsv(l);
    if (parts.size() != c.cols.size()) continue;
    std::vector<double> row;
    for (const auto& p : parts) row.push_back(std::strtod(p.c_str(), nullptr));
    c.rows.push_back(row);
  }
  return c;
}

// The number after "key=" in the last message that has it (NAN if none).
double numberAfter(const std::string& s, const std::string& key) {
  const size_t k = s.rfind(key);
  if (k == std::string::npos) return NAN;
  return std::strtod(s.c_str() + k + key.size(), nullptr);
}

bool motorCoasting(SimulatedBoard& p, int i) {
  const auto& n = p.motor(i).levels();
  return !n.in1 && !n.in2 && n.duty == 0;
}

}  // namespace

void setUp() {}
void tearDown() {}

// Power on: LISTO, CONFIG, AJUSTES with placa=simulada, STBY low, nothing moves.
void test_starts_stopped() {
  SimulatedBoard p;
  p.start();
  const std::string s = p.takeOutput();
  TEST_ASSERT_TRUE(contains(s, "# LISTO"));
  TEST_ASSERT_TRUE(contains(s, "# CONFIG rueda=A"));
  TEST_ASSERT_TRUE(contains(s, "# AJUSTES placa=simulada"));
  TEST_ASSERT_FALSE(p.stby());
  p.advance(500, false);
  for (int i = 0; i < NUM_WHEELS; ++i) {
    TEST_ASSERT_TRUE(motorCoasting(p, i));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, p.motor(i).electricalRps());
  }
}

// Every setting command, old and new, answers "# OK" with the motors stopped.
void test_commands_answer_ok() {
  SimulatedBoard p;
  p.start();
  const char* commands[] = {
      "kp 28.9", "ki 115.5", "kd 0", "ganancias 28.9 115.5 0", "maxout 180", "minout 0",
      "umbral 0", "reset 0", "unadir 1", "fixclamp 1", "fixreset 1", "fixunadir 1",
      "antiwindup 0", "antiwindup 1", "robot", "defecto", "pwmmax 180", "ppr 294", "alpha 0.3",
      "watchdog 2000", "encoder x2", "encoder x4", "encoder x1", "periodo 10", "periodo 25",
      "freno 1", "freno 0", "despues 500", "bateria 8.1", "bateria", "compensar 1",
      "compensar 0", "vnom 6", "vpiso 6", "trabado 300", "trabadoaccion limitar",
      "trabadoaccion apagar", "trabadopwm 80", "ruedaprueba 1", "ruedaprueba 0", "invertir 2 1",
      "invertir 2 0", "encinvertir 2 1", "encinvertir 2 0", "omnimax 4", "signocero 1",
      "signocero 0", "pasocero 0", "pasocero 1",
  };
  for (const char* c : commands) {
    const std::string s = cmd(p, c);
    TEST_ASSERT_TRUE_MESSAGE(contains(s, "# OK"), (std::string(c) + " → " + s).c_str());
    TEST_ASSERT_FALSE_MESSAGE(contains(s, "# ERROR"), c);
  }
  TEST_ASSERT_TRUE(contains(cmd(p, "config"), "# AJUSTES"));
  TEST_ASSERT_TRUE(contains(cmd(p, "ayuda"), "omni <vx> <vy> <w>"));
  TEST_ASSERT_TRUE(contains(cmd(p, "cine"), "# CINE_INFO"));
  TEST_ASSERT_TRUE(contains(cmd(p, "cine 0.3 0 0"), "# CINE vx=0.300000"));
  TEST_ASSERT_EQUAL_STRING("", cmd(p, "ping").c_str());   // ping says nothing
  TEST_ASSERT_FALSE(p.stby());                             // settings never wake the bridges
}

// Bad input gets a "# ERROR", never a half-applied setting or a moving motor.
void test_errors() {
  SimulatedBoard p;
  p.start();
  TEST_ASSERT_TRUE(contains(cmd(p, "volar"), "# ERROR no conozco"));
  TEST_ASSERT_TRUE(contains(cmd(p, "escalon 300"), "# ERROR"));     // above pwm_max
  TEST_ASSERT_TRUE(contains(cmd(p, "omni 1 0 0"), "# ERROR limites"));
  TEST_ASSERT_TRUE(contains(cmd(p, "rueda 3 1"), "# ERROR"));
  TEST_ASSERT_TRUE(contains(cmd(p, "periodo 15"), "# ERROR"));
  TEST_ASSERT_TRUE(contains(cmd(p, "pid 30"), "# ERROR"));
  TEST_ASSERT_FALSE(p.stby());

  SimOptions opts;
  opts.has_channel_b = false;
  SimulatedBoard q(opts);
  q.start();
  TEST_ASSERT_TRUE(contains(cmd(q, "encoder x4"), "# ERROR x4 necesita el canal B"));
  TEST_ASSERT_TRUE(contains(cmd(q, "config"), "encoder=x1"));
}

// During a test only alto/ping/config/ayuda/cine get through. "alto" stops all three
// wheels, coasting, and puts STBY low.
void test_during_test_and_stop() {
  SimulatedBoard p;
  p.start();
  TEST_ASSERT_TRUE(contains(cmd(p, "pid 3"), "# OK pid"));
  TEST_ASSERT_TRUE(p.stby());
  p.advance(500, true);
  TEST_ASSERT_TRUE(contains(cmd(p, "kp 5"), "# ERROR hay una prueba corriendo"));
  TEST_ASSERT_TRUE(contains(cmd(p, "config"), "# CONFIG"));
  TEST_ASSERT_TRUE(contains(cmd(p, "cine 0.3 0 0"), "# CINE"));
  const std::string s = cmd(p, "alto");
  TEST_ASSERT_TRUE(contains(s, "# FIN modo=pid motivo=alto"));
  TEST_ASSERT_FALSE(p.stby());
  for (int i = 0; i < NUM_WHEELS; ++i) TEST_ASSERT_TRUE(motorCoasting(p, i));
}

// The classic closed loop: 6 RPS then 3 RPS, one row every 25 ms, ends by itself.
void test_pid_6_3() {
  SimulatedBoard p;
  p.start();
  cmd(p, "pid 6 3 1500 1500");
  TEST_ASSERT_TRUE(p.runUntilEnd(10000, true));
  const std::string s = p.allOutput();
  TEST_ASSERT_TRUE(contains(s, "# FIN modo=pid motivo=fin"));
  const Csv c = readCsv(s);
  TEST_ASSERT_EQUAL_STRING("tiempo_ms,modo,target_rps,pulsos,rps_medida,pwm,p,i,d,vbat,banderas",
                           [&] {
                             std::string h;
                             for (size_t k = 0; k < c.cols.size(); ++k) h += (k ? "," : "") + c.cols[k];
                             return h;
                           }().c_str());
  TEST_ASSERT_TRUE(c.rows.size() > 100);
  for (size_t k = 2; k < c.rows.size(); ++k) {
    TEST_ASSERT_EQUAL_FLOAT(25.0f, static_cast<float>(c.rows[k][0] - c.rows[k - 1][0]));
  }
  // ANTES = 300 ms: 6 RPS until 1800, 3 RPS until 3300.
  TEST_ASSERT_FLOAT_WITHIN(0.35f, 6.0f, static_cast<float>(c.at(1790, "rps_medida")));
  TEST_ASSERT_FLOAT_WITHIN(0.25f, 3.0f, static_cast<float>(c.at(3290, "rps_medida")));
  TEST_ASSERT_TRUE(c.at(1790, "pwm") <= PWM_MAX_DEFAULT);
}

// "periodo 10": one row every 10 ms.
void test_period_10() {
  SimulatedBoard p;
  p.start();
  TEST_ASSERT_TRUE(contains(cmd(p, "periodo 10"), "# AVISO periodo 10 con encoder x1"));
  cmd(p, "pid 4 0 1000 200");   // with a2 given, ms2 defaults to 3000: keep it short
  TEST_ASSERT_TRUE(p.runUntilEnd(5000, true));
  const Csv c = readCsv(p.allOutput());
  int ten_ms_steps = 0;
  for (size_t k = 2; k < c.rows.size(); ++k) ten_ms_steps += (c.rows[k][0] - c.rows[k - 1][0]) == 10.0;
  TEST_ASSERT_EQUAL(static_cast<int>(c.rows.size()) - 2, ten_ms_steps);
}

// If the computer stops talking (no ping), the watchdog stops everything after 2 s.
void test_watchdog() {
  SimulatedBoard p;
  p.start();
  cmd(p, "pid 3");
  const uint32_t start_ms = p.timeMs();
  TEST_ASSERT_TRUE(p.runUntilEnd(6000, false));
  const std::string s = p.allOutput();
  TEST_ASSERT_TRUE(contains(s, "# AVISO watchdog"));
  TEST_ASSERT_TRUE(contains(s, "motivo=watchdog"));
  TEST_ASSERT_INT_WITHIN(60, 2000, static_cast<int>(p.timeMs() - start_ms));
  TEST_ASSERT_FALSE(p.stby());
}

// Wheel A gets stuck 1 s into the test: "apagar" stops the three wheels.
void test_stall_shuts_everything_down() {
  SimOptions opts;
  opts.stall_wheel = 0;
  opts.stall_from_ms = 1000;
  opts.stall_until_ms = 9000;
  SimulatedBoard p(opts);
  p.start();
  cmd(p, "pid 5");
  TEST_ASSERT_TRUE(p.runUntilEnd(6000, true));
  const std::string s = p.allOutput();
  TEST_ASSERT_TRUE(contains(s, "# AVISO motor trabado: rueda=A"));
  TEST_ASSERT_TRUE(contains(s, "motivo=trabado"));
  const Csv c = readCsv(s);
  const double last = c.rows.back()[0];
  TEST_ASSERT_TRUE(last >= 1250 && last <= 1500);   // ~300 ms after it got stuck
  TEST_ASSERT_FALSE(p.stby());
  for (int i = 0; i < NUM_WHEELS; ++i) TEST_ASSERT_TRUE(motorCoasting(p, i));
}

// "limitar": the PWM is capped at 80 while it's stuck; when it frees itself the test goes on.
void test_stall_limit() {
  SimOptions opts;
  opts.stall_wheel = 0;
  opts.stall_from_ms = 1000;
  opts.stall_until_ms = 1600;
  SimulatedBoard p(opts);
  p.start();
  TEST_ASSERT_TRUE(contains(cmd(p, "trabadoaccion limitar"), "# OK"));
  cmd(p, "pid 5 0 3000 200");
  TEST_ASSERT_TRUE(p.runUntilEnd(8000, true));
  const std::string s = p.allOutput();
  TEST_ASSERT_TRUE(contains(s, "limito el PWM a 80"));
  TEST_ASSERT_TRUE(contains(s, "se libero"));
  TEST_ASSERT_TRUE(contains(s, "motivo=fin"));
  const Csv c = readCsv(s);
  const int b = c.col("banderas"), pwm = c.col("pwm");
  int limited_rows = 0;
  for (const auto& f : c.rows) {
    if (static_cast<int>(f[b]) & 1) {
      ++limited_rows;
      TEST_ASSERT_TRUE(std::fabs(f[pwm]) <= 80.0);
    }
  }
  TEST_ASSERT_TRUE(limited_rows > 5);
  TEST_ASSERT_FLOAT_WITHIN(0.4f, 5.0f, static_cast<float>(c.at(3290, "rps_medida")));
}

// x4 with A/B swapped: positive feedback; the firmware catches it and stops.
// "encinvertir 0 1" fixes it.
void test_x4_ab_swapped() {
  SimOptions opts;
  opts.ab_swapped[0] = true;
  {
    SimulatedBoard p(opts);
    p.start();
    cmd(p, "encoder x4");
    cmd(p, "pid 3");
    TEST_ASSERT_TRUE(p.runUntilEnd(5000, true));
    TEST_ASSERT_TRUE(contains(p.allOutput(), "motivo=encoder_al_reves"));
    TEST_ASSERT_TRUE(contains(p.allOutput(), "encinvertir 0 1"));
  }
  {
    SimulatedBoard p(opts);
    p.start();
    cmd(p, "encoder x4");
    TEST_ASSERT_TRUE(contains(cmd(p, "encinvertir 0 1"), "# OK"));
    cmd(p, "pid 3 0 2000 200");
    TEST_ASSERT_TRUE(p.runUntilEnd(5000, true));
    TEST_ASSERT_TRUE(contains(p.allOutput(), "motivo=fin"));
    TEST_ASSERT_FLOAT_WITHIN(0.25f, 3.0f, static_cast<float>(readCsv(p.allOutput()).at(2290, "rps_medida")));
  }
}

// A motor mounted mirrored, in x1: the firmware CAN'T tell (the sign comes from the
// PWM), so the CSV looks fine while the wheel turns backwards. That's why the README
// says to look at each wheel with "rueda <i>" before "omni". "invertir" fixes it.
void test_reversed_motor_invisible_in_x1() {
  SimOptions opts;
  opts.mirrored[0] = true;
  {
    SimulatedBoard p(opts);
    p.start();
    cmd(p, "rueda 0 2 3000");
    p.advance(1500, true);
    TEST_ASSERT_TRUE(p.wheel(0).encoder.rps() > 1.5f);   // what the firmware believes
    TEST_ASSERT_TRUE(p.motor(0).rpsRobot() < -1.5f);     // what the wheel really does
    cmd(p, "alto");
  }
  {
    SimulatedBoard p(opts);
    p.start();
    TEST_ASSERT_TRUE(contains(cmd(p, "invertir 0 1"), "motor_invertido=1"));
    cmd(p, "rueda 0 2 3000");
    p.advance(1500, true);
    TEST_ASSERT_TRUE(p.motor(0).rpsRobot() > 1.5f);
    cmd(p, "alto");
  }
}

// Direct reversal in x1: held at PWM 0 until the wheel is still, then it goes on.
void test_reverse_goes_through_zero() {
  SimulatedBoard p;
  p.start();
  TEST_ASSERT_TRUE(contains(cmd(p, "pid 3 -3 1500 2500"), "# AVISO t1 y t2 tienen signo contrario"));
  TEST_ASSERT_TRUE(p.runUntilEnd(8000, true));
  const std::string s = p.allOutput();
  TEST_ASSERT_TRUE(contains(s, "reversa directa bloqueada"));
  TEST_ASSERT_TRUE(contains(s, "ya esta quieta, sigue la reversa"));
  TEST_ASSERT_TRUE(contains(s, "motivo=fin"));
  const Csv c = readCsv(s);
  const int b = c.col("banderas"), pwm = c.col("pwm");
  int waiting = 0;
  for (const auto& f : c.rows) {
    if (static_cast<int>(f[b]) & 2) {
      ++waiting;
      TEST_ASSERT_EQUAL_FLOAT(0.0f, static_cast<float>(f[pwm]));
    }
  }
  TEST_ASSERT_TRUE(waiting > 3);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, -3.0f, static_cast<float>(c.at(4290, "rps_medida")));
}

// omni forward at 0.3 m/s: wheel 1 (back) still, 0 and 2 opposite at 1.84 RPS, and the
// forward kinematics of the measurements gives back vx ≈ 0.3.
void test_omni_forward() {
  SimulatedBoard p;
  p.start();
  TEST_ASSERT_TRUE(contains(cmd(p, "omni 0.3 0 0 2500"), "rps=-1.836/0.000/1.836"));
  p.advance(2300, true);
  TEST_ASSERT_FLOAT_WITHIN(0.15f, -1.836f, p.motor(0).rpsRobot());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, p.motor(1).rpsRobot());
  TEST_ASSERT_FLOAT_WITHIN(0.15f, 1.836f, p.motor(2).rpsRobot());
  TEST_ASSERT_TRUE(p.runUntilEnd(3000, true));
  const Csv c = readCsv(p.allOutput());
  TEST_ASSERT_FLOAT_WITHIN(0.03f, 0.3f, static_cast<float>(c.at(2700, "vx_med")));
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, static_cast<float>(c.at(2700, "vy_med")));
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 0.0f, static_cast<float>(c.at(2700, "w_med")));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, static_cast<float>(c.at(2700, "target1")));
  TEST_ASSERT_TRUE(contains(p.allOutput(), "motivo=fin"));
}

// The full tour: 8 steps announced, ends by itself, nothing trips.
void test_full_sequence() {
  SimulatedBoard p;
  p.start();
  cmd(p, "secuencia");
  TEST_ASSERT_TRUE(p.runUntilEnd(30000, true));
  const std::string s = p.allOutput();
  TEST_ASSERT_EQUAL(SEQUENCE_STEPS, count(s, "# PASO n="));
  TEST_ASSERT_TRUE(contains(s, "# FIN modo=secuencia motivo=fin"));
  TEST_ASSERT_FALSE(contains(s, "trabado:"));
  TEST_ASSERT_FALSE(contains(s, "se perdieron"));
  // The saturating step: 0.5 m/s + 8 rad/s needs > 4 RPS on wheel 2 → factor < 1.
  TEST_ASSERT_TRUE(contains(s, "nombre=saturacion vx=0.500 vy=0.000 w=8.000 factor=0.80"));
}

// vueltas: with 294 real pulses per turn, "vueltas 2" stops after ~2 real turns.
// If the motors really gave 826, the same command would stop after 0.71 turns:
// that's how the README's Step 2 tells 294 from 826.
void test_turns_294_vs_826() {
  {
    SimulatedBoard p;
    p.start();
    cmd(p, "vueltas 2 80");
    TEST_ASSERT_TRUE(p.runUntilEnd(20000, true));
    const std::string out = p.allOutput();
    TEST_ASSERT_TRUE(contains(out, "meta=588"));
    // It stops in the first encoder window past the goal, so it overshoots a little.
    const double pulses = numberAfter(out, "# VUELTAS pulsos=");
    TEST_ASSERT_TRUE(pulses >= 588.0 && pulses <= 610.0);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 2.0f, static_cast<float>(p.motor(0).turns()));
  }
  {
    SimOptions opts;
    opts.real_ppr = 826.0f;
    SimulatedBoard p(opts);
    p.start();
    cmd(p, "vueltas 2 80");
    TEST_ASSERT_TRUE(p.runUntilEnd(20000, true));
    TEST_ASSERT_FLOAT_WITHIN(0.03f, 2.0f * 294.0f / 826.0f, static_cast<float>(p.motor(0).turns()));
  }
}

// Battery compensation: flag 16 in the CSV, and the loop still reaches the target.
void test_battery_compensation() {
  SimOptions opts;
  opts.vbat = 8.4f;
  SimulatedBoard p(opts);
  p.start();
  TEST_ASSERT_TRUE(contains(cmd(p, "bateria 8.4"), "vbat=8.40 fuente=manual"));
  TEST_ASSERT_TRUE(contains(cmd(p, "compensar 1"), "factor=0.7143"));
  cmd(p, "pid 4 0 2500 200");
  TEST_ASSERT_TRUE(p.runUntilEnd(6000, true));
  const Csv c = readCsv(p.allOutput());
  TEST_ASSERT_TRUE(static_cast<int>(c.at(1000, "banderas")) & 16);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.4f, static_cast<float>(c.at(1000, "vbat")));
  TEST_ASSERT_FLOAT_WITHIN(0.25f, 4.0f, static_cast<float>(c.at(2790, "rps_medida")));
}

// "freno 1": with PWM 0 inside a test, IN1 = IN2 = H. At the end of the test it
// always coasts (coast()), brake or not.
void test_brake() {
  SimulatedBoard p;
  p.start();
  cmd(p, "freno 1");
  cmd(p, "escalon 100 500");
  p.advance(300 + 500 + 100, true);   // into the rest at the end
  TEST_ASSERT_TRUE(p.motor(0).levels().in1 && p.motor(0).levels().in2);
  TEST_ASSERT_TRUE(p.runUntilEnd(3000, true));
  TEST_ASSERT_TRUE(motorCoasting(p, 0));
}

// Open-loop step: with PWM 150 at 7.4 V the simulated motor settles around 6 RPS.
void test_open_step() {
  SimulatedBoard p;
  p.start();
  cmd(p, "escalon 150 1500");
  TEST_ASSERT_TRUE(p.runUntilEnd(5000, true));
  const Csv c = readCsv(p.allOutput());
  TEST_ASSERT_EQUAL_FLOAT(150.0f, static_cast<float>(c.at(1700, "pwm")));
  TEST_ASSERT_FLOAT_WITHIN(0.6f, 6.0f, static_cast<float>(c.at(1790, "rps_medida")));
  TEST_ASSERT_TRUE(contains(p.allOutput(), "motivo=fin"));
}

// Dead-zone sweep: finds the start PWM of the simulated motor (dead zone 0.85 V
// → ~30 PWM at 7.4 V, plus the friction it has to beat).
void test_dead_zone() {
  SimulatedBoard p;
  p.start();
  cmd(p, "zona");
  TEST_ASSERT_TRUE(p.runUntilEnd(90000, true));
  const std::string s = p.allOutput();
  const size_t k = s.find("# ZONA arranque_pwm=");
  TEST_ASSERT_TRUE(k != std::string::npos);
  const int pwm = std::atoi(s.c_str() + k + 20);
  TEST_ASSERT_TRUE(pwm >= 26 && pwm <= 40);
  TEST_ASSERT_TRUE(contains(s, "# ZONA paro_pwm="));
  TEST_ASSERT_TRUE(contains(s, "motivo=fin"));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_starts_stopped);
  RUN_TEST(test_commands_answer_ok);
  RUN_TEST(test_errors);
  RUN_TEST(test_during_test_and_stop);
  RUN_TEST(test_pid_6_3);
  RUN_TEST(test_period_10);
  RUN_TEST(test_watchdog);
  RUN_TEST(test_stall_shuts_everything_down);
  RUN_TEST(test_stall_limit);
  RUN_TEST(test_x4_ab_swapped);
  RUN_TEST(test_reversed_motor_invisible_in_x1);
  RUN_TEST(test_reverse_goes_through_zero);
  RUN_TEST(test_omni_forward);
  RUN_TEST(test_full_sequence);
  RUN_TEST(test_turns_294_vs_826);
  RUN_TEST(test_battery_compensation);
  RUN_TEST(test_brake);
  RUN_TEST(test_open_step);
  RUN_TEST(test_dead_zone);
  return UNITY_END();
}

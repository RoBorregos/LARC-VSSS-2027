// test_autonomo_esp/test_main.cpp
// The autonomous mode as the ESP32 boards run it, on the computer: the same code (autonomo.cpp,
// the Boot state machine, the recorder) against a RAM stand-in that behaves like the LittleFS
// file: big, written in chunks, with a length. What is NOT here is LittleFS itself and the
// FreeRTOS tasks (autonomo_esp.cpp): that is checked by compiling and on the board.
//   * every control cycle is logged, for at least 30 s at any period;
//   * the log is the Mega's format (volcar prints the same lines);
//   * the boot sequence: wait, cancel by any byte or an open USB, run once, LED, two-phase
//     start/finish (the ESP32 runs them in the control task);
//   * a power cut leaves the rows that were already written.
//   pio test -e native -f test_autonomo_esp

#include <unity.h>

#include <cstdio>
#include <cstring>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "autonomo.h"
#include "config.h"
#include "registro.h"
#include "sim/placa_simulada.h"

using namespace logrec;
using autonomo::Boot;
using autonomo::LogRecorder;
using autonomo::RamStore;
using autonomo::Why;
using sim::SimulatedBoard;

void setUp() { autonomo::useStore(nullptr); }
void tearDown() {
  autonomo::useStore(nullptr);
  telemetry::setMuted(false);
}

namespace {

std::string cmd(SimulatedBoard& p, const std::string& c) {
  p.send(c);
  p.tick();
  return p.takeOutput();
}

bool contains(const std::string& s, const std::string& x) { return s.find(x) != std::string::npos; }

void collect(const char* text, void* ctx) { static_cast<std::string*>(ctx)->append(text); }

std::vector<std::string> lines(const std::string& text) {
  std::vector<std::string> out;
  std::stringstream ss(text);
  std::string l;
  while (std::getline(ss, l)) out.push_back(l);
  return out;
}

// The loop() of the ESP32: services the log every 5 ms while the control runs every 1 ms tick.
uint32_t runAutonomous(SimulatedBoard& p, LogRecorder& rec, autonomo::ByteStore& store,
                       uint32_t max_ms) {
  TEST_ASSERT_EQUAL(static_cast<int>(autonomo::StartResult::Started),
                    static_cast<int>(autonomo::start(p.tests(), store, rec)));
  const uint32_t t0 = p.timeMs();
  uint32_t n = 0;
  while (p.tests().running() && p.timeMs() - t0 < max_ms) {
    p.tick();
    if (++n % 5 == 0) rec.service();
  }
  autonomo::finish(p.tests(), rec);
  return p.timeMs() - t0;
}

size_t dumpedRows(const std::string& dump) {
  size_t rows = 0;
  bool in_rows = false;
  for (const std::string& l : lines(dump)) {
    if (l.rfind("tiempo_ms", 0) == 0) {
      in_rows = true;
      continue;
    }
    if (in_rows && !l.empty() && l[0] != '#') ++rows;
  }
  return rows;
}

int todo(Boot::Todo t) { return static_cast<int>(t); }
int st(Boot::State s) { return static_cast<int>(s); }

}  // namespace

// ---------------------------------------------------------------------------
// How much it keeps
// ---------------------------------------------------------------------------

void test_the_file_covers_at_least_30_s_at_every_period() {
  RamStore flash(AUTO_LOG_BYTES, true);
  for (uint8_t type : {ROW_SINGLE, ROW_OMNI}) {
    const uint8_t size = rowSize(type);
    const uint32_t cap = capacityRows(size, flash.size());
    for (uint32_t period = 2; period <= 50; ++period) {
      const uint16_t every = baseDecimationFast(size, period, flash.size(), AUTO_MIN_LOG_MS);
      TEST_ASSERT_TRUE(every >= 1);
      TEST_ASSERT_TRUE(cap * every * period >= AUTO_MIN_LOG_MS);
      // No slowing down when it fits: every cycle.
      if (cap * period >= AUTO_MIN_LOG_MS) TEST_ASSERT_EQUAL(1, every);
      // And never more than needed.
      if (every > 1) TEST_ASSERT_TRUE(cap * (every - 1) * period < AUTO_MIN_LOG_MS);
    }
  }
  // The usual cases: 25 ms and 10 ms, one or three wheels, every cycle.
  TEST_ASSERT_EQUAL(1, baseDecimationFast(OMNI_SIZE, 25, flash.size(), AUTO_MIN_LOG_MS));
  TEST_ASSERT_EQUAL(1, baseDecimationFast(OMNI_SIZE, 10, flash.size(), AUTO_MIN_LOG_MS));
  TEST_ASSERT_EQUAL(1, baseDecimationFast(SINGLE_SIZE, 2, flash.size(), AUTO_MIN_LOG_MS));
  // The EEPROM would have kept 1 of 8 at 25 ms (three wheels).
  TEST_ASSERT_EQUAL(8, baseDecimation(OMNI_SIZE, 25));
}

void test_every_control_cycle_is_logged_with_one_wheel() {
  RamStore flash(AUTO_LOG_BYTES, true);
  autonomo::useStore(&flash);
  SimulatedBoard p;
  p.start();
  cmd(p, "ganancias 10 360 0");
  const std::string armed = cmd(p, "auto pid 6 3 1500 1500");
  TEST_ASSERT_TRUE(contains(armed, "# OK auto armada"));
  TEST_ASSERT_TRUE(contains(armed, "guarda 1 de cada 1 cada 25 ms"));
  LogRecorder rec;
  const uint32_t ran = runAutonomous(p, rec, flash, 20000);
  TEST_ASSERT_EQUAL(0, rec.dropped());
  std::string out;
  TEST_ASSERT_TRUE(autonomo::dump(p.tests(), flash, collect, &out));
  const size_t rows = dumpedRows(out);
  // One row per 25 ms control cycle (the first one at t=0).
  TEST_ASSERT_TRUE(rows + 3 >= ran / 25 && rows <= ran / 25 + 3);
  TEST_ASSERT_TRUE(contains(out, "# EEPROM filas="));
  TEST_ASSERT_TRUE(contains(out, "# FIN modo=pid motivo=fin"));
}

void test_a_30_second_three_wheel_test_at_10_ms_keeps_every_cycle() {
  RamStore flash(AUTO_LOG_BYTES, true);
  autonomo::useStore(&flash);
  SimulatedBoard p;
  p.start();
  cmd(p, "ganancias 10 360 0");
  cmd(p, "periodo 10");
  cmd(p, "despues 10000");                      // the sequence + 10 s of stopping
  cmd(p, "auto secuencia");
  LogRecorder rec;
  const uint32_t ran = runAutonomous(p, rec, flash, 60000);
  TEST_ASSERT_TRUE(ran >= 30000);
  TEST_ASSERT_EQUAL(0, rec.dropped());
  TEST_ASSERT_FALSE(rec.full());
  TEST_ASSERT_EQUAL(1, rec.baseDecimation());
  std::string out;
  TEST_ASSERT_TRUE(autonomo::dump(p.tests(), flash, collect, &out));
  const size_t rows = dumpedRows(out);
  TEST_ASSERT_TRUE(rows + 3 >= ran / 10 && rows <= ran / 10 + 3);
  // The rows were written in chunks, never a byte at a time.
  TEST_ASSERT_TRUE(flash.bulkWrites() > 10);
  TEST_ASSERT_TRUE(flash.biggestChunk() <= 4096);
}

void test_a_short_period_keeps_one_of_n_to_cover_30_s() {
  RamStore flash(AUTO_LOG_BYTES, true);
  autonomo::useStore(&flash);
  SimulatedBoard p;
  p.start();
  cmd(p, "ganancias 10 360 0");
  cmd(p, "periodo 2");
  const std::string armed = cmd(p, "auto omni 0.2 0 0 2000");
  // 6547 rows x 2 ms = 13 s: it keeps 1 of 3, which covers 39 s.
  TEST_ASSERT_TRUE(contains(armed, "guarda 1 de cada 3 cada 2 ms"));
  TEST_ASSERT_TRUE(contains(armed, "cubre ~39 s"));
}

void test_the_ring_does_not_overflow_with_a_loop_that_runs_every_5_ms() {
  RamStore flash(AUTO_LOG_BYTES, true);
  autonomo::useStore(&flash);
  SimulatedBoard p;
  p.start();
  cmd(p, "ganancias 10 360 0");
  cmd(p, "periodo 5");                           // the fastest sensible period with three wheels
  TEST_ASSERT_TRUE(contains(cmd(p, "auto omni 0.2 0 0 4000"), "guarda 1 de cada 1 cada 5 ms"));
  LogRecorder rec;
  runAutonomous(p, rec, flash, 20000);
  TEST_ASSERT_EQUAL(0, rec.dropped());
  TEST_ASSERT_TRUE(rec.rows() > 700);
}

// ---------------------------------------------------------------------------
// Same format as the Mega: volcar prints the same lines
// ---------------------------------------------------------------------------

void test_volcar_prints_the_same_lines_as_the_mega() {
  std::string mega_dump, flash_dump;
  RamStore mega(logrec::EEPROM_SIZE, false);
  RamStore flash(AUTO_LOG_BYTES, true);
  for (int k = 0; k < 2; ++k) {
    autonomo::ByteStore& store = (k == 0) ? static_cast<autonomo::ByteStore&>(mega)
                                          : static_cast<autonomo::ByteStore&>(flash);
    autonomo::useStore(&store);
    SimulatedBoard p;
    p.start();
    cmd(p, "ganancias 10 360 0");
    cmd(p, "auto pid 6 3 1500 1500");
    LogRecorder rec;
    TEST_ASSERT_EQUAL(static_cast<int>(autonomo::StartResult::Started),
                      static_cast<int>(autonomo::start(p.tests(), store, rec)));
    while (p.tests().running()) {
      p.tick();
      for (int i = 0; i < 40; ++i) rec.service();
    }
    autonomo::finish(p.tests(), rec);
    autonomo::dump(p.tests(), store, collect, k == 0 ? &mega_dump : &flash_dump);
  }
  const std::vector<std::string> a = lines(mega_dump);
  const std::vector<std::string> b = lines(flash_dump);
  std::set<std::string> in_flash(b.begin(), b.end());
  size_t shared = 0, mega_rows = 0;
  for (const std::string& l : a) {
    if (l.empty() || l[0] == '#' || l.rfind("tiempo_ms", 0) == 0) continue;
    ++mega_rows;
    if (in_flash.count(l) != 0) ++shared;
  }
  TEST_ASSERT_TRUE(mega_rows > 20);
  TEST_ASSERT_EQUAL(mega_rows, shared);           // every Mega row is also a row of the flash log
  TEST_ASSERT_TRUE(dumpedRows(flash_dump) > 2 * dumpedRows(mega_dump));   // and the flash has more
  // The same header and the same closing line.
  TEST_ASSERT_TRUE(contains(flash_dump, "# INICIO modo=pid\n"));
  TEST_ASSERT_TRUE(contains(mega_dump, "# EEPROM filas="));
  TEST_ASSERT_TRUE(contains(flash_dump, "# EEPROM filas="));
}

void test_a_store_that_cannot_open_says_so() {
  RamStore broken(0, true);
  autonomo::useStore(&broken);
  SimulatedBoard p;
  p.start();
  TEST_ASSERT_TRUE(
      contains(cmd(p, "auto pid 6 3 1500 1500"), "# ERROR no puedo abrir el almacenamiento"));
  TEST_ASSERT_TRUE(contains(cmd(p, "volcar"), "# ERROR no hay datos"));
}

// ---------------------------------------------------------------------------
// Power cut
// ---------------------------------------------------------------------------

void test_a_cut_test_keeps_the_rows_that_reached_the_file() {
  RamStore flash(AUTO_LOG_BYTES, true);
  LogRecorder rec;
  OmniRow row{};
  row.mode = "omni";
  rec.begin(flash, ROW_OMNI, static_cast<uint8_t>(Mode::Omni), 1, 25, 7.4f);
  for (uint32_t i = 0; i < 300; ++i) {
    row.t_ms = i * 25;
    rec.onRow(row);
    if (i % 5 == 4) rec.service();
  }
  // Power cut here: no finish(). 300 rows = 15000 bytes; the chunks of 4096 that were written
  // are in the file, the rest was in RAM.
  LogHeader h;
  TEST_ASSERT_TRUE(autonomo::loadHeader(flash, h));
  TEST_ASSERT_EQUAL(STATE_RUNNING, h.state);
  TEST_ASSERT_TRUE(h.rows > 150 && h.rows < 300);
  TEST_ASSERT_EQUAL((flash.length() - DATA_ADDR) / OMNI_SIZE, h.rows);

  SimulatedBoard p;
  p.start();
  std::string out;
  autonomo::dump(p.tests(), flash, collect, &out);
  TEST_ASSERT_TRUE(contains(out, "# AVISO la prueba no termino"));
  TEST_ASSERT_EQUAL(h.rows, dumpedRows(out));
}

void test_a_new_run_forgets_the_rows_of_the_old_one() {
  RamStore flash(AUTO_LOG_BYTES, true);
  LogRecorder a;
  SingleRow row{};
  row.mode = "pid";
  a.begin(flash, ROW_SINGLE, static_cast<uint8_t>(Mode::PID), 1, 25, 7.4f);
  for (int i = 0; i < 2000; ++i) {
    row.t_ms = i;
    a.onRow(row);
    if (i % 3 == 0) a.service();
  }
  a.finish("fin", 0, 0);
  TEST_ASSERT_TRUE(flash.length() > 20000);
  LogRecorder b;
  b.begin(flash, ROW_SINGLE, static_cast<uint8_t>(Mode::PID), 1, 25, 7.4f);
  TEST_ASSERT_EQUAL(DATA_ADDR, flash.length());     // cut to the start of the rows
}

// ---------------------------------------------------------------------------
// Boot sequence
// ---------------------------------------------------------------------------

namespace {
void arm(SimulatedBoard& p, autonomo::ByteStore& store,
         const char* line = "auto pid 6 3 1000 1000") {
  autonomo::useStore(&store);
  cmd(p, "ganancias 10 360 0");
  TEST_ASSERT_TRUE(contains(cmd(p, line), "# OK auto armada"));
}
}  // namespace

void test_boot_waits_5_s_then_runs_once_and_the_led_follows() {
  RamStore flash(AUTO_LOG_BYTES, true);
  SimulatedBoard p;
  p.start();
  arm(p, flash);
  Boot b;
  TEST_ASSERT_EQUAL(st(Boot::State::Waiting), st(b.begin(flash, Why::None, 1000)));
  p.tick();
  TEST_ASSERT_TRUE(contains(p.takeOutput(), "# AUTO prueba armada"));
  // Slow blink (500 ms) while waiting.
  TEST_ASSERT_FALSE(b.led(1000, false));
  TEST_ASSERT_TRUE(b.led(1500, false));
  TEST_ASSERT_FALSE(b.led(2000, false));
  // Nothing before 5 s...
  TEST_ASSERT_EQUAL(todo(Boot::Todo::Nothing), todo(b.poll(5999, 0, false)));
  // ...then it asks to start. The board (the control task on the ESP32) does it later.
  TEST_ASSERT_EQUAL(todo(Boot::Todo::Start), todo(b.poll(6000, 0, false)));
  TEST_ASSERT_EQUAL(st(Boot::State::Starting), st(b.state()));
  TEST_ASSERT_EQUAL(todo(Boot::Todo::Nothing), todo(b.poll(6005, 0, false)));
  TEST_ASSERT_TRUE(b.led(6005, false));
  b.startTest(p.tests());
  TEST_ASSERT_EQUAL(st(Boot::State::Running), st(b.state()));
  TEST_ASSERT_TRUE(p.tests().running());

  uint32_t now = 6010;
  Boot::Todo t = Boot::Todo::Nothing;
  p.takeOutput();
  while (t != Boot::Todo::Finish && now < 20000) {
    for (int k = 0; k < 5; ++k) p.tick();
    now += 5;
    t = b.poll(now, 0, p.tests().running());
    TEST_ASSERT_TRUE(b.led(now, p.tests().running()));      // on while it runs
  }
  TEST_ASSERT_EQUAL(todo(Boot::Todo::Finish), todo(t));
  TEST_ASSERT_EQUAL(st(Boot::State::Finishing), st(b.state()));
  // Muted while it ran: the sim's output queue got nothing.
  TEST_ASSERT_EQUAL_STRING("", p.takeOutput().c_str());
  b.finishTest(p.tests());
  TEST_ASSERT_EQUAL(st(Boot::State::Done), st(b.state()));
  p.tick();
  TEST_ASSERT_TRUE(contains(p.takeOutput(), "# AUTO termino: fin"));
  // Fast blink (100 ms) at the end.
  TEST_ASSERT_FALSE(b.led(1000, false));
  TEST_ASSERT_TRUE(b.led(1100, false));

  // It ran once: it is disarmed, the log is there.
  autonomo::AutoConfig cfg;
  TEST_ASSERT_TRUE(autonomo::loadConfig(flash, cfg));
  TEST_ASSERT_EQUAL(0, cfg.enabled);
  std::string out;
  TEST_ASSERT_TRUE(autonomo::dump(p.tests(), flash, collect, &out));
  TEST_ASSERT_TRUE(dumpedRows(out) > 30);
  // Nothing more happens after Done.
  TEST_ASSERT_EQUAL(todo(Boot::Todo::Nothing), todo(b.poll(now + 60000, 0, false)));
}

void test_any_byte_during_the_wait_cancels_the_start() {
  RamStore flash(AUTO_LOG_BYTES, true);
  SimulatedBoard p;
  p.start();
  arm(p, flash);
  Boot b;
  b.begin(flash, Why::None, 0);
  p.tick();
  p.takeOutput();
  TEST_ASSERT_EQUAL(todo(Boot::Todo::Nothing), todo(b.poll(2000, 0, false)));
  TEST_ASSERT_EQUAL(todo(Boot::Todo::Nothing), todo(b.poll(2500, 1, false)));   // one byte
  TEST_ASSERT_EQUAL(st(Boot::State::Idle), st(b.state()));
  p.tick();
  TEST_ASSERT_TRUE(contains(p.takeOutput(), "# AUTO cancelada"));
  // Past the 5 s nothing starts, and it is still armed for the next power-on.
  TEST_ASSERT_EQUAL(todo(Boot::Todo::Nothing), todo(b.poll(9000, 5, false)));
  TEST_ASSERT_FALSE(p.tests().running());
  autonomo::AutoConfig cfg;
  TEST_ASSERT_TRUE(autonomo::loadConfig(flash, cfg));
  TEST_ASSERT_EQUAL(1, cfg.enabled);
  TEST_ASSERT_FALSE(b.led(9000, false));
}

void test_a_byte_counted_before_the_first_poll_also_cancels() {
  RamStore flash(AUTO_LOG_BYTES, true);
  SimulatedBoard p;
  p.start();
  arm(p, flash);
  Boot b;
  b.begin(flash, Why::None, 0);
  // The serial task had already counted a byte when loop() first looks at it, even after the
  // 5 s have passed: cancelled, not started.
  TEST_ASSERT_EQUAL(todo(Boot::Todo::Nothing), todo(b.poll(5000, 3, false)));
  TEST_ASSERT_EQUAL(st(Boot::State::Idle), st(b.state()));
}

void test_an_open_usb_or_an_external_reset_does_not_start_it() {
  RamStore flash(AUTO_LOG_BYTES, true);
  SimulatedBoard p;
  p.start();
  arm(p, flash);
  p.takeOutput();
  Boot usb;
  TEST_ASSERT_EQUAL(st(Boot::State::Idle), st(usb.begin(flash, Why::UsbOpen, 0)));
  p.tick();
  TEST_ASSERT_TRUE(contains(p.takeOutput(), "el USB esta abierto"));
  Boot reset;
  TEST_ASSERT_EQUAL(st(Boot::State::Idle), st(reset.begin(flash, Why::ExternalReset, 0)));
  p.tick();
  TEST_ASSERT_TRUE(contains(p.takeOutput(), "reset externo"));
  TEST_ASSERT_EQUAL(todo(Boot::Todo::Nothing), todo(usb.poll(60000, 0, false)));
}

void test_nothing_armed_means_nothing_to_wait_for() {
  RamStore flash(AUTO_LOG_BYTES, true);
  autonomo::useStore(&flash);
  Boot b;
  TEST_ASSERT_EQUAL(st(Boot::State::Idle), st(b.begin(flash, Why::None, 0)));
  TEST_ASSERT_EQUAL(todo(Boot::Todo::Nothing), todo(b.poll(60000, 0, false)));
  TEST_ASSERT_FALSE(b.led(0, false));
  TEST_ASSERT_TRUE(b.led(0, true));                 // a test from the computer lights it
}

void test_the_internal_start_commands_do_nothing_unless_the_boot_asks() {
  RamStore flash(AUTO_LOG_BYTES, true);
  SimulatedBoard p;
  p.start();
  arm(p, flash);
  cmd(p, "_auto_arrancar");                         // someone typed it: the boot is idle
  TEST_ASSERT_FALSE(p.tests().running());
  cmd(p, "_auto_fin");
  TEST_ASSERT_FALSE(p.tests().running());
}

void test_auto_off_and_estado_work_on_the_file() {
  RamStore flash(AUTO_LOG_BYTES, true);
  SimulatedBoard p;
  p.start();
  arm(p, flash);
  TEST_ASSERT_TRUE(contains(cmd(p, "auto estado"), "# AUTO armada: 'pid 6 3 1000 1000'"));
  TEST_ASSERT_TRUE(contains(cmd(p, "auto off"), "# OK auto desactivada"));
  TEST_ASSERT_TRUE(contains(cmd(p, "auto estado"), "# AUTO desarmada"));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_the_file_covers_at_least_30_s_at_every_period);
  RUN_TEST(test_every_control_cycle_is_logged_with_one_wheel);
  RUN_TEST(test_a_30_second_three_wheel_test_at_10_ms_keeps_every_cycle);
  RUN_TEST(test_a_short_period_keeps_one_of_n_to_cover_30_s);
  RUN_TEST(test_the_ring_does_not_overflow_with_a_loop_that_runs_every_5_ms);
  RUN_TEST(test_volcar_prints_the_same_lines_as_the_mega);
  RUN_TEST(test_a_store_that_cannot_open_says_so);
  RUN_TEST(test_a_cut_test_keeps_the_rows_that_reached_the_file);
  RUN_TEST(test_a_new_run_forgets_the_rows_of_the_old_one);
  RUN_TEST(test_boot_waits_5_s_then_runs_once_and_the_led_follows);
  RUN_TEST(test_any_byte_during_the_wait_cancels_the_start);
  RUN_TEST(test_a_byte_counted_before_the_first_poll_also_cancels);
  RUN_TEST(test_an_open_usb_or_an_external_reset_does_not_start_it);
  RUN_TEST(test_nothing_armed_means_nothing_to_wait_for);
  RUN_TEST(test_the_internal_start_commands_do_nothing_unless_the_boot_asks);
  RUN_TEST(test_auto_off_and_estado_work_on_the_file);
  return UNITY_END();
}

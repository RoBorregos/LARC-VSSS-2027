// placa_simulada.cpp

#include "sim/placa_simulada.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include "bateria_adc.h"
#include "hw_puente.h"
#include "telemetria.h"

// ============================================================================
// The board functions pruebas.cpp calls. On the ESP32-S3 they're in
// src/hw_puente.cpp and src/bateria_adc.cpp; here they talk to the simulated board.
// ============================================================================

void bridgesShutdownAll() {
  if (sim::SimulatedBoard::current()) sim::SimulatedBoard::current()->setStby(false);
}

void bridgesEnable(bool enabled_flag) {
  if (sim::SimulatedBoard::current()) sim::SimulatedBoard::current()->setStby(enabled_flag);
}

// Like today's PCB: no battery divider.
bool batteryADCAvailable() { return false; }
float batteryReadADC() { return -1.0f; }

namespace sim {

// ============================================================================
// SimCounter
// ============================================================================

int64_t SimCounter::absoluteCount() const {
  if (motor_ == nullptr) return 0;
  const double edges = motor_->turns() * static_cast<double>(motor_->model.real_ppr) *
                         static_cast<double>(control::modeFactor(mode_));
  return static_cast<int64_t>(std::floor(edges));
}

bool SimCounter::setMode(control::EncoderMode mode) {
  if (control::modeOwnDirection(mode) && !channel_b_) return false;   // x4 and x2d read B
  mode_ = mode;
  clear();
  return true;
}

int32_t SimCounter::readAndClear() {
  const int64_t now = absoluteCount();
  int64_t d = now - last_count_;
  last_count_ = now;
  if (control::modeOwnDirection(mode_)) {
    // Quadrature (x4) or direction from B (x2d): signed, in the shaft's direction (flipped if A/B are swapped).
    if (motor_ && motor_->ab_swapped) d = -d;
  } else {
    // x1/x2 count edges of channel A only: always up, whichever way it turns.
    if (d < 0) d = -d;
  }
  return static_cast<int32_t>(d);
}

void SimCounter::clear() {
  last_count_ = absoluteCount();
  if (clock_) last_read_us_ = *clock_;
}

// What the Mega's interrupts would report: the counts, how many edges made them, and when the
// last one happened. The last edge is placed by interpolation: the shaft is `frac` of the way
// to its next edge, and it moves at its current speed.
void SimCounter::readWindow(control::EdgeWindow& w) {
  w.counts = readAndClear();
  w.edges = static_cast<uint16_t>(w.counts < 0 ? -w.counts : w.counts);
  w.last_edge_us = 0;
  w.now_us = 0;
  if (clock_ == nullptr || motor_ == nullptr) return;
  const int64_t now = *clock_;
  w.now_us = static_cast<uint32_t>(now);
  if (w.edges > 0) {
    const double k = static_cast<double>(motor_->model.real_ppr) *
                       static_cast<double>(control::modeFactor(mode_));
    const double e = motor_->turns() * k;
    const double frac = e - std::floor(e);
    const double speed = std::fabs(static_cast<double>(motor_->electricalRps())) * k;   // edges per second
    double since_s = 0.0;
    if (speed > 1e-9) since_s = ((motor_->electricalRps() >= 0.0f) ? frac : (1.0 - frac)) / speed;
    int64_t t = now - static_cast<int64_t>(since_s * 1e6);
    if (t < last_read_us_) t = last_read_us_;
    w.last_edge_us = static_cast<uint32_t>(t);
  }
  last_read_us_ = now;
}

// ============================================================================
// SimulatedBoard
// ============================================================================

SimulatedBoard* SimulatedBoard::current_ = nullptr;

SimulatedBoard::SimulatedBoard(const SimOptions& options) : opts_(options) {
  current_ = this;
  for (int i = 0; i < NUM_WHEELS; ++i) {
    motors_[i].model.gain = opts_.gain[i];
    motors_[i].model.real_ppr = opts_.real_ppr;
    motors_[i].mounted_mirrored = opts_.mirrored[i];
    motors_[i].ab_swapped = opts_.ab_swapped[i];
    counters_[i].connect(&motors_[i], opts_.has_channel_b);
    counters_[i].setClock(&now_us_, opts_.edge_timestamps);
    bridges_[i].connect(&motors_[i]);
  }
}

SimulatedBoard::~SimulatedBoard() {
  if (current_ == this) current_ = nullptr;
}

void SimulatedBoard::start() {
  current_ = this;
  // The same order as setup() in main.cpp.
  bridgesShutdownAll();
  telemetry::init(48);
  for (int i = 0; i < NUM_WHEELS; ++i) {
    wheels_[i].init(&counters_[i], &bridges_[i], PULSES_PER_REV, FILTER_ALPHA,
                       MOTOR_INVERTED[i], ENCODER_INVERTED[i]);
  }
  tests_.init(wheels_);
  telemetry::text("\n# LISTO test_pid_motor (SIMULADA, 3 ruedas). Prueba de una rueda: %s (%s). "
                    "Escribe 'ayuda'.\n",
                    WHEEL_PINS[TEST_WHEEL].name, WHEEL_PINS[TEST_WHEEL].location);
  tests_.printConfig();
  scheduler_.init(&tests_, now_us_, opts_.clock);
  drainTelemetry();
}

void SimulatedBoard::send(const std::string& line) { pending_.push_back(line); }

void SimulatedBoard::tick() {
  current_ = this;
  constexpr int64_t TICK_US = TICK_PERIOD_MS * 1000;

  // 1) The world moves for 5 ms with the levels the firmware left on the pins.
  checkStall();
  for (auto& m : motors_) m.advance(TICK_US * 1e-6f, opts_.vbat, stby_);
  now_us_ += TICK_US;

  // 2) The control task's tick, the same code as on the board.
  scheduler_.beginTick(now_us_);
  for (std::string& line : pending_) {
    // The serial task cuts lines at 95 characters, like LINE_LENGTH - 1.
    char buf[96];
    std::snprintf(buf, sizeof(buf), "%s", line.c_str());
    scheduler_.command(buf);
  }
  pending_.clear();
  scheduler_.endTick();

  // 3) What the serial task would print.
  drainTelemetry();
}

void SimulatedBoard::advance(uint32_t ms, bool ping) {
  const uint32_t end_ms = timeMs() + ms;
  uint32_t next_ping = timeMs();
  while (timeMs() < end_ms) {
    if (ping && timeMs() >= next_ping) {
      send("ping");
      next_ping = timeMs() + 250;
    }
    tick();
  }
}

bool SimulatedBoard::runUntilEnd(uint32_t max_ms, bool ping) {
  const size_t from = total_.size();
  const uint32_t end_ms = timeMs() + max_ms;
  uint32_t next_ping = timeMs();
  while (timeMs() < end_ms) {
    if (ping && timeMs() >= next_ping) {
      send("ping");
      next_ping = timeMs() + 250;
    }
    tick();
    if (total_.find("# FIN", from) != std::string::npos) return true;
  }
  return false;
}

std::string SimulatedBoard::takeOutput() {
  std::string s;
  s.swap(new_output_);
  return s;
}

void SimulatedBoard::drainTelemetry() {
  Output s;
  char buf[TEXT_MAX + 64];
  while (telemetry::receive(s, 0)) {
    const size_t n = telemetry::formatOutput(s, buf, sizeof(buf));
    new_output_.append(buf, n);
    total_.append(buf, n);
    if (s.type == OutputType::Text && std::strncmp(s.text, "# INICIO", 8) == 0) {
      test_start_us_ = now_us_;
    }
  }
}

void SimulatedBoard::checkStall() {
  const int i = opts_.stall_wheel;
  if (i < 0 || i >= NUM_WHEELS) return;
  bool stall = false;
  if (test_start_us_ >= 0) {
    const int64_t t = (now_us_ - test_start_us_) / 1000;
    stall = t >= opts_.stall_from_ms && t < opts_.stall_until_ms;
  }
  motors_[i].stall = stall;
}

}  // namespace sim

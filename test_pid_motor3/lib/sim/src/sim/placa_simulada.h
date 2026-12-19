// placa_simulada.h
// The whole test firmware running on the computer, with three simulated motors
// instead of the real board. It uses the SAME code as the ESP32-S3 for everything
// except the hardware:
//
//   same:     lib/control (PID, encoder, driver, Wheel, kinematics, safety)
//             src/pruebas.cpp, src/comandos.cpp, src/planificador.cpp,
//             src/telemetria_formato.cpp (so the text and the CSV are identical)
//   replaced: PCNT        → SimCounter (pulses from MotorSim's shaft)
//             LEDC + GPIO → SimBridge (levels go to MotorSim)
//             STBY, ADC   → bridgesEnable() / batteryReadADC() in placa_simulada.cpp
//             FreeRTOS queues + esp_timer → a plain loop with a fake clock (5 ms ticks)
//
// What it can catch: commands, the test sequences, the CSV and "#" messages, the
// safety logic, the timing between encoder and control, the kinematics end to end.
// What it can't: anything electrical (noise, current, the real PCNT/LEDC, the real
// motors' numbers) and the real timing of two cores. The board still has the last word.
//
// It's used by test/test_firmware (unit tests) and by the "simulada" program
// (pio run -e sim) that tools/placa_simulada.py drives for prueba_pid.py / prueba_omni.py --sim.

#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "config.h"
#include "control/encoder.h"
#include "control/motor_driver.h"
#include "control/rueda.h"
#include "planificador.h"
#include "pruebas.h"
#include "sim/motor.h"

namespace sim {

struct SimOptions {
  float vbat = 7.4f;                      // what the battery really has
  float gain[NUM_WHEELS] = {1.0f, 1.0f, 1.0f};
  bool mirrored[NUM_WHEELS] = {false, false, false};      // motor mounted mirrored
  bool ab_swapped[NUM_WHEELS] = {false, false, false};   // encoder A/B swapped
  bool has_channel_b = true;                    // false = as if B weren't wired (x4 refused)
  float real_ppr = 294.0f;                // pulses per wheel turn the motors really give
  // The counter stamps every edge (like the Mega's interrupts do): needed by "velocidad tiempo".
  // false = like the ESP32's PCNT, which has no stamps.
  bool edge_timestamps = true;
  // The clock the scheduler times the control cycle with (nullptr = no timing, like before).
  // The tests give it a fake one that moves by a fixed step on every call.
  Scheduler::Clock clock = nullptr;
  // Hold wheel stall_wheel still from stall_from_ms to stall_until_ms after "# INICIO".
  int stall_wheel = -1;
  uint32_t stall_from_ms = 0;
  uint32_t stall_until_ms = 0;
};

// The PCNT stand-in: counts whole pulses of MotorSim's shaft in x1, x2 or x4.
class SimCounter : public control::PulseCounter {
 public:
  void connect(const MotorSim* motor, bool has_channel_b) { motor_ = motor; channel_b_ = has_channel_b; clear(); }
  // The board's clock (microseconds) and whether this counter stamps edges.
  void setClock(const int64_t* now_us, bool stamps) { clock_ = now_us; stamps_ = stamps; }
  bool setMode(control::EncoderMode mode) override;
  int32_t readAndClear() override;
  void clear() override;
  bool hasTimestamps() const override { return stamps_ && clock_ != nullptr; }
  void setTimestamps(bool) override {}
  void readWindow(control::EdgeWindow& w) override;

 private:
  int64_t absoluteCount() const;
  const MotorSim* motor_ = nullptr;
  bool channel_b_ = true;
  control::EncoderMode mode_ = control::EncoderMode::X1;
  int64_t last_count_ = 0;
  const int64_t* clock_ = nullptr;
  bool stamps_ = false;
  int64_t last_read_us_ = 0;
};

// The LEDC + GPIO stand-in: hands the levels to the motor.
class SimBridge : public control::BridgePins {
 public:
  void connect(MotorSim* motor) { motor_ = motor; }
  void write(const control::BridgeLevels& n) override { if (motor_) motor_->setLevels(n); }

 private:
  MotorSim* motor_ = nullptr;
};

class SimulatedBoard {
 public:
  explicit SimulatedBoard(const SimOptions& options = SimOptions{});
  ~SimulatedBoard();
  SimulatedBoard(const SimulatedBoard&) = delete;
  SimulatedBoard& operator=(const SimulatedBoard&) = delete;

  // setup(): the same steps as main.cpp.
  void start();

  // A line typed on the serial port. It reaches the firmware on the next tick.
  void send(const std::string& line);
  // One 5 ms tick: physics, then the same steps as the control task.
  void tick();
  // ping = true sends "ping" every 250 ms, like the Python scripts do.
  void advance(uint32_t ms, bool ping);
  // Runs until the firmware prints "# FIN" (true) or max_ms goes by (false).
  bool runUntilEnd(uint32_t max_ms, bool ping);

  // What the firmware printed since the last call (and everything, for the tests).
  std::string takeOutput();
  const std::string& allOutput() const { return total_; }

  uint32_t timeMs() const { return static_cast<uint32_t>(now_us_ / 1000); }
  bool stby() const { return stby_; }
  MotorSim& motor(int i) { return motors_[i]; }
  control::Wheel& wheel(int i) { return wheels_[i]; }
  TestRunner& tests() { return tests_; }
  const SimOptions& options() const { return opts_; }

  // For the free functions in placa_simulada.cpp (bridgesEnable, ...).
  static SimulatedBoard* current() { return current_; }
  void setStby(bool enabled_flag) { stby_ = enabled_flag; }

 private:
  void drainTelemetry();
  void checkStall();

  static SimulatedBoard* current_;

  SimOptions opts_;
  MotorSim motors_[NUM_WHEELS];
  SimCounter counters_[NUM_WHEELS];
  SimBridge bridges_[NUM_WHEELS];
  control::Wheel wheels_[NUM_WHEELS];
  TestRunner tests_;
  Scheduler scheduler_;

  std::vector<std::string> pending_;
  std::string new_output_;
  std::string total_;
  int64_t now_us_ = 0;
  int64_t test_start_us_ = -1;   // when the last "# INICIO" came out
  bool stby_ = false;
};

}  // namespace sim

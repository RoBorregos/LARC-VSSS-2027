// motor.h
// A simulated N20 motor + wheel + encoder, for the computer-side board (placa_simulada.h).
// It isn't meant to be exact. It's meant to behave like the real thing in the ways
// the firmware cares about: it needs a minimum voltage to start, it takes ~0.25 s
// to reach speed, it coasts slower than it brakes, and its encoder gives whole
// pulses on the motor shaft (so mounting and A/B order matter, like on the robot).
//
// Every number here is an ASSUMPTION, picked from the datasheet and from your
// simulator (control_simulation/simulador_motor_pid.py, REALISTIC_PLANT):
//   530 RPM at 6 V with no load → 1.47 RPS per volt
//   τ = 0.25 s, dead zone ≈ 30 PWM and friction ≈ 10 PWM at 7.4 V
//
// Two speeds you'll see below:
//   "electrical": the direction the bridge drives it (IN1 = H → positive).
//   "robot": electrical, flipped if the motor is mounted mirrored. That's the
//            convention of robot.py and of the firmware's CSV.

#pragma once
#include <cstdint>

#include "control/motor_driver.h"

namespace sim {

struct MotorModel {
  float rps_per_volt = 530.0f / 60.0f / 6.0f;   // datasheet, no load
  float tau_s = 0.25f;         // driven or braking: the terminals are connected
  float tau_coast_s = 0.8f;    // coasting (IN1 = IN2 = L or STBY low): only friction
  float v_dead_zone = 0.85f; // below this average voltage it doesn't push (~30 PWM at 7.4 V)
  float v_friction = 0.30f;    // Coulomb friction, in volts (~10 PWM at 7.4 V)
  float gain = 1.0f;       // no two N20 are equal; 1.0 = datasheet
  float real_ppr = 294.0f;     // pulses per wheel turn on channel A (7 x 42)
};

class MotorSim {
 public:
  MotorModel model;
  bool mounted_mirrored = false;   // the physical truth; "invertir" should match it
  bool ab_swapped = false;        // channel A/B swapped: only shows in x4
  bool stall = false;            // something holds the wheel still

  // What the bridge pins say right now (from the firmware, through SimBridge).
  void setLevels(const control::BridgeLevels& n) { levels_ = n; }
  const control::BridgeLevels& levels() const { return levels_; }

  // Advances the physics dt_s seconds (1 ms steps).
  void advance(float dt_s, float vbat, bool stby);

  float electricalRps() const { return rps_; }
  float rpsRobot() const { return mounted_mirrored ? -rps_ : rps_; }
  // Accumulated turns, electrical direction (what the encoder on the shaft sees).
  double turns() const { return turns_; }
  // Volts across the motor (average), for the record.
  float voltage() const { return v_applied_; }

 private:
  control::BridgeLevels levels_{false, false, 0};
  float rps_ = 0.0f;
  double turns_ = 0.0;
  float v_applied_ = 0.0f;
};

}  // namespace sim

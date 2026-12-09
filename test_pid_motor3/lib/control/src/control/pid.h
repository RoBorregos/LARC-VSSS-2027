// pid.h
// The wheel-speed PID. It follows the logic of the team's PID.cpp (robot_camion)
// step by step, so you can compare them side by side. What I changed:
//   * float instead of double: the ESP32-S3 FPU only speeds up float.
//   * dt comes from the caller, measured with esp_timer_get_time(), instead of
//     millis() inside the PID. That way it's precise to the microsecond and the
//     PID can be tested on a computer with made-up dt values.
//   * I store the integral already multiplied by Ki. If someone changes Ki in
//     the middle of a run, the I term doesn't jump (bumpless transfer).
//   * Three optional fixes. With all three off, it behaves like the original.
//
// It doesn't touch any hardware, so it lives in lib/control and has unit tests.

#pragma once
#include <cstdint>

namespace control {

// PID_ACCEPT_POSITIVES_ONLY / PID_ACCEPT_NEGATIVES_ONLY of the original.
enum class Direction : uint8_t { PositiveOnly, NegativeOnly };

// The fields keep the names of PID::PidParameters so you can match them.
struct PIDParams {
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;   // I leave it at 0: the derivative amplifies the encoder noise

  // 0 means "no limit", like the original. With 0 the anti-windup is OFF,
  // which is exactly how the robot runs today (max_output is never assigned).
  float max_output = 0.0f;
  float min_output = 0.0f;
  float error_threshold = 0.0f;   // inside this error band I don't integrate

  bool one_direction_only = false;
  bool reset_within_threshold = false;

  // --- Fixes (they don't exist in the robot) ---
  // Bug 1: on the first run, use max_output as the upper limit (not min_output).
  bool fix_clamp = false;
  // Bug 2: inside the threshold, don't call reset(); just stop integrating.
  bool fix_reset = false;
  // New: when one_direction_only cuts the output to 0 and the error keeps pushing
  // that way, don't integrate. Without it, the integral keeps "digging a hole"
  // while the output is stuck at 0, and it takes a while to climb out later.
  bool fix_one_dir = false;
};

class PID {
 public:
  PIDParams params;

  // PID::reset(): forget the memory and go back to first_run. Gains and limits stay.
  void reset();

  // PID::compute(). error = target - measured, in RPS. dt_s in seconds.
  // Returns the output (the PWM before it gets truncated to int).
  float compute(float error, float dt_s, Direction direction);

  // Freezes the integral (used by the stuck-wheel protection in "limitar" mode).
  void freezeIntegral(bool freeze) { frozen_ = freeze; }
  bool integralFrozen() const { return frozen_; }

  float output() const { return output_; }
  float p() const { return p_; }
  float i() const { return i_; }   // = Ki * integral of the error
  float d() const { return d_; }
  bool firstCycle() const { return first_cycle_; }
  // True when one_direction_only cut the output to 0 in the last calculation.
  bool clippedOneDirection() const { return clipped_; }

 private:
  float i_term_ = 0.0f;   // integral already multiplied by Ki
  float previous_error_ = 0.0f;
  float output_ = 0.0f;
  float p_ = 0.0f, i_ = 0.0f, d_ = 0.0f;   // only for the CSV
  bool first_cycle_ = true;
  bool frozen_ = false;
  bool clipped_ = false;
};

}  // namespace control

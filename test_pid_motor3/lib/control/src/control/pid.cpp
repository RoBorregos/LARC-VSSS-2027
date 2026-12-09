// pid.cpp
// The logic of PID.cpp, one block at a time. Each block says which lines of the
// original (robots_firmware/robot_camion/PID.cpp) it matches.

#include "control/pid.h"

#include <cmath>

namespace control {

namespace {
// Same clamp as PID.cpp (lines 28-32), with the same comparison order.
float limit(float v, float lo, float hi) {
  return (v < lo) ? lo : (hi < v) ? hi : v;
}
}  // namespace

// PID::reset() (PID.cpp 34-42).
void PID::reset() {
  i_term_ = 0.0f;
  previous_error_ = 0.0f;
  output_ = 0.0f;
  first_cycle_ = true;
  p_ = i_ = d_ = 0.0f;
  clipped_ = false;
}

// PID::compute() (PID.cpp 44-122).
float PID::compute(float error, float dt_s, Direction direction) {
  clipped_ = false;

  // --- First run (PID.cpp 47-66) ---
  // There's no dt yet, so it only uses P. No integral, no derivative.
  if (first_cycle_) {
    previous_error_ = error;
    first_cycle_ = false;

    float output = params.kp * error;
    p_ = output;
    i_ = 0.0f;
    d_ = 0.0f;

    if (params.min_output > 0.0f && std::fabs(output) < params.min_output) output = 0.0f;

    if (params.max_output > 0.0f) {
      // BUG 1 (PID.cpp 60): the original uses min_output as the upper limit.
      // With min_output = 0, any positive output of the first run comes out as 0.
      const float hi = params.fix_clamp ? params.max_output : params.min_output;
      output_ = limit(output, -params.max_output, hi);
    } else {
      output_ = output;
    }
    // Careful: the original leaves here without looking at one_direction_only.
    return output_;
  }

  // --- dt (PID.cpp 68-71) ---
  // The original returns when dt == 0 ms. Here dt comes in seconds.
  if (!(dt_s > 0.0f)) return output_;

  // --- P (PID.cpp 73) ---
  const float p = params.kp * error;

  // --- Do I integrate? (PID.cpp 74-86) ---
  bool integrate = true;

  // Dead band: if the error is tiny, it doesn't go into the integral.
  if (std::fabs(error) <= params.error_threshold) integrate = false;

  // Anti-windup: it looks at the output of the PREVIOUS cycle. If it was already
  // saturated and the error pushes the same way, I don't integrate. It only works
  // with max_output > 0; in the robot max_output = 0, so it's off there.
  if (params.max_output > 0.0f) {
    if ((output_ >= params.max_output && error > 0.0f) ||
        (output_ <= -params.max_output && error < 0.0f)) {
      integrate = false;
    }
  }

  // Stuck-wheel protection ("limitar" mode) freezes the integral.
  if (frozen_) integrate = false;

  // I add Ki * error * dt instead of error * dt: same result while Ki is
  // constant, but if Ki changes the I term stays where it was.
  const float i_before = i_term_;
  if (integrate) i_term_ += params.ki * error * dt_s;

  // --- D (PID.cpp 92-95) ---
  // Derivative of the ERROR (not of the measurement): it spikes when the target
  // changes. With kd = 0 it doesn't matter.
  const float d = params.kd * (error - previous_error_) / dt_s;

  float output = p + i_term_ + d;

  // --- Fix "unadir" (new) ---
  // If one_direction_only is going to cut this output to 0 and the error pushes
  // in that same direction, I undo this cycle's integration.
  if (params.one_direction_only && params.fix_one_dir && integrate) {
    const bool falls_below = (direction == Direction::PositiveOnly) && output < 0.0f && error < 0.0f;
    const bool rises_above = (direction == Direction::NegativeOnly) && output > 0.0f && error > 0.0f;
    if (falls_below || rises_above) {
      i_term_ = i_before;
      output = p + i_term_ + d;
    }
  }

  p_ = p;
  i_ = i_term_;
  d_ = d;

  // --- min_output (PID.cpp 99-103): if the output is very small, it goes to 0 ---
  if (params.min_output > 0.0f && std::fabs(output) < params.min_output) output = 0.0f;

  // --- Output limit (PID.cpp 105-109) ---
  if (params.max_output > 0.0f) {
    output_ = limit(output, -params.max_output, params.max_output);
  } else {
    output_ = output;
  }

  // --- One direction only (PID.cpp 111-114) ---
  // If the target is positive and the PID wants to go backwards, it stays at 0.
  if (params.one_direction_only) {
    if (direction == Direction::PositiveOnly && output_ < 0.0f) {
      output_ = 0.0f;
      clipped_ = true;
    }
    if (direction == Direction::NegativeOnly && output_ > 0.0f) {
      output_ = 0.0f;
      clipped_ = true;
    }
  }

  // --- BUG 2 (PID.cpp 116-121) ---
  // The original calls reset() after a SINGLE cycle inside the threshold. That
  // erases the integral, which is exactly what holds the PWM in a speed loop.
  const bool within_threshold =
      params.reset_within_threshold && (std::fabs(error) < params.error_threshold);

  if (within_threshold && !params.fix_reset) {
    reset();
  } else {
    previous_error_ = error;
  }
  return output_;
}

}  // namespace control

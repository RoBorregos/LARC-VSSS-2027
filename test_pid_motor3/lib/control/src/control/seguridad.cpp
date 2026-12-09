// seguridad.cpp

#include "control/seguridad.h"

namespace control {

const char* actionName(StallAction a) {
  return a == StallAction::Limit ? "limitar" : "apagar";
}

StallState StallDetector::update(int pwm_abs, int32_t pulses, float dt_s, int pwm_max) {
  if (state_ == StallState::Tripped) return state_;

  const int threshold = (cfg.pwm_threshold < pwm_max) ? cfg.pwm_threshold : pwm_max;
  const bool has_pulses = (pulses != 0);

  if (state_ == StallState::Normal) {
    if (pwm_abs >= threshold && !has_pulses) {
      no_pulses_s_ += dt_s;
    } else {
      no_pulses_s_ = 0.0f;
    }
    // I compare with a tiny margin so 30 x 10 ms counts as 300 ms even with float rounding.
    if (no_pulses_s_ >= cfg.time_s - 1e-4f) {
      if (cfg.action == StallAction::Shutdown) {
        state_ = StallState::Tripped;
      } else {
        state_ = StallState::Limited;
        limited_s_ = 0.0f;
        moving_s_ = 0.0f;
      }
    }
    return state_;
  }

  // Limited: the PWM is capped (usually below the threshold), so I can't use the
  // "high PWM, no pulses" rule anymore. Instead I wait for the wheel to move.
  limited_s_ += dt_s;
  if (has_pulses) {
    moving_s_ += dt_s;
  } else {
    moving_s_ = 0.0f;
  }
  if (moving_s_ >= cfg.release_s - 1e-4f) {
    state_ = StallState::Normal;
    no_pulses_s_ = 0.0f;
  } else if (limited_s_ >= cfg.max_limited_s - 1e-4f) {
    state_ = StallState::Tripped;   // stuck for too long: protect the motor
  }
  return state_;
}

void StallDetector::restart() {
  state_ = StallState::Normal;
  no_pulses_s_ = 0.0f;
  limited_s_ = 0.0f;
  moving_s_ = 0.0f;
}

bool SignDetector::update(int pwm, float rps, float dt_s) {
  if (tripped_) return true;
  const bool pushing = (pwm >= pwm_min) || (pwm <= -pwm_min);
  const bool mirrored = (pwm > 0 && rps < -rps_min) || (pwm < 0 && rps > rps_min);
  if (pushing && mirrored) {
    against_s_ += dt_s;
  } else {
    against_s_ = 0.0f;
  }
  if (against_s_ >= time_s - 1e-4f) tripped_ = true;
  return tripped_;
}

}  // namespace control

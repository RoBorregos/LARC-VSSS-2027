// seguridad.h
// The safety checks that don't need hardware:
//   * StallDetector: a wheel pushed hard (high PWM) that sends no pulses is stuck,
//     or its encoder cable came loose. It can shut down ("apagar", like before) or
//     cap the PWM and freeze the integral ("limitar"), which is what a robot in a
//     match would want after a crash.
//   * SignDetector: in x4 the sign comes from the encoder. If A/B are swapped, the
//     PID pushes, the wheel "goes backwards", the PID pushes harder... positive
//     feedback. This catches it and stops.
//   * Watchdog: if no command arrives for a while, everything goes to 0.

#pragma once
#include <cstdint>

namespace control {

enum class StallAction : uint8_t { Shutdown, Limit };
enum class StallState : uint8_t { Normal, Limited, Tripped };

const char* actionName(StallAction a);   // "apagar" / "limitar"

struct StallConfig {
  int pwm_threshold = 100;          // from this |PWM| up, no pulses = suspicious
  float time_s = 0.3f;         // suspicious for this long = stuck
  StallAction action = StallAction::Shutdown;
  int pwm_limit = 80;           // "limitar": PWM cap while stuck
  float max_limited_s = 2.0f;   // "limitar": after this, shut down anyway
  float release_s = 0.05f;       // "limitar": pulses for this long = it's free
};

class StallDetector {
 public:
  StallConfig cfg;

  // Call it every encoder reading. pwm_max lowers the threshold if the cap is lower
  // than it (like min(PWM_STALL, pwm_max) in the old firmware).
  StallState update(int pwm_abs, int32_t pulses, float dt_s, int pwm_max);
  void restart();
  StallState state() const { return state_; }
  float timeWithoutPulses() const { return no_pulses_s_; }

 private:
  StallState state_ = StallState::Normal;
  float no_pulses_s_ = 0.0f;
  float limited_s_ = 0.0f;
  float moving_s_ = 0.0f;
};

class SignDetector {
 public:
  int pwm_min = 60;
  float rps_min = 0.5f;
  float time_s = 0.15f;

  // true when the speed points against the PWM for too long.
  bool update(int pwm, float rps, float dt_s);
  void restart() { against_s_ = 0.0f; tripped_ = false; }
  bool tripped() const { return tripped_; }

 private:
  float against_s_ = 0.0f;
  bool tripped_ = false;
};

class Watchdog {
 public:
  void configure(uint32_t limit_ms) { limit_us_ = static_cast<int64_t>(limit_ms) * 1000; }
  uint32_t limitMs() const { return static_cast<uint32_t>(limit_us_ / 1000); }
  void feed(int64_t now_us) { last_us_ = now_us; }
  bool expired(int64_t now_us) const { return (now_us - last_us_) > limit_us_; }

 private:
  int64_t limit_us_ = 2000000;
  int64_t last_us_ = 0;
};

}  // namespace control

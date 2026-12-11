// rueda.cpp

#include "control/rueda.h"

#include <cmath>
#include <cstdlib>

namespace control {

void Wheel::init(PulseCounter* counter, BridgePins* bridge, float ppr_x1, float alpha,
                    bool motor_inverted, bool encoder_inverted) {
  encoder.init(counter, ppr_x1, alpha);
  motor.init(bridge, motor_inverted);
  setInversion(motor_inverted, encoder_inverted);
  restart();
}

void Wheel::setInversion(bool motor_inverted, bool encoder_inverted) {
  motor.setInverted(motor_inverted);
  enc_inverted_ = encoder_inverted;
  // In x4 the count follows the PHYSICAL rotation. If the motor is mirrored, positive
  // PWM spins it physically backwards, so the count has to be flipped too.
  // A/B swapped flips it once more.
  encoder.setInverted(motor_inverted != encoder_inverted);
}

int32_t Wheel::updateEncoder(float dt_s, bool watch) {
  const int32_t counts = encoder.update(dt_s);
  cycle_pulses_ += counts;
  total_pulses_ += std::abs(counts);

  // How long has the wheel been still? (for the through-zero reversal)
  if (std::fabs(encoder.rps()) < reverse.still_rps) {
    still_s_ += dt_s;
  } else {
    still_s_ = 0.0f;
  }

  if (!watch) return counts;

  const StallState before = stall.state();
  const StallState now = stall.update(std::abs(pwm_), counts, dt_s, pwm_max_);
  if (before != now) {
    if (now == StallState::Limited) {
      events_ |= event::STALL_LIMITED;
      pid.freezeIntegral(true);   // don't let the integral wind up against a wall
    } else if (now == StallState::Normal) {
      events_ |= event::STALL_RELEASED;
      pid.freezeIntegral(false);
    } else if (now == StallState::Tripped) {
      events_ |= event::STALL_TRIP;
    }
  }

  if (encoder.ownDirection()) {
    const bool already = sign.tripped();
    if (sign.update(pwm_, encoder.rps(), dt_s) && !already) events_ |= event::SIGN_TRIP;
  }
  return counts;
}

void Wheel::update(float dt_s, float battery_factor) {
  const float target = target_;

  // Motor::move(): with target ~0 the robot turns the motor off and resets the PID.
  if (std::fabs(target) <= 0.01f) {
    applyPWM(0);
    pid.reset();
    return;
  }

  const int target_sign = (target > 0.0f) ? 1 : -1;

  // --- Through-zero reversal (only when the encoder can't see the direction) ---
  // Same tiny margin as the stuck-wheel check, so 10 x 10 ms counts as 100 ms.
  const bool still = still_s_ >= reverse.still_s - 1e-4f;
  if (reverse.enabled && !encoder.ownDirection() && direction_sign_ != 0 &&
      target_sign != direction_sign_ && !waiting_) {
    if (still) {
      direction_sign_ = target_sign;   // it was already still: nothing to wait for
    } else {
      waiting_ = true;
      wait_s_ = 0.0f;
      events_ |= event::REVERSE_BLOCKED;
    }
  }
  if (waiting_) {
    wait_s_ += dt_s;
    const bool timeout = wait_s_ >= reverse.timeout_s - 1e-4f;
    // If the target went back to the original direction, there's nothing to wait for.
    const bool gave_up = (target_sign == direction_sign_);
    if (still || timeout || gave_up) {
      waiting_ = false;
      if (!gave_up) events_ |= still ? event::REVERSE_RELEASED : event::REVERSE_TIMEOUT;
    } else {
      applyPWM(0);
      pid.reset();
      return;
    }
  }
  direction_sign_ = target_sign;

  // --- The loop itself, like Motor::move() ---
  const float error = target - encoder.rps();
  const Direction direction = (target > 0.0f) ? Direction::PositiveOnly : Direction::NegativeOnly;
  float output = pid.compute(error, dt_s, direction);
  if (pid.firstCycle()) pid_resets_++;   // still in first_run: there was a reset() inside

  // The robot casts the output to int (truncates). I clamp it first so the cast
  // can't overflow if the integral grew a lot (that happens with max_output = 0).
  if (output > 32000.0f) output = 32000.0f;
  if (output < -32000.0f) output = -32000.0f;

  compensated_ = (battery_factor != 1.0f);
  int pwm = static_cast<int>(output * battery_factor);

  // Stuck wheel in "limitar" mode: cap the PWM.
  if (stall.state() == StallState::Limited) {
    const int lim = stall.cfg.pwm_limit;
    if (pwm > lim) pwm = lim;
    if (pwm < -lim) pwm = -lim;
  }
  applyPWM(pwm);
}

void Wheel::applyPWM(int value) {
  int pwm = value;
  if (pwm > pwm_max_) pwm = pwm_max_;
  if (pwm < -pwm_max_) pwm = -pwm_max_;
  encoder.setPWMDirection(value);   // like set_pwm(): the sign of the requested value
  motor.write(pwm);
  pwm_ = pwm;
}

void Wheel::applyPWMLimited(int value) {
  if (stall.state() == StallState::Limited) {
    const int lim = stall.cfg.pwm_limit;
    if (value > lim) value = lim;
    if (value < -lim) value = -lim;
  }
  applyPWM(value);
}

void Wheel::restart() {
  applyPWM(0);
  pid.reset();
  pid.freezeIntegral(false);
  encoder.restart();
  stall.restart();
  sign.restart();
  target_ = 0.0f;
  cycle_pulses_ = 0;
  total_pulses_ = 0;
  pid_resets_ = 0;
  events_ = 0;
  direction_sign_ = 0;
  waiting_ = false;
  wait_s_ = 0.0f;
  still_s_ = 0.0f;
  compensated_ = false;
}

void Wheel::coast() {
  motor.coast();
  encoder.setPWMDirection(0);
  pwm_ = 0;
  pid.reset();
  pid.freezeIntegral(false);
  target_ = 0.0f;
}

WheelTelemetry Wheel::telemetry() const {
  WheelTelemetry t{};
  t.target = target_;
  t.measured = encoder.rps();
  t.p = pid.p();
  t.i = pid.i();
  t.d = pid.d();
  t.pwm = pwm_;
  t.pulses = cycle_pulses_;
  uint8_t b = 0;
  if (stall.state() == StallState::Limited) b |= flag::LIMITED;
  if (stall.state() == StallState::Tripped) b |= flag::STALLED;
  if (waiting_) b |= flag::REVERSE;
  if (pid.clippedOneDirection()) b |= flag::ONE_DIR_CLIP;
  if (pwm_ != 0 && (pwm_ >= pwm_max_ || pwm_ <= -pwm_max_)) b |= flag::SATURATED;
  if (compensated_) b |= flag::COMPENSATED;
  if (sign.tripped()) b |= flag::SIGN;
  t.flags = b;
  return t;
}

}  // namespace control

// motor.cpp

#include "sim/motor.h"

#include <cmath>

namespace sim {

void MotorSim::advance(float dt_s, float vbat, bool stby) {
  // What the TB6612 does with these levels (same truth table as motor_driver.h):
  //   STBY low or IN1 = IN2 = L → outputs open: the motor coasts.
  //   IN1 = IN2 = H             → short brake.
  //   IN1 != IN2                → drives; on the OFF slices of the PWM it's a short
  //                               brake, so on average it's duty * Vbat with the
  //                               terminals always connected.
  bool connected = false;
  float v = 0.0f;
  if (stby) {
    if (levels_.in1 != levels_.in2) {
      connected = true;
      const float sign = levels_.in1 ? 1.0f : -1.0f;
      v = sign * static_cast<float>(levels_.duty) / 255.0f * vbat;
    } else if (levels_.in1 && levels_.in2) {
      connected = true;   // brake
    }
  }
  v_applied_ = v;

  if (stall) {
    rps_ = 0.0f;
    return;
  }

  const float k = model.rps_per_volt * model.gain;
  const float v_eff = (std::fabs(v) < model.v_dead_zone) ? 0.0f : v;
  const float drive = k * v_eff;              // the speed the voltage pushes toward
  const float friction = k * model.v_friction;

  const int n = (dt_s > 0.0f) ? static_cast<int>(std::lround(dt_s / 0.001f)) : 0;
  const float h = (n > 0) ? dt_s / static_cast<float>(n) : 0.0f;
  for (int i = 0; i < n; ++i) {
    float next;
    if (std::fabs(rps_) > 1e-6f) {
      const float opposing = std::copysign(friction, rps_);
      if (connected) {
        next = rps_ + h * (drive - rps_ - opposing) / model.tau_s;
      } else {
        next = rps_ - h * (rps_ + opposing) / model.tau_coast_s;
      }
      // Friction stops it; it never makes it turn the other way.
      if (next * rps_ < 0.0f && std::fabs(drive) <= friction) next = 0.0f;
    } else if (connected && std::fabs(drive) > friction) {
      next = h * (drive - std::copysign(friction, drive)) / model.tau_s;
    } else {
      next = 0.0f;   // still, and not pushed hard enough
    }
    turns_ += 0.5 * static_cast<double>(rps_ + next) * static_cast<double>(h);
    rps_ = next;
  }
}

}  // namespace sim

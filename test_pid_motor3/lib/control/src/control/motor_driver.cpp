// motor_driver.cpp

#include "control/motor_driver.h"

#include <cstdlib>

namespace control {

BridgeLevels tb6612Levels(int pwm, StopMode stop_mode, bool inverted) {
  BridgeLevels n{false, false, 0};
  if (pwm == 0) {
    // Stopping. Brake = both high, coast = both low. Duty stays at 0 either way.
    const bool high = (stop_mode == StopMode::Brake);
    n.in1 = high;
    n.in2 = high;
    return n;
  }
  const bool ahead = (pwm > 0) != inverted;   // a mirrored motor swaps the pins
  n.in1 = ahead;
  n.in2 = !ahead;
  n.duty = static_cast<uint32_t>(std::abs(pwm));
  return n;
}

void MotorDriver::init(BridgePins* hw, bool inverted) {
  hw_ = hw;
  inverted_ = inverted;
  coast();
}

void MotorDriver::write(int pwm) {
  pwm_ = pwm;
  apply(tb6612Levels(pwm, stop_mode_, inverted_));
}

void MotorDriver::coast() {
  pwm_ = 0;
  apply(tb6612Levels(0, StopMode::Coast, inverted_));
}

void MotorDriver::apply(const BridgeLevels& n) {
  levels_ = n;
  if (hw_) hw_->write(n);
}

}  // namespace control

// motor_driver.h
// The logic of the TB6612FNG H-bridge: which levels IN1, IN2 and PWM need for a
// given signed PWM. It's the logic half of Motor::set_pwm() and Motor::brake();
// src/hw_puente.* does the digitalWrite/ledcWrite through BridgePins.
//
// Truth table (Toshiba TB6612FNG datasheet, 2007-06-30, page 4):
//   IN1 IN2 PWM  → outputs
//    H   L   H   → forward (CW)
//    L   H   H   → backward (CCW)
//    H   H   x   → short brake (both terminals shorted: the motor brakes itself)
//    L   L   H   → stop: outputs open, the wheel coasts (Coast)
//    x   x   L   → short brake (that's what happens on every OFF slice of the PWM)
//   STBY = L     → standby, outputs open
//
// When the PWM is 0 there are two ways to stop:
//   Coast: IN1 = IN2 = L. What the robot does today. The wheel coasts.
//   Brake: IN1 = IN2 = H. The motor terminals get shorted and it stops sooner.
//          The simulation gives ~0.73 s against ~1.87 s coasting (from 6 RPS).

#pragma once
#include <cstdint>

namespace control {

enum class StopMode : uint8_t { Coast, Brake };

struct BridgeLevels {
  bool in1;
  bool in2;
  uint32_t duty;   // 0..255
};

// Pure truth table. pwm already limited, positive = robot's positive direction.
// inverted swaps IN1/IN2 for a motor that's mounted mirrored.
BridgeLevels tb6612Levels(int pwm, StopMode stop_mode, bool inverted);

// What the hardware has to provide.
class BridgePins {
 public:
  virtual ~BridgePins() = default;
  virtual void write(const BridgeLevels& n) = 0;
};

class MotorDriver {
 public:
  void init(BridgePins* hw, bool inverted);

  // Motor::set_pwm(). The value arrives already limited.
  void write(int pwm);
  // PWM 0 and IN1 = IN2 = L no matter the stop mode (end of test, safety).
  void coast();

  void setStopMode(StopMode m) { stop_mode_ = m; }
  StopMode stopMode() const { return stop_mode_; }
  void setInverted(bool inverted) { inverted_ = inverted; }
  bool inverted() const { return inverted_; }
  int pwm() const { return pwm_; }
  const BridgeLevels& levels() const { return levels_; }

 private:
  void apply(const BridgeLevels& n);

  BridgePins* hw_ = nullptr;
  StopMode stop_mode_ = StopMode::Coast;
  bool inverted_ = false;
  int pwm_ = 0;
  BridgeLevels levels_{false, false, 0};
};

}  // namespace control

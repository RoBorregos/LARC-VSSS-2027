// rueda.h
// One wheel = one Encoder + one MotorDriver + one PID (mentor's advice), plus the
// per-wheel safety checks. main.cpp and the tests only create three of these and
// ask them for speeds; nothing outside this class knows about IN1/IN2 or PCNT.
//
//   setTarget(rps)       what you want, in RPS, robot convention (+ = counterclockwise push)
//   updateEncoder()      every 10 ms: read pulses, speed, stuck-wheel check
//   update(dt)           every control cycle: PID → PWM → driver (closed loop)
//   applyPWM(pwm)        open loop (escalon, zona, vueltas)
//   telemetry()          what goes in the CSV
//
// update() does exactly what Motor::move() does in the robot:
//   |target| <= 0.01 → PWM 0 and PID reset
//   otherwise error = target - rps, accept_type by the target's sign, PID, truncate to int
// plus two things the robot doesn't have:
//   * Battery compensation (factor = 1 when it's off, so nothing changes).
//   * Through-zero reversals: without channel B the encoder can't tell the
//     direction, so a direct +6 → -6 would be measured wrong while the wheel is
//     still spinning forward. When that happens I hold PWM at 0 until the wheel
//     is still, and then let the reversal through. It can be turned off ("pasocero 0").

#pragma once
#include <cstdint>

#include "control/encoder.h"
#include "control/motor_driver.h"
#include "control/pid.h"
#include "control/seguridad.h"

namespace control {

// Bits of the "banderas" column of the CSV.
namespace flag {
constexpr uint8_t LIMITED = 1;         // stuck wheel, PWM capped ("limitar")
constexpr uint8_t REVERSE = 2;          // waiting to be still before a reversal
constexpr uint8_t ONE_DIR_CLIP = 4;   // one_direction_only cut the output to 0
constexpr uint8_t SATURATED = 8;         // |PWM| hit pwm_max
constexpr uint8_t COMPENSATED = 16;      // battery compensation on
constexpr uint8_t STALLED = 32;         // stuck wheel, shut down
constexpr uint8_t SIGN = 64;           // x4 encoder pointing the wrong way
}  // namespace flag

// One-shot events, so the caller can print a message once.
namespace event {
constexpr uint8_t REVERSE_BLOCKED = 1;
constexpr uint8_t REVERSE_RELEASED = 2;
constexpr uint8_t REVERSE_TIMEOUT = 4;
constexpr uint8_t STALL_LIMITED = 8;
constexpr uint8_t STALL_RELEASED = 16;
constexpr uint8_t STALL_TRIP = 32;
constexpr uint8_t SIGN_TRIP = 64;
}  // namespace event

struct WheelTelemetry {
  float target;
  float measured;
  float p, i, d;
  int pwm;
  int32_t pulses;     // counts since the last CSV row
  uint8_t flags;
};

struct ReverseConfig {
  bool enabled = true;         // "pasocero 0|1"
  float still_rps = 0.1f;
  float still_s = 0.1f;      // still for this long = I can reverse
  float timeout_s = 3.0f;     // give up waiting after this
};

class Wheel {
 public:
  Encoder encoder;
  MotorDriver motor;
  PID pid;
  StallDetector stall;
  SignDetector sign;
  ReverseConfig reverse;

  void init(PulseCounter* counter, BridgePins* bridge, float ppr_x1, float alpha,
               bool motor_inverted, bool encoder_inverted);

  // The mounting of the motor, and the A/B order of the encoder (x4 only).
  void setInversion(bool motor_inverted, bool encoder_inverted);
  bool motorInverted() const { return motor.inverted(); }
  bool encoderInverted() const { return enc_inverted_; }

  void setPwmMax(int pwm_max) { pwm_max_ = pwm_max; }
  int pwmMax() const { return pwm_max_; }

  // Every encoder reading (10 ms). watch = false skips the safety checks
  // (when no test is running, like the old revisarTrabado()).
  int32_t updateEncoder(float dt_s, bool watch);

  void setTarget(float rps) { target_ = rps; }
  float target() const { return target_; }
  // Closed loop. battery_factor = 1 means no compensation.
  void update(float dt_s, float battery_factor = 1.0f);
  // Open loop: Motor::set_pwm(). Clamps to ±pwm_max and sets the encoder's sign.
  void applyPWM(int value);
  // Same, but honouring "trabadoaccion limitar": while the wheel is flagged stuck and
  // limited, |PWM| is capped at the limit (sign kept). The open-loop tests (escalon, zona,
  // vueltas) use this; the closed loop does the same cap inside update().
  void applyPWMLimited(int value);

  // Start of a test: PWM 0, PID and encoder clean, detectors reset.
  void restart();
  // End of a test or safety: PWM 0 coasting (never brakes), PID reset.
  void coast();

  WheelTelemetry telemetry() const;
  void resetCyclePulses() { cycle_pulses_ = 0; }
  int32_t totalPulses() const { return total_pulses_; }   // |counts| since restart()
  int pidResets() const { return pid_resets_; }
  uint8_t takeEvents() { const uint8_t e = events_; events_ = 0; return e; }
  bool waitingReverse() const { return waiting_; }

 private:
  float target_ = 0.0f;
  int pwm_max_ = 180;
  int pwm_ = 0;
  bool enc_inverted_ = false;
  bool compensated_ = false;
  int32_t cycle_pulses_ = 0;
  int32_t total_pulses_ = 0;
  int pid_resets_ = 0;
  uint8_t events_ = 0;

  // Through-zero reversal
  int direction_sign_ = 0;           // sign of the last target that reached the PID (0 = none yet)
  bool waiting_ = false;
  float wait_s_ = 0.0f;
  float still_s_ = 0.0f;
};

}  // namespace control

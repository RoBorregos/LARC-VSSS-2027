// encoder.h
// Turns encoder pulses into wheel speed (RPS). It's the math half of the
// Encoder class of robot_camion (Encoder.hpp). The other half, the one that
// talks to the ESP32's pulse counter (PCNT), lives in src/hw_encoder.* and plugs
// in here through the PulseCounter interface.
//
// I split it like this so the math can be tested on a computer with a fake
// counter, without a board.
//
// Four counting modes:
//   x1:  rising edges of channel A only (what the robot does: 294 per turn)
//   x2:  both edges of channel A (588 per turn, no new wires)
//   x2d: both edges of A, and the direction is read from B in the same interrupt
//        (588 per turn, signed). It is what the Arduino Mega can do: it has no
//        pulse counter, so it can't do x4. The ESP32 boards don't offer it.
//   x4:  both edges of A and B (1176 per turn) and the direction comes from the
//        encoder itself (ESP32 PCNT). In x1/x2 the encoder can't tell which way it
//        turns, so I take the sign from the PWM, like Encoder::set_direction().

#pragma once
#include <cstdint>

namespace control {

enum class EncoderMode : uint8_t { X1 = 1, X2 = 2, X4 = 4, X2D = 5 };

// Counts per x1 pulse: 1, 2, 4 (x2d counts like x2).
inline int modeFactor(EncoderMode m) {
  switch (m) {
    case EncoderMode::X2:
    case EncoderMode::X2D: return 2;
    case EncoderMode::X4:  return 4;
    default:               return 1;
  }
}
// True if the count itself carries the direction (x4 and x2d), false if the sign
// has to come from the PWM (x1 and x2).
inline bool modeOwnDirection(EncoderMode m) {
  return m == EncoderMode::X4 || m == EncoderMode::X2D;
}
const char* modeName(EncoderMode m);   // "x1", "x2", "x2d", "x4"

// counts → RPS. ppr_x1 is always the x1 value (294); the mode multiplies it.
float pulsesToRps(int32_t counts, float ppr_x1, EncoderMode mode, float dt_s);

// What the hardware has to provide.
class PulseCounter {
 public:
  virtual ~PulseCounter() = default;
  // false if the hardware can't do that mode (x4 without channel B, x4 on the Mega,
  // x2d on the ESP32).
  virtual bool setMode(EncoderMode mode) = 0;
  // Counts since the last call, and clears the counter.
  // Always >= 0 in x1/x2; with sign in x4 and x2d.
  virtual int32_t readAndClear() = 0;
  virtual void clear() = 0;
};

class Encoder {
 public:
  void init(PulseCounter* hw, float ppr_x1, float alpha);

  bool setMode(EncoderMode mode);
  EncoderMode mode() const { return mode_; }
  // True when the direction comes from the encoder (x4, x2d), false when it comes from the PWM.
  bool ownDirection() const { return modeOwnDirection(mode_); }

  // Encoder::set_direction(): only the sign matters. Ignored in x4.
  void setPWMDirection(int pwm);
  // What sign to assume when the PWM is 0. The robot assumes "+" (set_direction(0)
  // gives +1), so a wheel coasting backwards reads positive. With keep = true
  // I keep the last non-zero sign instead. Default: like the robot.
  void setKeepSignAtZero(bool keep) { keep_sign_ = keep; }
  bool keepSignAtZero() const { return keep_sign_; }

  // x4 and x2d only: flips the sign of the count (A/B swapped, or motor mounted backwards).
  void setInverted(bool inverted) { inverted_ = inverted; }

  // Encoder::update(): reads the counts of this window, updates the filtered speed.
  // Returns the counts of the window (with sign only in x4 and x2d).
  int32_t update(float dt_s);

  float rps() const { return rps_; }          // filtered: what the PID sees
  float rawRps() const { return raw_rps_; }

  void restart();                           // Encoder::reset()
  void setAlpha(float alpha);                 // Encoder::setFilterAlpha()
  void setPPR(float ppr_x1);
  float ppr() const { return ppr_; }
  float alpha() const { return alpha_; }

 private:
  PulseCounter* hw_ = nullptr;
  EncoderMode mode_ = EncoderMode::X1;
  float ppr_ = 294.0f;
  float alpha_ = 0.3f;
  bool inverted_ = false;
  bool keep_sign_ = false;
  int direction_ = 1;
  float rps_ = 0.0f;
  float raw_rps_ = 0.0f;
};

}  // namespace control

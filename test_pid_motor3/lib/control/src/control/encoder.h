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

// How the speed is computed from the pulses (see README, "Medicion de velocidad"):
//   Count   counts in the last reading window / its duration. The default, what every
//           earlier test used. At short periods a window holds only a few pulses and the
//           reading is quantized: one pulse in 5 ms at x1 is 0.68 RPS.
//   Window  the same, but over a sliding window of at least window_ms (several readings
//           averaged). Works on any board; it trades noise for a delay of about half the window.
//   Time    time between pulses: the interrupt stamps the last edge, and the speed is the
//           counts between two stamped edges over the time between them (the window ends
//           at an edge, not at an arbitrary instant). Needs a counter that stamps edges
//           (the Mega's interrupts do, the ESP32's PCNT does not: then it behaves as Window).
enum class SpeedMethod : uint8_t { Count = 0, Window = 1, Time = 2 };
const char* speedMethodName(SpeedMethod m);   // "conteo", "ventana", "tiempo"

// What a counter reports for one reading window.
struct EdgeWindow {
  int32_t counts = 0;          // like readAndClear()
  uint16_t edges = 0;          // how many edges made those counts (0 = none arrived)
  uint32_t last_edge_us = 0;   // stamp of the last edge (only if the counter stamps)
  uint32_t now_us = 0;         // the counter's clock at the reading (same time base)
};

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

  // --- Optional: edge time stamps, for SpeedMethod::Time ---
  // true if the counter stamps every edge with its clock (microseconds, wraps at 2^32).
  virtual bool hasTimestamps() const { return false; }
  // Turn the stamping on or off (it costs time inside the interrupt, so it is only on
  // while the Time method is selected).
  virtual void setTimestamps(bool) {}
  // Counts, edges and the last edge's stamp since the last call, and clears them. The
  // default is readAndClear() with no stamps.
  virtual void readWindow(EdgeWindow& w) {
    w.counts = readAndClear();
    w.edges = static_cast<uint16_t>(w.counts < 0 ? -w.counts : w.counts);
    w.last_edge_us = 0;
    w.now_us = 0;
  }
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

  // The filter constant is "alpha per REFERENCE_DT_S (10 ms) reading". With a different
  // reading period the filter keeps the same time constant: alpha' = 1 - (1 - alpha)^(dt/10 ms).
  // At exactly 10 ms (the default) alpha' = alpha, so nothing changes for old tests.
  static constexpr float REFERENCE_DT_S = 0.010f;
  void setSamplePeriod(float dt_s);
  float effectiveAlpha() const { return alpha_eff_; }

  // How the speed is computed (see SpeedMethod). window_ms only matters for Window (and for
  // Time on a counter that can't stamp edges).
  void setSpeedMethod(SpeedMethod m, uint32_t window_ms);
  SpeedMethod speedMethod() const { return method_; }
  uint32_t windowMs() const { return window_ms_; }
  // The method that is really in use (Time falls back to Window without stamps).
  SpeedMethod activeMethod() const;
  static constexpr uint32_t DEFAULT_WINDOW_MS = 20;

 private:
  float countRps(int32_t signed_counts, float dt_s) const;
  float windowRps(int32_t signed_counts, float dt_s);
  float timeRps(const EdgeWindow& w, int32_t signed_counts, float dt_s);
  void refreshAlpha();

  // 16 readings x 4 bytes per wheel: RAM is scarce on the Mega. The window is at most 16 readings
  // long (32 ms at a 2 ms period, 400 ms at 25 ms); a longer "ventana" is cut to that.
  static constexpr uint8_t WINDOW_SLOTS = 16;
  static constexpr uint32_t MAX_GAP_US = 500000;   // no edge for this long = stopped

  PulseCounter* hw_ = nullptr;
  EncoderMode mode_ = EncoderMode::X1;
  float ppr_ = 294.0f;
  float alpha_ = 0.3f;
  float alpha_eff_ = 0.3f;
  float sample_dt_s_ = REFERENCE_DT_S;
  SpeedMethod method_ = SpeedMethod::Count;
  uint32_t window_ms_ = DEFAULT_WINDOW_MS;
  // Window method: the last readings
  int16_t win_counts_[WINDOW_SLOTS] = {};     // counts of one reading (saturated to 16 bits)
  uint16_t win_dt_[WINDOW_SLOTS] = {};        // its duration in units of 10 us (up to 655 ms)
  uint8_t win_head_ = 0;
  uint8_t win_n_ = 0;
  // Time method
  bool have_edge_ = false;
  uint32_t prev_edge_us_ = 0;
  float last_mag_ = 0.0f;       // |RPS| of the last estimate
  int last_sign_ = 1;
  bool inverted_ = false;
  bool keep_sign_ = false;
  int direction_ = 1;
  float rps_ = 0.0f;
  float raw_rps_ = 0.0f;
};

}  // namespace control

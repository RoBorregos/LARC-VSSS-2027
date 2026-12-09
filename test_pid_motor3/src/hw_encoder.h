// hw_encoder.h
// The hardware half of the encoder: the ESP32-S3 pulse counter (PCNT). It counts
// in hardware, so it doesn't spend interrupts or CPU, and it can decode quadrature.
// The math (RPS, filter, sign) lives in lib/control/encoder.*.
//
// How each mode is wired inside the PCNT (one "unit" per wheel):
//   x1: channel A counts +1 on the rising edge, nothing on the falling one.
//   x2: channel A counts +1 on both edges.
//   x4: two channels. Channel 0 watches edges of A and looks at the level of B;
//       channel 1 watches edges of B and looks at the level of A. Depending on
//       which signal leads, they add or subtract: that's where the direction comes from.

#pragma once
#include <cstdint>

#include "control/encoder.h"
#include "driver/pulse_cnt.h"

class PCNTCounter : public control::PulseCounter {
 public:
  // pin_b = -1 if channel B isn't wired (then x4 is not available).
  bool init(int pin_a, int pin_b, uint32_t glitch_ns);

  bool setMode(control::EncoderMode mode) override;
  int32_t readAndClear() override;
  void clear() override;

  bool hasChannelB() const { return pin_b_ >= 0; }

 private:
  int pin_a_ = -1;
  int pin_b_ = -1;
  pcnt_unit_handle_t unit_ = nullptr;
  pcnt_channel_handle_t channel_a_ = nullptr;
  pcnt_channel_handle_t channel_b_ = nullptr;
};

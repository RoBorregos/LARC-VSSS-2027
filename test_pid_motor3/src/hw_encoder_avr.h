// hw_encoder_avr.h
// The hardware half of the encoder on the Arduino Mega, which has no pulse counter.
// Channel A goes to an external-interrupt pin and fires an interrupt on every change;
// the routine adds to a counter what control::edgeDelta() says (it reads B straight
// from the port register, digitalRead() is too slow for ~15 000 interrupts a second).
// The math (RPS, filter, sign) lives in lib/control/encoder.*.
//
// Channel A must be on pin 2 (INT4), 3 (INT5) or 18 (INT3): there is one interrupt
// vector for each, so the pin decides the vector. Channel B can be any pin.
//
// Modes: x1 and x2 (counts >= 0, sign from the PWM) and x2d (both edges of A, signed
// by B). x4 is not possible here. There is no hardware glitch filter.

#pragma once
#include <cstdint>

#include "control/encoder.h"

class ISRCounter : public control::PulseCounter {
 public:
  // pin_a must be 2, 3 or 18. pin_b = -1 if channel B isn't wired (then x2d is not
  // available). glitch_ns is ignored: this chip has no hardware filter.
  bool init(int pin_a, int pin_b, uint32_t glitch_ns);

  bool setMode(control::EncoderMode mode) override;
  // The count is 32 bits and the AVR is 8: it is read with interrupts off.
  int32_t readAndClear() override;
  void clear() override;
  // Edge time stamps for the "tiempo" speed method (micros() inside the interrupt, ~3 us
  // per edge, only while it is on).
  bool hasTimestamps() const override { return true; }
  void setTimestamps(bool on) override;
  void readWindow(control::EdgeWindow& w) override;

  bool hasChannelB() const { return has_b_; }

 private:
  int8_t slot_ = -1;   // 0 = INT4 (pin 2), 1 = INT5 (pin 3), 2 = INT3 (pin 18)
  bool has_b_ = false;
};

// cuadratura.h
// What one edge of encoder channel A adds to the count. Pure logic, no hardware:
// the Arduino Mega's interrupt routine (src/hw_encoder_avr.cpp) calls it on every
// change of channel A, and the tests call it on the computer with made-up levels.
//
// A rising edge with B low is "forward" (+1); the other three combinations follow
// from the quadrature table. That is the same convention the ESP32's PCNT uses in
// x4 (see hw_encoder.cpp), so a wheel counts the same way on both boards.
//
//   mode  rising edge of A         falling edge of A
//   x1    +1                       0
//   x2    +1                       +1                 (no direction: the sign comes from the PWM)
//   x2d   B low: +1, B high: -1    B high: +1, B low: -1   (signed, direction from B)
//   x4    not available here (it needs interrupts on channel B too)

#pragma once
#include <cstdint>

#include "control/encoder.h"

namespace control {

// a_after: level of A after the edge (true = it was a rising edge).
// b: level of B when the edge happened.
inline int8_t edgeDelta(EncoderMode mode, bool a_after, bool b) {
  switch (mode) {
    case EncoderMode::X1:
      return a_after ? 1 : 0;
    case EncoderMode::X2:
      return 1;
    case EncoderMode::X2D:
      // Rising: B low = forward. Falling: B high = forward.
      return (a_after != b) ? 1 : -1;
    default:
      return 0;
  }
}

}  // namespace control

// hw_encoder_avr.cpp

#include "hw_encoder_avr.h"

#include <Arduino.h>
#include <avr/interrupt.h>
#include <avr/io.h>

#include "control/cuadratura.h"

using control::EncoderMode;

namespace {

constexpr int SLOTS = 3;

// Everything the interrupt routines touch. All of it is set up before the interrupt
// is enabled, except the counters and the mode, which are volatile.
volatile int32_t counts[SLOTS];
volatile uint8_t mode_of[SLOTS];                       // EncoderMode, as a number
// For the "tiempo" speed method: when stamping is on, every counted edge records micros() and
// bumps `edges`. Off by default, so the default method costs the interrupt nothing extra.
volatile uint8_t stamp_on[SLOTS];
volatile uint16_t edge_count[SLOTS];
volatile uint32_t last_edge_us[SLOTS];
volatile const uint8_t* a_reg[SLOTS];                  // PINx of channel A
volatile const uint8_t* b_reg[SLOTS];                  // PINx of channel B (null = no B)
uint8_t a_mask[SLOTS];
uint8_t b_mask[SLOTS];

// One edge of channel A. Inlined into each ISR: no function call, no digitalRead.
inline __attribute__((always_inline)) void onEdge(uint8_t slot) {
  const bool a = (*a_reg[slot] & a_mask[slot]) != 0;
  const bool b = (b_reg[slot] != nullptr) && ((*b_reg[slot] & b_mask[slot]) != 0);
  const int8_t d = control::edgeDelta(static_cast<EncoderMode>(mode_of[slot]), a, b);
  counts[slot] += d;
  if (stamp_on[slot] && d != 0) {
    last_edge_us[slot] = micros();   // safe inside an ISR: Arduino's micros() handles it
    ++edge_count[slot];
  }
}

}  // namespace

// One vector per external-interrupt pin of the Mega.
ISR(INT4_vect) { onEdge(0); }   // pin 2
ISR(INT5_vect) { onEdge(1); }   // pin 3
ISR(INT3_vect) { onEdge(2); }   // pin 18

bool ISRCounter::init(int pin_a, int pin_b, uint32_t) {
  switch (pin_a) {
    case 2:  slot_ = 0; break;
    case 3:  slot_ = 1; break;
    case 18: slot_ = 2; break;
    default: return false;   // not an interrupt pin
  }
  has_b_ = (pin_b >= 0);

  pinMode(pin_a, INPUT);
  a_reg[slot_] = portInputRegister(digitalPinToPort(pin_a));
  a_mask[slot_] = digitalPinToBitMask(pin_a);
  if (has_b_) {
    pinMode(pin_b, INPUT);
    b_reg[slot_] = portInputRegister(digitalPinToPort(pin_b));
    b_mask[slot_] = digitalPinToBitMask(pin_b);
  } else {
    b_reg[slot_] = nullptr;
    b_mask[slot_] = 0;
  }
  mode_of[slot_] = static_cast<uint8_t>(EncoderMode::X1);
  counts[slot_] = 0;
  stamp_on[slot_] = 0;
  edge_count[slot_] = 0;
  last_edge_us[slot_] = 0;

  // "Any change" on the pin (ISCn1:ISCn0 = 01), then clear a stale flag and enable it.
  switch (slot_) {
    case 0:  // INT4 (EICRB)
      EICRB = (EICRB & ~(_BV(ISC41) | _BV(ISC40))) | _BV(ISC40);
      EIFR = _BV(INTF4);
      EIMSK |= _BV(INT4);
      break;
    case 1:  // INT5 (EICRB)
      EICRB = (EICRB & ~(_BV(ISC51) | _BV(ISC50))) | _BV(ISC50);
      EIFR = _BV(INTF5);
      EIMSK |= _BV(INT5);
      break;
    default:  // INT3 (EICRA)
      EICRA = (EICRA & ~(_BV(ISC31) | _BV(ISC30))) | _BV(ISC30);
      EIFR = _BV(INTF3);
      EIMSK |= _BV(INT3);
      break;
  }
  return true;
}

bool ISRCounter::setMode(EncoderMode mode) {
  if (slot_ < 0) return false;
  if (mode == EncoderMode::X4) return false;               // needs interrupts on B too
  if (mode == EncoderMode::X2D && !has_b_) return false;   // needs channel B
  noInterrupts();
  mode_of[slot_] = static_cast<uint8_t>(mode);
  counts[slot_] = 0;
  edge_count[slot_] = 0;
  interrupts();
  return true;
}

void ISRCounter::setTimestamps(bool on) {
  if (slot_ < 0) return;
  noInterrupts();
  stamp_on[slot_] = on ? 1 : 0;
  edge_count[slot_] = 0;
  interrupts();
}

void ISRCounter::readWindow(control::EdgeWindow& w) {
  if (slot_ < 0) {
    w = control::EdgeWindow{};
    return;
  }
  noInterrupts();
  w.counts = counts[slot_];
  w.edges = stamp_on[slot_] ? edge_count[slot_]
                              : static_cast<uint16_t>(counts[slot_] < 0 ? -counts[slot_] : counts[slot_]);
  w.last_edge_us = last_edge_us[slot_];
  w.now_us = micros();
  counts[slot_] = 0;
  edge_count[slot_] = 0;
  interrupts();
}

int32_t ISRCounter::readAndClear() {
  if (slot_ < 0) return 0;
  noInterrupts();
  const int32_t value = counts[slot_];
  counts[slot_] = 0;
  interrupts();
  return value;
}

void ISRCounter::clear() {
  if (slot_ < 0) return;
  noInterrupts();
  counts[slot_] = 0;
  edge_count[slot_] = 0;
  interrupts();
}

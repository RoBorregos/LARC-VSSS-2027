// hw_puente.cpp

#include "hw_puente.h"

#include <Arduino.h>

#include "config.h"

#ifdef BOARD_MEGA
// The Mega's PWM is analogWrite(), 8 bits, which is what the control code already
// produces (duty 0..255), so no conversion is needed. This keeps it that way.
static_assert(PWM_RESOLUTION_BITS == 8, "analogWrite() on the Mega is 8 bits");

namespace {
// The Arduino core leaves Timer3/Timer4 in phase-correct 8-bit PWM with prescaler 64
// (490 Hz, audible as a whine). Prescaler 1 makes it 16 MHz / 510 = 31.37 kHz. Timer3
// drives pin 5 and Timer4 pins 6 and 7. Timer0 (millis/micros) is not touched.
void raisePwmFrequency() {
  TCCR3B = (TCCR3B & 0xF8) | _BV(CS30);
  TCCR4B = (TCCR4B & 0xF8) | _BV(CS40);
}
}  // namespace
#endif

void TB6612Bridge::init(int in1, int in2, int pwm, uint32_t frequency_hz, uint8_t bits) {
  in1_ = in1;
  in2_ = in2;
  pwm_ = pwm;
  // First the pins low, so the motor can't move while I set things up.
  pinMode(in1_, OUTPUT);
  pinMode(in2_, OUTPUT);
  digitalWrite(in1_, LOW);
  digitalWrite(in2_, LOW);
  pinMode(pwm_, OUTPUT);
  digitalWrite(pwm_, LOW);
#ifdef BOARD_MEGA
  (void)frequency_hz;   // fixed by the timers, see raisePwmFrequency()
  (void)bits;
  analogWrite(pwm_, 0);
  raisePwmFrequency();
#else
  ledcAttach(pwm_, frequency_hz, bits);
  ledcWrite(pwm_, 0);
#endif
}

void TB6612Bridge::write(const control::BridgeLevels& n) {
  // Same order as Motor::set_pwm(): direction pins first, then the duty cycle.
  digitalWrite(in1_, n.in1 ? HIGH : LOW);
  digitalWrite(in2_, n.in2 ? HIGH : LOW);
#ifdef BOARD_MEGA
  analogWrite(pwm_, static_cast<int>(n.duty));
#else
  ledcWrite(pwm_, n.duty);
#endif
}

void bridgesShutdownAll() {
  for (const WheelPins& p : WHEEL_PINS) {
    pinMode(p.pwm, OUTPUT);
    digitalWrite(p.pwm, LOW);
    pinMode(p.in1, OUTPUT);
    digitalWrite(p.in1, LOW);
    pinMode(p.in2, OUTPUT);
    digitalWrite(p.in2, LOW);
  }
  if (PIN_STBY >= 0) {
    pinMode(PIN_STBY, OUTPUT);
    digitalWrite(PIN_STBY, LOW);   // standby = driver off
  }
}

void bridgesEnable(bool enabled_flag) {
  if (PIN_STBY >= 0) digitalWrite(PIN_STBY, enabled_flag ? HIGH : LOW);
}

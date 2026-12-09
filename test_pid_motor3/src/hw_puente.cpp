// hw_puente.cpp

#include "hw_puente.h"

#include <Arduino.h>

#include "config.h"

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
  ledcAttach(pwm_, frequency_hz, bits);
  ledcWrite(pwm_, 0);
}

void TB6612Bridge::write(const control::BridgeLevels& n) {
  // Same order as Motor::set_pwm(): direction pins first, then the duty cycle.
  digitalWrite(in1_, n.in1 ? HIGH : LOW);
  digitalWrite(in2_, n.in2 ? HIGH : LOW);
  ledcWrite(pwm_, n.duty);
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

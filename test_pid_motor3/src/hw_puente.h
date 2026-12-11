// hw_puente.h
// The hardware half of the TB6612FNG: it takes the levels that
// lib/control/motor_driver.* decided and writes them to the pins.
// IN1/IN2 are plain GPIOs; PWM uses the LEDC peripheral at 20 kHz, 8 bits
// (same as Motor.hpp). On the Arduino Mega it is analogWrite() (8 bits) with
// Timer3/Timer4 raised to ~31 kHz.

#pragma once
#include <cstdint>

#include "control/motor_driver.h"

class TB6612Bridge : public control::BridgePins {
 public:
  void init(int in1, int in2, int pwm, uint32_t frequency_hz, uint8_t bits);
  void write(const control::BridgeLevels& n) override;

 private:
  int in1_ = -1;
  int in2_ = -1;
  int pwm_ = -1;
};

// Every motor pin low and STBY low. I call this first thing in setup() so no wheel
// moves while the board finishes booting.
void bridgesShutdownAll();

// STBY is shared by both TB6612. true = awake, false = standby (outputs open).
void bridgesEnable(bool enabled_flag);

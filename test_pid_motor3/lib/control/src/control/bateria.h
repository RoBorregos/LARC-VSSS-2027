// bateria.h
// Keeps track of the battery voltage and computes the compensation factor.
// The voltage can come from three places:
//   supuesto: nobody told me anything, I use BATTERY_VOLTAGE from config.h
//   manual:   you typed "bateria <V>" with what the multimeter reads
//   adc:      a voltage divider read by the ADC (src/bateria_adc.*), if the board has one
//
// Why it matters: the motor's gain K (RPS per PWM unit) grows with the voltage.
// The simulation gives the same gains settling in 1.02 s at 6 V and in 0.70 s at
// 8.4 V. Without the voltage in the CSV, two runs on different days can't be compared.
//
// Compensation: PWM x V_nom / max(V_bat, V_floor). That keeps the PID seeing the
// motor as if it always had V_nom. The floor (V_floor) keeps a bad reading
// (e.g. 1 V) from blowing the PWM up.

#pragma once
#include <cstdint>

namespace control {

enum class VoltageSource : uint8_t { Assumed, Manual, Adc };   // "Adc", not "ADC": avr/io.h defines ADC as a macro
const char* sourceName(VoltageSource f);   // "supuesto" / "manual" / "adc"

class Battery {
 public:
  bool compensate = false;
  float v_nom = 6.0f;
  float v_floor = 6.0f;

  void init(float v_assumed);
  void setManual(float v);
  // ADC reading, smoothed with a first-order filter (tau = 0.5 s) because the
  // battery voltage dips for a moment on every PWM pulse.
  void adcReading(float v, float dt_s, float tau_s = 0.5f);

  float voltage() const { return v_; }
  VoltageSource source() const { return source_; }
  // 1.0 when not compensating, so the PWM stays exactly the same as before.
  float factor() const;

 private:
  float v_ = 7.4f;
  VoltageSource source_ = VoltageSource::Assumed;
};

}  // namespace control

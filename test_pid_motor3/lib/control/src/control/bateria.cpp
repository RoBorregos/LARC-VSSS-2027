// bateria.cpp

#include "control/bateria.h"

namespace control {

const char* sourceName(VoltageSource f) {
  switch (f) {
    case VoltageSource::Manual: return "manual";
    case VoltageSource::Adc:    return "adc";
    default:                    return "supuesto";
  }
}

void Battery::init(float v_assumed) {
  v_ = v_assumed;
  source_ = VoltageSource::Assumed;
}

void Battery::setManual(float v) {
  v_ = v;
  source_ = VoltageSource::Manual;
}

void Battery::adcReading(float v, float dt_s, float tau_s) {
  if (!(v > 0.0f)) return;
  if (source_ != VoltageSource::Adc || !(tau_s > 0.0f)) {
    v_ = v;   // first reading: start the filter from it
  } else {
    const float a = dt_s / (tau_s + dt_s);
    v_ += a * (v - v_);
  }
  source_ = VoltageSource::Adc;
}

float Battery::factor() const {
  if (!compensate) return 1.0f;
  const float v = (v_ > v_floor) ? v_ : v_floor;
  return v_nom / v;
}

}  // namespace control

// bateria_adc.cpp

#include "bateria_adc.h"

#include <Arduino.h>

#include "config.h"

bool batteryADCAvailable() { return PIN_BATTERY_ADC >= 0; }

float batteryReadADC() {
  if (PIN_BATTERY_ADC < 0) return -1.0f;
  // analogReadMilliVolts() already applies the chip's factory calibration.
  const uint32_t mv = analogReadMilliVolts(PIN_BATTERY_ADC);
  return static_cast<float>(mv) * BATTERY_DIVIDER / 1000.0f;
}

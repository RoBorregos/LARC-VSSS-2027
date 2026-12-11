// bateria_adc.cpp

#include "bateria_adc.h"

#include <Arduino.h>

#include "config.h"

bool batteryADCAvailable() { return PIN_BATTERY_ADC >= 0; }

float batteryReadADC() {
  if (PIN_BATTERY_ADC < 0) return -1.0f;
#ifdef BOARD_MEGA
  // 10-bit ADC against the 5 V reference.
  const uint16_t raw = analogRead(PIN_BATTERY_ADC);
  return static_cast<float>(raw) * 5.0f / 1023.0f * BATTERY_DIVIDER;
#else
  // analogReadMilliVolts() already applies the chip's factory calibration.
  const uint32_t mv = analogReadMilliVolts(PIN_BATTERY_ADC);
  return static_cast<float>(mv) * BATTERY_DIVIDER / 1000.0f;
#endif
}

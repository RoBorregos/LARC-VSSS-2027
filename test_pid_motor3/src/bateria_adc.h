// bateria_adc.h
// Reads the battery through a voltage divider on an ADC pin, if the board has one.
// Today's PCB doesn't (PIN_BATTERY_ADC = -1 in config.h), so this returns "no
// reading" and the voltage comes from "bateria <V>" instead.

#pragma once

// true if there's a divider configured.
bool batteryADCAvailable();
// Battery volts, or a negative number if there's no divider.
float batteryReadADC();

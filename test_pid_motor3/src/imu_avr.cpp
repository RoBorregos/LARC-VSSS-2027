// imu_avr.cpp
// See imu_avr.h. The MPU-6050 is optional hardware: the tests don't use it, so this only
// reads it for the "imu" command and never blocks for long (a read takes ~2 ms).
//
// Wiring (README, Mega section): SDA = 20, SCL = 21, AD0 = GND (address 0x68). The module
// is powered with 3.3 V while the Mega's pins swing 5 V: check the checklist before using it.

#include "imu_avr.h"

#include <Arduino.h>
#include <Wire.h>

#include "config.h"
#include "telemetria.h"

namespace imu {

namespace {

constexpr uint8_t ADDRESS = 0x68;
constexpr uint8_t REG_WHO_AM_I = 0x75;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint32_t SAMPLE_PERIOD_MS = 200;     // 5 lines per second
constexpr uint32_t DURATION_MS = 4000;

bool reading = false;
uint32_t next_ms = 0;
uint32_t end_ms = 0;

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegisters(uint8_t reg, uint8_t* out, uint8_t n) {
  Wire.beginTransmission(ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(ADDRESS, n) != n) return false;
  for (uint8_t i = 0; i < n; ++i) out[i] = static_cast<uint8_t>(Wire.read());
  return true;
}

void stopReading(bool sleep) {
  reading = false;
  if (sleep) writeRegister(REG_PWR_MGMT_1, 0x40);   // back to sleep: it draws less
}

}  // namespace

void start() {
  Wire.begin();
  Wire.setClock(100000);
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(5000, true);   // a stuck bus must not freeze the firmware
#endif

  // Scan the whole bus and list who answers.
  TELEMETRY_TEXT("# IMU escaneo I2C (SDA=%d, SCL=%d):", PIN_I2C_SDA, PIN_I2C_SCL);
  uint8_t found = 0;
  bool at_0x68 = false;
  bool at_0x69 = false;
  for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      TELEMETRY_TEXT(" 0x%02X", addr);
      ++found;
      if (addr == 0x68) at_0x68 = true;
      if (addr == 0x69) at_0x69 = true;
    }
  }
  TELEMETRY_TEXT("%s\n", found == 0 ? " ninguno" : "");

  if (!at_0x68) {
    if (at_0x69) {
      TELEMETRY_TEXT("# AVISO hay algo en 0x69: AD0 esta en alto. Ponlo a GND para 0x68\n");
    }
    TELEMETRY_TEXT("# AVISO no encontre la MPU-6050 en 0x68. Revisa SDA=20, SCL=21, la "
                      "alimentacion y AD0=GND. Las pruebas de las ruedas no la necesitan\n");
    return;
  }

  uint8_t who = 0;
  if (!readRegisters(REG_WHO_AM_I, &who, 1) || !writeRegister(REG_PWR_MGMT_1, 0x00)) {
    TELEMETRY_TEXT("# AVISO la MPU-6050 contesta el escaneo pero no la lectura. Revisa el cableado\n");
    return;
  }
  TELEMETRY_TEXT("# IMU MPU-6050 en 0x68 (WHO_AM_I=0x%02X, el original da 0x68). "
                    "Mueve el robot: ejes en g y grados/s\n", who);
  reading = true;
  next_ms = millis() + 100;   // the sensor needs a moment after waking up
  end_ms = millis() + DURATION_MS;
}

void poll(bool running_test) {
  if (!reading) return;
  if (running_test) {   // a test started: the I2C reads stop (the motors go first)
    stopReading(false);
    return;
  }
  const uint32_t now = millis();
  if (static_cast<int32_t>(now - end_ms) >= 0) {
    stopReading(true);
    TELEMETRY_TEXT("# OK imu fin\n");
    return;
  }
  if (static_cast<int32_t>(now - next_ms) < 0) return;
  next_ms += SAMPLE_PERIOD_MS;

  uint8_t raw[14];
  if (!readRegisters(REG_ACCEL_XOUT_H, raw, sizeof(raw))) {
    stopReading(false);
    TELEMETRY_TEXT("# AVISO la MPU-6050 dejo de contestar\n");
    return;
  }
  int16_t v[7];   // ax ay az temp gx gy gz, big endian
  for (uint8_t i = 0; i < 7; ++i) {
    v[i] = static_cast<int16_t>((static_cast<uint16_t>(raw[2 * i]) << 8) | raw[2 * i + 1]);
  }
  // Default ranges: +-2 g (16384 LSB/g) and +-250 deg/s (131 LSB per deg/s).
  TELEMETRY_TEXT("# IMU a=%.3f/%.3f/%.3f g  giro=%.1f/%.1f/%.1f grados/s  temp=%.1f C\n",
                    static_cast<double>(v[0] / 16384.0f), static_cast<double>(v[1] / 16384.0f),
                    static_cast<double>(v[2] / 16384.0f), static_cast<double>(v[4] / 131.0f),
                    static_cast<double>(v[5] / 131.0f), static_cast<double>(v[6] / 131.0f),
                    static_cast<double>(v[3] / 340.0f + 36.53f));
}

}  // namespace imu

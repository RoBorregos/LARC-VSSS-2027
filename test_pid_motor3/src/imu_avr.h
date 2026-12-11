// imu_avr.h
// The "imu" command of the Arduino Mega: scans the I2C bus and, if an MPU-6050 answers at
// 0x68, shows its acceleration and rotation for a few seconds. If it is not there it only
// says so; nothing else in the firmware uses the IMU, so it never makes anything fail.

#pragma once

namespace imu {

// Scans the bus and starts the readings (a few lines, 5 per second).
void start();
// Call it from loop(). running_test = a test is running: the readings stop, the motors first.
void poll(bool running_test);

}  // namespace imu

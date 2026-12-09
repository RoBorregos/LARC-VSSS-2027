// config.h
// Everything that depends on the hardware, plus the default values of the tests.
// I keep it all in this one file so there's a single place to check before
// powering anything. Every value marked "TODO: CONFIRMAR" is something I took
// from the PCB, the robot firmware or a datasheet, but couldn't verify on the
// real robot. Please go through them before you connect the battery.

#pragma once
#include <cstdint>

// ============================================================================
// Board: ESP32-S3 (PCB VSSS_ESP32_MAIN_2025_V1 / V2_1 in electronics/)
// ============================================================================
// I read the pins straight from the PCB netlist. V1 and V2_1 have the same pinout.
// The robot firmware (robot_camion) still targets an ESP32-C6 with other pins;
// those don't apply here.
//
// TODO: CONFIRMAR: the module variant. GPIO35, GPIO36 and GPIO37 (encoders of
// wheels B and C) are free on WROOM-1U-N4/N8/N16, but on the "R8" variants
// (octal PSRAM) the chip uses them internally and the encoders won't count.

// Wheel order is the one robot.py uses (ANGLES_OMNI = 90, 180, 270) and the
// one robot_camion uses (motorLeft, motorBack, motorRight):
//   index 0 = A = left  (90°)   → TB6612 #1 channel A, connector U11
//   index 1 = B = back  (180°)  → TB6612 #1 channel B, connector U12
//   index 2 = C = right (270°)  → TB6612 #2 channel A, connector U13
// TODO: CONFIRMAR: that connector U11 really goes to the left wheel, U12 to the
// back one and U13 to the right one. Use "rueda <i> <rps>" to check.
struct WheelPins {
  int in1;            // AIN1/BIN1 of the TB6612
  int in2;            // AIN2/BIN2
  int pwm;            // PWMA/PWMB
  int enc_a;          // encoder channel A (net FAEx on the PCB)
  int enc_b;          // encoder channel B (net FBEx); -1 if it isn't wired
  const char* name; // the letter I print in the CSV
  const char* location;  // where it sits on the robot
};

constexpr int NUM_WHEELS = 3;

constexpr WheelPins WHEEL_PINS[NUM_WHEELS] = {
  //  IN1 IN2 PWM ENC_A ENC_B
  {   1,  2,  3,  14,  21, "A", "izquierda" },   // INA1, INA2, PWMA, FAE1, FBE1
  {   4,  5,  6,  35,  36, "B", "atras"     },   // INB1, INB2, PWMB, FAE2, FBE2
  {  12, 11, 10,  39,  37, "C", "derecha"   },   // INC1, INC2, PWMC, FAE3, FBE3
};

// STBY of BOTH TB6612 goes to the same net (STBY_MOTOR = IO7).
// Low = driver asleep, outputs open. The TB6612 has an internal pull-down on
// STBY, so while the ESP32 boots the motors stay off.
constexpr int PIN_STBY = 7;

// Other things on the PCB that this test doesn't use, listed so nobody reuses them:
//   IO8 = SDA, IO9 = SCL (4-pin connector U14, for the MPU6050)
//   IO13 = kicker signal, IO38 = RGB LED (SK6812), IO17/IO18 = UART1
constexpr int PIN_I2C_SDA = 8;    // TODO: CONFIRMAR (IMU, not used in this test)
constexpr int PIN_I2C_SCL = 9;    // TODO: CONFIRMAR (IMU, not used in this test)

// Which way each motor is mounted. If "rueda <i> 1" spins the wheel the wrong way
// (see README), set its flag here, or try it first with "invertir <i> 1".
// TODO: CONFIRMAR: one per wheel, after looking at the real robot.
constexpr bool MOTOR_INVERTED[NUM_WHEELS] = { false, false, false };
// Only for x4: if channels A and B of an encoder are swapped, the count goes
// backwards. The firmware stops with "encoder al reves" if it notices.
// TODO: CONFIRMAR: one per wheel, with "encoder x4" and "rueda <i> 1".
constexpr bool ENCODER_INVERTED[NUM_WHEELS] = { false, false, false };

// Wheel used by the single-wheel tests (escalon, zona, pid, vueltas).
// It can be changed without recompiling with "ruedaprueba <0|1|2>".
constexpr int TEST_WHEEL = 0;

// ============================================================================
// Driver (TB6612FNG)
// ============================================================================
constexpr uint32_t PWM_FREQUENCY_HZ = 20000;   // same as Motor.hpp
constexpr uint8_t PWM_RESOLUTION_BITS = 8;      // 0..255

// ============================================================================
// Motor: E-S Motor 1220WG-N20VA-42-EN 6VB45 (N20, worm gear 1:42, 6 V)
// ============================================================================
// Datasheet: 530 RPM with no load at 6 V, stall current <= 0.65 A.
// With 0.65 A at 6 V, a stall at 8.4 V would draw ~0.91 A: under the 1.2 A
// average the TB6612 allows per channel. Still, measure it (see README).
// TODO: CONFIRMAR: the stall current, with a bench supply and a multimeter (< 1 s).
constexpr float MOTOR_DATASHEET_RPM = 530.0f;
constexpr float MOTOR_STALL_CURRENT_A = 0.65f;

// Wheel pulses per turn counting only the rising edges of channel A (x1):
// 7 PPR on the motor x 42 = 294. In x2 it's 588 and in x4 1176; the firmware
// does that math by itself, here you always write the x1 value.
// TODO: CONFIRMAR: robot_camion uses ENCODER_RESOLUTION = 826 (Constants.hpp:5).
// 826 = 7 x 118, as if the motor were 1:118. The firmware doesn't explain where it
// comes from. Measure it with "vueltas 10" (README); "ppr <v>" changes it live.
constexpr float PULSES_PER_REV = 294.0f;

constexpr float FILTER_ALPHA = 0.3f;   // EMA of the encoder (Encoder.hpp: alpha_)
constexpr uint32_t GLITCH_NS = 5000;  // pulses shorter than this are noise

// ============================================================================
// Robot geometry (copied from robot.py / rSim vssconfig.h)
// ============================================================================
// TODO: CONFIRMAR: robot.py itself asks "Why are the two radii different?".
// I can't answer that from the code. Compare with the CAD.
constexpr float WHEEL_RADIUS_M = 0.026f;                      // WHEEL_RADIUS
constexpr float CENTER_DIST_M = 0.0375f + 0.0025f / 2.0f;    // CENTRAL_DIST_WHEEL
// TODO: CONFIRMAR: robot.py asks "Are these angles the same as in our real robot?"
// and the wheel orientation is being changed in the CAD right now.
constexpr float WHEEL_ANGLES_DEG[NUM_WHEELS] = { 90.0f, 180.0f, 270.0f };
// TODO: CONFIRMAR: robot.py uses MAX_RPM = 440, but the motor datasheet says
// 530 RPM with no load at 6 V. 440 may be a "with load" value; I don't know.
constexpr float ROBOT_PY_MAX_RPM = 440.0f;

// ============================================================================
// Battery
// ============================================================================
// TODO: CONFIRMAR: probably a 2S LiPo: 7.4 V nominal, 8.4 V full, 6.0 V empty.
// This is only the value assumed when nobody says otherwise; the command
// "bateria <V>" overrides it with what your multimeter reads.
constexpr float BATTERY_VOLTAGE = 7.4f;

// There's no battery divider on the PCB: the 7.4 V net only goes to the TB6612s
// and the 5 V regulator. If you add one, put its ADC pin and its ratio here.
// TODO: CONFIRMAR: -1 = no divider (only "bateria <V>" by hand).
constexpr int PIN_BATTERY_ADC = -1;
constexpr float BATTERY_DIVIDER = 3.0f;   // (R1 + R2) / R2, e.g. 20k over 10k

// Compensation: PWM x V_nom / max(V_bat, V_floor). V_nom is the voltage the gains
// were tuned for: the simulator computes K at 6 V (SUPPLY_V), so it's 6 V.
// With V_floor = V_nom the factor can never go above 1, so compensating can only
// lower the PWM, never push it up.
constexpr float V_NOMINAL = 6.0f;
constexpr float V_FLOOR = 6.0f;

// ============================================================================
// Loop timing
// ============================================================================
// A hardware timer (esp_timer) wakes the control task every 5 ms. The encoder
// is read every 2 ticks (10 ms, like Motor::tick) and the PID runs every
// 5 ticks (25 ms, like the robot) or every 2 ticks with "periodo 10".
constexpr uint32_t TICK_PERIOD_MS = 5;
constexpr uint32_t ENCODER_PERIOD_MS = 10;
constexpr uint32_t CONTROL_PERIOD_MS = 25;

constexpr uint32_t BAUD_RATE = 921600;   // same as monitor_speed in platformio.ini

// ============================================================================
// Safety
// ============================================================================
constexpr int PWM_MAX_DEFAULT = 180;        // with 8.4 V, 180/255 gives ~5.9 V on average
constexpr int PWM_MAX_ABSOLUTE = 255;
constexpr uint32_t WATCHDOG_DEFAULT_MS = 2000;
constexpr uint32_t WATCHDOG_MIN_MS = 200;
constexpr uint32_t WATCHDOG_MAX_MS = 30000;

// Stuck wheel: |PWM| >= PWM_STALL with no pulses for STALL_TIME_MS.
constexpr int PWM_STALL = 100;
constexpr uint32_t STALL_TIME_MS = 300;     // "trabado <ms>"
constexpr int STALL_PWM_LIMIT = 80;          // "limitar" mode: PWM cap while stuck
constexpr uint32_t STALL_MAX_LIMITED_MS = 2000;  // after this, it shuts down anyway
constexpr uint32_t STALL_RELEASE_MS = 50;     // pulses for this long = it's free again

// Encoder pointing the wrong way (only x4): |PWM| >= 60, the speed has the
// opposite sign and is above 0.5 RPS for 150 ms → stop.
constexpr int SIGN_PWM_MIN = 60;
constexpr float SIGN_RPS_MIN = 0.5f;
constexpr uint32_t SIGN_TIME_MS = 150;

// Reversals without channel B: wait until the wheel is still before reversing.
constexpr float REVERSE_STILL_RPS = 0.1f;
constexpr uint32_t REVERSE_STILL_MS = 100;
constexpr uint32_t REVERSE_TIMEOUT_MS = 3000;

// ============================================================================
// Default gains
// ============================================================================
// Pole-zero cancellation tuning from control_simulation/simulador_motor_pid.py.
constexpr float KP_DEFAULT = 28.9f;
constexpr float KI_DEFAULT = 115.5f;
// Kd stays at 0: the derivative amplifies the encoder noise (mentor's advice).
constexpr float KD_DEFAULT = 0.0f;

// What robot_camion.ino uses today (lines 50-52). Only the "robot" command loads them.
constexpr float KP_ROBOT = 10.0f;
constexpr float KI_ROBOT[NUM_WHEELS] = { 360.0f, 210.0f, 250.0f };   // Left, Back, Right

// ============================================================================
// Test defaults
// ============================================================================
constexpr uint32_t BEFORE_MS = 300;            // at rest before each test
constexpr uint32_t AFTER_MS = 500;          // at rest at the end ("despues <ms>")
constexpr uint32_t OPEN_STEP_MS_DEFAULT = 3000;
constexpr uint32_t PID_MS_DEFAULT = 3000;

constexpr int DEAD_ZONE_STEP_DEFAULT = 2;
constexpr uint32_t DEAD_ZONE_MS_DEFAULT = 200;
constexpr int DEAD_ZONE_TURNING_PULSES = 3;
constexpr uint32_t DEAD_ZONE_HOLD_MS = 500;

constexpr int TURNS_PWM_DEFAULT = 80;
constexpr uint32_t TURNS_TIMEOUT_MS = 30000;

// ============================================================================
// Three-wheel tests
// ============================================================================
// Low limits on purpose. For reference, basic.py uses V_MAX = 0.8 m/s and W_MAX = 8 rad/s.
constexpr float OMNI_V_MAX = 0.5f;            // m/s, per axis
constexpr float OMNI_W_MAX = 8.0f;            // rad/s
constexpr float OMNI_MAX_RPS_DEFAULT = 4.0f;  // wheel cap for the scaling ("omnimax <rps>")
constexpr uint32_t OMNI_MS_DEFAULT = 2000;
constexpr uint32_t WHEEL_MS_DEFAULT = 3000;

constexpr uint32_t SEQUENCE_STEP_MS = 1500;
constexpr uint32_t SEQUENCE_PAUSE_MS = 1000;

struct SequenceStep {
  const char* name;
  float vx, vy, w;   // m/s, m/s, rad/s, in the robot frame
};

// Every step is followed by a pause at 0, so "atras" after "adelante" always goes through 0.
constexpr SequenceStep SEQUENCE[] = {
  { "adelante",        0.30f,  0.00f,  0.0f },
  { "atras",          -0.30f,  0.00f,  0.0f },
  { "izquierda",       0.00f,  0.30f,  0.0f },
  { "derecha",         0.00f, -0.30f,  0.0f },
  { "diagonal",        0.20f,  0.20f,  0.0f },
  { "giro_antihorario", 0.00f, 0.00f,  6.0f },
  { "giro_horario",    0.00f,  0.00f, -6.0f },
  // Right wheel would need ~4.96 RPS; with omnimax = 4 everything is scaled by ~0.81.
  { "saturacion",      0.50f,  0.00f,  8.0f },
};
constexpr int SEQUENCE_STEPS = sizeof(SEQUENCE) / sizeof(SEQUENCE[0]);

// config.h
// Everything that depends on the hardware, plus the default values of the tests.
// I keep it all in this one file so there's a single place to check before
// powering anything. Every value marked "TODO: CONFIRMAR" is something I took
// from the PCB, the robot firmware or a datasheet, but couldn't verify on the
// real robot. Please go through them before you connect the battery.

#pragma once
#include <cstdint>

// ============================================================================
// Board selection
// ============================================================================
// platformio.ini defines one of these per environment:
//   BOARD_ESP32S3  → env esp32s3: ESP32-S3 SuperMini (the robot)
//   BOARD_ESP32    → env esp32:   classic ESP32 (esp32dev), for bench tests
//   BOARD_MEGA     → env mega:    Arduino Mega 2560 (AVR, 8 KB of RAM)
// native and sim define none: they get the S3 pins (the tests don't touch pins).
// BOARD_NAME is what "# AJUSTES placa=..." prints. The simulator overrides it with
// "simulada", so a CSV from a simulated run can never be mistaken for a real one.
#if (defined(BOARD_ESP32) + defined(BOARD_ESP32S3) + defined(BOARD_MEGA)) > 1
#error "Define only one of BOARD_ESP32, BOARD_ESP32S3 or BOARD_MEGA"
#endif
#if !defined(BOARD_ESP32) && !defined(BOARD_ESP32S3) && !defined(BOARD_MEGA)
#define BOARD_ESP32S3
#endif

#ifndef BOARD_NAME
#if defined(BOARD_ESP32)
#define BOARD_NAME "esp32"
#elif defined(BOARD_MEGA)
#define BOARD_NAME "mega"
#else
#define BOARD_NAME "esp32s3"
#endif
#endif

// Autonomous mode (auto / volcar, see autonomo.h): on every board. The Mega keeps the log in
// its EEPROM; the ESP32 boards in a LittleFS file; the computer-side builds (native tests,
// simulator: no ARDUINO macro) use a RAM stand-in, so it can be tested without the board.
#define AUTONOMO_DISPONIBLE 1

// Wheel order is the one robot.py uses (ANGLES_OMNI = 90, 180, 270) and the
// one robot_camion uses (motorLeft, motorBack, motorRight):
//   index 0 = A = left  (90°)   → motor 1
//   index 1 = B = back  (180°)  → motor 2
//   index 2 = C = right (270°)  → motor 3
// Confirmed by the team: motor 1 is the left one, motor 2 the back one and motor 3
// the right one. The same assignment is used on both boards.
struct WheelPins {
  int in1;            // IN1 of the driver
  int in2;            // IN2
  int pwm;            // PWM
  int enc_a;          // encoder channel A
  int enc_b;          // encoder channel B; -1 if it isn't wired
  const char* name; // the letter I print in the CSV
  const char* location;  // where it sits on the robot
};

constexpr int NUM_WHEELS = 3;

#ifdef BOARD_ESP32S3
// ----------------------------------------------------------------------------
// ESP32-S3 SuperMini (the robot). Pins match the schematic SCH_Schematic1
// (EasyEDA, roborregos, V1.0, updated 2026-12-03). It uses the native USB of the
// S3 (no CP2102 bridge): see the USB-CDC flags in platformio.ini.
// The robot firmware (robot_camion) still targets an ESP32-C6 with other pins;
// those don't apply here.
//
// TODO: CONFIRMAR: GPIO33 and GPIO34 (IN1/IN2 of wheel C) and GPIO35/36 (I2C) are
// not available on modules with octal PSRAM (R8/R16 variants); check the
// SuperMini's module before powering. Also check that every GPIO in this table is
// actually broken out on the SuperMini header.
// ----------------------------------------------------------------------------
inline constexpr WheelPins WHEEL_PINS[NUM_WHEELS] = {
  //  IN1 IN2 PWM ENC_A ENC_B
  {  12, 13, 11,   2,   4, "A", "izquierda" },   // Motor 1, driver 1 channel A
  {  17, 18, 14,   5,   6, "B", "atras"     },   // Motor 2, driver 1 channel B
  {  33, 34, 21,   7,  10, "C", "derecha"   },   // Motor 3, driver 2 channel A
};

// STBY of both drivers goes to the same pin.
// Low = driver asleep, outputs open. The TB6612FNG has an internal pull-down on
// STBY, so the motors stay off while the ESP32 boots. Driver 1 uses channels A
// and B; driver 2 only channel A (its channel B is unconnected).
// The encoders are powered from 3V3, so their outputs never exceed 3.3 V.
constexpr int PIN_STBY = 8;

// I2C bus: MPU-6050 (3V3). Not used in this test.
constexpr int PIN_I2C_SDA = 35;
constexpr int PIN_I2C_SCL = 36;

// Spare pins: Extra1 = GPIO37, Extra2 = GPIO38, on the JST connector (3V3, GND,
// Extra1, Extra2). Listed here so nobody reuses them.
constexpr int PIN_EXTRA1 = 37;
constexpr int PIN_EXTRA2 = 38;

// Status LED of the autonomous mode. The SuperMini's on-board LED is the RGB one on GPIO48
// (a WS2812: it is driven with neopixelWrite, not digitalWrite).
// TODO: CONFIRMAR: that your SuperMini has it on GPIO48; if not, change this pin (set
// STATUS_LED_RGB to false for a plain LED, e.g. one on PIN_EXTRA1).
constexpr int PIN_STATUS_LED = 48;
constexpr bool STATUS_LED_RGB = true;
#endif  // BOARD_ESP32S3

#ifdef BOARD_ESP32
// ----------------------------------------------------------------------------
// Classic ESP32 (esp32dev), bench wiring only: it is not the robot's board.
// Pins as in "conexiones_esp32.pdf" (2 x TB6612FNG, 3 encoders, MPU-6050):
//   driver 1: PWMA=4  AIN1=5  AIN2=13 (motor 1)   PWMB=14 BIN1=16 BIN2=17 (motor 2)
//   driver 2: PWMA=18 AIN1=19 AIN2=15 (motor 3)   PWMB, BIN1, BIN2 to GND
//   STBY of both drivers: GPIO23.   Encoders: C1 = channel A, C2 = channel B.
// GPIO34..39 are input-only and have NO internal pull-up or pull-down: motor 2's
// encoder (34, 35) is on them. That is fine for push-pull outputs powered at 3.3 V, but
// they would need an external pull-up if an encoder had open-collector outputs.
// GPIO16/17 are used by the PSRAM on WROVER modules; on a WROOM (esp32dev) they are free.
// GPIO5 and GPIO15 are strapping pins (read at reset, pulled high): AIN2 of motor 3 is on
// GPIO15, so it is high while the chip boots. It is harmless because STBY (GPIO23) has the
// driver's internal pull-down, but do not add an external pull-down on GPIO15 or GPIO5.
// ----------------------------------------------------------------------------
inline constexpr WheelPins WHEEL_PINS[NUM_WHEELS] = {
  //  IN1 IN2 PWM ENC_A ENC_B
  {   5, 13,  4,  32,  33, "A", "izquierda" },   // Motor 1, driver 1 channel A
  {  16, 17, 14,  34,  35, "B", "atras"     },   // Motor 2, driver 1 channel B
  {  19, 15, 18,  25,  26, "C", "derecha"   },   // Motor 3, driver 2 channel A
};

constexpr int PIN_STBY = 23;   // shared by both drivers

// Status LED of the autonomous mode: the dev board's own LED on GPIO2 (a plain LED).
constexpr int PIN_STATUS_LED = 2;
constexpr bool STATUS_LED_RGB = false;

constexpr int PIN_I2C_SDA = 21;
constexpr int PIN_I2C_SCL = 22;

// A typo here must not reach the robot: no GPIO may be used twice.
constexpr bool pinsAreUnique() {
  int pins[NUM_WHEELS * 5 + 3] = {};
  int n = 0;
  for (int i = 0; i < NUM_WHEELS; ++i) {
    pins[n++] = WHEEL_PINS[i].in1;
    pins[n++] = WHEEL_PINS[i].in2;
    pins[n++] = WHEEL_PINS[i].pwm;
    pins[n++] = WHEEL_PINS[i].enc_a;
    pins[n++] = WHEEL_PINS[i].enc_b;
  }
  pins[n++] = PIN_STBY;
  pins[n++] = PIN_I2C_SDA;
  pins[n++] = PIN_I2C_SCL;
  for (int i = 0; i < n; ++i) {
    for (int k = i + 1; k < n; ++k) {
      if (pins[i] == pins[k]) return false;
    }
  }
  return true;
}
static_assert(pinsAreUnique(), "a GPIO is assigned twice in BOARD_ESP32");
#endif  // BOARD_ESP32

#ifdef BOARD_MEGA
// ----------------------------------------------------------------------------
// Arduino Mega 2560 (5 V logic). Two TB6612FNG:
//   driver 1: motor 1 = channel A, motor 2 = channel B (VM 7.4 V, VCC 5 V)
//   driver 2: motor 3 = channel A (VM 6 V); its channel B is not used (inputs to GND)
// STBY is shared by both drivers. GND must be common (Mega, drivers, supplies).
//
// Encoder channel A goes to an external-interrupt pin: pin 2 = INT4, pin 3 = INT5,
// pin 18 = INT3 (src/hw_encoder_avr.cpp has one ISR per vector, so channel A of the
// wheels must stay on exactly these three pins). Channel B goes to any pin: the ISR
// reads it straight from the port register (pins 30, 31, 32 = PC7, PC6, PC5).
// Pin 18 is TX1, so Serial1 can't be used. The PWM pins are on Timer3 (5) and
// Timer4 (6, 7), never Timer0, so millis()/micros() are not affected.
//
// Encoder modes here: x1 and x2 (like the ESP32), plus x2d = both edges of A with
// the direction read from B (signed count, 588 per turn). x4 does not exist (B has
// no interrupt). There is no hardware glitch filter either (GLITCH_NS is unused).
// ----------------------------------------------------------------------------
inline constexpr WheelPins WHEEL_PINS[NUM_WHEELS] = {
  //  IN1 IN2 PWM ENC_A ENC_B
  {  22, 23,  5,   2,  30, "A", "izquierda" },   // Motor 1, driver 1 channel A
  {  24, 25,  6,   3,  31, "B", "atras"     },   // Motor 2, driver 1 channel B
  {  26, 27,  7,  18,  32, "C", "derecha"   },   // Motor 3, driver 2 channel A
};

constexpr int PIN_STBY = 28;

// STBY of driver 1 (motors 1 and 2) is wired to pin 29. setup() drives it HIGH
// before any motor initialisation (see main.cpp).
constexpr int STBY_DRIVER1 = 29;

// I2C bus: MPU-6050 (AD0 = GND → address 0x68, INT not connected). Not used in this
// test; the pins are the Mega's hardware I2C. The module takes 3.3 V while the Mega
// drives 5 V: see the checklist in the README before connecting it.
constexpr int PIN_I2C_SDA = 20;
constexpr int PIN_I2C_SCL = 21;

// Status LED (the one on the board): slow blink = waiting, on = running, fast blink = done or failed.
constexpr int PIN_STATUS_LED = 13;

// Compile-time checks of the table above, so a typo can't reach the robot.
static_assert(WHEEL_PINS[0].enc_a == 2 && WHEEL_PINS[1].enc_a == 3 && WHEEL_PINS[2].enc_a == 18,
              "encoder channel A of wheels 0, 1, 2 must be on pins 2, 3, 18 (INT4, INT5, INT3)");
static_assert(WHEEL_PINS[0].pwm == 5 && WHEEL_PINS[1].pwm == 6 && WHEEL_PINS[2].pwm == 7,
              "PWM pins must be 5 (Timer3) and 6, 7 (Timer4)");
static_assert(WHEEL_PINS[0].enc_b >= 0 && WHEEL_PINS[1].enc_b >= 0 && WHEEL_PINS[2].enc_b >= 0,
              "x2d needs channel B on every wheel");
#endif  // BOARD_MEGA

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
#ifdef BOARD_MEGA
// Timer3/Timer4 at prescaler 1, phase-correct 8 bits: 16 MHz / 510 = 31.37 kHz.
// (The Arduino default for these pins is 490 Hz, which makes the motors whine.)
constexpr uint32_t PWM_FREQUENCY_HZ = 31372;
#else
constexpr uint32_t PWM_FREQUENCY_HZ = 20000;   // same as Motor.hpp
#endif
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
// Schematic: 2S LiPo "BATERIA7.4V", 800 mAh: 7.4 V nominal, 8.4 V full, 6.0 V empty.
// Three motors stalled at once would draw ~2 A: keep the stall tests short.
// This is only the value assumed when nobody says otherwise; the command
// "bateria <V>" overrides it with what your multimeter reads.
constexpr float BATTERY_VOLTAGE = 7.4f;

// The schematic has no battery divider: the battery voltage is not measured. If
// you add one, put its ADC pin and its ratio here.
// -1 = no divider (only "bateria <V>" by hand).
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
// A hardware timer (esp_timer on the ESP32, micros() on the Mega) wakes the control
// loop every TICK_PERIOD_MS = 1 ms. The control period is a whole number of ticks, so
// "periodo <ms>" accepts any value from PERIOD_MIN_MS to PERIOD_MAX_MS. (It used to be a
// 5 ms tick, which only allowed multiples of 5.)
//
// The encoder is read:
//   * period < ENCODER_SYNC_BELOW_MS (20): right before each control cycle, so the PID
//     always sees a fresh measurement and the encoder window equals the control period;
//   * otherwise every ENCODER_PERIOD_MS = 10 ms, like Motor::tick in the robot. That is
//     what the default (25 ms) has always done, so earlier tests stay comparable.
constexpr uint32_t TICK_PERIOD_MS = 1;
constexpr uint32_t ENCODER_PERIOD_MS = 10;
constexpr uint32_t ENCODER_SYNC_BELOW_MS = 20;
constexpr uint32_t CONTROL_PERIOD_MS = 25;      // the default: do not change (comparable tests)
constexpr uint32_t PERIOD_MIN_MS = 2;
constexpr uint32_t PERIOD_MAX_MS = 50;
// "periodo <ms>" is refused when the slowest cycle measured so far, times this, does not
// fit in the period (the rest is headroom for serial and interrupts). See "tiempos".
constexpr float PERIOD_HEADROOM = 1.5f;
// How often the encoder is read for a given control period (see above).
inline constexpr uint32_t encoderPeriodFor(uint32_t control_period_ms) {
  return control_period_ms < ENCODER_SYNC_BELOW_MS ? control_period_ms : ENCODER_PERIOD_MS;
}
// A control cycle that starts later than this many periods after the previous one counts
// as overrun ("ciclo atrasado").
constexpr float OVERRUN_LATE_FACTOR = 1.5f;

// Telemetry decimation: "decimar <n>" sends 1 of every n rows over serial.
constexpr uint32_t DECIMATION_MAX = 1000;
// A serial link is "full" for the bandwidth warning at this fraction of baud / 10.
constexpr float SERIAL_USABLE_FRACTION = 0.8f;

#ifdef BOARD_MEGA
// 921600 has a large UBRR error on a 16 MHz AVR; 500000 is exact with U2X.
constexpr uint32_t BAUD_RATE = 500000;   // same as monitor_speed of env:mega
#else
constexpr uint32_t BAUD_RATE = 921600;   // same as monitor_speed in platformio.ini
#endif

// ============================================================================
// Mega autonomous mode (no computer): "auto <test>" arms it, the next boot without USB runs it
// ============================================================================
constexpr uint32_t AUTO_WAIT_MS = 5000;      // after power-on, before the motors move
constexpr uint32_t AUTO_MAX_MS = 60000;      // total time ceiling of an autonomous test
                                             // (the log stores time in 16 bits: 65 s at most)
// ESP32 boards: the log is a LittleFS file. It keeps every control cycle (25 ms or the current
// period) for at least AUTO_MIN_LOG_MS: if the file is too small for that at a short period,
// the log keeps one row of every N instead.
constexpr uint32_t AUTO_LOG_BYTES = 327680;  // 320 KB: 6547 three-wheel rows (32 s at 5 ms) or 19252 one-wheel rows
constexpr uint32_t AUTO_MIN_LOG_MS = 30000;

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

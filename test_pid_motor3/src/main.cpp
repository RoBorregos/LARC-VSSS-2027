// main.cpp
// Test firmware for the wheel-speed PID of the VSS robot (ESP32-S3, classic ESP32
// or Arduino Mega 2560: see config.h and platformio.ini).
//
// main only builds things and starts the cores; it has no hardware logic:
//   1. Every motor pin low, so nothing moves while the board boots.
//   2. Three wheels, each one = encoder (PCNT) + driver (TB6612) + PID.
//   3. The test sequencer, which asks the wheels for speeds.
//   4. The two tasks: control on core 1, serial on core 0 (see nucleos.h).
//
// Over serial it takes text commands (type "ayuda") and answers with "#" lines
// and one CSV row per control cycle.

#include <Arduino.h>

#include "config.h"
#include "control/rueda.h"
#include "autonomo_placa.h"
#ifdef BOARD_MEGA
#include "hw_encoder_avr.h"
#include "imu_avr.h"
#else
#include "hw_encoder.h"
#endif
#include "hw_puente.h"
#include "nucleos.h"
#include "pruebas.h"
#include "telemetria.h"

namespace {
#ifdef BOARD_MEGA
ISRCounter counters[NUM_WHEELS];     // external interrupts (the Mega has no PCNT)
#else
PCNTCounter counters[NUM_WHEELS];
#endif
TB6612Bridge bridges[NUM_WHEELS];
control::Wheel wheels[NUM_WHEELS];
TestRunner tests;
}  // namespace

void setup() {
  // First of all: every motor pin and STBY low.
  bridgesShutdownAll();

#ifdef BOARD_MEGA
  // STBY of driver 1 is wired to pin 29: HIGH before any motor init so the driver is awake.
  pinMode(STBY_DRIVER1, OUTPUT);
  digitalWrite(STBY_DRIVER1, HIGH);
#endif

#ifndef BOARD_MEGA
  // A bigger TX buffer so a burst of rows doesn't block the serial task.
  Serial.setTxBufferSize(4096);
#endif
  Serial.begin(BAUD_RATE);

  telemetry::init(48);

  bool hardware_ok = true;
  for (int i = 0; i < NUM_WHEELS; ++i) {
    const WheelPins& p = WHEEL_PINS[i];
    bridges[i].init(p.in1, p.in2, p.pwm, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
    if (!counters[i].init(p.enc_a, p.enc_b, GLITCH_NS)) hardware_ok = false;
    wheels[i].init(&counters[i], &bridges[i], PULSES_PER_REV, FILTER_ALPHA,
                      MOTOR_INVERTED[i], ENCODER_INVERTED[i]);
  }
  tests.init(wheels);

  TELEMETRY_TEXT("\n# LISTO test_pid_motor (placa %s, 3 ruedas). Prueba de una rueda: %s (%s). "
                    "Escribe 'ayuda'.\n",
                    BOARD_NAME, WHEEL_PINS[TEST_WHEEL].name, WHEEL_PINS[TEST_WHEEL].location);
  if (!hardware_ok) {
    TELEMETRY_TEXT("# AVISO no se pudo configurar algun encoder (PCNT). Revisa los pines en config.h\n");
  }
  tests.printConfig();

  if (!cores::init(tests)) {
    // Without the tasks nothing works; at least say it on the UART directly.
    Serial.println("# ERROR no pude crear las tareas o el temporizador");
  }
  autorun::begin(tests);   // armed by "auto": waits 5 s and runs once, if no computer is there
}

void loop() {
#ifdef BOARD_MEGA
  // One core, no tasks: the whole firmware is this call (see nucleos_avr.cpp).
  cores::poll();
  autorun::poll();
  imu::poll(tests.running());
#else
  // Everything happens in the two tasks. Arduino's loop only serves the autonomous mode (the
  // wait, the LED, the log in flash): it runs at priority 1, under the control task.
  autorun::poll();
  vTaskDelay(pdMS_TO_TICKS(5));
#endif
}

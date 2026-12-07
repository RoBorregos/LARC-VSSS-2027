// config.h
// Aquí está TODO lo que depende del hardware y los valores por defecto de la prueba.
// Si algo dice "TODO: CONFIRMAR", lo saqué del firmware del robot o de la PCB,
// pero no estoy seguro de que sea así en tu robot. Revísalo antes de energizar.
//
// Lo único que vive fuera de aquí es el modo USB, en platformio.ini.

#pragma once
#include <Arduino.h>
#include "driver/gpio.h"

// ============================================================================
// Placa
// ============================================================================
// sketch.yaml del robot dice esp32:esp32:esp32c6 → ESP32-C6.
// TODO: CONFIRMAR: la PCB de electronics/ usa un ESP32-S3-WROOM-1U, con otros pines.
// Este proyecto está hecho para el C6, que es lo que usa el firmware.

// ============================================================================
// ¿Qué rueda vamos a probar?
// ============================================================================
// 0 = A (motorLeft), 1 = B (motorBack), 2 = C (motorRight). Igual que en Constants.hpp.
#define RUEDA_PRUEBA 0

struct PinesRueda {
  uint8_t in1;      // inX1 en Constants.hpp
  uint8_t in2;      // inX2
  uint8_t pwm;      // PWMX
  gpio_num_t enc;   // ENCX (un solo cable de encoder por motor)
  const char* nombre;
};

// Copiados de Constants.hpp (líneas 9-22).
// TODO: CONFIRMAR: no coinciden con la PCB del repo (allá PWMA=IO3, AIN1=IO1, AIN2=IO2).
// Ojo: en el C6, los pines 8 y 9 (rueda A) son de "strapping". Mientras la placa
// arranca no los controlamos, así que la rueda A podría dar un brinco al prender.
constexpr PinesRueda PINES_RUEDAS[3] = {
  {  9, 14,  8, GPIO_NUM_7, "A" },
  { 19, 18, 20, GPIO_NUM_6, "B" },
  {  2,  1,  0, GPIO_NUM_5, "C" },
};

// Ganancias que tiene hoy cada rueda en robot_camion.ino (líneas 50-52).
// Solo las usa el comando "robot".
constexpr float KI_ROBOT[3] = { 360.0f, 210.0f, 250.0f };  // A=Left, B=Back, C=Right
constexpr float KP_ROBOT = 10.0f;

// ============================================================================
// Driver de motor
// ============================================================================
// TODO: CONFIRMAR: el firmware no dice qué driver es. La PCB usa un TB6612FNG, y
// la lógica de Motor::set_pwm() (IN1/IN2 + PWM) es la de ese driver.
//
// Pin STBY del TB6612. Si es -1, no lo tocamos (como hace el firmware del robot).
// TODO: CONFIRMAR: si en tu placa STBY va a un GPIO, pon aquí el número. Si no,
// el motor nunca se va a mover. En la PCB del repo es el IO7 del S3.
constexpr int PIN_STBY = -1;

// PWM: igual que Motor.hpp (líneas 16-17).
constexpr uint32_t PWM_FRECUENCIA_HZ = 20000;
constexpr uint8_t  PWM_RESOLUCION_BITS = 8;     // 0..255

// ============================================================================
// Alimentación
// ============================================================================
// TODO: CONFIRMAR: la PCB dice 7.4 V (LiPo 2S). Cargada llega a 8.4 V.
// El motor es de 6 V. Con 8.4 V, un PWM de 180/255 da en promedio unos 5.9 V,
// así que el límite de 180 de abajo deja al motor cerca de su voltaje nominal.
// Este número es solo informativo: el código no lo usa para calcular nada.
constexpr float VOLTAJE_BATERIA = 7.4f;

// ============================================================================
// Encoder
// ============================================================================
// Pulsos por vuelta de la RUEDA, contando solo flancos de subida de un canal (×1),
// que es como cuenta Encoder.hpp.
// TODO: CONFIRMAR: tu hoja de datos da 7 PPR × 42 = 294, pero el robot usa
// ENCODER_RESOLUTION = 826 (= 7 × 118, como si fuera un motor 1:118).
// Para salir de dudas usa el comando "vueltas 10" (ver README).
// También se puede cambiar sin recompilar con el comando "ppr".
constexpr float PULSOS_POR_VUELTA = 294.0f;

constexpr float ALFA_FILTRO = 0.3f;       // Encoder.hpp: alpha_
constexpr uint32_t GLITCH_NS = 5000;      // Encoder.hpp: max_glitch_ns

// ============================================================================
// Tiempos del lazo (igual que el robot)
// ============================================================================
constexpr uint32_t PERIODO_ENCODER_MS = 10;   // Motor::tick()
constexpr uint32_t PERIODO_CONTROL_MS = 25;   // loop() de robot_camion.ino

constexpr uint32_t BAUDIOS = 115200;          // el robot usa 9600, pero no alcanza para el CSV

// ============================================================================
// Seguridad
// ============================================================================
constexpr int PWM_MAX_DEFECTO = 180;          // tope por defecto (se cambia con "pwmmax")
constexpr int PWM_MAX_ABSOLUTO = 255;         // de aquí no pasa nunca
constexpr uint32_t WATCHDOG_DEFECTO_MS = 2000;  // si no llega nada en este tiempo, PWM = 0
constexpr uint32_t WATCHDOG_MIN_MS = 200;
constexpr uint32_t WATCHDOG_MAX_MS = 30000;
// Corte por motor trabado: |PWM| >= PWM_TRABADO por más de TIEMPO_TRABADO_MS sin pulsos.
constexpr int PWM_TRABADO = 100;
constexpr uint32_t TIEMPO_TRABADO_MS = 300;

// ============================================================================
// Valores por defecto de las pruebas
// ============================================================================
// Tu sintonía por cancelación polo-cero (control_vsss2/simultator_motor.py).
constexpr float KP_DEFECTO = 28.9f;
constexpr float KI_DEFECTO = 115.5f;
constexpr float KD_DEFECTO = 0.0f;

constexpr uint32_t ANTES_MS = 300;            // tiempo en reposo antes de cada prueba
constexpr uint32_t DESPUES_MS = 500;          // tiempo en reposo al final
constexpr uint32_t ESCALON_MS_DEFECTO = 3000;
constexpr uint32_t PID_MS_DEFECTO = 3000;     // duración de cada target en la prueba de PID

constexpr int ZONA_PASO_DEFECTO = 2;          // cuánto sube el PWM en cada paso
constexpr uint32_t ZONA_MS_DEFECTO = 200;     // cuánto dura cada paso
constexpr int ZONA_PULSOS_GIRA = 3;           // con 3 pulsos o más en un paso, decimos que gira
constexpr uint32_t ZONA_SOSTENER_MS = 500;    // ya que arrancó, cuánto lo dejamos antes de bajar

constexpr int VUELTAS_PWM_DEFECTO = 80;
constexpr uint32_t VUELTAS_TIMEOUT_MS = 30000;

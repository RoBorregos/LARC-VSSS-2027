// pid_vss.h
// El mismo PID que PID.h / PID.cpp del robot (es la librería del equipo AIZER).
// Dejé los nombres de los campos igual que en PID.h para que puedas comparar
// línea por línea. Lo nuevo son dos banderas para corregir los errores que encontraste,
// y p/i/d, que solo sirven para el CSV.

#pragma once
#include <Arduino.h>

// Igual que PID_ACCEPT_POSITIVES_ONLY / PID_ACCEPT_NEGATIVES_ONLY.
constexpr bool SOLO_POSITIVOS = true;
constexpr bool SOLO_NEGATIVOS = false;

// Corresponde a PID::PidParameters.
struct EstadoPID {
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;

  // 0 significa "sin límite", igual que en el original.
  double max_output = 0.0;
  double min_output = 0.0;
  float error_threshold = 0.0f;   // dentro de este error no se integra

  double integral_error = 0.0;
  double previous_error = 0.0;
  unsigned long last_iteration_ms = 0;
  bool first_run = true;

  double target = 0.0;
  double error = 0.0;    // lo escribe quien llama, antes de calcular
  double output = 0.0;

  bool one_direction_only = false;
  bool accept_type = SOLO_POSITIVOS;
  bool reset_within_threshold = false;

  // --- Correcciones (NO existen en el robot) ---
  // Apagadas, el PID se porta EXACTO como el original.
  // Error 1: en first_run, usar max_output como límite de arriba (y no min_output).
  bool corregir_clamp = false;
  // Error 2: dentro del umbral, NO llamar a reset(). Solo se deja de integrar
  // (eso ya lo hace la zona sin integración) y se mantiene la salida.
  bool corregir_reset = false;

  // --- Solo para el CSV ---
  double p = 0.0;
  double i = 0.0;
  double d = 0.0;
};

void pidReset(EstadoPID& pid);      // PID::reset()
void pidCalcular(EstadoPID& pid);   // PID::compute()

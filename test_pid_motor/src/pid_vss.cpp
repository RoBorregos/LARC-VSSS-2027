// pid_vss.cpp
// La lógica de PID.cpp, paso por paso. Cada bloque dice a qué líneas del
// original corresponde.

#include "pid_vss.h"

namespace {
// El mismo clamp de PID.cpp (líneas 28-32), con el mismo orden de comparaciones.
double limitar(double v, double abajo, double arriba) {
  return (v < abajo) ? abajo : (arriba < v) ? arriba : v;
}
}  // namespace

// PID::reset() (PID.cpp 34-42). Borra la memoria y vuelve a poner first_run.
// No toca ganancias ni límites.
void pidReset(EstadoPID& pid) {
  pid.integral_error = 0;
  pid.previous_error = 0;
  pid.output = 0;
  pid.error = 0;
  pid.target = 0;
  pid.last_iteration_ms = 0;
  pid.first_run = true;
  pid.p = pid.i = pid.d = 0;
}

// PID::compute() (PID.cpp 44-122).
void pidCalcular(EstadoPID& pid) {
  unsigned long ahora_ms = millis();

  // --- Primer ciclo (PID.cpp 47-66) ---
  // Todavía no hay dt, así que solo usa P. No integra ni deriva.
  if (pid.first_run) {
    pid.last_iteration_ms = ahora_ms;
    pid.previous_error = pid.error;
    pid.first_run = false;

    double salida = pid.kp * pid.error;
    pid.p = salida;
    pid.i = 0;
    pid.d = 0;

    if (pid.min_output > 0.0 && fabs(salida) < pid.min_output) {
      salida = 0.0;
    }

    if (pid.max_output > 0.0) {
      // ERROR 1 (PID.cpp 60): el original usa min_output como límite de arriba.
      // Con min_output = 0, cualquier salida positiva queda en 0.
      double tope_arriba = pid.corregir_clamp ? pid.max_output : pid.min_output;
      pid.output = limitar(salida, -pid.max_output, tope_arriba);
    } else {
      pid.output = salida;
    }
    // Ojo: aquí el original sale sin revisar one_direction_only.
    return;
  }

  // --- dt (PID.cpp 68-71) ---
  const unsigned long dt_ms = ahora_ms - pid.last_iteration_ms;
  if (dt_ms == 0) return;
  const double dt_s = static_cast<double>(dt_ms) / 1000.0;

  // --- P (PID.cpp 73) ---
  const double p = pid.kp * pid.error;

  // --- ¿Integramos? (PID.cpp 74-86) ---
  bool integrar = true;

  // Zona sin integración: si el error es chiquito, no se suma al integral.
  if (fabs(pid.error) <= pid.error_threshold) integrar = false;

  // Anti-windup: se fija en la salida del ciclo ANTERIOR. Si ya estaba saturada
  // y el error empuja hacia el mismo lado, no integra (si no, el integral crece
  // sin parar mientras el motor ya no puede dar más).
  // Solo funciona si max_output > 0. En el robot max_output = 0, así que está apagado.
  if (pid.max_output > 0.0) {
    if ((pid.output >= pid.max_output && pid.error > 0) ||
        (pid.output <= -pid.max_output && pid.error < 0)) {
      integrar = false;
    }
  }

  if (integrar) {
    pid.integral_error += pid.error * dt_s;
  }

  // --- I y D (PID.cpp 92-95) ---
  const double i = pid.ki * pid.integral_error;
  // Derivada sobre el ERROR (no sobre la medición): cuando cambia el target hay
  // un pico. Con kd = 0 da igual.
  const double d = pid.kd * (pid.error - pid.previous_error) / dt_s;

  double salida = p + i + d;
  pid.p = p;
  pid.i = i;
  pid.d = d;

  // --- min_output (PID.cpp 99-103): si la salida es muy chica, se va a 0 ---
  if (pid.min_output > 0.0 && fabs(salida) < pid.min_output) {
    salida = 0.0;
  }

  // --- Límite de la salida (PID.cpp 105-109) ---
  if (pid.max_output > 0.0) {
    pid.output = limitar(salida, -pid.max_output, pid.max_output);
  } else {
    pid.output = salida;
  }

  // --- Una sola dirección (PID.cpp 111-114) ---
  // Si el target es positivo y el PID quiere ir para atrás, se queda en 0.
  // Ojo: esto no detiene el integral.
  if (pid.one_direction_only) {
    if (pid.accept_type == SOLO_POSITIVOS && pid.output < 0) pid.output = 0;
    if (pid.accept_type == SOLO_NEGATIVOS && pid.output > 0) pid.output = 0;
  }

  // --- ERROR 2 (PID.cpp 116-121) ---
  // El original llama a reset() con UN solo ciclo dentro del umbral. Eso borra
  // el integral y pone la salida en 0, y en un lazo de velocidad el integral es
  // justo lo que sostiene el PWM.
  // Con la corrección no se resetea: dentro del umbral el integral ya está
  // congelado (zona sin integración) y la salida se mantiene.
  const bool dentro_del_umbral =
      pid.reset_within_threshold && (fabs(pid.error) < pid.error_threshold);

  if (dentro_del_umbral && !pid.corregir_reset) {
    pidReset(pid);
  } else {
    pid.previous_error = pid.error;
    pid.last_iteration_ms = millis();
  }
}

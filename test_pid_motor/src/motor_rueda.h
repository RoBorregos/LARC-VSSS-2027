// motor_rueda.h
// Manda el PWM al puente H (TB6612FNG). Corresponde a Motor::begin(),
// Motor::set_pwm() y Motor::brake() de Motor.hpp.
//
// Cómo se mueve el TB6612:
//   IN1=H, IN2=L → hacia adelante     IN1=L, IN2=H → hacia atrás
//   IN1=L, IN2=L → suelto (sin fuerza) IN1=H, IN2=H → freno
// La velocidad la da el ciclo de trabajo del pin PWM.

#pragma once
#include <Arduino.h>
#include "config.h"

class MotorRueda {
public:
  // Igual que Motor::begin(), pero primero deja el pin PWM en bajo
  // para que el motor no se mueva mientras configuramos.
  void iniciar(const PinesRueda& pines) {
    pines_ = pines;
    pinMode(pines_.in1, OUTPUT);
    pinMode(pines_.in2, OUTPUT);
    digitalWrite(pines_.in1, LOW);
    digitalWrite(pines_.in2, LOW);

    pinMode(pines_.pwm, OUTPUT);
    digitalWrite(pines_.pwm, LOW);
    ledcAttach(pines_.pwm, PWM_FRECUENCIA_HZ, PWM_RESOLUCION_BITS);
    ledcWrite(pines_.pwm, 0);
  }

  // Igual que Motor::set_pwm(). El valor ya viene limitado (lo hace main.cpp).
  // Positivo = adelante, negativo = atrás, 0 = suelto.
  void escribir(int pwm) {
    if (pwm > 0) {
      digitalWrite(pines_.in1, HIGH);
      digitalWrite(pines_.in2, LOW);
    } else if (pwm < 0) {
      digitalWrite(pines_.in1, LOW);
      digitalWrite(pines_.in2, HIGH);
    } else {
      digitalWrite(pines_.in1, LOW);
      digitalWrite(pines_.in2, LOW);
    }
    ledcWrite(pines_.pwm, abs(pwm));
  }

  // PWM a cero y los dos IN en bajo, igual que set_pwm(0).
  // No usamos el freno (IN1=IN2=H) para no frenar de golpe con el sinfín.
  void apagar() { escribir(0); }

private:
  PinesRueda pines_{};
};

// Pone en bajo los pines de las TRES ruedas. Lo llamamos al principio de setup()
// para que ninguna rueda se mueva mientras la placa termina de arrancar,
// aunque solo probemos una.
inline void apagarTodasLasRuedas() {
  for (const PinesRueda& p : PINES_RUEDAS) {
    pinMode(p.pwm, OUTPUT);
    digitalWrite(p.pwm, LOW);
    pinMode(p.in1, OUTPUT);
    digitalWrite(p.in1, LOW);
    pinMode(p.in2, OUTPUT);
    digitalWrite(p.in2, LOW);
  }
  if (PIN_STBY >= 0) {
    pinMode(PIN_STBY, OUTPUT);
    digitalWrite(PIN_STBY, LOW);   // STBY en bajo = driver apagado
  }
}

// Prende o apaga el driver con STBY (si está configurado).
inline void driverHabilitado(bool habilitado) {
  if (PIN_STBY >= 0) digitalWrite(PIN_STBY, habilitado ? HIGH : LOW);
}

// encoder_rueda.h
// Lee el encoder de una rueda. Corresponde a la clase Encoder de Encoder.hpp.
//
// Hace lo mismo que el robot:
//  - Usa el contador de pulsos del ESP32 (PCNT), así que no gasta interrupciones.
//  - Solo cuenta los flancos de SUBIDA de un canal → ×1 (294 o 826 pulsos por vuelta).
//  - Con un solo canal no sabemos hacia dónde gira. El signo lo toma del PWM
//    que mandamos (igual que Encoder::set_direction).
//  - Pasa la velocidad por un filtro pasa-bajas exponencial (alfa = 0.3).
//
// La única diferencia es que el robot calcula en RPM y al final divide entre 60.
// Aquí calculamos directo en RPS, que da el mismo número.

#pragma once
#include <Arduino.h>
#include "driver/pulse_cnt.h"
#include "esp_timer.h"

class EncoderRueda {
public:
  // Igual que Encoder::begin().
  void iniciar(gpio_num_t pin, float pulsos_por_vuelta, float alfa, uint32_t glitch_ns) {
    pin_ = pin;
    ppr_ = pulsos_por_vuelta;
    alfa_ = alfa;

    gpio_set_direction(pin_, GPIO_MODE_INPUT);

    // Una "unidad" de PCNT es un contador. Le ponemos los mismos límites que el robot.
    pcnt_unit_config_t cfg_unidad = {};
    cfg_unidad.low_limit = -32768;
    cfg_unidad.high_limit = 32767;
    ESP_ERROR_CHECK(pcnt_new_unit(&cfg_unidad, &unidad_));

    // El "canal" dice qué pin se cuenta. No usamos pin de nivel (-1).
    pcnt_chan_config_t cfg_canal = {};
    cfg_canal.edge_gpio_num = pin_;
    cfg_canal.level_gpio_num = -1;
    ESP_ERROR_CHECK(pcnt_new_channel(unidad_, &cfg_canal, &canal_));

    // Flanco de subida: suma uno. Flanco de bajada: no hace nada. Eso es ×1.
    // (Si pusieras INCREASE en los dos, sería ×2 y tendrías el doble de pulsos.)
    pcnt_channel_set_edge_action(canal_,
                                 PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                 PCNT_CHANNEL_EDGE_ACTION_HOLD);

    // Ignora pulsos de menos de 5 µs (ruido).
    pcnt_glitch_filter_config_t filtro = {};
    filtro.max_glitch_ns = glitch_ns;
    pcnt_unit_set_glitch_filter(unidad_, &filtro);

    pcnt_unit_enable(unidad_);
    pcnt_unit_clear_count(unidad_);
    pcnt_unit_start(unidad_);

    ultimo_us_ = esp_timer_get_time();
  }

  // Igual que Encoder::set_direction(): solo importa el signo.
  void ponerDireccion(int signo) { direccion_ = (signo >= 0) ? 1 : -1; }

  // Igual que Encoder::update(). Lee cuántos pulsos hubo desde la última vez,
  // borra el contador y actualiza la velocidad filtrada.
  // Regresa los pulsos de esta ventana (para el CSV y para detectar si está trabado).
  int actualizar() {
    int64_t ahora_us = esp_timer_get_time();
    int64_t transcurrido_us = ahora_us - ultimo_us_;
    if (transcurrido_us <= 0) return 0;

    int pulsos = 0;
    pcnt_unit_get_count(unidad_, &pulsos);
    pcnt_unit_clear_count(unidad_);
    ultimo_us_ = ahora_us;

    float dt_s = transcurrido_us * 1e-6f;
    float rps_cruda = (static_cast<float>(pulsos) / (ppr_ * dt_s)) * direccion_;

    // Filtro exponencial: nos quedamos con 30 % del valor nuevo y 70 % del anterior.
    rps_filtrada_ = alfa_ * rps_cruda + (1.0f - alfa_) * rps_filtrada_;
    return pulsos;
  }

  // Igual que Encoder::get_rps(). Es lo que ve el PID.
  float rps() const { return rps_filtrada_; }

  // Igual que Encoder::reset().
  void reiniciar() {
    pcnt_unit_clear_count(unidad_);
    ultimo_us_ = esp_timer_get_time();
    rps_filtrada_ = 0.0f;
  }

  // Igual que Encoder::setFilterAlpha().
  void ponerAlfa(float alfa) {
    if (alfa > 0.0f && alfa <= 1.0f) alfa_ = alfa;
  }

  void ponerPulsosPorVuelta(float ppr) {
    if (ppr > 0.0f) ppr_ = ppr;
  }

private:
  gpio_num_t pin_ = GPIO_NUM_NC;
  pcnt_unit_handle_t unidad_ = nullptr;
  pcnt_channel_handle_t canal_ = nullptr;
  float ppr_ = 1.0f;
  float alfa_ = 0.3f;
  int direccion_ = 1;
  int64_t ultimo_us_ = 0;
  float rps_filtrada_ = 0.0f;
};

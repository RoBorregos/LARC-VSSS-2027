// telemetria.cpp
// The ESP32-S3 transport of telemetria.h: a FreeRTOS queue between the control
// core (producer) and the serial core (consumer). The formatting itself is in
// telemetria_formato.cpp, so the computer-side simulator (lib/sim) can reuse it
// and print exactly the same text.

#include "telemetria.h"

#include <Arduino.h>
#include <cstdarg>
#include <cstdio>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

namespace telemetry {

namespace {
QueueHandle_t queue = nullptr;
uint32_t dropped = 0;   // only the control core touches it

void send(const Output& s) {
  if (queue == nullptr) return;
  // If rows were lost, I say so as soon as there's room for the warning too.
  if (dropped > 0 && uxQueueSpacesAvailable(queue) >= 2) {
    Output warning;
    warning.type = OutputType::Text;
    snprintf(warning.text, TEXT_MAX,
             "# AVISO se perdieron %lu renglones: la compu no alcanza a leer "
             "(revisa los baudios o usa 'periodo 25')\n",
             static_cast<unsigned long>(dropped));
    if (xQueueSend(queue, &warning, 0) == pdTRUE) dropped = 0;
  }
  if (xQueueSend(queue, &s, 0) != pdTRUE) dropped++;
}
}  // namespace

bool init(unsigned queue_length) {
  queue = xQueueCreate(queue_length, sizeof(Output));
  return queue != nullptr;
}

void text(const char* fmt, ...) {
  Output s;
  s.type = OutputType::Text;
  va_list args;
  va_start(args, fmt);
  vsnprintf(s.text, TEXT_MAX, fmt, args);
  va_end(args);
  send(s);
}

void row(const SingleRow& f) {
  Output s;
  s.type = OutputType::SingleRow;
  s.single = f;
  send(s);
}

void row(const OmniRow& f) {
  Output s;
  s.type = OutputType::OmniRow;
  s.omni = f;
  send(s);
}

bool receive(Output& s, uint32_t wait_ms) {
  if (queue == nullptr) return false;
  return xQueueReceive(queue, &s, pdMS_TO_TICKS(wait_ms)) == pdTRUE;
}

}  // namespace telemetry

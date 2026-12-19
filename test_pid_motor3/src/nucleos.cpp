// nucleos.cpp

#include "nucleos.h"

#include <Arduino.h>
#include <cstring>

#include "config.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "planificador.h"
#include "pruebas.h"
#include "telemetria.h"

namespace cores {

namespace {

constexpr size_t LINE_LENGTH = 96;        // same buffer as the old firmware
constexpr unsigned COMMAND_QUEUE_LENGTH = 16;
constexpr unsigned OUTPUT_QUEUE_LENGTH = 48;
constexpr UBaseType_t CONTROL_PRIORITY = 10;   // above Arduino's loop (1)
constexpr UBaseType_t SERIAL_PRIORITY = 5;

struct Line {
  char text[LINE_LENGTH];
};

QueueHandle_t command_queue = nullptr;
TaskHandle_t control_task = nullptr;
esp_timer_handle_t timer = nullptr;
TestRunner* tests = nullptr;
volatile uint32_t rx_count = 0;   // bytes received since boot (only the serial task writes it)

// The clock the Scheduler times the control cycle with (microseconds, wraps at 2^32).
uint32_t clockUs() { return static_cast<uint32_t>(esp_timer_get_time()); }

// esp_timer callback. It runs in the esp_timer task, not in an interrupt, so
// xTaskNotifyGive is the right call. It only wakes the control task: no work here.
void onTick(void*) {
  if (control_task != nullptr) xTaskNotifyGive(control_task);
}

// ---------------------------------------------------------------------------
// Core 1: control
// ---------------------------------------------------------------------------
void controlTask(void*) {
  // The order of each tick lives in Scheduler (planificador.h), so the
  // computer-side simulator runs exactly the same steps. Here I only add the
  // FreeRTOS parts: sleeping until the timer and taking lines off the queue.
  Scheduler scheduler;
  scheduler.init(tests, esp_timer_get_time(), clockUs);
  Line line;

  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   // sleep until the timer says so
    scheduler.beginTick(esp_timer_get_time());
    while (xQueueReceive(command_queue, &line, 0) == pdTRUE) scheduler.command(line.text);
    scheduler.endTick();
  }
}

// ---------------------------------------------------------------------------
// Core 0: communication
// ---------------------------------------------------------------------------
void serialTask(void*) {
  Line line;
  size_t length = 0;
  Output output;
  static char buf[TEXT_MAX + 64];

  for (;;) {
    // Collect characters until a whole line arrives, then hand it to core 1.
    while (Serial.available() > 0) {
      const char c = static_cast<char>(Serial.read());
      rx_count = rx_count + 1;
      if (c == '\n' || c == '\r') {
        line.text[length] = '\0';
        xQueueSend(command_queue, &line, 0);   // if it's full, the line is lost
        length = 0;
      } else if (length < LINE_LENGTH - 1) {
        line.text[length++] = c;
      }
    }

    // Print everything core 1 left for us. The 2 ms wait also lets the idle task run.
    if (telemetry::receive(output, 2)) {
      do {
        const size_t n = telemetry::formatOutput(output, buf, sizeof(buf));
        Serial.write(reinterpret_cast<const uint8_t*>(buf), n);
      } while (telemetry::receive(output, 0));
    }
  }
}

}  // namespace

uint32_t rxCount() { return rx_count; }

bool submit(const char* text) {
  if (command_queue == nullptr) return false;
  Line line;
  strncpy(line.text, text, LINE_LENGTH - 1);
  line.text[LINE_LENGTH - 1] = '\0';
  return xQueueSend(command_queue, &line, 0) == pdTRUE;
}

bool init(TestRunner& p) {
  tests = &p;
  command_queue = xQueueCreate(COMMAND_QUEUE_LENGTH, sizeof(Line));
  if (command_queue == nullptr) return false;

  // The control task first, pinned to core 1.
  if (xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, CONTROL_PRIORITY,
                              &control_task, 1) != pdPASS) {
    return false;
  }
  // The communication task, pinned to core 0.
  if (xTaskCreatePinnedToCore(serialTask, "serial", 6144, nullptr, SERIAL_PRIORITY, nullptr,
                              0) != pdPASS) {
    return false;
  }

  // The 1 ms heartbeat (TICK_PERIOD_MS). esp_timer is a hardware timer with microsecond resolution,
  // so the period doesn't drift like "if (millis() - last >= 25)" did.
  esp_timer_create_args_t args = {};
  args.callback = onTick;
  args.dispatch_method = ESP_TIMER_TASK;
  args.name = "tick_control";
  if (esp_timer_create(&args, &timer) != ESP_OK) return false;
  return esp_timer_start_periodic(timer, TICK_PERIOD_MS * 1000ULL) == ESP_OK;
}

}  // namespace cores

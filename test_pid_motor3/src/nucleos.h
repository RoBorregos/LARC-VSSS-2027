// nucleos.h
// How the work is split between the two cores of the ESP32-S3 (mentor's advice):
//
//   Core 1: the control task. A hardware timer (esp_timer) wakes it every 5 ms.
//           Every 2 ticks it reads the encoders (10 ms); every 5 ticks (25 ms) or
//           every 2 ticks ("periodo 10") it runs the PID of the three wheels.
//           Between those, it applies the commands that came in. Nothing here
//           waits on the UART.
//   Core 0: the communication task. It collects characters from Serial into
//           lines, and prints whatever the control task left in the output queue.
//
// What the two cores share is ONLY two FreeRTOS queues:
//   command queue (core 0 → core 1): whole text lines.
//   output queue  (core 1 → core 0): "#" messages and raw CSV rows.
// A queue copies the data in and out under its own lock, so neither core ever
// reads something the other is halfway through writing. All the rest of the state
// (wheels, PID, settings) belongs to core 1 alone, so it needs no mutex at all.

#pragma once
#include <cstdint>

class TestRunner;

namespace cores {

// Creates the queues, the two tasks and the timer. Call it at the end of setup().
bool init(TestRunner& tests);

// How many bytes have come in on the serial port since boot (the autonomous mode uses it to
// notice a computer).
uint32_t rxCount();

#ifdef __AVR__
// Arduino Mega (nucleos_avr.cpp): there are no tasks, so loop() calls this all the time.
void poll();
#else
// ESP32: hands a command line to the control task, from any other task (the autonomous mode
// uses it, because everything that touches the TestRunner must run there). False if the
// queue is full.
bool submit(const char* line);
#endif

}  // namespace cores

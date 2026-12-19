// autonomo_placa.h
// The autonomous mode, board side: the real store (the Mega's EEPROM in autonomo_avr.cpp, a
// LittleFS file on the ESP32 boards in autonomo_esp.cpp), how this board notices a computer,
// and the status LED. The boot sequence (5 s wait, run once, stop) is autonomo::Boot.

#pragma once

class TestRunner;

namespace autorun {

// At the end of setup(): reads what "auto" left in the store and, if it is armed and no
// computer seems to be connected, starts the 5 s wait.
void begin(TestRunner& tests);
// Call it from loop(), every time: the wait, the log, the LED.
void poll();

}  // namespace autorun

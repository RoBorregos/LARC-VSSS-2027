// autonomo_avr.h
// The Arduino Mega's autonomous mode, board side: the real EEPROM, the boot sequence
// (5 s wait, run once, stop) and the status LED. The logic is in autonomo.h/.cpp.

#pragma once

class TestRunner;

namespace autorun {

// At the end of setup(): reads what "auto" left in the EEPROM and, if it is armed and no
// computer seems to be connected, starts the 5 s wait.
void begin(TestRunner& tests);
// Call it from loop(), every time: the wait, the log, the LED.
void poll();

}  // namespace autorun

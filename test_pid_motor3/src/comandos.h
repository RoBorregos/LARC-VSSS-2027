// comandos.h
// The serial command parser. Every line that arrives ("pid 6 3", "freno 1"...)
// comes through here. It checks the arguments and calls TestRunner.
//
// It runs on the control core, between two control cycles: the communication
// core only collects the characters and hands over whole lines through a queue.
// That way the settings (gains, limits, flags) are only ever touched by one core
// and never change in the middle of a PID calculation.

#pragma once

class TestRunner;

namespace commands {

// line gets modified (lowercased and split into tokens).
void process(char* line, TestRunner& p);
void printHelp();

}  // namespace commands

// main_sim.cpp
// The "simulada" program: the test firmware on the computer, talked to over
// stdin/stdout instead of a serial port. Build it with:
//   pio run -e sim          → .pio/build/sim/program
// tools/placa_simulada.py drives it; you can also type into it by hand.
//
// Input, one line at a time:
//   <any firmware command>  goes to the firmware; 5 ms pass so it gets processed
//   @correr <max_ms>        runs until "# FIN" (or max_ms), sending "ping" every 250 ms
//   @esperar <ms>           lets time pass (also with pings)
//   @salir
// After each line it prints what the firmware said, then "@listo". That last line
// is how the Python side knows the answer is complete.
//
// Options (what the simulated hardware is like; the firmware doesn't know them):
//   --vbat 8.1                 real battery voltage (default 7.4)
//   --ganancias 1,0.9,1.08     motor gain of each wheel (default 1,1,1)
//   --al-reves 1               wheel 1's motor is mounted mirrored (repeatable)
//   --ab-al-reves 2            wheel 2's encoder has A/B swapped (repeatable)
//   --sin-canal-b              as if channel B weren't wired (x4 is refused)
//   --ppr-real 826             pulses per turn the motors really give
//   --trabar 0:1000:1500       hold wheel 0 still from 1000 to 1500 ms after "# INICIO"
//   --sin-ping                 never send "ping" (to watch the watchdog fire)

#ifdef SIM_CLI

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

#include "sim/placa_simulada.h"

namespace {

void usage() {
  std::fprintf(stderr,
               "uso: program [--vbat V] [--ganancias a,b,c] [--al-reves i] [--ab-al-reves i]\n"
               "             [--sin-canal-b] [--ppr-real N] [--trabar i:desde_ms:hasta_ms] "
               "[--sin-ping]\n");
  std::exit(2);
}

int wheel(const char* s) {
  const int i = std::atoi(s);
  if (i < 0 || i >= NUM_WHEELS) usage();
  return i;
}

}  // namespace

int main(int argc, char** argv) {
  sim::SimOptions opts;
  bool ping = true;
  for (int k = 1; k < argc; ++k) {
    const char* a = argv[k];
    const char* v = (k + 1 < argc) ? argv[k + 1] : nullptr;
    if (!std::strcmp(a, "--vbat") && v) {
      opts.vbat = std::strtof(v, nullptr);
      ++k;
    } else if (!std::strcmp(a, "--ganancias") && v) {
      if (std::sscanf(v, "%f,%f,%f", &opts.gain[0], &opts.gain[1], &opts.gain[2]) != 3) usage();
      ++k;
    } else if (!std::strcmp(a, "--al-reves") && v) {
      opts.mirrored[wheel(v)] = true;
      ++k;
    } else if (!std::strcmp(a, "--ab-al-reves") && v) {
      opts.ab_swapped[wheel(v)] = true;
      ++k;
    } else if (!std::strcmp(a, "--sin-canal-b")) {
      opts.has_channel_b = false;
    } else if (!std::strcmp(a, "--ppr-real") && v) {
      opts.real_ppr = std::strtof(v, nullptr);
      ++k;
    } else if (!std::strcmp(a, "--trabar") && v) {
      unsigned from = 0, until = 0;
      int i = -1;
      if (std::sscanf(v, "%d:%u:%u", &i, &from, &until) != 3 || i < 0 || i >= NUM_WHEELS) usage();
      opts.stall_wheel = i;
      opts.stall_from_ms = from;
      opts.stall_until_ms = until;
      ++k;
    } else if (!std::strcmp(a, "--sin-ping")) {
      ping = false;
    } else {
      usage();
    }
  }

  sim::SimulatedBoard board(opts);
  board.start();
  std::fputs(board.takeOutput().c_str(), stdout);
  std::fputs("@listo\n", stdout);
  std::fflush(stdout);

  std::string line;
  while (std::getline(std::cin, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line == "@salir") break;
    if (line.rfind("@correr", 0) == 0) {
      const unsigned long ms = std::strtoul(line.c_str() + 7, nullptr, 10);
      board.runUntilEnd(ms > 0 ? static_cast<uint32_t>(ms) : 60000u, ping);
    } else if (line.rfind("@esperar", 0) == 0) {
      board.advance(static_cast<uint32_t>(std::strtoul(line.c_str() + 8, nullptr, 10)), ping);
    } else {
      board.send(line);
      board.tick();
    }
    std::fputs(board.takeOutput().c_str(), stdout);
    std::fputs("@listo\n", stdout);
    std::fflush(stdout);
  }
  return 0;
}

#endif  // SIM_CLI

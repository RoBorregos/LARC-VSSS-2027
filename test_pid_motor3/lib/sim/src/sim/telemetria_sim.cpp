// telemetria_sim.cpp
// The computer's transport for telemetria.h. On the board, text() and row() put
// the message in a FreeRTOS queue for the serial core (src/telemetria.cpp). Here
// it's a plain queue with the same size and the same "drop and count" rule, and
// SimulatedBoard empties it after every tick, like the serial core would.

#include <cstdarg>
#include <cstdio>
#include <deque>

#include "telemetria.h"

namespace telemetry {

namespace {
std::deque<Output> queue;
unsigned max_length = 0;
unsigned long dropped = 0;
uint32_t dropped_total = 0;
bool muted = false;

void send(const Output& s) {
  if (max_length == 0 || muted) return;
  if (dropped > 0 && queue.size() + 2 <= max_length) {
    Output warning;
    warning.type = OutputType::Text;
    std::snprintf(warning.text, TEXT_MAX,
                  "# AVISO se perdieron %lu renglones: la compu no alcanza a leer "
                  "(revisa los baudios o usa 'decimar <n>' o 'periodo 25')\n",
                  dropped);
    queue.push_back(warning);
    dropped = 0;
  }
  if (queue.size() < max_length) {
    queue.push_back(s);
  } else {
    dropped++;
    ++dropped_total;
  }
}
}  // namespace

uint32_t droppedTotal() { return dropped_total; }

void setMuted(bool m) { muted = m; }

void textBlocking(const char* line) {
  Output s;
  s.type = OutputType::Text;
  std::snprintf(s.text, TEXT_MAX, "%s", line);
  queue.push_back(s);   // the computer's queue has no limit to wait for
}

bool init(unsigned queue_length) {
  muted = false;
  dropped_total = 0;
  queue.clear();
  max_length = queue_length;
  dropped = 0;
  return true;
}

void text(const char* fmt, ...) {
  Output s;
  s.type = OutputType::Text;
  va_list args;
  va_start(args, fmt);
  std::vsnprintf(s.text, TEXT_MAX, fmt, args);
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

bool receive(Output& s, uint32_t) {
  if (queue.empty()) return false;
  s = queue.front();
  queue.pop_front();
  return true;
}

}  // namespace telemetry

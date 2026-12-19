// medicion_ciclo.h
// How long the control cycle really takes, measured with micros() on the boards. Pure
// arithmetic (no Arduino): the Scheduler feeds it, the "tiempos" command prints it, and
// "periodo <ms>" checks the new period against it. The native tests feed it by hand.
//
// What is measured (only while a test is running, otherwise the PID does almost nothing
// and the numbers would flatter the board):
//   enc    one encoder reading of the three wheels (counter + speed + safety checks)
//   ctl    one control cycle: PID + driver (+ the row handed to the telemetry)
//   ciclo  everything the control loop did in one tick: enc + ctl when both fall on the
//          same tick (which is the worst case, and the one that must fit in the period)
//   jitter how far the START of each control cycle was from the nominal period
//   overruns  control cycles that were late: the work took longer than the period, or the
//          cycle started more than OVERRUN_LATE_FACTOR periods after the previous one
//          (a tick was lost: on the Mega a long row formatting does that)

#pragma once
#include <stdint.h>

#include "config.h"

class RunningStat {
 public:
  void add(uint32_t v) {
    if (n_ == 0 || v < min_) min_ = v;
    if (v > max_) max_ = v;
    sum_ += v;
    ++n_;
  }
  void reset() { n_ = 0; sum_ = 0; min_ = 0; max_ = 0; }
  uint32_t count() const { return n_; }
  uint32_t peak() const { return max_; }
  uint32_t least() const { return min_; }
  uint32_t mean() const { return n_ ? static_cast<uint32_t>((sum_ + n_ / 2) / n_) : 0; }

 private:
  uint32_t n_ = 0;
  uint64_t sum_ = 0;
  uint32_t min_ = 0;
  uint32_t max_ = 0;
};

class CycleTiming {
 public:
  RunningStat enc_us;      // encoder reading
  RunningStat ctl_us;      // control cycle
  RunningStat cycle_us;    // all the work of one tick
  RunningStat pump_us;     // Mega only: time spent formatting/sending telemetry between ticks

  void reset() {
    enc_us.reset();
    ctl_us.reset();
    cycle_us.reset();
    pump_us.reset();
    jitter_max_us_ = 0;
    jitter_sum_us_ = 0;
    jitter_n_ = 0;
    overruns_work_ = 0;
    overruns_late_ = 0;
    last_start_us_ = 0;
    have_last_ = false;
  }

  // A control cycle (or the first cycle of a test: restart = true, no interval to judge).
  // start_us: the time stamp of the tick that ran it. work_us: all the work of that tick.
  void controlCycle(int64_t start_us, uint32_t work_us, uint32_t period_us, bool restart) {
    if (restart) have_last_ = false;
    if (have_last_) {
      const int64_t interval = start_us - last_start_us_;
      int64_t dev = interval - static_cast<int64_t>(period_us);
      if (dev < 0) dev = -dev;
      const uint32_t d = static_cast<uint32_t>(dev);
      if (d > jitter_max_us_) jitter_max_us_ = d;
      jitter_sum_us_ += d;
      ++jitter_n_;
      if (static_cast<float>(interval) > OVERRUN_LATE_FACTOR * static_cast<float>(period_us)) {
        ++overruns_late_;
      }
    }
    if (work_us > period_us) ++overruns_work_;
    last_start_us_ = start_us;
    have_last_ = true;
  }

  uint32_t jitterMaxUs() const { return jitter_max_us_; }
  uint32_t jitterMeanUs() const {
    return jitter_n_ ? static_cast<uint32_t>(jitter_sum_us_ / jitter_n_) : 0;
  }
  uint32_t overruns() const { return overruns_work_ + overruns_late_; }
  uint32_t overrunsWork() const { return overruns_work_; }
  uint32_t overrunsLate() const { return overruns_late_; }
  uint32_t samples() const { return cycle_us.count(); }

  // The worst a tick can take: the slowest tick measured, or the slowest encoder reading and
  // the slowest control cycle together (they land on the same tick now and then, and a short
  // test may not have seen it happen).
  uint32_t worstCycleUs() const {
    const uint32_t both = enc_us.peak() + ctl_us.peak();
    return both > cycle_us.peak() ? both : cycle_us.peak();
  }

  // The smallest period (ms) in which the worst tick fits with headroom, plus the longest time
  // the loop was busy with telemetry (Mega). 0 if nothing was measured.
  uint32_t minPeriodMs() const {
    if (cycle_us.count() == 0) return 0;
    const float us = (static_cast<float>(worstCycleUs()) + static_cast<float>(pump_us.peak())) *
                     PERIOD_HEADROOM;
    const uint32_t ms = static_cast<uint32_t>(us / 1000.0f);
    return (static_cast<float>(ms) * 1000.0f < us) ? ms + 1 : ms;
  }

  // Does a control period of period_ms fit what was measured? With no measurement it fits
  // (there is nothing to judge by; the caller says so).
  bool fits(uint32_t period_ms) const {
    return cycle_us.count() == 0 || period_ms >= minPeriodMs();
  }

 private:
  uint32_t jitter_max_us_ = 0;
  uint64_t jitter_sum_us_ = 0;
  uint32_t jitter_n_ = 0;
  uint32_t overruns_work_ = 0;
  uint32_t overruns_late_ = 0;
  int64_t last_start_us_ = 0;
  bool have_last_ = false;
};

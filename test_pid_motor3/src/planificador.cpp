// planificador.cpp

#include "planificador.h"

#include "comandos.h"
#include "config.h"
#include "pruebas.h"

void Scheduler::init(TestRunner* tests, int64_t now_us, Clock clock) {
  tests_ = tests;
  clock_ = clock;
  tick_ = 0;
  now_us_ = now_us;
  last_encoder_us_ = now_us;
  last_control_us_ = now_us;
  enc_work_us_ = 0;
  period_cache_ = 0;   // forces a reload on the first tick
}

uint32_t Scheduler::ticksToNextWork() const {
  uint32_t k = ctl_left_;
  if (!synced_ && enc_left_ < k) k = enc_left_;
  return k < 1 ? 1 : k;
}

void Scheduler::beginTick(int64_t now_us) {
  ++tick_;
  now_us_ = now_us;
  enc_work_us_ = 0;
  tests_->setTime(now_us);

  // "periodo <ms>" can change at any time: restart both countdowns from here.
  const uint32_t period = tests_->settings().period_ms;
  if (period != period_cache_) {
    period_cache_ = period;
    const uint32_t enc_period = tests_->encoderPeriodMs();
    synced_ = (enc_period == period);
    ctl_left_ = period / TICK_PERIOD_MS;
    enc_left_ = enc_period / TICK_PERIOD_MS;
    if (ctl_left_ < 1) ctl_left_ = 1;
    if (enc_left_ < 1) enc_left_ = 1;
  }

  // Encoders: right before each control cycle if the period is short, every 10 ms
  // otherwise. The dt is measured, not assumed.
  bool due;
  if (synced_) {
    due = (ctl_left_ == 1);                    // the control cycle falls on this tick
  } else {
    due = (--enc_left_ == 0);
    if (due) enc_left_ = tests_->encoderPeriodMs() / TICK_PERIOD_MS;
  }
  if (due) {
    const float dt = static_cast<float>(now_us - last_encoder_us_) * 1e-6f;
    last_encoder_us_ = now_us;
    const bool measure = clock_ != nullptr && tests_->running();
    const uint32_t t0 = measure ? clock_() : 0;
    tests_->encoderTick(dt);
    if (measure) {
      enc_work_us_ = clock_() - t0;
      tests_->timing().enc_us.add(enc_work_us_);
    }
  }
}

void Scheduler::command(char* line) {
  tests_->feedWatchdog();
  commands::process(line, *tests_);
}

void Scheduler::endTick() {
  // If the computer stops talking, everything goes to 0.
  tests_->checkWatchdog();

  // Control every `period` ms (2..50). If a test just started, I run the first cycle
  // right away and count the period from here.
  const uint32_t div_control = period_cache_ / TICK_PERIOD_MS;
  bool due = (--ctl_left_ == 0);
  const bool started = tests_->takeStarted();
  if (started) due = true;
  if (due) ctl_left_ = div_control < 1 ? 1 : div_control;

  if (due) {
    const float dt = static_cast<float>(now_us_ - last_control_us_) * 1e-6f;
    last_control_us_ = now_us_;
    const bool measure = clock_ != nullptr && tests_->running();
    const uint32_t t0 = measure ? clock_() : 0;
    tests_->tickControl(dt);
    if (measure) {
      const uint32_t ctl = clock_() - t0;
      const uint32_t work = ctl + enc_work_us_;
      CycleTiming& tm = tests_->timing();
      tm.ctl_us.add(ctl);
      tm.cycle_us.add(work);
      tm.controlCycle(now_us_, work, period_cache_ * 1000u, started);
    }
  } else if (enc_work_us_ > 0) {
    tests_->timing().cycle_us.add(enc_work_us_);   // an encoder-only tick (period >= 20 ms)
  }
}

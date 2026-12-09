// planificador.cpp

#include "planificador.h"

#include "comandos.h"
#include "config.h"
#include "pruebas.h"

void Scheduler::init(TestRunner* tests, int64_t now_us) {
  tests_ = tests;
  tick_ = 0;
  control_phase_ = 0;
  now_us_ = now_us;
  last_encoder_us_ = now_us;
  last_control_us_ = now_us;
}

void Scheduler::beginTick(int64_t now_us) {
  ++tick_;
  now_us_ = now_us;
  tests_->setTime(now_us);

  // Encoders every 10 ms (like Motor::tick). dt measured, not assumed.
  constexpr uint32_t encoder_div = ENCODER_PERIOD_MS / TICK_PERIOD_MS;   // 2
  if (tick_ % encoder_div == 0) {
    const float dt = static_cast<float>(now_us - last_encoder_us_) * 1e-6f;
    last_encoder_us_ = now_us;
    tests_->encoderTick(dt);
  }
}

void Scheduler::command(char* line) {
  tests_->feedWatchdog();
  commands::process(line, *tests_);
}

void Scheduler::endTick() {
  // If the computer stops talking, everything goes to 0.
  tests_->checkWatchdog();

  // Control every 25 ms (or 10 ms). If a test just started, I run the first cycle
  // right away and count the period from here.
  const uint32_t div_control = tests_->settings().period_ms / TICK_PERIOD_MS;
  bool due = ((tick_ - control_phase_) % div_control) == 0;
  if (tests_->takeStarted()) {
    control_phase_ = tick_;
    due = true;
  }
  if (due) {
    const float dt = static_cast<float>(now_us_ - last_control_us_) * 1e-6f;
    last_control_us_ = now_us_;
    tests_->tickControl(dt);
  }
}

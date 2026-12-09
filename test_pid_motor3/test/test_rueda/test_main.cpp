// test_rueda/test_main.cpp
// Unit tests for a whole wheel (lib/control/rueda.*) with a fake encoder and a
// fake H-bridge. Here I check the behaviours that come from putting the pieces
// together: through-zero reversals, the stuck-wheel protection, battery
// compensation, the wrong-way encoder check and motor inversion.
//   pio test -e native -f test_rueda
//
// Every step() is one 10 ms step: control update, then encoder reading, the same
// order the firmware uses.

#include <unity.h>

#include "../../src/config.h"
#include "control/rueda.h"

using namespace control;

namespace {

constexpr float DT = 0.01f;

class FakeCounter : public PulseCounter {
 public:
  int32_t next_counts = 0;   // counts every reading gives back (a constant speed)
  bool setMode(EncoderMode) override { return true; }
  int32_t readAndClear() override { return next_counts; }
  void clear() override {}
};

class FakeBridge : public BridgePins {
 public:
  BridgeLevels last{false, false, 0};
  void write(const BridgeLevels& n) override { last = n; }
};

struct Bench {
  FakeCounter hw;
  FakeBridge bridge;
  Wheel r;

  explicit Bench(bool motor_inverted = false, bool encoder_inverted = false) {
    r.init(&hw, &bridge, PULSES_PER_REV, FILTER_ALPHA, motor_inverted, encoder_inverted);
    // The robot's setup: no anti-windup, one direction only. Wheel 0 gains of
    // the test firmware's "defecto".
    r.pid.params.kp = KP_DEFAULT;
    r.pid.params.ki = KI_DEFAULT;
    r.pid.params.one_direction_only = true;
  }

  void step(bool watch = true) {
    r.update(DT);
    r.updateEncoder(DT, watch);
  }
};

}  // namespace

void setUp() {}
void tearDown() {}

// Target ~0: PWM 0 and the PID reset, like Motor::move(). Coasting by default,
// braking with "freno 1".
void test_zero_target_turns_off() {
  Bench b;
  b.r.setTarget(2.0f);
  b.step();
  b.r.setTarget(0.0f);
  b.r.update(DT);
  TEST_ASSERT_EQUAL(0, b.r.telemetry().pwm);
  TEST_ASSERT_TRUE(b.r.pid.firstCycle());
  TEST_ASSERT_FALSE(b.bridge.last.in1);
  TEST_ASSERT_FALSE(b.bridge.last.in2);

  b.r.motor.setStopMode(StopMode::Brake);
  b.r.update(DT);
  TEST_ASSERT_TRUE(b.bridge.last.in1);
  TEST_ASSERT_TRUE(b.bridge.last.in2);
}

// First cycle: P only and truncated to int. 28.9 * 2 = 57.8 → 57.
void test_first_cycle_truncates() {
  Bench b;
  b.r.setTarget(2.0f);
  b.r.update(DT);
  TEST_ASSERT_EQUAL(57, b.r.telemetry().pwm);
  TEST_ASSERT_TRUE(b.bridge.last.in1);
  TEST_ASSERT_EQUAL_UINT32(57, b.bridge.last.duty);
}

// The PWM never goes above pwm_max (180 by default), and the CSV flags it.
void test_pwm_limit_and_flag() {
  Bench b;
  b.r.setTarget(10.0f);   // 289 on the first cycle
  b.r.update(DT);
  TEST_ASSERT_EQUAL(180, b.r.telemetry().pwm);
  TEST_ASSERT_TRUE(b.r.telemetry().flags & flag::SATURATED);
  b.r.setPwmMax(120);
  b.r.update(DT);
  TEST_ASSERT_EQUAL(120, b.bridge.last.duty);
}

// x1: a direct +3 → -3 while the wheel still spins forward is held at PWM 0
// until the wheel is still for 100 ms, then let through.
void test_reverse_blocked_in_x1_then_released() {
  Bench b;
  b.r.setTarget(3.0f);
  b.hw.next_counts = 20;   // 20 counts / 10 ms = 6.8 RPS
  for (int k = 0; k < 20; ++k) b.step();
  b.r.takeEvents();

  b.r.setTarget(-3.0f);
  b.r.update(DT);
  TEST_ASSERT_EQUAL(0, b.r.telemetry().pwm);
  TEST_ASSERT_TRUE(b.r.waitingReverse());
  TEST_ASSERT_TRUE(b.r.takeEvents() & event::REVERSE_BLOCKED);
  TEST_ASSERT_TRUE(b.r.telemetry().flags & flag::REVERSE);

  // The wheel slows down and stops. While it isn't still, PWM stays at 0.
  b.hw.next_counts = 0;
  int steps = 0;
  while (b.r.waitingReverse() && steps < 100) {
    b.r.updateEncoder(DT, true);
    b.r.update(DT);
    if (b.r.waitingReverse()) TEST_ASSERT_EQUAL(0, b.r.telemetry().pwm);
    ++steps;
  }
  // EMA from 6.8 to < 0.1 RPS takes 12 readings, then 10 more still (100 ms).
  TEST_ASSERT_INT_WITHIN(2, 22, steps);
  TEST_ASSERT_TRUE(b.r.takeEvents() & event::REVERSE_RELEASED);
  TEST_ASSERT_TRUE(b.r.telemetry().pwm < 0);
}

// If the target goes back to the original direction while waiting, no event.
void test_reverse_gives_up() {
  Bench b;
  b.r.setTarget(3.0f);
  b.hw.next_counts = 20;
  for (int k = 0; k < 20; ++k) b.step();
  b.r.setTarget(-3.0f);
  b.step();
  b.r.takeEvents();
  // Back to forward, faster than the wheel spins now (8 > 6.8 RPS), so P pushes forward.
  // (With +3 the first cycle would give a negative PWM: the first run of the
  // original PID skips one_direction_only.)
  b.r.setTarget(8.0f);
  b.step();
  TEST_ASSERT_FALSE(b.r.waitingReverse());
  TEST_ASSERT_EQUAL_UINT8(0, b.r.takeEvents() & (event::REVERSE_RELEASED | event::REVERSE_TIMEOUT));
  TEST_ASSERT_TRUE(b.r.telemetry().pwm > 0);
}

// If the wheel never stops, it gives up after 3 s and lets the reversal through.
void test_reverse_timeout() {
  Bench b;
  b.r.setTarget(3.0f);
  b.hw.next_counts = 20;
  for (int k = 0; k < 20; ++k) b.step();
  b.r.setTarget(-3.0f);
  int steps = 0;
  do {
    b.step();
    ++steps;
  } while (b.r.waitingReverse() && steps < 400);
  TEST_ASSERT_INT_WITHIN(2, 300, steps);
  TEST_ASSERT_TRUE(b.r.takeEvents() & event::REVERSE_TIMEOUT);
}

// The reversal guard only exists without channel B: in x4 it goes straight through.
void test_x4_does_not_block() {
  Bench b;
  TEST_ASSERT_TRUE(b.r.encoder.setMode(EncoderMode::X4));
  b.r.setTarget(3.0f);
  b.hw.next_counts = 80;   // x4: 80 counts / 10 ms = 6.8 RPS
  for (int k = 0; k < 20; ++k) b.step();
  b.r.setTarget(-3.0f);
  b.r.update(DT);
  TEST_ASSERT_FALSE(b.r.waitingReverse());
  TEST_ASSERT_TRUE(b.r.telemetry().pwm < 0);
}

// "pasocero 0" turns the guard off (the old behaviour).
void test_through_zero_off_does_not_block() {
  Bench b;
  b.r.reverse.enabled = false;
  b.r.setTarget(3.0f);
  b.hw.next_counts = 20;
  for (int k = 0; k < 20; ++k) b.step();
  b.r.setTarget(-3.0f);
  b.r.update(DT);
  TEST_ASSERT_FALSE(b.r.waitingReverse());
  TEST_ASSERT_TRUE(b.r.telemetry().pwm < 0);
}

// Stuck wheel, "apagar": high PWM and no pulses for 300 ms (30 readings) trips it.
void test_stall_shutdown() {
  Bench b;
  b.r.setTarget(5.0f);   // 144 PWM on the first cycle, above the 100 threshold
  b.hw.next_counts = 0;
  for (int k = 0; k < 29; ++k) {
    b.step();
    TEST_ASSERT_EQUAL(static_cast<int>(StallState::Normal), static_cast<int>(b.r.stall.state()));
  }
  b.step();
  TEST_ASSERT_EQUAL(static_cast<int>(StallState::Tripped), static_cast<int>(b.r.stall.state()));
  TEST_ASSERT_TRUE(b.r.takeEvents() & event::STALL_TRIP);
  TEST_ASSERT_TRUE(b.r.telemetry().flags & flag::STALLED);
}

// A low PWM (below the threshold) with no pulses is just a wheel that can't
// overcome friction yet, not a stuck one.
void test_stall_not_tripped_with_low_pwm() {
  Bench b;
  b.r.pid.params.ki = 0.0f;
  b.r.setTarget(3.0f);   // 86 PWM, P only
  b.hw.next_counts = 0;
  for (int k = 0; k < 100; ++k) b.step();
  TEST_ASSERT_EQUAL(static_cast<int>(StallState::Normal), static_cast<int>(b.r.stall.state()));
}

// With "pwmmax 80" the threshold drops to 80, like min(PWM_STALL, pwm_max) before.
void test_stall_threshold_drops_with_pwmmax() {
  Bench b;
  b.r.setPwmMax(80);
  b.r.pid.params.ki = 0.0f;
  b.r.setTarget(3.0f);   // 86 → capped at 80
  b.hw.next_counts = 0;
  for (int k = 0; k < 30; ++k) b.step();
  TEST_ASSERT_EQUAL(static_cast<int>(StallState::Tripped), static_cast<int>(b.r.stall.state()));
}

// "limitar": instead of shutting down, cap the PWM at 80 and freeze the integral.
// When pulses come back for 50 ms, it goes back to normal.
void test_stall_limit_and_release() {
  Bench b;
  b.r.stall.cfg.action = StallAction::Limit;
  b.r.setTarget(5.0f);
  b.hw.next_counts = 0;
  for (int k = 0; k < 30; ++k) b.step();
  TEST_ASSERT_EQUAL(static_cast<int>(StallState::Limited), static_cast<int>(b.r.stall.state()));
  TEST_ASSERT_TRUE(b.r.takeEvents() & event::STALL_LIMITED);
  TEST_ASSERT_TRUE(b.r.pid.integralFrozen());

  const float i_frozen = b.r.pid.i();
  b.step();
  TEST_ASSERT_EQUAL(80, b.r.telemetry().pwm);
  TEST_ASSERT_TRUE(b.r.telemetry().flags & flag::LIMITED);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, i_frozen, b.r.pid.i());

  b.hw.next_counts = 5;   // it moves again
  for (int k = 0; k < 5; ++k) b.step();
  TEST_ASSERT_EQUAL(static_cast<int>(StallState::Normal), static_cast<int>(b.r.stall.state()));
  TEST_ASSERT_TRUE(b.r.takeEvents() & event::STALL_RELEASED);
  TEST_ASSERT_FALSE(b.r.pid.integralFrozen());
}

// "limitar" doesn't last forever: still stuck after 2 s, it shuts down.
void test_stall_limited_too_long() {
  Bench b;
  b.r.stall.cfg.action = StallAction::Limit;
  b.r.setTarget(5.0f);
  b.hw.next_counts = 0;
  for (int k = 0; k < 30; ++k) b.step();
  int steps = 0;
  while (b.r.stall.state() == StallState::Limited && steps < 300) {
    b.step();
    ++steps;
  }
  TEST_ASSERT_INT_WITHIN(2, 200, steps);
  TEST_ASSERT_EQUAL(static_cast<int>(StallState::Tripped), static_cast<int>(b.r.stall.state()));
}

// Without watch (no test running) nothing trips.
void test_without_watch_does_not_trip() {
  Bench b;
  b.r.setTarget(5.0f);
  b.hw.next_counts = 0;
  for (int k = 0; k < 100; ++k) b.step(false);
  TEST_ASSERT_EQUAL(static_cast<int>(StallState::Normal), static_cast<int>(b.r.stall.state()));
}

// Battery compensation: factor 1 gives exactly the same PWM as no compensation.
// 6 V / 8.4 V = 0.714: 57.8 * 0.714 = 41.3 → 41.
void test_battery_compensation() {
  Bench a, b, c;
  a.r.setTarget(2.0f);
  b.r.setTarget(2.0f);
  c.r.setTarget(2.0f);
  a.r.update(DT);
  b.r.update(DT, 1.0f);
  c.r.update(DT, 6.0f / 8.4f);
  TEST_ASSERT_EQUAL(a.r.telemetry().pwm, b.r.telemetry().pwm);
  TEST_ASSERT_FALSE(b.r.telemetry().flags & flag::COMPENSATED);
  TEST_ASSERT_EQUAL(41, c.r.telemetry().pwm);
  TEST_ASSERT_TRUE(c.r.telemetry().flags & flag::COMPENSATED);
}

// x4 with A/B swapped: the PID pushes forward, the encoder says backwards.
// After 150 ms of that, the SIGN_TRIP event fires so the test stops.
void test_reversed_encoder_trips_sign() {
  Bench b;
  TEST_ASSERT_TRUE(b.r.encoder.setMode(EncoderMode::X4));
  b.r.setTarget(3.0f);
  b.hw.next_counts = -40;   // -3.4 RPS
  for (int k = 0; k < 14; ++k) b.step();
  TEST_ASSERT_FALSE(b.r.takeEvents() & event::SIGN_TRIP);
  b.step();
  TEST_ASSERT_TRUE(b.r.takeEvents() & event::SIGN_TRIP);
  TEST_ASSERT_TRUE(b.r.telemetry().flags & flag::SIGN);
}

// A mirrored motor: positive PWM swaps IN1/IN2, and in x4 the count is flipped,
// so the rest of the code still sees "positive = robot's positive direction".
void test_inverted_motor() {
  Bench b(true, false);
  TEST_ASSERT_TRUE(b.r.encoder.setMode(EncoderMode::X4));
  b.r.setTarget(2.0f);
  b.r.update(DT);
  TEST_ASSERT_TRUE(b.r.telemetry().pwm > 0);
  TEST_ASSERT_FALSE(b.bridge.last.in1);
  TEST_ASSERT_TRUE(b.bridge.last.in2);
  b.hw.next_counts = -40;   // it physically turns "backwards", which is forward for the robot
  b.r.updateEncoder(DT, true);
  TEST_ASSERT_TRUE(b.r.encoder.rps() > 0.0f);

  // Motor mirrored AND A/B swapped: the two cancel out.
  Bench c(true, true);
  TEST_ASSERT_TRUE(c.r.encoder.setMode(EncoderMode::X4));
  c.hw.next_counts = 40;
  c.r.updateEncoder(DT, true);
  TEST_ASSERT_TRUE(c.r.encoder.rps() > 0.0f);
}

// Open loop (escalon, zona, vueltas): clamped, and the encoder takes the sign.
void test_open_loop() {
  Bench b;
  b.r.applyPWM(-300);
  TEST_ASSERT_EQUAL(-180, b.r.telemetry().pwm);
  b.hw.next_counts = 10;
  b.r.updateEncoder(DT, false);
  TEST_ASSERT_TRUE(b.r.encoder.rps() < 0.0f);
}

// Counts for the CSV: per row (reset by the caller) and in total.
void test_pulse_count() {
  Bench b;
  b.hw.next_counts = 7;
  b.r.updateEncoder(DT, false);
  b.r.updateEncoder(DT, false);
  TEST_ASSERT_EQUAL_INT32(14, b.r.telemetry().pulses);
  b.r.resetCyclePulses();
  b.r.updateEncoder(DT, false);
  TEST_ASSERT_EQUAL_INT32(7, b.r.telemetry().pulses);
  TEST_ASSERT_EQUAL_INT32(21, b.r.totalPulses());
  b.r.restart();
  TEST_ASSERT_EQUAL_INT32(0, b.r.totalPulses());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_zero_target_turns_off);
  RUN_TEST(test_first_cycle_truncates);
  RUN_TEST(test_pwm_limit_and_flag);
  RUN_TEST(test_reverse_blocked_in_x1_then_released);
  RUN_TEST(test_reverse_gives_up);
  RUN_TEST(test_reverse_timeout);
  RUN_TEST(test_x4_does_not_block);
  RUN_TEST(test_through_zero_off_does_not_block);
  RUN_TEST(test_stall_shutdown);
  RUN_TEST(test_stall_not_tripped_with_low_pwm);
  RUN_TEST(test_stall_threshold_drops_with_pwmmax);
  RUN_TEST(test_stall_limit_and_release);
  RUN_TEST(test_stall_limited_too_long);
  RUN_TEST(test_without_watch_does_not_trip);
  RUN_TEST(test_battery_compensation);
  RUN_TEST(test_reversed_encoder_trips_sign);
  RUN_TEST(test_inverted_motor);
  RUN_TEST(test_open_loop);
  RUN_TEST(test_pulse_count);
  return UNITY_END();
}

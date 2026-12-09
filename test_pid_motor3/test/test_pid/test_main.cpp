// test_pid/test_main.cpp
// Unit tests for the PID port (lib/control/pid.*). They run on the computer:
//   pio test -e native -f test_pid
//
// Each test pins down ONE behaviour of robot_camion/PID.cpp (bugs included) or of
// one of the fixes, with numbers small enough to check by hand. The comment above
// each test has the hand calculation.

#include <unity.h>

#include "../../src/config.h"
#include "control/pid.h"

using control::PID;
using control::Direction;

namespace {
constexpr float TOL = 1e-4f;
constexpr Direction POSITIVE = Direction::PositiveOnly;
constexpr Direction NEGATIVE = Direction::NegativeOnly;
}  // namespace

void setUp() {}
void tearDown() {}

// First run: no dt yet, so P only. kp = 2, error = 3 → 6. No I, no D.
void test_first_cycle_only_p() {
  PID pid;
  pid.params.kp = 2.0f;
  pid.params.ki = 10.0f;
  TEST_ASSERT_TRUE(pid.firstCycle());
  TEST_ASSERT_FLOAT_WITHIN(TOL, 6.0f, pid.compute(3.0f, 0.1f, POSITIVE));
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.i());
  TEST_ASSERT_FALSE(pid.firstCycle());
}

// kp = 2, ki = 10, error = 1, dt = 0.1:
//   cycle 1: P only → 2
//   cycle 2: P 2 + I (10 * 1 * 0.1 = 1) → 3
//   cycle 3: P 2 + I 2 → 4
void test_integral_and_proportional() {
  PID pid;
  pid.params.kp = 2.0f;
  pid.params.ki = 10.0f;
  TEST_ASSERT_FLOAT_WITHIN(TOL, 2.0f, pid.compute(1.0f, 0.1f, POSITIVE));
  TEST_ASSERT_FLOAT_WITHIN(TOL, 3.0f, pid.compute(1.0f, 0.1f, POSITIVE));
  TEST_ASSERT_FLOAT_WITHIN(TOL, 4.0f, pid.compute(1.0f, 0.1f, POSITIVE));
  TEST_ASSERT_FLOAT_WITHIN(TOL, 2.0f, pid.p());
  TEST_ASSERT_FLOAT_WITHIN(TOL, 2.0f, pid.i());
}

// Bumpless: I store Ki * integral, so changing Ki doesn't move the I term.
// ki = 10, error 5 for one integrating cycle → I = 5. Then ki = 100 and error 0:
// I stays at 5. (The original keeps the bare integral 0.5 and would jump to 100 * 0.5 = 50.)
void test_ki_change_without_jump() {
  PID pid;
  pid.params.kp = 0.0f;
  pid.params.ki = 10.0f;
  pid.compute(5.0f, 0.1f, POSITIVE);
  TEST_ASSERT_FLOAT_WITHIN(TOL, 5.0f, pid.compute(5.0f, 0.1f, POSITIVE));
  pid.params.ki = 100.0f;
  TEST_ASSERT_FLOAT_WITHIN(TOL, 5.0f, pid.compute(0.0f, 0.1f, POSITIVE));
  TEST_ASSERT_FLOAT_WITHIN(TOL, 5.0f, pid.i());
}

// Bug 1 (PID.cpp line 60): on the first run the clamp is [-max_output, min_output].
// kp = 10, error 2 → 20, but min_output = 0 → it comes out as 0.
void test_bug1_original_first_cycle_gives_zero() {
  PID pid;
  pid.params.kp = 10.0f;
  pid.params.max_output = 100.0f;
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.compute(2.0f, 0.1f, POSITIVE));
}

// fixclamp: same case, the clamp is [-100, 100] → 20.
void test_bug1_fixclamp_gives_20() {
  PID pid;
  pid.params.kp = 10.0f;
  pid.params.max_output = 100.0f;
  pid.params.fix_clamp = true;
  TEST_ASSERT_FLOAT_WITHIN(TOL, 20.0f, pid.compute(2.0f, 0.1f, POSITIVE));
}

// Without max_output (the robot's setup) bug 1 never shows up: 20.
void test_bug1_without_maxout_does_not_apply() {
  PID pid;
  pid.params.kp = 10.0f;
  TEST_ASSERT_FLOAT_WITHIN(TOL, 20.0f, pid.compute(2.0f, 0.1f, POSITIVE));
}

// Anti-windup: kp = 10, ki = 100, max_output = 100, error 20.
// The first run gives 200 → 100 (saturated). From then on the previous output is
// at the limit and the error pushes the same way, so the integral stays at 0.
void test_antiwindup_stops_integral() {
  PID pid;
  pid.params.kp = 10.0f;
  pid.params.ki = 100.0f;
  pid.params.max_output = 100.0f;
  pid.params.fix_clamp = true;
  TEST_ASSERT_FLOAT_WITHIN(TOL, 100.0f, pid.compute(20.0f, 0.1f, POSITIVE));
  for (int k = 0; k < 5; ++k) {
    TEST_ASSERT_FLOAT_WITHIN(TOL, 100.0f, pid.compute(20.0f, 0.1f, POSITIVE));
  }
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.i());
}

// Same numbers with max_output = 0 (the robot): the integral grows 200 per cycle.
void test_without_antiwindup_integral_grows() {
  PID pid;
  pid.params.kp = 10.0f;
  pid.params.ki = 100.0f;
  pid.compute(20.0f, 0.1f, POSITIVE);
  pid.compute(20.0f, 0.1f, POSITIVE);
  pid.compute(20.0f, 0.1f, POSITIVE);
  TEST_ASSERT_FLOAT_WITHIN(TOL, 400.0f, pid.i());
  TEST_ASSERT_FLOAT_WITHIN(TOL, 600.0f, pid.output());
}

// one_direction_only, target positive, the wheel goes too fast (error -1):
// kp = 1, ki = 25, dt = 0.1 → each cycle adds -2.5 to I. The output is cut to 0,
// but the integral keeps "digging": -10 after 4 integrating cycles.
// When the error turns +1 again, 1 + (-10 + 2.5) = -6.5 → still cut to 0.
void test_original_onedir_digs_integral() {
  PID pid;
  pid.params.kp = 1.0f;
  pid.params.ki = 25.0f;
  pid.params.one_direction_only = true;
  pid.compute(-1.0f, 0.1f, POSITIVE);   // first run (it doesn't look at one_direction_only)
  for (int k = 0; k < 4; ++k) {
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.compute(-1.0f, 0.1f, POSITIVE));
    TEST_ASSERT_TRUE(pid.clippedOneDirection());
  }
  TEST_ASSERT_FLOAT_WITHIN(TOL, -10.0f, pid.i());
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.compute(1.0f, 0.1f, POSITIVE));
}

// fixunadir: the same run, but the cut cycles don't integrate. I stays at 0, and
// when the error turns +1 the output is 1 + 2.5 = 3.5 right away.
void test_fixunadir_does_not_dig() {
  PID pid;
  pid.params.kp = 1.0f;
  pid.params.ki = 25.0f;
  pid.params.one_direction_only = true;
  pid.params.fix_one_dir = true;
  pid.compute(-1.0f, 0.1f, POSITIVE);
  for (int k = 0; k < 4; ++k) {
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.compute(-1.0f, 0.1f, POSITIVE));
    TEST_ASSERT_TRUE(pid.clippedOneDirection());
  }
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.i());
  TEST_ASSERT_FLOAT_WITHIN(TOL, 3.5f, pid.compute(1.0f, 0.1f, POSITIVE));
}

// fixunadir mirrored, for negative targets: error +1 with NegativeOnly.
void test_fixunadir_negative_direction() {
  PID pid;
  pid.params.kp = 1.0f;
  pid.params.ki = 25.0f;
  pid.params.one_direction_only = true;
  pid.params.fix_one_dir = true;
  pid.compute(1.0f, 0.1f, NEGATIVE);
  for (int k = 0; k < 3; ++k) pid.compute(1.0f, 0.1f, NEGATIVE);
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.i());
  TEST_ASSERT_FLOAT_WITHIN(TOL, -3.5f, pid.compute(-1.0f, 0.1f, NEGATIVE));
}

// fixunadir only undoes the cycles that end up cut. A cycle that integrates
// against the cut (error positive with PositiveOnly) keeps its integral.
void test_fixunadir_leaves_normal_cycles_alone() {
  PID pid;
  pid.params.kp = 1.0f;
  pid.params.ki = 25.0f;
  pid.params.one_direction_only = true;
  pid.params.fix_one_dir = true;
  pid.compute(1.0f, 0.1f, POSITIVE);
  pid.compute(1.0f, 0.1f, POSITIVE);
  TEST_ASSERT_FLOAT_WITHIN(TOL, 2.5f, pid.i());
}

// Bug 2 (PID.cpp 116-121): one cycle inside the threshold calls reset().
// kp = 1, ki = 10, threshold 0.5. Error 3 twice → I = 3. Then error 0.2:
// no integration (dead band), output 0.2 + 3 = 3.2, but reset() erases
// everything and the output that comes back is 0.
void test_bug2_reset_clears_integral() {
  PID pid;
  pid.params.kp = 1.0f;
  pid.params.ki = 10.0f;
  pid.params.error_threshold = 0.5f;
  pid.params.reset_within_threshold = true;
  pid.compute(3.0f, 0.1f, POSITIVE);
  TEST_ASSERT_FLOAT_WITHIN(TOL, 6.0f, pid.compute(3.0f, 0.1f, POSITIVE));
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.compute(0.2f, 0.1f, POSITIVE));
  TEST_ASSERT_TRUE(pid.firstCycle());
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.i());
}

// fixreset: the same, but the integral survives: output 3.2, I = 3.
void test_bug2_fixreset_keeps_integral() {
  PID pid;
  pid.params.kp = 1.0f;
  pid.params.ki = 10.0f;
  pid.params.error_threshold = 0.5f;
  pid.params.reset_within_threshold = true;
  pid.params.fix_reset = true;
  pid.compute(3.0f, 0.1f, POSITIVE);
  pid.compute(3.0f, 0.1f, POSITIVE);
  TEST_ASSERT_FLOAT_WITHIN(TOL, 3.2f, pid.compute(0.2f, 0.1f, POSITIVE));
  TEST_ASSERT_FALSE(pid.firstCycle());
  TEST_ASSERT_FLOAT_WITHIN(TOL, 3.0f, pid.i());
}

// min_output: |output| below it goes to 0. kp = 1, min 5, error 3 → 0.
void test_min_output() {
  PID pid;
  pid.params.kp = 1.0f;
  pid.params.min_output = 5.0f;
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.compute(3.0f, 0.1f, POSITIVE));
  TEST_ASSERT_FLOAT_WITHIN(TOL, 6.0f, pid.compute(6.0f, 0.1f, POSITIVE));
}

// dt = 0: like "delta_time_ms == 0 → return": the previous output, no integration.
void test_zero_dt_returns_previous_output() {
  PID pid;
  pid.params.kp = 2.0f;
  pid.params.ki = 10.0f;
  TEST_ASSERT_FLOAT_WITHIN(TOL, 2.0f, pid.compute(1.0f, 0.1f, POSITIVE));
  TEST_ASSERT_FLOAT_WITHIN(TOL, 2.0f, pid.compute(5.0f, 0.0f, POSITIVE));
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.i());
}

// The stuck-wheel protection freezes the integral; P keeps working.
void test_integral_frozen() {
  PID pid;
  pid.params.kp = 2.0f;
  pid.params.ki = 10.0f;
  pid.freezeIntegral(true);
  pid.compute(1.0f, 0.1f, POSITIVE);
  TEST_ASSERT_FLOAT_WITHIN(TOL, 2.0f, pid.compute(1.0f, 0.1f, POSITIVE));
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.i());
  pid.freezeIntegral(false);
  TEST_ASSERT_FLOAT_WITHIN(TOL, 3.0f, pid.compute(1.0f, 0.1f, POSITIVE));
}

// Kd is 0 by default (struct and config.h), so D never shows up unless asked.
void test_kd_zero_by_default() {
  control::PIDParams params;
  TEST_ASSERT_EQUAL_FLOAT(0.0f, params.kd);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, KD_DEFAULT);
  TEST_ASSERT_FALSE(params.fix_clamp);
  TEST_ASSERT_FALSE(params.fix_reset);
  TEST_ASSERT_FALSE(params.fix_one_dir);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, params.max_output);   // the robot's default: no anti-windup
}

// If someone does set kd: derivative of the error. 1 → 3 in 0.1 s with kd = 1 → D = 20.
void test_derivative_when_asked() {
  PID pid;
  pid.params.kd = 1.0f;
  pid.compute(1.0f, 0.1f, POSITIVE);
  TEST_ASSERT_FLOAT_WITHIN(TOL, 20.0f, pid.compute(3.0f, 0.1f, POSITIVE));
  TEST_ASSERT_FLOAT_WITHIN(TOL, 20.0f, pid.d());
}

// reset() keeps gains and limits, and goes back to first_run.
void test_reset_keeps_gains() {
  PID pid;
  pid.params.kp = 3.0f;
  pid.params.ki = 7.0f;
  pid.compute(1.0f, 0.1f, POSITIVE);
  pid.compute(1.0f, 0.1f, POSITIVE);
  pid.reset();
  TEST_ASSERT_TRUE(pid.firstCycle());
  TEST_ASSERT_EQUAL_FLOAT(3.0f, pid.params.kp);
  TEST_ASSERT_EQUAL_FLOAT(7.0f, pid.params.ki);
  TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, pid.output());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_first_cycle_only_p);
  RUN_TEST(test_integral_and_proportional);
  RUN_TEST(test_ki_change_without_jump);
  RUN_TEST(test_bug1_original_first_cycle_gives_zero);
  RUN_TEST(test_bug1_fixclamp_gives_20);
  RUN_TEST(test_bug1_without_maxout_does_not_apply);
  RUN_TEST(test_antiwindup_stops_integral);
  RUN_TEST(test_without_antiwindup_integral_grows);
  RUN_TEST(test_original_onedir_digs_integral);
  RUN_TEST(test_fixunadir_does_not_dig);
  RUN_TEST(test_fixunadir_negative_direction);
  RUN_TEST(test_fixunadir_leaves_normal_cycles_alone);
  RUN_TEST(test_bug2_reset_clears_integral);
  RUN_TEST(test_bug2_fixreset_keeps_integral);
  RUN_TEST(test_min_output);
  RUN_TEST(test_zero_dt_returns_previous_output);
  RUN_TEST(test_integral_frozen);
  RUN_TEST(test_kd_zero_by_default);
  RUN_TEST(test_derivative_when_asked);
  RUN_TEST(test_reset_keeps_gains);
  return UNITY_END();
}

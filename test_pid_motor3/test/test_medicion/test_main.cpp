// test_medicion/test_main.cpp
// Unit tests for what measures and what drives: pulses → RPS, the encoder's sign
// and filter, the TB6612 truth table, the battery factor and the watchdog.
//   pio test -e native -f test_medicion

#include <unity.h>

#include "../../src/config.h"
#include "control/bateria.h"
#include "control/encoder.h"
#include "control/motor_driver.h"
#include "control/seguridad.h"

using namespace control;

namespace {

// A pulse counter I control by hand: every read gives back next_counts.
class FakeCounter : public PulseCounter {
 public:
  int32_t next_counts = 0;
  bool has_b = true;
  EncoderMode mode = EncoderMode::X1;
  bool setMode(EncoderMode m) override {
    if (m == EncoderMode::X4 && !has_b) return false;
    mode = m;
    return true;
  }
  int32_t readAndClear() override { return next_counts; }
  void clear() override {}
};

class FakeBridge : public BridgePins {
 public:
  BridgeLevels last{false, false, 0};
  void write(const BridgeLevels& n) override { last = n; }
};

constexpr float PPR = PULSES_PER_REV;   // 294 x1
constexpr float DT = 0.01f;

}  // namespace

void setUp() {}
void tearDown() {}

// One full turn in one second is 1 RPS in every mode.
void test_pulses_to_rps_one_turn() {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, pulsesToRps(294, PPR, EncoderMode::X1, 1.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, pulsesToRps(588, PPR, EncoderMode::X2, 1.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, pulsesToRps(1176, PPR, EncoderMode::X4, 1.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, pulsesToRps(-1176, PPR, EncoderMode::X4, 1.0f));
}

// Resolution in a 10 ms window: one count is 0.340 RPS in x1 and 0.085 in x4.
// That's why x1 at 10 ms is so noisy, and why "periodo 10" warns with x1.
void test_resolution_per_mode() {
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.3401f, pulsesToRps(1, PPR, EncoderMode::X1, DT));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.1701f, pulsesToRps(1, PPR, EncoderMode::X2, DT));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0850f, pulsesToRps(1, PPR, EncoderMode::X4, DT));
  // 6 RPS in x1 is 17.6 counts per 10 ms window, but the counter only gives whole
  // counts: a raw reading jumps between 17 (5.78 RPS) and 18 (6.12 RPS).
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 5.782f, pulsesToRps(17, PPR, EncoderMode::X1, DT));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 6.122f, pulsesToRps(18, PPR, EncoderMode::X1, DT));
}

// Nonsense inputs give 0, not infinity.
void test_pulses_to_rps_bad_inputs() {
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pulsesToRps(10, PPR, EncoderMode::X1, 0.0f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pulsesToRps(10, 0.0f, EncoderMode::X1, DT));
}

// x1: the counter only counts up; the sign comes from the PWM.
void test_sign_from_pwm() {
  FakeCounter hw;
  Encoder enc;
  enc.init(&hw, PPR, 1.0f);   // alpha 1 = no filter, easier to read
  hw.next_counts = 10;
  enc.setPWMDirection(120);
  enc.update(DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.401f, enc.rps());
  enc.setPWMDirection(-120);
  enc.update(DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -3.401f, enc.rps());
  TEST_ASSERT_FALSE(enc.ownDirection());
}

// PWM 0: like the robot, the sign goes back to "+" (a wheel coasting backwards
// reads positive). With "signocero 1" it keeps the last sign instead.
void test_sign_with_zero_pwm() {
  FakeCounter hw;
  Encoder enc;
  enc.init(&hw, PPR, 1.0f);
  hw.next_counts = 10;

  enc.setPWMDirection(-100);
  enc.setPWMDirection(0);
  enc.update(DT);
  TEST_ASSERT_TRUE(enc.rps() > 0.0f);   // default: like set_direction(0)

  enc.setKeepSignAtZero(true);
  enc.setPWMDirection(-100);
  enc.setPWMDirection(0);
  enc.update(DT);
  TEST_ASSERT_TRUE(enc.rps() < 0.0f);   // conserve: still negative
}

// x4: the sign is the encoder's own and the PWM is ignored. setInverted flips it.
void test_x4_own_sign_and_inversion() {
  FakeCounter hw;
  Encoder enc;
  enc.init(&hw, PPR, 1.0f);
  TEST_ASSERT_TRUE(enc.setMode(EncoderMode::X4));
  TEST_ASSERT_TRUE(enc.ownDirection());
  hw.next_counts = -40;
  enc.setPWMDirection(200);   // ignored in x4
  enc.update(DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -3.401f, enc.rps());
  enc.setInverted(true);
  enc.update(DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.401f, enc.rps());
}

// x4 without channel B: the counter refuses and the encoder stays in x1.
void test_x4_without_channel_b_rejected() {
  FakeCounter hw;
  hw.has_b = false;
  Encoder enc;
  enc.init(&hw, PPR, 0.3f);
  TEST_ASSERT_FALSE(enc.setMode(EncoderMode::X4));
  TEST_ASSERT_EQUAL(static_cast<int>(EncoderMode::X1), static_cast<int>(enc.mode()));
  TEST_ASSERT_TRUE(enc.setMode(EncoderMode::X2));
}

// The EMA filter with alpha 0.3 and a constant raw speed of 1 RPS:
// 0.3, then 0.3 + 0.7 * 0.3 = 0.51, then 0.657.
void test_ema_filter() {
  FakeCounter hw;
  Encoder enc;
  enc.init(&hw, PPR, 0.3f);
  hw.next_counts = 294;   // 294 counts in 1 s = 1 RPS
  enc.update(1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f, enc.rps());
  enc.update(1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.51f, enc.rps());
  enc.update(1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.657f, enc.rps());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, enc.rawRps());
}

// dt = 0: no reading, the speed doesn't change (Encoder::update()'s guard).
void test_encoder_zero_dt() {
  FakeCounter hw;
  Encoder enc;
  enc.init(&hw, PPR, 1.0f);
  hw.next_counts = 50;
  TEST_ASSERT_EQUAL_INT32(0, enc.update(0.0f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, enc.rps());
}

// TB6612 truth table.
void test_tb6612_table() {
  BridgeLevels n = tb6612Levels(100, StopMode::Coast, false);
  TEST_ASSERT_TRUE(n.in1);
  TEST_ASSERT_FALSE(n.in2);
  TEST_ASSERT_EQUAL_UINT32(100, n.duty);

  n = tb6612Levels(-100, StopMode::Coast, false);
  TEST_ASSERT_FALSE(n.in1);
  TEST_ASSERT_TRUE(n.in2);
  TEST_ASSERT_EQUAL_UINT32(100, n.duty);

  // Mirrored motor: same PWM, swapped pins.
  n = tb6612Levels(100, StopMode::Coast, true);
  TEST_ASSERT_FALSE(n.in1);
  TEST_ASSERT_TRUE(n.in2);

  // PWM 0 coasting: L/L. Braking: H/H. Duty 0 either way.
  n = tb6612Levels(0, StopMode::Coast, false);
  TEST_ASSERT_FALSE(n.in1);
  TEST_ASSERT_FALSE(n.in2);
  TEST_ASSERT_EQUAL_UINT32(0, n.duty);
  n = tb6612Levels(0, StopMode::Brake, false);
  TEST_ASSERT_TRUE(n.in1);
  TEST_ASSERT_TRUE(n.in2);
  TEST_ASSERT_EQUAL_UINT32(0, n.duty);
}

// coast() always coasts, even with "freno 1" (end of test, safety).
void test_coast_ignores_brake() {
  FakeBridge hw;
  MotorDriver m;
  m.init(&hw, false);
  m.setStopMode(StopMode::Brake);
  m.write(0);
  TEST_ASSERT_TRUE(hw.last.in1 && hw.last.in2);
  m.write(150);
  m.coast();
  TEST_ASSERT_FALSE(hw.last.in1);
  TEST_ASSERT_FALSE(hw.last.in2);
  TEST_ASSERT_EQUAL_UINT32(0, hw.last.duty);
  TEST_ASSERT_EQUAL(0, m.pwm());
}

// Battery: factor = V_nom / max(V, V_floor), and exactly 1 when compensation is off.
void test_battery_factor() {
  Battery b;
  b.init(BATTERY_VOLTAGE);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, b.factor());   // off by default
  TEST_ASSERT_EQUAL_STRING("supuesto", sourceName(b.source()));

  b.compensate = true;
  b.setManual(8.4f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 6.0f / 8.4f, b.factor());   // 0.714
  TEST_ASSERT_EQUAL_STRING("manual", sourceName(b.source()));
  b.setManual(7.4f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.8108f, b.factor());
  // Below the floor (a bad reading, or a flat battery): never more than 1.
  b.setManual(1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, b.factor());
}

// ADC: the first reading is taken as is, the next ones are smoothed (tau 0.5 s).
void test_battery_adc_filtered() {
  Battery b;
  b.init(7.4f);
  b.adcReading(8.0f, 0.1f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 8.0f, b.voltage());
  b.adcReading(7.0f, 0.1f);   // a = 0.1 / 0.6 → 8 - 1/6
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 8.0f - 1.0f / 6.0f, b.voltage());
  b.adcReading(-1.0f, 0.1f);  // invalid: ignored
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 8.0f - 1.0f / 6.0f, b.voltage());
}

// Watchdog: it expires strictly after the limit.
void test_watchdog() {
  Watchdog w;
  w.configure(2000);
  w.feed(1000000);
  TEST_ASSERT_FALSE(w.expired(1000000 + 2000000));
  TEST_ASSERT_TRUE(w.expired(1000000 + 2000001));
  w.feed(3000000);
  TEST_ASSERT_FALSE(w.expired(3500000));
  TEST_ASSERT_EQUAL_UINT32(2000, w.limitMs());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_pulses_to_rps_one_turn);
  RUN_TEST(test_resolution_per_mode);
  RUN_TEST(test_pulses_to_rps_bad_inputs);
  RUN_TEST(test_sign_from_pwm);
  RUN_TEST(test_sign_with_zero_pwm);
  RUN_TEST(test_x4_own_sign_and_inversion);
  RUN_TEST(test_x4_without_channel_b_rejected);
  RUN_TEST(test_ema_filter);
  RUN_TEST(test_encoder_zero_dt);
  RUN_TEST(test_tb6612_table);
  RUN_TEST(test_coast_ignores_brake);
  RUN_TEST(test_battery_factor);
  RUN_TEST(test_battery_adc_filtered);
  RUN_TEST(test_watchdog);
  return UNITY_END();
}

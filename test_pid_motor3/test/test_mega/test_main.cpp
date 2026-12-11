// test_mega/test_main.cpp
// The parts of the Arduino Mega port that can be checked on a computer:
//   * what one edge of channel A adds to the count (the interrupt routine's logic),
//   * the new x2d mode (588 counts per turn, signed by channel B),
//   * that the PWM duty always fits the 8 bits of analogWrite(),
//   * that a CSV row fits the Mega's formatting buffer (288 bytes).
//   pio test -e native -f test_mega

#include <unity.h>

#include <cstring>

#include "../../src/config.h"
#include "../../src/telemetria.h"
#include "control/cuadratura.h"
#include "control/encoder.h"
#include "control/motor_driver.h"

using namespace control;

namespace {

// Feeds a sequence of channel A edges to a decoder, the way the ISR does. Each
// entry is {A after the edge, B at that moment}.
struct Edge { bool a; bool b; };

int32_t decode(EncoderMode mode, const Edge* edges, int n) {
  int32_t count = 0;
  for (int i = 0; i < n; ++i) count += edgeDelta(mode, edges[i].a, edges[i].b);
  return count;
}

// One full quadrature cycle. Forward: A rises while B is low, B rises, A falls while
// B is high, B falls. Backward: B rises first, so A rises while B is high, etc.
// (B's own edges are not interrupts here, so only A's two edges show up.)
constexpr Edge FORWARD_CYCLE[2] = { {true, false}, {false, true} };
constexpr Edge BACKWARD_CYCLE[2] = { {true, true}, {false, false} };

// A counter that behaves like the Mega's: it has no x4, and x2d needs channel B.
class MegaLikeCounter : public PulseCounter {
 public:
  int32_t next_counts = 0;
  bool has_b = true;
  bool setMode(EncoderMode m) override {
    if (m == EncoderMode::X4) return false;
    if (m == EncoderMode::X2D && !has_b) return false;
    return true;
  }
  int32_t readAndClear() override { return next_counts; }
  void clear() override {}
};

}  // namespace

void setUp() {}
void tearDown() {}

void test_edge_delta_x1_counts_only_rising() {
  TEST_ASSERT_EQUAL_INT(1, edgeDelta(EncoderMode::X1, true, false));
  TEST_ASSERT_EQUAL_INT(1, edgeDelta(EncoderMode::X1, true, true));
  TEST_ASSERT_EQUAL_INT(0, edgeDelta(EncoderMode::X1, false, false));
  TEST_ASSERT_EQUAL_INT(0, edgeDelta(EncoderMode::X1, false, true));
}

void test_edge_delta_x2_counts_both_edges_unsigned() {
  for (int a = 0; a < 2; ++a) {
    for (int b = 0; b < 2; ++b) TEST_ASSERT_EQUAL_INT(1, edgeDelta(EncoderMode::X2, a, b));
  }
}

void test_edge_delta_x2d_signed_by_b() {
  TEST_ASSERT_EQUAL_INT(1, edgeDelta(EncoderMode::X2D, true, false));    // rising, B low
  TEST_ASSERT_EQUAL_INT(-1, edgeDelta(EncoderMode::X2D, true, true));    // rising, B high
  TEST_ASSERT_EQUAL_INT(1, edgeDelta(EncoderMode::X2D, false, true));    // falling, B high
  TEST_ASSERT_EQUAL_INT(-1, edgeDelta(EncoderMode::X2D, false, false));  // falling, B low
}

void test_edge_delta_x4_does_not_exist_here() {
  TEST_ASSERT_EQUAL_INT(0, edgeDelta(EncoderMode::X4, true, false));
  TEST_ASSERT_EQUAL_INT(0, edgeDelta(EncoderMode::X4, false, true));
}

// 294 pulses per wheel turn on channel A (x1) → 294, 588, +588 / -588 per turn.
void test_one_turn_counts_per_mode() {
  const int cycles = static_cast<int>(PULSES_PER_REV);   // one A cycle per x1 pulse
  int32_t x1 = 0, x2 = 0, x2d_fwd = 0, x2d_back = 0;
  for (int i = 0; i < cycles; ++i) {
    x1 += decode(EncoderMode::X1, FORWARD_CYCLE, 2);
    x2 += decode(EncoderMode::X2, FORWARD_CYCLE, 2);
    x2d_fwd += decode(EncoderMode::X2D, FORWARD_CYCLE, 2);
    x2d_back += decode(EncoderMode::X2D, BACKWARD_CYCLE, 2);
  }
  TEST_ASSERT_EQUAL_INT32(294, x1);
  TEST_ASSERT_EQUAL_INT32(588, x2);
  TEST_ASSERT_EQUAL_INT32(588, x2d_fwd);
  TEST_ASSERT_EQUAL_INT32(-588, x2d_back);
}

void test_x2d_factor_and_rps() {
  TEST_ASSERT_EQUAL_INT(2, modeFactor(EncoderMode::X2D));
  TEST_ASSERT_EQUAL_INT(modeFactor(EncoderMode::X2), modeFactor(EncoderMode::X2D));
  TEST_ASSERT_TRUE(modeOwnDirection(EncoderMode::X2D));
  TEST_ASSERT_FALSE(modeOwnDirection(EncoderMode::X2));
  TEST_ASSERT_EQUAL_STRING("x2d", modeName(EncoderMode::X2D));
  // 588 counts in 1 s is exactly 1 RPS, forward or backward.
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, pulsesToRps(588, PULSES_PER_REV, EncoderMode::X2D, 1.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.0f, pulsesToRps(-588, PULSES_PER_REV, EncoderMode::X2D, 1.0f));
}

void test_encoder_x2d_takes_its_sign_from_the_count() {
  MegaLikeCounter hw;
  Encoder enc;
  enc.init(&hw, PULSES_PER_REV, 1.0f);   // alpha 1 = no filter
  TEST_ASSERT_TRUE(enc.setMode(EncoderMode::X2D));
  TEST_ASSERT_TRUE(enc.ownDirection());

  hw.next_counts = -5;                    // spinning backwards
  enc.setPWMDirection(+100);              // the PWM says forward: ignored in x2d
  enc.update(0.01f);
  TEST_ASSERT_TRUE(enc.rps() < 0.0f);

  enc.setInverted(true);                  // motor mounted the other way
  enc.update(0.01f);
  TEST_ASSERT_TRUE(enc.rps() > 0.0f);
}

void test_mega_encoder_modes_available() {
  MegaLikeCounter hw;
  Encoder enc;
  enc.init(&hw, PULSES_PER_REV, 0.3f);
  TEST_ASSERT_TRUE(enc.setMode(EncoderMode::X1));
  TEST_ASSERT_TRUE(enc.setMode(EncoderMode::X2));
  TEST_ASSERT_TRUE(enc.setMode(EncoderMode::X2D));
  TEST_ASSERT_FALSE(enc.setMode(EncoderMode::X4));   // no interrupts on channel B
  TEST_ASSERT_EQUAL(EncoderMode::X2D, enc.mode());   // a refused mode changes nothing
  hw.has_b = false;
  TEST_ASSERT_FALSE(enc.setMode(EncoderMode::X2D));  // x2d needs channel B
}

// analogWrite() takes 0..255. The control code already produces 8-bit duty, so the
// Mega needs no conversion: this pins that down for every PWM the firmware can ask for.
void test_pwm_duty_fits_8_bits() {
  static_assert(PWM_RESOLUTION_BITS == 8, "the Mega's analogWrite() is 8 bits");
  TEST_ASSERT_TRUE(PWM_MAX_ABSOLUTE <= 255);
  for (int pwm = -PWM_MAX_ABSOLUTE; pwm <= PWM_MAX_ABSOLUTE; ++pwm) {
    const BridgeLevels n = tb6612Levels(pwm, StopMode::Coast, false);
    TEST_ASSERT_TRUE(n.duty <= 255);
    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(pwm < 0 ? -pwm : pwm), n.duty);
  }
}

// The Mega formats a row into a 288-byte buffer (telemetria_avr.cpp). The longest
// row the firmware can print has to fit with room to spare.
void test_csv_rows_fit_the_mega_buffer() {
  constexpr size_t MEGA_ROW_BUFFER = 288;
  char buf[MEGA_ROW_BUFFER];

  WheelTelemetry w{};
  w.target = -99.999f;
  w.measured = -99.9999f;
  w.p = -99999.99f;
  w.i = -99999.99f;
  w.d = -99999.99f;
  w.pwm = -255;
  w.pulses = -2000000000;
  w.flags = 255;

  SingleRow s{};
  s.t_ms = 4294967295u;
  s.mode = "secuencia";
  s.r = w;
  s.vbat = 12.34f;
  const size_t n_single = telemetry::formatSingle(s, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n_single > 20 && n_single < MEGA_ROW_BUFFER - 40);
  TEST_ASSERT_EQUAL_CHAR('\n', buf[n_single - 1]);

  OmniRow o{};
  o.t_ms = 4294967295u;
  o.mode = "secuencia";
  o.step = 255;
  for (int k = 0; k < 3; ++k) {
    o.ref[k] = -999.999f;
    o.measured_vel[k] = -999.9999f;
    o.r[k] = w;
  }
  o.factor = 1.0f;
  o.vbat = 12.34f;
  const size_t n_omni = telemetry::formatOmni(o, buf, sizeof(buf));
  // Not truncated (a truncated row returns buffer size - 1) and a good margin left.
  TEST_ASSERT_TRUE(n_omni < MEGA_ROW_BUFFER - 20);
  TEST_ASSERT_EQUAL_CHAR('\n', buf[n_omni - 1]);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_edge_delta_x1_counts_only_rising);
  RUN_TEST(test_edge_delta_x2_counts_both_edges_unsigned);
  RUN_TEST(test_edge_delta_x2d_signed_by_b);
  RUN_TEST(test_edge_delta_x4_does_not_exist_here);
  RUN_TEST(test_one_turn_counts_per_mode);
  RUN_TEST(test_x2d_factor_and_rps);
  RUN_TEST(test_encoder_x2d_takes_its_sign_from_the_count);
  RUN_TEST(test_mega_encoder_modes_available);
  RUN_TEST(test_pwm_duty_fits_8_bits);
  RUN_TEST(test_csv_rows_fit_the_mega_buffer);
  return UNITY_END();
}

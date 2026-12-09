// test_cinematica/test_main.cpp
// Unit tests for the omni kinematics (lib/control/cinematica.*):
//   pio test -e native -f test_cinematica
//
// The reference numbers in casos_robot_py.h come from running robot.py itself
// (tools/verificar_cinematica.py --generar-header). If robot.py changes, I
// regenerate that file and these tests tell me whether the firmware still agrees.

#include <unity.h>

#include <cmath>
#include <cstdio>

#include "../../src/config.h"
#include "casos_robot_py.h"
#include "control/cinematica.h"

using namespace control;
namespace ref = robot_py_cases;

namespace {

// float32 here, float64 in robot.py: ~7 significant digits.
float tol(float expected) { return 2e-5f + 2e-5f * std::fabs(expected); }

Kinematics kin;
float max_rad_s = 0.0f;

void build(Kinematics& c, float a0, float a1, float a2) {
  OmniGeometry g{};
  g.radius_m = WHEEL_RADIUS_M;
  g.center_dist_m = CENTER_DIST_M;
  g.angles_deg[0] = a0;
  g.angles_deg[1] = a1;
  g.angles_deg[2] = a2;
  c.configure(g);
}

}  // namespace

void setUp() {
  build(kin, WHEEL_ANGLES_DEG[0], WHEEL_ANGLES_DEG[1], WHEEL_ANGLES_DEG[2]);
  max_rad_s = rpmToRadS(ROBOT_PY_MAX_RPM);
}
void tearDown() {}

// The constants in config.h are robot.py's.
void test_constants_match_robot_py() {
  TEST_ASSERT_FLOAT_WITHIN(1e-7f, ref::WHEEL_RADIUS, WHEEL_RADIUS_M);
  TEST_ASSERT_FLOAT_WITHIN(1e-7f, ref::CENTRAL_DIST_WHEEL, CENTER_DIST_M);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, ref::MAX_RPM, ROBOT_PY_MAX_RPM);
  TEST_ASSERT_FLOAT_WITHIN(tol(ref::MAX_W_WHEEL), ref::MAX_W_WHEEL, max_rad_s);
  for (int i = 0; i < 3; ++i) {
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, ref::ANGLES_OMNI[i], WHEEL_ANGLES_DEG[i]);
  }
}

// Inverse kinematics + saturate, case by case, against robot.omni_wheels().
void test_saturated_inverse_matches_robot_py() {
  char msg[96];
  for (int k = 0; k < ref::NUM_CASES; ++k) {
    const ref::Case& c = ref::CASES[k];
    float factor = 0.0f;
    const WheelVels r = kin.inverseSaturated(RobotVel{c.vx, c.vy, c.w}, max_rad_s, &factor);
    for (int i = 0; i < 3; ++i) {
      snprintf(msg, sizeof(msg), "caso %d (vx=%g vy=%g w=%g) rueda %d", k + 1,
               static_cast<double>(c.vx), static_cast<double>(c.vy), static_cast<double>(c.w), i);
      TEST_ASSERT_FLOAT_WITHIN_MESSAGE(tol(c.saturated[i]), c.saturated[i], r.w[i], msg);
    }
    snprintf(msg, sizeof(msg), "caso %d factor", k + 1);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(tol(c.factor), c.factor, factor, msg);
  }
}

// Without saturation, against the same formula.
void test_unsaturated_inverse_matches_robot_py() {
  for (int k = 0; k < ref::NUM_CASES; ++k) {
    const ref::Case& c = ref::CASES[k];
    const WheelVels r = kin.inverse(RobotVel{c.vx, c.vy, c.w});
    for (int i = 0; i < 3; ++i) {
      TEST_ASSERT_FLOAT_WITHIN(tol(c.unsaturated[i]), c.unsaturated[i], r.w[i]);
    }
  }
}

// Forward kinematics undoes the inverse: forward(inverse(v)) = v.
void test_forward_undoes_inverse() {
  for (int k = 0; k < ref::NUM_CASES; ++k) {
    const ref::Case& c = ref::CASES[k];
    const RobotVel v = kin.forward(kin.inverse(RobotVel{c.vx, c.vy, c.w}));
    TEST_ASSERT_FLOAT_WITHIN(5e-5f + 5e-5f * std::fabs(c.vx), c.vx, v.vx);
    TEST_ASSERT_FLOAT_WITHIN(5e-5f + 5e-5f * std::fabs(c.vy), c.vy, v.vy);
    TEST_ASSERT_FLOAT_WITHIN(5e-4f + 5e-5f * std::fabs(c.w), c.w, v.w);
  }
}

// After saturating, the robot goes in the same direction, only slower:
// forward(saturated) = factor * (vx, vy, w).
void test_forward_of_saturated_is_v_times_factor() {
  for (int k = 0; k < ref::NUM_CASES; ++k) {
    const ref::Case& c = ref::CASES[k];
    float factor = 0.0f;
    const RobotVel v = kin.forward(kin.inverseSaturated(RobotVel{c.vx, c.vy, c.w}, max_rad_s, &factor));
    TEST_ASSERT_FLOAT_WITHIN(5e-5f + 5e-5f * std::fabs(c.vx), c.vx * factor, v.vx);
    TEST_ASSERT_FLOAT_WITHIN(5e-5f + 5e-5f * std::fabs(c.vy), c.vy * factor, v.vy);
    TEST_ASSERT_FLOAT_WITHIN(5e-4f + 5e-5f * std::fabs(c.w), c.w * factor, v.w);
  }
}

// With wheels at 90, 180, 270 the determinant of the 3x3 matrix is 2L.
void test_determinant_is_2L() {
  TEST_ASSERT_TRUE(kin.invertible());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.0f * CENTER_DIST_M, kin.determinant());
}

// T layout: going straight ahead the back wheel (1) doesn't turn; going sideways
// only the back wheel turns.
void test_layout_T() {
  const WheelVels fwd = kin.inverse(RobotVel{0.3f, 0.0f, 0.0f});
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, fwd.w[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -fwd.w[0], fwd.w[2]);   // left and right opposite
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.3f / WHEEL_RADIUS_M, fwd.w[0]);

  const WheelVels sideways = kin.inverse(RobotVel{0.0f, 0.3f, 0.0f});
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, sideways.w[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, sideways.w[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.3f / WHEEL_RADIUS_M, sideways.w[1]);

  // Spinning in place: the three wheels equal, L*w/R.
  const WheelVels spin = kin.inverse(RobotVel{0.0f, 0.0f, 6.0f});
  for (int i = 0; i < 3; ++i) {
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, CENTER_DIST_M * 6.0f / WHEEL_RADIUS_M, spin.w[i]);
  }
}

// saturate() scales every wheel by the same factor, so the ratios stay the same,
// and the busiest wheel ends exactly at the limit.
void test_saturation_keeps_proportions() {
  const WheelVels raw{{-50.0f, 20.0f, 100.0f}};
  float factor = 0.0f;
  const WheelVels s = saturate(raw, 40.0f, &factor);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.4f, factor);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 40.0f, s.w[2]);
  for (int i = 0; i < 3; ++i) {
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, raw.w[i] * 0.4f, s.w[i]);
  }
}

// Below the limit nothing changes and the factor is 1. A negative wheel counts by |w|.
void test_saturation_leaves_it_alone_if_it_fits() {
  const WheelVels r{{-46.0f, 10.0f, 3.0f}};
  float factor = 0.0f;
  const WheelVels s = saturate(r, 46.0767f, &factor);
  TEST_ASSERT_EQUAL_FLOAT(1.0f, factor);
  for (int i = 0; i < 3; ++i) TEST_ASSERT_EQUAL_FLOAT(r.w[i], s.w[i]);

  saturate(WheelVels{{-60.0f, 0.0f, 0.0f}}, 30.0f, &factor);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, factor);
}

// global_to_local against robot.py.
void test_global_to_local_matches_robot_py() {
  for (int k = 0; k < ref::NUM_GLOBALS; ++k) {
    const ref::GlobalCase& c = ref::GLOBALS[k];
    const RobotVel v = globalToLocal(c.vx_g, c.vy_g, 1.5f, c.theta_deg);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, c.vx, v.vx);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, c.vy, v.vy);
    TEST_ASSERT_EQUAL_FLOAT(1.5f, v.w);   // the spin is the same in both frames
  }
}

// rad/s ↔ RPS ↔ RPM.
void test_conversions() {
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, radSToRps(2.0f * PI_F));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f * PI_F, rpsToRadS(1.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 46.0767f, rpmToRadS(440.0f));
  // 440 RPM = 7.333 RPS: the top wheel target robot.py can ask for.
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 440.0f / 60.0f, radSToRps(rpmToRadS(440.0f)));
  // 11.5385 rad/s (0.3 m/s straight ahead) = 1.836 RPS
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.8364f, radSToRps(0.3f / WHEEL_RADIUS_M));
}

// Top speeds with MAX_RPM = 440 (rim speed 46.08 * 0.026 = 1.198 m/s):
//   straight ahead and sideways 1.198 m/s, diagonal 1.198 * sqrt(2) = 1.694 m/s,
//   spinning 1.198 / 0.03875 = 30.92 rad/s.
void test_max_speeds() {
  const float rim = max_rad_s * WHEEL_RADIUS_M;
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.198f, rim);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, rim, kin.vMaxDirection(0.0f, max_rad_s));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, rim, kin.vMaxDirection(90.0f, max_rad_s));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, rim * std::sqrt(2.0f), kin.vMaxDirection(45.0f, max_rad_s));
  TEST_ASSERT_FLOAT_WITHIN(1e-2f, 30.92f, kin.wMax(max_rad_s));
}

// Angles that put two wheels on the same line can't be inverted: configure() says no
// and the forward kinematics answers 0 instead of garbage.
void test_singular_angles_rejected() {
  Kinematics bad;
  build(bad, 90.0f, 90.0f, 270.0f);
  TEST_ASSERT_FALSE(bad.invertible());
  const RobotVel v = bad.forward(WheelVels{{1.0f, 2.0f, 3.0f}});
  TEST_ASSERT_EQUAL_FLOAT(0.0f, v.vx);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, v.vy);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, v.w);
}

// If the CAD ends up with the classic 120° layout, the same code still works.
void test_layout_120_also_works() {
  Kinematics c;
  build(c, 60.0f, 180.0f, 300.0f);
  TEST_ASSERT_TRUE(c.invertible());
  const RobotVel v{0.2f, -0.1f, 3.0f};
  const RobotVel d = c.forward(c.inverse(v));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, v.vx, d.vx);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, v.vy, d.vy);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, v.w, d.w);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_constants_match_robot_py);
  RUN_TEST(test_saturated_inverse_matches_robot_py);
  RUN_TEST(test_unsaturated_inverse_matches_robot_py);
  RUN_TEST(test_forward_undoes_inverse);
  RUN_TEST(test_forward_of_saturated_is_v_times_factor);
  RUN_TEST(test_determinant_is_2L);
  RUN_TEST(test_layout_T);
  RUN_TEST(test_saturation_keeps_proportions);
  RUN_TEST(test_saturation_leaves_it_alone_if_it_fits);
  RUN_TEST(test_global_to_local_matches_robot_py);
  RUN_TEST(test_conversions);
  RUN_TEST(test_max_speeds);
  RUN_TEST(test_singular_angles_rejected);
  RUN_TEST(test_layout_120_also_works);
  return UNITY_END();
}

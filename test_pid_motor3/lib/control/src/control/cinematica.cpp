// cinematica.cpp

#include "control/cinematica.h"

#include <cmath>
#include <cstdio>

namespace control {

namespace {
float toRadians(float deg) { return deg * PI_F / 180.0f; }
}  // namespace

WheelVels saturate(const WheelVels& r, float max_rad_s, float* factor) {
  // robot.py: maximum = max(abs(w) for w in wheels)
  float maximum = 0.0f;
  for (float w : r.w) {
    const float a = std::fabs(w);
    if (a > maximum) maximum = a;
  }
  WheelVels out = r;
  float f = 1.0f;
  if (maximum > max_rad_s) {
    f = max_rad_s / maximum;
    for (float& w : out.w) w *= f;
  }
  if (factor) *factor = f;
  return out;
}

RobotVel globalToLocal(float vx_g, float vy_g, float w, float theta_deg) {
  const float t = toRadians(theta_deg);
  RobotVel v;
  v.vx = vx_g * std::cos(t) + vy_g * std::sin(t);
  v.vy = -vx_g * std::sin(t) + vy_g * std::cos(t);
  v.w = w;   // the spin is the same in both frames
  return v;
}

bool Kinematics::configure(const OmniGeometry& g) {
  g_ = g;
  for (int i = 0; i < 3; ++i) {
    const float a = toRadians(g.angles_deg[i]);
    s_[i] = std::sin(a);
    c_[i] = std::cos(a);
    // Row i: rim speed = -sin(a)*vx + cos(a)*vy + L*w
    a_[i][0] = -s_[i];
    a_[i][1] = c_[i];
    a_[i][2] = g.center_dist_m;
  }

  // 3x3 determinant and inverse by cofactors (adjugate / det).
  const float (&m)[3][3] = a_;
  det_ = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
         m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
         m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);

  ok_ = std::fabs(det_) > 1e-6f && g.radius_m > 0.0f;
  if (!ok_) return false;

  const float k = 1.0f / det_;
  inv_[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * k;
  inv_[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * k;
  inv_[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * k;
  inv_[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * k;
  inv_[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * k;
  inv_[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * k;
  inv_[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * k;
  inv_[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * k;
  inv_[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * k;
  return true;
}

WheelVels Kinematics::inverse(const RobotVel& v) const {
  WheelVels r{};
  for (int i = 0; i < 3; ++i) {
    // Same expression and order as robot.py: L*w - vx*sin(a) + vy*cos(a)
    const float v_wheel = g_.center_dist_m * v.w - v.vx * s_[i] + v.vy * c_[i];
    r.w[i] = v_wheel / g_.radius_m;
  }
  return r;
}

WheelVels Kinematics::inverseSaturated(const RobotVel& v, float max_rad_s, float* factor) const {
  return saturate(inverse(v), max_rad_s, factor);
}

RobotVel Kinematics::forward(const WheelVels& r) const {
  RobotVel v{0.0f, 0.0f, 0.0f};
  if (!ok_) return v;
  float rim[3];
  for (int i = 0; i < 3; ++i) rim[i] = r.w[i] * g_.radius_m;   // rad/s → m/s at the rim
  v.vx = inv_[0][0] * rim[0] + inv_[0][1] * rim[1] + inv_[0][2] * rim[2];
  v.vy = inv_[1][0] * rim[0] + inv_[1][1] * rim[1] + inv_[1][2] * rim[2];
  v.w  = inv_[2][0] * rim[0] + inv_[2][1] * rim[1] + inv_[2][2] * rim[2];
  return v;
}

float Kinematics::vMaxDirection(float angle_deg, float max_rad_s) const {
  const float t = toRadians(angle_deg);
  const float ux = std::cos(t), uy = std::sin(t);
  // For a speed of 1 m/s in that direction, how fast does the busiest wheel spin?
  float worst = 0.0f;
  for (int i = 0; i < 3; ++i) {
    const float coef = std::fabs(a_[i][0] * ux + a_[i][1] * uy) / g_.radius_m;
    if (coef > worst) worst = coef;
  }
  return (worst > 0.0f) ? max_rad_s / worst : 0.0f;
}

float Kinematics::wMax(float max_rad_s) const {
  // Spinning in place every wheel goes at L*w/R.
  return (g_.center_dist_m > 0.0f) ? max_rad_s * g_.radius_m / g_.center_dist_m : 0.0f;
}

int formatKin(char* buf, size_t n, const Kinematics& c, const RobotVel& v, float max_rad_s) {
  float factor = 1.0f;
  const WheelVels r = c.inverseSaturated(v, max_rad_s, &factor);
  const RobotVel d = c.forward(r);
  return std::snprintf(
      buf, n,
      "# CINE vx=%.6f vy=%.6f w=%.6f w0=%.6f w1=%.6f w2=%.6f factor=%.6f "
      "rps0=%.5f rps1=%.5f rps2=%.5f dvx=%.6f dvy=%.6f dw=%.6f max_rad_s=%.5f\n",
      static_cast<double>(v.vx), static_cast<double>(v.vy), static_cast<double>(v.w),
      static_cast<double>(r.w[0]), static_cast<double>(r.w[1]), static_cast<double>(r.w[2]),
      static_cast<double>(factor),
      static_cast<double>(radSToRps(r.w[0])), static_cast<double>(radSToRps(r.w[1])),
      static_cast<double>(radSToRps(r.w[2])),
      static_cast<double>(d.vx), static_cast<double>(d.vy), static_cast<double>(d.w),
      static_cast<double>(max_rad_s));
}

int formatKinInfo(char* buf, size_t n, const Kinematics& c, float max_rad_s) {
  const OmniGeometry& g = c.geometry();
  return std::snprintf(
      buf, n,
      "# CINE_INFO R=%.5f L=%.5f angulos=%.1f/%.1f/%.1f det=%.6f invertible=%d "
      "max_rad_s=%.4f vmax_frente=%.4f vmax_lado=%.4f vmax_diagonal=%.4f wmax=%.4f\n",
      static_cast<double>(g.radius_m), static_cast<double>(g.center_dist_m),
      static_cast<double>(g.angles_deg[0]), static_cast<double>(g.angles_deg[1]),
      static_cast<double>(g.angles_deg[2]), static_cast<double>(c.determinant()),
      c.invertible() ? 1 : 0, static_cast<double>(max_rad_s),
      static_cast<double>(c.vMaxDirection(0.0f, max_rad_s)),
      static_cast<double>(c.vMaxDirection(90.0f, max_rad_s)),
      static_cast<double>(c.vMaxDirection(45.0f, max_rad_s)),
      static_cast<double>(c.wMax(max_rad_s)));
}

}  // namespace control

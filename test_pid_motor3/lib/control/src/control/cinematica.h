// cinematica.h
// Kinematics of the omnidirectional robot, copied from robot.py (omni_wheels,
// saturate, global_to_local) and extended with the forward kinematics.
//
// Conventions (the same as robot.py):
//   * vx, vy in the ROBOT frame: x = the robot's front, y = its left. m/s.
//   * w (omega) positive = counterclockwise, rad/s.
//   * Wheel i sits at angle a_i measured from the front (ANGLES_OMNI).
//   * Wheel speed positive = it pushes the robot counterclockwise around its center.
//
// Inverse (robot → wheels), exactly as robot.py:
//   v_wheel_i = L*w - vx*sin(a_i) + vy*cos(a_i)      [m/s, rim speed]
//   w_wheel_i = v_wheel_i / R                         [rad/s]
// Forward (wheels → robot): I write the inverse as a 3x3 matrix A and invert it.
// With a = 90, 180, 270 the determinant is 2L: the matrix is invertible.
// CINEMATICA.md explains where all this comes from.

#pragma once
#include <cstddef>
#include <cstdint>

namespace control {

constexpr float PI_F = 3.14159265358979f;

struct RobotVel {
  float vx;   // m/s
  float vy;   // m/s
  float w;    // rad/s
};

struct WheelVels {
  float w[3];   // rad/s, one per wheel, in ANGLES_OMNI order
};

struct OmniGeometry {
  float radius_m;          // WHEEL_RADIUS
  float center_dist_m;    // CENTRAL_DIST_WHEEL
  float angles_deg[3];   // ANGLES_OMNI
};

// What the PID uses: rotations per second. rad/s / (2*pi).
inline float radSToRps(float w_rad_s) { return w_rad_s / (2.0f * PI_F); }
inline float rpsToRadS(float rps) { return rps * 2.0f * PI_F; }
inline float rpmToRadS(float rpm) { return rpm * 2.0f * PI_F / 60.0f; }

// robot.py saturate(): if a wheel needs more than max_rad_s, scale ALL of them
// by the same factor. That keeps the direction of motion (the robot just goes slower).
// If factor isn't null, it gets the factor used (1 = no scaling).
WheelVels saturate(const WheelVels& r, float max_rad_s, float* factor = nullptr);

// robot.py global_to_local(): rotate a velocity from the FIELD frame to the ROBOT frame.
RobotVel globalToLocal(float vx_g, float vy_g, float w, float theta_deg);

class Kinematics {
 public:
  // Precomputes sines, cosines and the inverse matrix. false if it isn't invertible.
  bool configure(const OmniGeometry& g);

  WheelVels inverse(const RobotVel& v) const;   // no saturation
  // = robot.py omni_wheels(): inverse + saturate.
  WheelVels inverseSaturated(const RobotVel& v, float max_rad_s, float* factor = nullptr) const;
  RobotVel forward(const WheelVels& r) const;   // wheels (rad/s) → robot

  float determinant() const { return det_; }
  bool invertible() const { return ok_; }
  const OmniGeometry& geometry() const { return g_; }

  // Top speed in a direction (degrees from the front, w = 0) and top spin,
  // when no wheel may go above max_rad_s.
  float vMaxDirection(float angle_deg, float max_rad_s) const;
  float wMax(float max_rad_s) const;

 private:
  OmniGeometry g_{};
  float s_[3]{}, c_[3]{};
  float a_[3][3]{};     // rim speed of each wheel = a_ * [vx, vy, w]
  float inv_[3][3]{};   // inverse of a_
  float det_ = 0.0f;
  bool ok_ = false;
};

// The line the "cine" command prints. It's here (and not in src/) so the
// computer-side check (tools/verificar_cinematica.py) runs the very same code.
int formatKin(char* buf, size_t n, const Kinematics& c, const RobotVel& v, float max_rad_s);
int formatKinInfo(char* buf, size_t n, const Kinematics& c, float max_rad_s);

}  // namespace control

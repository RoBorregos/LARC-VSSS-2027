// cine_cli.cpp
// A tiny computer-side program that runs the firmware's kinematics
// (lib/control/cinematica.cpp) with the firmware's constants (src/config.h).
// tools/verificar_cinematica.py compiles it with the computer's C++ compiler and
// compares what it prints against robot.py. It reads "vx vy w" lines from stdin
// and answers with the same "# CINE ..." line the "cine" command prints on the board.

#include <cstdio>

#include "config.h"
#include "control/cinematica.h"

int main() {
  control::OmniGeometry g{};
  g.radius_m = WHEEL_RADIUS_M;
  g.center_dist_m = CENTER_DIST_M;
  for (int i = 0; i < NUM_WHEELS; ++i) g.angles_deg[i] = WHEEL_ANGLES_DEG[i];

  control::Kinematics kin;
  const bool ok = kin.configure(g);
  const float max_rad_s = control::rpmToRadS(ROBOT_PY_MAX_RPM);

  char buf[512];
  control::formatKinInfo(buf, sizeof(buf), kin, max_rad_s);
  std::fputs(buf, stdout);
  if (!ok) return 2;

  float vx, vy, w;
  while (std::scanf("%f %f %f", &vx, &vy, &w) == 3) {
    control::formatKin(buf, sizeof(buf), kin, control::RobotVel{vx, vy, w}, max_rad_s);
    std::fputs(buf, stdout);
  }
  return 0;
}

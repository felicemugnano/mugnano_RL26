#include <cstdio>
#include "GaitScheduler.hpp"

static const char * name(SegKind k) {
  switch (k) {
    case SegKind::Stand: return "Stand";
    case SegKind::Shift: return "Shift";
    case SegKind::Swing: return "Swing";
    case SegKind::Land: return "Land ";
    case SegKind::Final: return "Final";
  }
  return "?";
}

int main(int argc, char ** argv)
{
  const int scenario = (argc > 1) ? std::atoi(argv[1]) : 0;
  GaitScheduler g;
  Footstep L, R;
  L.foot = 0; L.p = Eigen::Vector3d(0, 0.1, 0.035);
  R.foot = 1; R.p = Eigen::Vector3d(0, -0.1, 0.035);
  g.reset(0.0, L, R);

  SegKind last = SegKind::Final;
  double last_t0 = -1;
  const double dt = 0.001;
  for (double t = 0; t < 12.0; t += dt) {
    VelocityCommand cmd;
    if (scenario == 0) {          // avanti 0.15 fino a t=5, poi fermo
      if (t >= 0.5 && t < 5.0) {cmd.vx = 0.15;}
    } else if (scenario == 1) {   // curva a sinistra
      if (t >= 0.5 && t < 6.0) {cmd.vx = 0.1; cmd.wz = 0.2;}
    } else if (scenario == 2) {   // avanti poi laterale poi indietro
      if (t >= 0.5 && t < 3.0) {cmd.vx = 0.2;}
      else if (t >= 3.0 && t < 5.0) {cmd.vy = 0.08;}
      else if (t >= 5.0 && t < 7.0) {cmd.vx = -0.1;}
    }
    g.update(t, cmd);
    const GaitSeg & s = g.current();
    if (s.t0 != last_t0) {
      last_t0 = s.t0;
      if (s.kind == SegKind::Swing) {
        std::printf("t=%6.3f %s foot=%d%s  from (%.3f,%.3f) -> to (%.3f,%.3f) yaw %.3f\n",
          s.t0, name(s.kind), s.swing, s.closing ? " [chiusura]" : "",
          s.from.x(), s.from.y(), s.to.x(), s.to.y(), s.yaw_to);
      } else {
        std::printf("t=%6.3f %s (%.2f s)\n", s.t0, name(s.kind), s.t1 - s.t0);
      }
    }
  }
  return 0;
}

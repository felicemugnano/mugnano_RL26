#pragma once

// Tipi condivisi tra scheduler dei passi, pattern, MPC e WalkManager.

#include <Eigen/Dense>

// Un appoggio: quale piede, dove (caviglia a terra) e con che orientazione.
struct Footstep
{
  int foot = 1;                                   // 0 = sinistro, 1 = destro
  Eigen::Vector3d p = Eigen::Vector3d::Zero();    // posizione della caviglia [m]
  double yaw = 0.0;                               // [rad]
};

// Riferimento di un piede in un istante.
struct WalkFootRef
{
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  Eigen::Vector3d a = Eigen::Vector3d::Zero();
  bool contact = true;
  double load = 1.0;       // 0..1: quota massima di carico ammessa
  double phase = 0.0;      // frazione del volo completata (0..1)
  double yaw = 0.0;        // orientamento del piede nel mondo [rad]
};

// Velocita' richiesta, nel sistema di riferimento del robot.
struct VelocityCommand
{
  double vx = 0.0;         // avanti [m/s]
  double vy = 0.0;         // a sinistra [m/s]
  double wz = 0.0;         // rotazione antioraria [rad/s]
};
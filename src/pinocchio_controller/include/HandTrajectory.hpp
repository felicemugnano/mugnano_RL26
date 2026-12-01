#pragma once

#include <Eigen/Dense>
#include <pinocchio/spatial/explog.hpp>
#include <pinocchio/spatial/se3.hpp>

// Un campione della traiettoria della mano
struct HandSample
{
  pinocchio::SE3 pose;                                  // posa di riferimento (mondo)
  Eigen::Vector3d vel = Eigen::Vector3d::Zero();        // velocita' lineare di riferimento
  Eigen::Vector3d acc = Eigen::Vector3d::Zero();        // accelerazione lineare di riferimento
};

// Traiettoria minimum-jerk da 'from' a 'to' in 'duration' secondi.
// t_rel = tempo trascorso dall'inizio del movimento [s].
// Posizione: interpolazione lineare pesata da s(t).
// Orientamento: R(s) = R_from * exp(s * log(R_from^T * R_to)), cioe' rotazione a velocita'
// angolare costante in direzione, modulata da s(t).
// Prima dell'inizio restituisce 'from', dopo la fine restituisce 'to' con velocita' nulla.
inline HandSample minJerkHand(
  const pinocchio::SE3 & from, const pinocchio::SE3 & to, double t_rel, double duration)
{
  HandSample out;

  double tau = 1.0;
  if (duration > 1e-6) {
    tau = t_rel / duration;
  }
  if (tau < 0.0) {
    tau = 0.0;
  }
  if (tau > 1.0) {
    tau = 1.0;
  }

  const double tau2 = tau * tau;
  const double tau3 = tau2 * tau;
  const double tau4 = tau3 * tau;
  const double tau5 = tau4 * tau;

  // s(tau): 0 -> 1 con velocita' e accelerazione nulle agli estremi
  const double s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5;
  double ds = 0.0;
  double dds = 0.0;
  if (tau > 0.0 && tau < 1.0) {
    ds = (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / duration;
    dds = (60.0 * tau - 180.0 * tau2 + 120.0 * tau3) / (duration * duration);
  }

  // posizione
  const Eigen::Vector3d dp = to.translation() - from.translation();
  out.pose.translation() = from.translation() + s * dp;
  out.vel = ds * dp;
  out.acc = dds * dp;

  // orientamento
  const Eigen::Vector3d w = pinocchio::log3(from.rotation().transpose() * to.rotation());
  out.pose.rotation() = from.rotation() * pinocchio::exp3(s * w);

  return out;
}
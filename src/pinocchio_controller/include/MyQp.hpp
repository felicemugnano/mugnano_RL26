#pragma once

#include <vector>
#include <Eigen/Dense>
#include <pinocchio/spatial/se3.hpp>

#include "pinocchio_modello_robot.hpp"

// Pesi, guadagni e geometria dei contatti
struct QpParams
{
  // pesi del costo
  double w_posture = 1.0;
  double w_com = 100.0;
  double w_rot = 50.0;
  double w_force = 1e-3;
  double reg = 1e-6;

  // guadagni PD (producono accelerazioni desiderate)
  double Kp_com = 100.0, Kd_com = 20.0;
  double Kp_rot = 100.0, Kd_rot = 20.0;
  double Kp_contact = 100.0, Kd_contact = 20.0;   // Baumgarte sui piedi fermi

  // contatto
  double mu = 0.5;
  double fmin = 10.0;                // [N]
  // Piede nel frame della caviglia (ankle_roll_link). DA VERIFICARE sulla geometria del G1.
  double x_min = -0.05, x_max = 0.12;
  double y_min = -0.04, y_max = 0.04;
  double sole_d = 0.03;              // altezza dell'origine del frame sopra la suola [m]
  int debug_mask = 0; 
};

// Riferimenti per un singolo passo di controllo
struct QpTargets
{
  Eigen::VectorXd ddq_posture;       // size na, ordine Pinocchio (indice v - 6)

  Eigen::Vector3d com_ref = Eigen::Vector3d::Zero();
  Eigen::Vector3d vcom_ref = Eigen::Vector3d::Zero();
  Eigen::Vector3d acom_ref = Eigen::Vector3d::Zero();

  Eigen::Matrix3d R_base_ref = Eigen::Matrix3d::Identity();   // orientamento tronco, mondo

  std::vector<pinocchio::SE3> foot_ref;   // posa di riferimento di ogni piede (stesso ordine di feet)

  Eigen::VectorXd tau_min, tau_max;  // size na, ordine Pinocchio
};

class MyQp
{
public:
  QpParams params;

  bool solve(
    pinocchio_controller::RobotModel & robot,
    const std::vector<pinocchio::FrameIndex> & feet,
    const QpTargets & T,
    Eigen::VectorXd & tau_output,    // size na, ordine Pinocchio
    Eigen::VectorXd & forza_out);    // size 6*nc, wrench in LOCAL_WORLD_ALIGNED
};
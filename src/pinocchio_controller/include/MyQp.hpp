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
  double w_swing = 200.0;            // task del piede in volo
  double w_hand = 50.0;             // task delle mani
  double w_hand_rot = 5.0;           // orientamento della mano: 10 volte piu' debole della posizione
  
  double w_force = 1e-3;
  double reg = 1e-6;

  // guadagni PD (producono accelerazioni desiderate)
  double Kp_com = 40.0, Kd_com = 12.6;
  double Kp_rot = 40.0, Kd_rot = 12.6;
  double Kp_contact = 100.0, Kd_contact = 20.0;   // Baumgarte sui piedi a terra
  double Kp_swing = 300.0, Kd_swing = 35.0;       // inseguimento del piede in volo
  double Kp_hand = 100.0, Kd_hand = 20.0;         // inseguimento delle mani (smorzamento critico)
  double Kp_hand_rot = 400.0;
  double Kd_hand_rot = 40.0;  
  double a_c_max = 50.0;             // limite alla correzione sui piedi a terra [m/s^2, rad/s^2]

  // contatto
  double mu = 0.5;
  double yaw_arm = 0.03; 
  double fmin = 10.0;                // [N]
  double fz_cap = 600.0;             // [N] tetto di fz a carico pieno (rampa in doppio appoggio)
  // Piede nel frame della caviglia (ankle_roll_link). DA VERIFICARE sulla geometria del G1.
  double x_min = -0.04, x_max = 0.11;
  double y_min = -0.025, y_max = 0.025;
  double sole_d = 0.035;             // altezza dell'origine del frame sopra la suola [m]
  double a_hand_max = 10.0;          // limite all'accelerazione chiesta alla mano [m/s^2, rad/s^2]
  double a_hand_max_rot = 120.0;          
  int max_iter = 200;
  int debug_mask = 0;                // DEBUG: bit 1=fmin, 2=attrito, 4=CoP, 8=yaw, 16=limiti coppia
};

// Riferimenti per un singolo passo di controllo
struct QpTargets
{
  Eigen::VectorXd ddq_posture;       // size na, ordine Pinocchio (indice v - 6)
  Eigen::VectorXd w_posture;         // opzionale, size na: peso per giunto (vuoto = QpParams::w_posture)

  Eigen::Vector3d com_ref = Eigen::Vector3d::Zero();
  Eigen::Vector3d vcom_ref = Eigen::Vector3d::Zero();
  Eigen::Vector3d acom_ref = Eigen::Vector3d::Zero();

  Eigen::Matrix3d R_base_ref = Eigen::Matrix3d::Identity();   // orientamento tronco, mondo

  // Per ogni piede (stesso ordine di feet):
  std::vector<pinocchio::SE3> foot_ref;      // posa di riferimento (a terra o in volo)
  std::vector<bool> contact;                 // vuoto = tutti a terra
  std::vector<double> load;                  // 0..1, vuoto = 1 (tetto di fz in doppio appoggio)
  std::vector<Eigen::Vector3d> foot_vel;     // velocita' lineare di riferimento (piede in volo)
  std::vector<Eigen::Vector3d> foot_acc;     // accelerazione lineare di riferimento (piede in volo)

  // Per ogni mano (stesso ordine di hands). Tutti vuoti = nessun task delle mani.
  std::vector<pinocchio::SE3> hand_ref;      // posa di riferimento nel mondo
  std::vector<bool> hand_active;             // false = la mano segue solo la postura
  std::vector<Eigen::Vector3d> hand_vel;     // opzionale: velocita' lineare di riferimento
  std::vector<Eigen::Vector3d> hand_acc;     // opzionale: accelerazione lineare di riferimento
  Eigen::VectorXd hand_dof_mask; 
  
  Eigen::VectorXd tau_min, tau_max;  // size na, ordine Pinocchio
};

class MyQp
{
public:
  QpParams params;

  bool solve(
    pinocchio_controller::RobotModel & robot,
    const std::vector<pinocchio::FrameIndex> & feet,
    const std::vector<pinocchio::FrameIndex> & hands,
    const QpTargets & T,
    Eigen::VectorXd & tau_output,    // size na, ordine Pinocchio
    Eigen::VectorXd & forza_out);    // size 6*feet.size(), LOCAL_WORLD_ALIGNED (zero per il piede in volo)

  int last_status = -1;              // stato proxsuite dell'ultima chiamata (0 = risolto)
};
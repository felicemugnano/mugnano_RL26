#pragma once

#include <string>
#include <vector>

#include <Eigen/Dense>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace pinocchio_controller
{

struct IKOptions
{
  int max_iter{100};
  double tolerance{1e-4};   // norma dell'errore [m, rad]
  double damping{1e-3};     // lambda del damped least squares
  double step{0.5};         // fattore di passo (0-1)
};

struct IKResult
{
  bool converged{false};
  int iterations{0};
  double error_norm{0.0};
};

class RobotModel
{
public:
  using Matrix6x = pinocchio::Data::Matrix6x;

  // urdf: percorso del file OPPURE stringa XML (is_xml = true, es. robot_description)
  // joint_names: giunti attuati nell'ordine di ros2_control
  bool load(
    const std::string & urdf, bool is_xml, const std::vector<std::string> & joint_names,
    const std::vector<std::string> & frame_names);

  // Stato dal simulatore (base nel mondo, giunti in ordine ros2_control)
  void setState(
    const Eigen::Vector3d & base_pos, const Eigen::Quaterniond & base_quat,
    const Eigen::Vector3d & base_lin_vel_world, const Eigen::Vector3d & base_ang_vel_world,
    const Eigen::VectorXd & q_joints, const Eigen::VectorXd & dq_joints);

  // Calcola M, h, Jacobiani, CoM. Da chiamare dopo setState().
  void update();

  // Quantita' dinamiche
  const Eigen::MatrixXd & M() const {return data_.M;}      // simmetrica piena
  const Eigen::VectorXd & nle() const {return data_.nle;}  // h = Coriolis + gravita'
  const Eigen::Vector3d & comPos() const {return data_.com[0];}
  const Eigen::Vector3d & comVel() const {return data_.vcom[0];}
  double mass() const {return mass_;}
  // Limiti di coppia nell'ordine ros2_control (dall'URDF)
  const Eigen::VectorXd & effortLimits() const {return effort_limit_;}
  Eigen::Matrix3d baseRotation() const{return Eigen::Quaterniond(q_[6], q_[3], q_[4], q_[5]).toRotationMatrix();} 


  pinocchio::FrameIndex frameId(const std::string & name) const;
  const pinocchio::SE3 & framePlacement(pinocchio::FrameIndex id) const {return data_.oMf[id];}
  // Jacobiano 6 x nv in LOCAL_WORLD_ALIGNED (righe 0:3 lineari, 3:6 angolari)
  void frameJacobian(pinocchio::FrameIndex id, Matrix6x & J);
  // J_dot * v, 6 x 1 in LOCAL_WORLD_ALIGNED
  Eigen::Matrix<double, 6, 1> frameJdotV(pinocchio::FrameIndex id);

  // ---- Cinematica diretta / inversa (base ferma, non toccano lo stato di update()) ----
  // Posa del frame rispetto alla base (pelvi) per una configurazione dei giunti
  // (ordine ros2_control). La base e' posta a identita'.
  pinocchio::SE3 forwardKinematics(const Eigen::VectorXd & q_joints, pinocchio::FrameIndex id);

  // Sceglie quali giunti l'IK puo' muovere (es. i 7 del braccio); gli altri restano fermi.
  // Da chiamare in on_configure().
  bool setIKJoints(const std::vector<std::string> & joint_names);

  // IK numerica (damped least squares) del frame `id` verso `target`, espresso nel
  // frame della base. q_joints e' il guess iniziale e contiene la soluzione (ordine
  // ros2_control). Rispetta i limiti di posizione dei giunti.
  IKResult inverseKinematics(
    pinocchio::FrameIndex id, const pinocchio::SE3 & target, Eigen::VectorXd & q_joints,
    const IKOptions & opt = IKOptions());

  // Mappe di ordinamento: tau_pin e' il vettore di nv-6 elementi (ordine Pinocchio, v[6:])
  void tauPinToControl(const Eigen::VectorXd & tau_pin, Eigen::VectorXd & tau_ctrl) const;
  /*Eigen::VectorXd getStandingGravity(const std::vector<pinocchio::FrameIndex> & feet);
  Eigen::VectorXd getCoriolis() const;
  const Eigen::VectorXd & effortLimits() const { return effort_limit_; }*/


    // Jacobiano e J_dot*v nel frame LOCAL del frame (wrench della suola nel suo frame)
  void frameJacobianLocal(pinocchio::FrameIndex id, Matrix6x & J);
  Eigen::Matrix<double, 6, 1> frameJdotVLocal(pinocchio::FrameIndex id);

  // CoM: Jacobiano (3 x nv) e J_dot*v (3)
  Eigen::MatrixXd Jcom() const {return data_.Jcom;}
  Eigen::Vector3d comDriftJdotV() const {return data_.acom[0];}

  // Mappa ros2_control -> indice in v (serve a buildSelection)
  const std::vector<int> & ctrlToV() const {return ctrl_to_v_;}

  int nq() const {return model_.nq;}
  int nv() const {return model_.nv;}
  int nActuated() const {return model_.nv - 6;}
  const Eigen::VectorXd & q() const {return q_;}
  const Eigen::VectorXd & v() const {return v_;}
  const pinocchio::Model & model() const {return model_;}


  Eigen::Vector3d com();
  Eigen::VectorXd staticTorques(const std::vector<pinocchio::FrameIndex> & cf);

  bool setPayload(const std::string & frame, const pinocchio::SE3 & fMp, double mass, const Eigen::Vector3d & size);
  void clearPayload();

private:
  pinocchio::Model model_;
  pinocchio::Data data_;

  std::vector<int> ctrl_to_q_;  // indice in q di Pinocchio per ogni giunto ros2_control
  std::vector<int> ctrl_to_v_;  // indice in v di Pinocchio per ogni giunto ros2_control

  Eigen::VectorXd q_, v_, a_zero_, effort_limit_;

  // buffer e dati separati per FK/IK (non sporcano data_)
  pinocchio::Data ik_data_;
  Eigen::VectorXd q_ik_, dq_ik_;
  Matrix6x J6_ik_, J_ik_;
  std::vector<int> ik_v_idx_, ik_q_idx_;
  std::vector<pinocchio::FrameIndex> frame_ids_;  // id dei frame, nell'ordine di frame_names
  double mass_{0.0};
  bool has_payload_{false};
  pinocchio::JointIndex payload_joint_{0};
  pinocchio::Inertia saved_inertia_;
};
} // namespace pinocchio_controller
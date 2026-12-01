#include "pinocchio_modello_robot.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/compute-all-terms.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/explog.hpp>
#include <pinocchio/fwd.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>



namespace pinocchio_controller
{

bool RobotModel::load(
  const std::string & urdf, bool is_xml, const std::vector<std::string> & joint_names,
  const std::vector<std::string> & frame_names)
{
  model_ = pinocchio::Model();
  try {
    if (is_xml) {
      pinocchio::urdf::buildModelFromXML(urdf, pinocchio::JointModelFreeFlyer(), model_);
    } else {
      pinocchio::urdf::buildModel(urdf, pinocchio::JointModelFreeFlyer(), model_);
    }
  } catch (const std::exception & e) {
    std::cerr << "RobotModel: errore nel parsing dell'URDF: " << e.what() << std::endl;
    return false;
  }
  data_ = pinocchio::Data(model_);
  ik_data_ = pinocchio::Data(model_);

  // Se l'URDF ha piu' giunti di quelli in joint_names (es. dita), servono
  // pinocchio::buildReducedModel() con i giunti in piu' bloccati.
  if (model_.nv - 6 != static_cast<int>(joint_names.size())) {
    std::cerr << "RobotModel: nv-6 = " << model_.nv - 6 << " ma joint_names ne ha "
              << joint_names.size() << ". Blocca i giunti non attuati." << std::endl;
    return false;
  }

  // Mappatura nome -> indici in q (nq) e in v/tau (nv)
  ctrl_to_q_.clear();
  ctrl_to_v_.clear();
  ctrl_to_q_.reserve(joint_names.size());
  ctrl_to_v_.reserve(joint_names.size());

  for (const auto & name : joint_names) {
    if (!model_.existJointName(name)) {
      std::cerr << "RobotModel: giunto non trovato nell'URDF: " << name << std::endl;
      return false;
    }
    const auto id = model_.getJointId(name);
    const auto & jm = model_.joints[id];
    if (jm.nq() != 1 || jm.nv() != 1) {
      std::cerr << "RobotModel: il giunto " << name
                << " non e' a 1 DOF (nq=" << jm.nq() << ", nv=" << jm.nv() << ")" << std::endl;
      return false;
    }
    ctrl_to_q_.push_back(jm.idx_q());
    ctrl_to_v_.push_back(jm.idx_v());
  }

  // Mappatura nome -> frame id
  frame_ids_.clear();
  frame_ids_.reserve(frame_names.size());
  for (const auto & name : frame_names) {
    if (!model_.existFrame(name)) {
      std::cerr << "RobotModel: frame non trovato nell'URDF: " << name << std::endl;
      return false;
    }
    frame_ids_.push_back(model_.getFrameId(name));
  }

  q_ = pinocchio::neutral(model_);
  q_ik_ = pinocchio::neutral(model_);
  J6_ik_ = Matrix6x::Zero(6, model_.nv);
  v_ = Eigen::VectorXd::Zero(model_.nv);
  a_zero_ = Eigen::VectorXd::Zero(model_.nv);
  mass_ = pinocchio::computeTotalMass(model_);

  effort_limit_.resize(joint_names.size());
  for (size_t i = 0; i < joint_names.size(); ++i) {
    const double lim = model_.effortLimit[ctrl_to_v_[i]];
    if (!std::isfinite(lim) || lim <= 0.0) {
      std::cerr << "RobotModel: limite di coppia mancante per '" << joint_names[i]
                << "', nessun clamp" << std::endl;
      effort_limit_[i] = 1e9;
    } else {
      effort_limit_[i] = lim;
    }
  }

  std::cout << "RobotModel: nq=" << model_.nq << " nv=" << model_.nv << " massa=" << mass_ << " kg" << std::endl;
  return true;
}


void RobotModel::setState(
  const Eigen::Vector3d & base_pos, const Eigen::Quaterniond & base_quat,
  const Eigen::Vector3d & base_lin_vel_world, const Eigen::Vector3d & base_ang_vel_world,
  const Eigen::VectorXd & q_joints, const Eigen::VectorXd & dq_joints)
{
  const Eigen::Quaterniond quat = base_quat.normalized();
  const Eigen::Matrix3d R = quat.toRotationMatrix();

  q_.segment<3>(0) = base_pos;
  q_.segment<4>(3) = quat.coeffs();  // (x, y, z, w): stesso ordine di Pinocchio

  // Pinocchio vuole la velocita' della base nel frame della base
  v_.segment<3>(0) = R.transpose() * base_lin_vel_world;
  v_.segment<3>(3) = R.transpose() * base_ang_vel_world;

  for (size_t i = 0; i < ctrl_to_q_.size(); ++i) {
    q_[ctrl_to_q_[i]] = q_joints[i];
    v_[ctrl_to_v_[i]] = dq_joints[i];
  }
}

void RobotModel::update()
{
  pinocchio::jacobianCenterOfMass(model_, data_, q_, false);   // data_.Jcom (prima di computeAllTerms)
  pinocchio::computeAllTerms(model_, data_, q_, v_);
  data_.M.triangularView<Eigen::StrictlyLower>() =
    data_.M.transpose().triangularView<Eigen::StrictlyLower>();
  pinocchio::centerOfMass(model_, data_, q_, v_, a_zero_);     // com, vcom, acom[0] = Jcom_dot*v
  pinocchio::updateFramePlacements(model_, data_);
}

pinocchio::FrameIndex RobotModel::frameId(const std::string & name) const
{
  return model_.getFrameId(name);
}

void RobotModel::frameJacobian(pinocchio::FrameIndex id, Matrix6x & J)
{
  J.setZero(6, model_.nv);
  pinocchio::getFrameJacobian(model_, data_, id, pinocchio::LOCAL_WORLD_ALIGNED, J);
}

Eigen::Matrix<double, 6, 1> RobotModel::frameJdotV(pinocchio::FrameIndex id)
{
  // Con a = 0 l'accelerazione risultante e' il solo termine di drift J_dot * v.
  // Nota: sovrascrive data_.a (non tocca M, nle, J).
  pinocchio::forwardKinematics(model_, data_, q_, v_, a_zero_);
  return pinocchio::getFrameClassicalAcceleration(
    model_, data_, id, pinocchio::LOCAL_WORLD_ALIGNED).toVector();
}

void RobotModel::tauPinToControl(const Eigen::VectorXd & tau_pin, Eigen::VectorXd & tau_ctrl) const
{
  for (size_t i = 0; i < ctrl_to_v_.size(); ++i) {
    tau_ctrl[i] = tau_pin[ctrl_to_v_[i] - 6];
  }
}

Eigen::Vector3d RobotModel::com()
{
    pinocchio::centerOfMass(model_, data_, q_);

    return data_.com[0];
}

// Coppie di gravità dei soli 29 giunti attuati
Eigen::VectorXd RobotModel::staticTorques(const std::vector<pinocchio::FrameIndex> & cf)
{
  pinocchio::computeGeneralizedGravity(model_, data_, q_);
  const Eigen::VectorXd g = data_.g;

  const int nc = static_cast<int>(cf.size());
  Eigen::MatrixXd Jc(6 * nc, model_.nv);
  Matrix6x J(6, model_.nv);
  for (int k = 0; k < nc; ++k) {
    frameJacobian(cf[k], J);            // LOCAL_WORLD_ALIGNED
    Jc.middleRows<6>(6 * k) = J;
  }

  // forze di contatto che bilanciano la base (norma minima)
  const Eigen::MatrixXd A = Jc.leftCols<6>().transpose();   // 6 x 6nc
  const Eigen::VectorXd f = A.completeOrthogonalDecomposition().solve(g.head<6>());

  const Eigen::VectorXd tau_full = g - Jc.transpose() * f;

  Eigen::VectorXd tau(ctrl_to_v_.size());
  for (size_t i = 0; i < ctrl_to_v_.size(); ++i) tau[i] = tau_full[ctrl_to_v_[i]];
  return tau;
}


void RobotModel::frameJacobianLocal(pinocchio::FrameIndex id, Matrix6x & J)
{
  J.resize(6, model_.nv);
  J.setZero();
  pinocchio::getFrameJacobian(model_, data_, id, pinocchio::LOCAL, J);
}

Eigen::Matrix<double, 6, 1> RobotModel::frameJdotVLocal(pinocchio::FrameIndex id)
{
  return pinocchio::getFrameAcceleration(model_, data_, id, pinocchio::LOCAL).toVector();
}


pinocchio::SE3 RobotModel::forwardKinematics(
  const Eigen::VectorXd & q_joints, pinocchio::FrameIndex id)
{
  q_ik_.head<7>() << 0, 0, 0, 0, 0, 0, 1;  // base: posizione 0, quaternione identita'
  for (size_t i = 0; i < ctrl_to_q_.size(); ++i) {
    q_ik_[ctrl_to_q_[i]] = q_joints[i];
  }
  pinocchio::forwardKinematics(model_, ik_data_, q_ik_);
  return pinocchio::updateFramePlacement(model_, ik_data_, id);
}

bool RobotModel::setIKJoints(const std::vector<std::string> & joint_names)
{
  ik_v_idx_.clear();
  ik_q_idx_.clear();
  for (const auto & name : joint_names) {
    if (!model_.existJointName(name)) {
      std::cerr << "RobotModel::setIKJoints: giunto '" << name << "' sconosciuto" << std::endl;
      return false;
    }
    const auto id = model_.getJointId(name);
    if (model_.joints[id].nv() != 1 || model_.joints[id].nq() != 1) {
      std::cerr << "RobotModel::setIKJoints: '" << name << "' non e' a 1 DoF" << std::endl;
      return false;
    }
    ik_v_idx_.push_back(model_.joints[id].idx_v());
    ik_q_idx_.push_back(model_.joints[id].idx_q());
  }
  J_ik_ = Matrix6x::Zero(6, ik_v_idx_.size());
  dq_ik_ = Eigen::VectorXd::Zero(ik_v_idx_.size());
  return !ik_v_idx_.empty();
}

IKResult RobotModel::inverseKinematics(
  pinocchio::FrameIndex id, const pinocchio::SE3 & target, Eigen::VectorXd & q_joints,
  const IKOptions & opt)
{
  IKResult res;
  if (ik_v_idx_.empty()) {
    std::cerr << "RobotModel::inverseKinematics: chiama prima setIKJoints()" << std::endl;
    return res;
  }

  q_ik_.head<7>() << 0, 0, 0, 0, 0, 0, 1;
  for (size_t i = 0; i < ctrl_to_q_.size(); ++i) {
    q_ik_[ctrl_to_q_[i]] = q_joints[i];
  }

  Eigen::Matrix<double, 6, 1> err;
  Eigen::Matrix<double, 6, 6> JJt;
  const double lambda2 = opt.damping * opt.damping;

  for (int it = 0; it < opt.max_iter; ++it) {
    pinocchio::computeJointJacobians(model_, ik_data_, q_ik_);  // include la FK
    const pinocchio::SE3 & cur = pinocchio::updateFramePlacement(model_, ik_data_, id);

    // errore nel mondo (= frame base, che qui e' identita'): posizione + rotazione
    err.head<3>() = target.translation() - cur.translation();
    err.tail<3>() = pinocchio::log3(target.rotation() * cur.rotation().transpose());

    res.error_norm = err.norm();
    res.iterations = it;
    if (res.error_norm < opt.tolerance) {
      res.converged = true;
      break;
    }

    pinocchio::getFrameJacobian(model_, ik_data_, id, pinocchio::LOCAL_WORLD_ALIGNED, J6_ik_);
    for (size_t j = 0; j < ik_v_idx_.size(); ++j) {
      J_ik_.col(j) = J6_ik_.col(ik_v_idx_[j]);   // solo i giunti liberi
    }

    // damped least squares: dq = J^T (J J^T + lambda^2 I)^-1 e
    JJt = J_ik_ * J_ik_.transpose();
    JJt.diagonal().array() += lambda2;
    dq_ik_.noalias() = J_ik_.transpose() * JJt.ldlt().solve(err);

    for (size_t j = 0; j < ik_q_idx_.size(); ++j) {
      const int iq = ik_q_idx_[j];
      q_ik_[iq] = std::min(
        std::max(q_ik_[iq] + opt.step * dq_ik_[j], model_.lowerPositionLimit[iq]),
        model_.upperPositionLimit[iq]);
    }
  }

  for (size_t i = 0; i < ctrl_to_q_.size(); ++i) {
    q_joints[i] = q_ik_[ctrl_to_q_[i]];
  }
  return res;
}

bool RobotModel::setPayload(const std::string & frame, const pinocchio::SE3 & fMp, double mass, const Eigen::Vector3d & size)
{
  if (has_payload_) {
    clearPayload();
  }
  if (!model_.existFrame(frame)) {
    return false;
  }
  const pinocchio::FrameIndex fid = model_.getFrameId(frame);
  const pinocchio::JointIndex jid = model_.frames[fid].parentJoint;   // Pinocchio 2: .parent
  const pinocchio::SE3 jMp = model_.frames[fid].placement * fMp;      // scatola nel frame del giunto
  const pinocchio::Inertia Ip =
  pinocchio::Inertia::FromBox(mass, size.x(), size.y(), size.z());

  saved_inertia_ = model_.inertias[jid];
  model_.inertias[jid] += jMp.act(Ip);
  mass_ = pinocchio::computeTotalMass(model_);
  payload_joint_ = jid;
  has_payload_ = true;
  return true;
}

void RobotModel::clearPayload()
{
  if (has_payload_) {
    model_.inertias[payload_joint_] = saved_inertia_;
    mass_ = pinocchio::computeTotalMass(model_);
    has_payload_ = false;
  }
}



}  // namespace pinocchio_controller
#pragma once

// Camminata guidata da velocita' (cmd_vel). Compone:
//   GaitScheduler      : decide i passi (quale piede, quando, dove atterra)
//   DcmHorizonPlanner  : riferimento del CoM sull'orizzonte dei passi (domani: MPC)
//   ContactLogic       : sensore F/T (tocco in anticipo/ritardo, rampa del carico)
// e riempie QpTargets per il QP. Convenzione: piede 0 = sinistro, 1 = destro.

#include <vector>
#include <Eigen/Dense>
#include <cmath>
#include <pinocchio/spatial/se3.hpp>

#include "MyQp.hpp"
#include "WalkTypes.hpp"
#include "GaitScheduler.hpp"
#include "DcmHorizonPlanner.hpp"
#include "ContactLogic.hpp"
#include "DcmMpc.hpp"

class Walker
{
public:
  GaitScheduler sched;       // sched.params: tempi e limiti dei passi
  DcmHorizonPlanner dcm;     // dcm.params: altezza CoM, offset ZMP
  ContactLogic contact;      // contact.*: soglie del sensore
  DcmMpc mpc;                // mpc.params: pesi, vincoli, retroazione, spostamento dei passi
  bool use_mpc = false;      // false = riferimento nominale a ciclo aperto (DcmHorizonPlanner)

  bool started() const {return started_;}
  int footState(int k) const {return contact.state(k);}
  const Eigen::Vector2d & zmp() const
  {
    if (use_mpc) {return mpc.zmp();}
    return dcm.zmp();
  }
  const Eigen::Vector2d & shift() const {return sched.shift();}
  const GaitSeg & segment() const {return sched.current();}

    void setCommand(const VelocityCommand & c) {cmd_ = c;}
    double vel_tau = 0.03;
    void setMeasurement(double t, const Eigen::Vector3d & com)
    {
      if (have_est_ && t > t_est_) {
        const double dt = t - t_est_;
        const Eigen::Vector2d raw = (com.head<2>() - com_est_) / dt;
        const double a = dt / (vel_tau + dt);
        vel_est_ += a * (raw - vel_est_);
      } else if (!have_est_) {
        vel_est_.setZero();
      }
      com_est_ = com.head<2>();
      t_est_ = t;
      have_est_ = true;
      meas_c_ = com.head<2>();
      meas_v_ = vel_est_;
      meas_valid_ = true;
    }

  // robot fermo: piedi e CoM attuali
  void start(double t, const Eigen::Vector3d & com_ref, const std::vector<pinocchio::SE3> & foot_ref)
  {
    Footstep L, R;
    L.foot = 0;
    L.p = foot_ref[0].translation();
    R.foot = 1;
    R.p = foot_ref[1].translation();
    // yaw iniziale dei piedi nel mondo (rotazione attorno a z)
    const double yaw_l = std::atan2(foot_ref[0].rotation()(1, 0), foot_ref[0].rotation()(0, 0));
    const double yaw_r = std::atan2(foot_ref[1].rotation()(1, 0), foot_ref[1].rotation()(0, 0));
    yaw0_ = 0.5 * (yaw_l + yaw_r);
    L.yaw = yaw0_;
    R.yaw = yaw0_;
    foot_rot0_[0] = foot_ref[0].rotation();
    foot_rot0_[1] = foot_ref[1].rotation();
    sched.reset(t, L, R);
    dcm.reset(com_ref.head<2>());
    mpc.com_height = dcm.params.com_height;
    mpc.g = dcm.params.g;
    mpc.reset(com_ref.head<2>());
    have_est_ = false;
    meas_valid_ = false;
    com_z_ = com_ref.z();
    contact.reset();
    contact.setInitialRotation(yaw0_, foot_rot0_[0], foot_rot0_[1]);
    cmd_ = VelocityCommand();
    started_ = true;
  }

  void update(
    double t, pinocchio_controller::RobotModel & robot,
    const std::vector<pinocchio::FrameIndex> & feet,
    std::vector<pinocchio::SE3> & foot_ref, QpTargets & T, const bool * sensed = nullptr)
  {
    if (!started_) {return;}
    sched.update(t, cmd_);
    dcm.update(t, sched);

    if (use_mpc) {
      mpc.setFootMeasurement(robot.framePlacement(feet[0]).translation().head<2>(),robot.framePlacement(feet[1]).translation().head<2>());
      mpc.update(t, sched, dcm, meas_c_, meas_v_, meas_valid_);
      T.com_ref << mpc.com().x(), mpc.com().y(), com_z_;
      T.vcom_ref << mpc.vcom().x(), mpc.vcom().y(), 0.0;
      T.acom_ref << mpc.acom().x(), mpc.acom().y(), 0.0;
    } else {
      T.com_ref << dcm.com().x(), dcm.com().y(), com_z_;
      T.vcom_ref << dcm.vcom().x(), dcm.vcom().y(), 0.0;
      T.acom_ref << dcm.acom().x(), dcm.acom().y(), 0.0;
    }

    WalkFootRef ref[2];
    ref[0] = sched.footRef(0, t);
    ref[1] = sched.footRef(1, t);
    const double yaw_base = 0.5 * (ref[0].yaw + ref[1].yaw) - yaw0_;
    const Eigen::AngleAxisd dz_base(yaw_base, Eigen::Vector3d::UnitZ());
    T.R_base_ref = dz_base.toRotationMatrix() * T.R_base_ref;
    contact.update(t, ref, robot, feet, foot_ref, T, sensed);
  }

private:
  VelocityCommand cmd_;
  Eigen::Vector2d meas_c_ = Eigen::Vector2d::Zero(), meas_v_ = Eigen::Vector2d::Zero();
  bool meas_valid_ = false;
  Eigen::Vector2d com_est_ = Eigen::Vector2d::Zero(), vel_est_ = Eigen::Vector2d::Zero();
  double t_est_ = 0.0;
  bool have_est_ = false;
  double com_z_ = 0.0;
  double yaw0_ = 0.0;
  Eigen::Matrix3d foot_rot0_[2] = {Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()};
  bool started_ = false;
};
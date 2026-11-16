#pragma once

// Collega il generatore di camminata (WalkingPattern) ai riferimenti del QP (QpTargets).
// Convenzione: feet[0] = piede sinistro, feet[1] = piede destro.

#include <vector>
#include <Eigen/Dense>
#include <pinocchio/spatial/se3.hpp>
#include <algorithm>

#include "MyQp.hpp"
#include "WalkingPattern.hpp"

class WalkManager
{
public:
  WalkParams params;
  double early_phase_min = 0.8;   // il tocco anticipato vale solo dopo questa frazione del volo
  double late_descent_vel = 0.20; // [m/s] discesa del piede se a fine volo non ha ancora toccato
  double late_max_depth = 0.04;   // [m] discesa massima oltre la quota pianificata
  double load_ramp_time = 0.15;   // [s] rampa del carico ammesso dopo l'atterraggio

  bool started() const {return started_;}
  bool finished(double t) const {return started_ && (t - t_start_) >= pattern_.duration();}
  const WalkSample & last() const {return last_;}
  int footState(int k) const {return state_[k];}

  // t: tempo attuale [s]; com_ref: riferimento attuale del CoM (robot fermo);
  // foot_ref: riferimenti di contatto attuali dei due piedi (sinistro, destro).
  void start(double t, const Eigen::Vector3d & com_ref, const std::vector<pinocchio::SE3> & foot_ref)
  {
    pattern_.plan(params, com_ref, foot_ref[0].translation(), foot_ref[1].translation());
    t_start_ = t;
    prev_contact_[0] = prev_contact_[1] = true;
    for (int k = 0; k < 2; ++k) {
    lifted_[k] = early_[k] = late_[k] = false;
    td_time_[k] = -1e9;
    state_[k] = 0;
}
    started_ = true;
  }

  // Riempie i riferimenti di CoM e piedi in T. Aggiorna foot_ref (riferimento di contatto)
  // nel momento in cui un piede torna a terra.
  void update(
    double t, pinocchio_controller::RobotModel & robot,
    const std::vector<pinocchio::FrameIndex> & feet,
    std::vector<pinocchio::SE3> & foot_ref, QpTargets & T, const bool * sensed = nullptr)
  {
    if (!started_) {return;}
    last_ = pattern_.sample(t - t_start_);
    const WalkSample & s = last_;

    T.com_ref = s.com;
    T.vcom_ref = s.vcom;
    T.acom_ref = s.acom;

    T.foot_ref.resize(2);
    T.contact.assign(2, true);
    T.load.assign(2, 1.0);
    T.foot_vel.assign(2, Eigen::Vector3d::Zero());
    T.foot_acc.assign(2, Eigen::Vector3d::Zero());

    for (int k = 0; k < 2; ++k) {
      const WalkFootRef & f = s.foot[k];
      const bool plan_contact = f.contact;              // cosa dice il piano adesso
      const bool was_plan_contact = prev_contact_[k];   // cosa diceva al ciclo prima
      prev_contact_[k] = plan_contact;

      // aggancia il riferimento di contatto dove il piede si trova adesso
      auto latch = [&](bool use_actual_z) {
          Eigen::Vector3d p = robot.framePlacement(feet[k]).translation();
          if (!use_actual_z) {p.z() = f.p.z();}         // quota del piano invece di quella reale
          foot_ref[k] = pinocchio::SE3(foot_ref[k].rotation(), p);
          td_time_[k] = t;                              // istante dell'atterraggio
        };

      bool contact = plan_contact;                      // cosa passo al QP
      Eigen::Vector3d p_sw = f.p, v_sw = f.v, a_sw = f.a;   // riferimento se il piede e' in volo

      if (!plan_contact) {
        // ---------- il piano dice: in volo ----------
        // all'inizio di ogni volo si riparte con i foglietti puliti
        if (was_plan_contact) {early_[k] = false; late_[k] = false; lifted_[k] = false;}

        if (sensed) {
          if (!sensed[k]) {lifted_[k] = true;}       // il sensore ha visto lo stacco
          if (!early_[k] && lifted_[k] && sensed[k] && f.phase >= early_phase_min) {
            early_[k] = true;                        // TOCCO IN ANTICIPO
            latch(true);
          }
        }
        contact = early_[k];                         // a terra solo se ha toccato in anticipo
      }
      else {
          // ---------- il piano dice: a terra ----------
        if (!was_plan_contact && !early_[k]) {       // istante di atterraggio previsto dal piano
          if (!sensed) {
            latch(false);                            // senza sensore: mi fido del piano
          } else if (sensed[k]) {
            latch(true);                             // il sensore conferma: atterrato in orario
          } else {
            late_[k] = true;                         // non ha ancora toccato: comincio ad aspettare
            late_t0_[k] = t;
            late_p_[k] = f.p;
          }
        }

        if (late_[k]) {
          if (sensed && sensed[k]) {
            late_[k] = false;                        // TOCCO IN RITARDO: finalmente a terra
            latch(true);
          } else {
            // continua a scendere dal punto previsto, fino a un massimo
            const double dz = std::min(late_descent_vel * (t - late_t0_[k]), late_max_depth);
            p_sw = late_p_[k];
            p_sw.z() -= dz;
            v_sw = Eigen::Vector3d(0, 0, dz < late_max_depth ? -late_descent_vel : 0.0);
            a_sw.setZero();
            contact = false;                         // per il QP e' ancora in volo
          }
        }
      }

      T.contact[k] = contact;
      if (contact) {
        double load = plan_contact ? f.load : 0.0;    // quello che concede il piano
        if (sensed) {
          // rampa che parte dall'atterraggio reale
          const double ramp = std::min(std::max((t - td_time_[k]) / load_ramp_time, 0.0), 1.0);
          load = std::min(load, ramp);
        }
        T.load[k] = load;
        T.foot_ref[k] = foot_ref[k];
      }
      else {
        T.load[k] = 0.0;
        T.foot_ref[k] = pinocchio::SE3(foot_ref[k].rotation(), p_sw);
        T.foot_vel[k] = v_sw;
        T.foot_acc[k] = a_sw;
      }
      state_[k] = contact ? (early_[k] && !plan_contact ? 2 : 0) : (late_[k] ? 3 : 1);
    }


  }


  private:
    WalkingPattern pattern_;
    WalkSample last_;
    double t_start_ = 0.0;
    bool started_ = false;
    bool prev_contact_[2] = {true, true};
    bool lifted_[2] = {false, false};     // in questo volo il sensore ha gia' visto il piede staccato
    bool early_[2] = {false, false};      // in questo volo il piede ha toccato in anticipo
    bool late_[2] = {false, false};       // il volo e' finito ma il piede non ha ancora toccato
    double td_time_[2] = {-1e9, -1e9};    // istante dell'ultimo atterraggio reale
    double late_t0_[2] = {0.0, 0.0};      // istante in cui e' cominciata l'attesa del suolo
    Eigen::Vector3d late_p_[2] = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};  // punto da cui scendere
    int state_[2] = {0, 0};               // 0 a terra, 1 in volo, 2 anticipo, 3 in attesa (per i log)
    // stato per piede: 0 = a terra, 1 = in volo, 2 = toccato in anticipo, 3 = in attesa del suolo
};
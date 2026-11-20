#pragma once

// Logica di contatto con il sensore F/T, estratta dal vecchio WalkManager (comportamento identico).
//
// Ingresso : riferimento di ciascun piede secondo il piano (WalkFootRef: posizione, contatto, carico, fase)
//            + sensore (sensed[k] = il piede k sente il suolo), se disponibile.
// Uscita   : in T, per ciascun piede: foot_ref, contact, load, foot_vel, foot_acc.
//
// Il piano decide lo stacco, il sensore decide l'atterraggio:
//   - tocco in anticipo : il sensore vede il suolo dopo early_phase_min del volo
//   - tocco in ritardo  : il volo e' finito ma il piede non ha toccato, continua a scendere
//   - rampa del carico  : dopo l'atterraggio reale il carico ammesso sale in load_ramp_time
//
// Non sa nulla di pattern, scheduler o velocita': e' valida con qualsiasi sorgente di WalkFootRef.
// Non tocca com_ref / vcom_ref / acom_ref.

#include <algorithm>
#include <vector>
#include <Eigen/Dense>
#include <pinocchio/spatial/se3.hpp>

#include "MyQp.hpp"
#include "WalkTypes.hpp"

class ContactLogic
{
public:
  double early_phase_min = 0.8;   // il tocco anticipato vale solo dopo questa frazione del volo
  double late_descent_vel = 0.20; // [m/s] discesa del piede se a fine volo non ha ancora toccato
  double late_max_depth = 0.04;   // [m] discesa massima oltre la quota pianificata
  double load_ramp_time = 0.3;   // [s] rampa del carico ammesso dopo l'atterraggio

  // stato per piede: 0 = a terra, 1 = in volo, 2 = toccato in anticipo, 3 = in attesa del suolo
  int state(int k) const {return state_[k];}

  void reset()
  {
    for (int k = 0; k < 2; ++k) {
      prev_contact_[k] = true;
      lifted_[k] = false;
      early_[k] = false;
      late_[k] = false;
      td_time_[k] = -1e9;
      state_[k] = 0;
    }
  }

    // yaw di partenza e rotazioni iniziali dei piedi (da Walker::start)
  void setInitialRotation(double yaw0, const Eigen::Matrix3d & rot_left, const Eigen::Matrix3d & rot_right)
  {
    yaw0_ = yaw0;
    rot0_[0] = rot_left;
    rot0_[1] = rot_right;
  }

  // ref[0], ref[1]: riferimenti del piano per il piede sinistro e destro.
  // foot_ref: riferimento di contatto di ciascun piede, aggiornato quando il piede atterra.
  void update(
    double t, const WalkFootRef * ref, pinocchio_controller::RobotModel & robot,
    const std::vector<pinocchio::FrameIndex> & feet,
    std::vector<pinocchio::SE3> & foot_ref, QpTargets & T, const bool * sensed = nullptr)
  {
    T.foot_ref.resize(2);
    T.contact.assign(2, true);
    T.load.assign(2, 1.0);
    T.foot_vel.assign(2, Eigen::Vector3d::Zero());
    T.foot_acc.assign(2, Eigen::Vector3d::Zero());

    for (int k = 0; k < 2; ++k) {
      const WalkFootRef & f = ref[k];
      const bool plan_contact = f.contact;              // cosa dice il piano adesso
      const bool was_plan_contact = prev_contact_[k];   // cosa diceva al ciclo prima
      prev_contact_[k] = plan_contact;

      // aggancia il riferimento di contatto dove il piede si trova adesso
      auto latch = [&](bool use_actual_z) {
          Eigen::Vector3d p = robot.framePlacement(feet[k]).translation();
          if (!use_actual_z) {p.z() = f.p.z();}         // quota del piano invece di quella reale
          foot_ref[k] = pinocchio::SE3(footRotation(k, f.yaw), p);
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
      } else {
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
            v_sw = Eigen::Vector3d::Zero();
            if (dz < late_max_depth) {v_sw.z() = -late_descent_vel;}
            a_sw.setZero();
            contact = false;                         // per il QP e' ancora in volo
          }
        }
      }

      T.contact[k] = contact;
      if (contact) {
        double load = 0.0;
        if (plan_contact) {load = f.load;}           // quello che concede il piano
        if (sensed) {
          // rampa che parte dall'atterraggio reale
          const double ramp = std::min(std::max((t - td_time_[k]) / load_ramp_time, 0.0), 1.0);
          load = std::min(load, ramp);
        }
        T.load[k] = load;
        T.foot_ref[k] = foot_ref[k];
      } else {
        T.load[k] = 0.0;
        T.foot_ref[k] = pinocchio::SE3(footRotation(k, f.yaw), p_sw);
        T.foot_vel[k] = v_sw;
        T.foot_acc[k] = a_sw;
      }

      if (contact) {
        if (early_[k] && !plan_contact) {
          state_[k] = 2;
        } else {
          state_[k] = 0;
        }
      } else {
        if (late_[k]) {
          state_[k] = 3;
        } else {
          state_[k] = 1;
        }
      }
    }
  }

private:
  bool prev_contact_[2] = {true, true};
  bool lifted_[2] = {false, false};     // in questo volo il sensore ha gia' visto il piede staccato
  bool early_[2] = {false, false};      // in questo volo il piede ha toccato in anticipo
  bool late_[2] = {false, false};       // il volo e' finito ma il piede non ha ancora toccato
  double td_time_[2] = {-1e9, -1e9};    // istante dell'ultimo atterraggio reale
  double late_t0_[2] = {0.0, 0.0};      // istante in cui e' cominciata l'attesa del suolo
  Eigen::Vector3d late_p_[2] = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};  // punto da cui scendere
  int state_[2] = {0, 0};               // per i log
  double yaw0_ = 0.0;
  Eigen::Matrix3d rot0_[2] = {Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Identity()};

  // rotazione del riferimento del piede k per un dato yaw del piano
  Eigen::Matrix3d footRotation(int k, double yaw) const
  {
    const Eigen::AngleAxisd dz(yaw - yaw0_, Eigen::Vector3d::UnitZ());
    return dz.toRotationMatrix() * rot0_[k];
  }
};
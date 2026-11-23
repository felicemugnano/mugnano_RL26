#pragma once
#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Dense>

#include "WalkTypes.hpp"

struct GaitParams
{
  double t_freeze = 0.25;     // negli ultimi t_freeze s del volo il punto di atterraggio non si sposta piu' [s]
  double max_shift = 0.08;    // spostamento massimo dei prossimi appoggi rispetto al piano nominale [m]
  double shift_rate = 0.4;    // velocita' massima con cui lo spostamento viene applicato [m/s]
  double t_init = 1.0;        // doppio appoggio iniziale [s]
  double t_ss = 0.5;          // appoggio singolo [s]
  double t_ds = 0.2;          // doppio appoggio tra due passi [s]
  double t_final = 1.0;       // doppio appoggio dopo il passo di chiusura [s]
  double t_stand = 0.1;       // durata di un "pezzo" di attesa in piedi [s]
  double horizon = 2.0;       // quanto futuro tenere pronto [s]
  double step_height = 0.04;  // alzata massima del piede [m]
  double width = 0.0;         // distanza laterale tra i piedi; 0 = quella dei piedi iniziali
  double default_width = 0.2; // usata se i piedi iniziali sono troppo vicini
  double max_step_x = 0.25;   // passo massimo in avanti [m]
  double max_back_x = 0.10;   // passo massimo indietro [m]
  double max_step_y = 0.03;   // spostamento laterale massimo per passo [m]
  double min_width = 0.12;    // distanza laterale minima tra i piedi (non incrociarli) [m]
  double max_width = 0.35;    // distanza laterale massima [m]
  double max_step_yaw = 0.35; // rotazione massima per passo [rad]
  double v_eps = 0.02;        // sotto queste soglie il comando vale zero
  double w_eps = 0.05;
  bool first_swing_left = false;
  double transfer_tol = 0.05; // il CoM deve stare entro questa distanza laterale dal piede d'appoggio prima dello stacco [m]
  double hold_step = 0.02;    // di quanto si sposta in avanti la fine del doppio appoggio a ogni ciclo di attesa [s]
  double max_hold = 0.5;      // attesa massima per il trasferimento del peso [s]
};

enum class SegKind {Stand, Shift, Swing, Land, Final};

struct GaitSeg
{
  SegKind kind = SegKind::Stand;
  double t0 = 0.0, t1 = 0.0;
  int swing = -1;                                  // piede in volo (-1 = doppio appoggio)
  int lifting = -1, landed = -1;                   // doppio appoggio: piede che sta per alzarsi / appena atterrato
  bool closing = false;                            // passo di chiusura (piedi pari)
  Eigen::Vector3d pos[2] = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};  // piedi a terra nel segmento
  double yaw[2] = {0.0, 0.0};
  Eigen::Vector3d from = Eigen::Vector3d::Zero();  // traiettoria del piede in volo
  Eigen::Vector3d to = Eigen::Vector3d::Zero();
  double yaw_to = 0.0;
  Eigen::Vector3d to_nom = Eigen::Vector3d::Zero();  // atterraggio senza spostamento
  bool adjustable = false;                         // e' il volo il cui atterraggio si puo' spostare
  bool frozen = false;                             // volo gia' in fase finale: atterraggio bloccato
  bool sh[2] = {false, false};                     // la posizione del piede si sposta se cambia lo spostamento
};

class GaitScheduler
{
public:
  GaitParams params;

  bool started() const {return started_;}
  const GaitSeg & current() const {return cur_;}
  const std::vector<GaitSeg> & upcoming() const {return queue_;}
  double width() const {return w_;}
  const Eigen::Vector2d & shift() const {return shift_;}
  void setShiftCommand(const Eigen::Vector2d & sft)
  {
    shift_cmd_ = sft;
    const double n = shift_cmd_.norm();
    if (n > params.max_shift) {shift_cmd_ *= params.max_shift / n;}
  }
  void setTransferOk(bool ok) {transfer_ok_ = ok;}
  bool holding() const {return hold_t0_ >= 0.0;}
  const GaitSeg & segmentAt(double tt) const
  {
    if (tt < cur_.t1) {return cur_;}
    for (const GaitSeg & q : queue_) {
      if (tt < q.t1) {return q;}
    }
    if (queue_.empty()) {return cur_;}
    return queue_.back();
  }

  // piedi di partenza, fermi
  void reset(double t, const Footstep & left, const Footstep & right)
  {
    double w = (left.p.head<2>() - right.p.head<2>()).norm();
    if (params.width > 0.0) {
      w = params.width;
    } else if (w < 0.05) {
      w = params.default_width;
    }
    w_ = w;

    GaitSeg s;
    s.kind = SegKind::Stand;
    s.t0 = t;
    s.t1 = t + params.t_stand;
    s.pos[0] = left.p;
    s.pos[1] = right.p;
    s.yaw[0] = left.yaw;
    s.yaw[1] = right.yaw;
    cur_ = s;
    t_now_ = t;
    started_ = true;
    have_t_ = false;
    shift_.setZero();
    shift_cmd_.setZero();
    transfer_ok_ = true;
    hold_t0_ = -1.0;
    rebuild(VelocityCommand());
  }

  // da chiamare a ogni ciclo di controllo
    // da chiamare a ogni ciclo di controllo
  void update(double t, const VelocityCommand & cmd)
  {
    if (!started_) {return;}
    double dt = 0.0;
    if (have_t_) {dt = t - t_now_;}
    have_t_ = true;
    t_now_ = t;

    // lo spostamento applicato raggiunge quello richiesto con velocita' limitata
    if (dt > 0.0) {
      const Eigen::Vector2d err = shift_cmd_ - shift_;
      const double n = err.norm();
      const double step = params.shift_rate * dt;
      if (n <= step) {
        shift_ = shift_cmd_;
      } else {
        shift_ += err * (step / n);
      }
    }

    // volo in corso: l'atterraggio segue lo spostamento, ma si blocca alla fine del volo
    if (cur_.kind == SegKind::Swing && !cur_.frozen) {
      if (t >= cur_.t1 - params.t_freeze) {
        cur_.frozen = true;
        cur_.adjustable = false;
        shift_.setZero();
        shift_cmd_.setZero();
      } else {
        cur_.to.x() = cur_.to_nom.x() + shift_.x();
        cur_.to.y() = cur_.to_nom.y() + shift_.y();
      }
    }

    rebuild(cmd);
    bool advanced = false;
    while (t >= cur_.t1 && !queue_.empty()) {
      cur_ = queue_.front();
      queue_.erase(queue_.begin());
      advanced = true;
    }
    if (advanced) {rebuild(cmd);}
  }

  // riferimento del piede k all'istante t (segmento corrente)
  WalkFootRef footRef(int k, double t) const
  {
    const GaitSeg & s = cur_;
    WalkFootRef out;
    out.p = s.pos[k];
    out.yaw = s.yaw[k];
    out.contact = true;
    out.load = 1.0;
    double tau = 1.0;
    if (s.t1 > s.t0) {
      tau = std::min(std::max((t - s.t0) / (s.t1 - s.t0), 0.0), 1.0);
    }
    if (s.swing == k) {
      const double T = s.t1 - s.t0;
      const double t2 = tau * tau, t3 = t2 * tau;
      const double sp = 10 * t3 - 15 * t3 * tau + 6 * t3 * t2;        // min-jerk
      const double sv = (30 * t2 - 60 * t3 + 30 * t2 * t2) / T;
      const double sa = (60 * tau - 180 * t2 + 120 * t3) / (T * T);
      const double b = tau * (1 - tau);
      const double hp = 64 * b * b * b;                               // campana 0..1..0
      const double hv = 192 * b * b * (1 - 2 * tau) / T;
      const double ha = 384 * b * ((1 - 2 * tau) * (1 - 2 * tau) - b) / (T * T);
      const Eigen::Vector3d d = s.to - s.from;
      out.p = s.from + d * sp;  out.p.z() += params.step_height * hp;
      out.v = d * sv;           out.v.z() += params.step_height * hv;
      out.a = d * sa;           out.a.z() += params.step_height * ha;
      out.yaw = s.yaw[k] + (s.yaw_to - s.yaw[k]) * sp;
      out.contact = false;
      out.load = 0.0;
      out.phase = tau;
    } else if (s.swing < 0) {
      if (s.lifting == k) {out.load = 1.0 - tau;}
      if (s.landed == k) {out.load = tau;}
    }
    return out;
  }

private:
  bool wantWalk(const VelocityCommand & c) const
  {
    return std::fabs(c.vx) > params.v_eps || std::fabs(c.vy) > params.v_eps ||
           std::fabs(c.wz) > params.w_eps;
  }

  static double clampd(double v, double lo, double hi) {return std::min(std::max(v, lo), hi);}

    // ricostruisce i segmenti futuri a partire da quello corrente
  void rebuild(const VelocityCommand & cmd)
  {
    queue_.clear();
    GaitSeg s = cur_;
    const double t_end = t_now_ + params.horizon;

    // il primo volo non ancora bloccato porta lo spostamento; i passi successivi lo seguono rigidamente
    bool used = (cur_.kind == SegKind::Swing && !cur_.frozen);
    cur_.adjustable = used;
    int guard = 0;
    while (s.t1 < t_end && guard < 64) {
      s = next(s, cmd);
      if (s.kind == SegKind::Swing && !used) {
        used = true;
        s.adjustable = true;
        s.to.x() = s.to_nom.x() + shift_.x();
        s.to.y() = s.to_nom.y() + shift_.y();
      }
      queue_.push_back(s);
      ++guard;
    }

    // quali posizioni dei piedi cambiano se cambia lo spostamento
    bool shf[2] = {false, false};
    bool seen = false;
    auto mark = [&](GaitSeg & q) {
        q.sh[0] = shf[0];
        q.sh[1] = shf[1];
        if (q.kind == SegKind::Swing) {
          if (q.adjustable) {seen = true;}
          if (seen) {shf[q.swing] = true;}
        }
      };
    mark(cur_);
    for (GaitSeg & q : queue_) {mark(q);}
  }

  // segmento di volo del piede foot: decide dove atterra
  void makeSwing(GaitSeg & s, int foot, const VelocityCommand & cmd, bool first, bool closing) const
  {
    s.kind = SegKind::Swing;
    s.swing = foot;
    s.closing = closing;
    s.t1 = s.t0 + params.t_ss;
    const int st = 1 - foot;
    s.from = s.pos[foot];

    double sigma;
    if (foot == 0) {
      sigma = 1.0;     // il sinistro sta a sinistra (+y)
    } else {
      sigma = -1.0;
    }

    double dx = 0.0, dy = sigma * w_, dyaw = 0.0;
    if (!closing) {
      const double T = params.t_ss + params.t_ds;
      double f;
      if (first) {
        f = 0.5;       // primo passo: mezzo passo
      } else {
        f = 1.0;
      }
      dx = clampd(cmd.vx * T * f, -params.max_back_x, params.max_step_x);
      const double vyT = clampd(cmd.vy * T * f, -params.max_step_y, params.max_step_y);
      const double mag = clampd(w_ + sigma * vyT, params.min_width, params.max_width);
      dy = sigma * mag;
      dyaw = clampd(cmd.wz * T * f, -params.max_step_yaw, params.max_step_yaw);
    }
    const double psi = s.yaw[st] + dyaw;
    const double c = std::cos(psi), sn = std::sin(psi);
    s.to = Eigen::Vector3d(
      s.pos[st].x() + c * dx - sn * dy,
      s.pos[st].y() + sn * dx + c * dy,
      s.pos[st].z());
    s.yaw_to = psi;
    s.to_nom = s.to;
  }

  // segmento che segue p
  GaitSeg next(const GaitSeg & p, const VelocityCommand & cmd) const
  {
    GaitSeg s;
    s.t0 = p.t1;
    s.pos[0] = p.pos[0];
    s.pos[1] = p.pos[1];
    s.yaw[0] = p.yaw[0];
    s.yaw[1] = p.yaw[1];
    if (p.swing >= 0) {          // il piede in volo e' atterrato dove era previsto
      s.pos[p.swing] = p.to;
      s.yaw[p.swing] = p.yaw_to;
    }

    switch (p.kind) {
      case SegKind::Stand:
        if (wantWalk(cmd)) {
          s.kind = SegKind::Shift;
          s.t1 = s.t0 + params.t_init;
          if (params.first_swing_left) {
            s.lifting = 0;
          } else {
            s.lifting = 1;
          }
        } else {
          s.kind = SegKind::Stand;
          s.t1 = s.t0 + params.t_stand;
        }
        break;

      case SegKind::Shift:
        makeSwing(s, p.lifting, cmd, true, false);
        break;

      case SegKind::Swing:
        if (p.closing) {
          s.kind = SegKind::Final;
          s.t1 = s.t0 + params.t_final;
          s.landed = p.swing;
        } else {
          s.kind = SegKind::Land;
          s.t1 = s.t0 + params.t_ds;
          s.landed = p.swing;
          s.lifting = 1 - p.swing;
        }
        break;

      case SegKind::Land:
        makeSwing(s, p.lifting, cmd, false, !wantWalk(cmd));
        break;

      case SegKind::Final:
        s.kind = SegKind::Stand;
        s.t1 = s.t0 + params.t_stand;
        break;
    }
    return s;
  }

  GaitSeg cur_;
  std::vector<GaitSeg> queue_;
  double w_ = 0.2;
  double t_now_ = 0.0;
  bool started_ = false;
  bool have_t_ = false;                                   // ho gia' un istante precedente per calcolare dt
  Eigen::Vector2d shift_ = Eigen::Vector2d::Zero();       // spostamento applicato adesso
  Eigen::Vector2d shift_cmd_ = Eigen::Vector2d::Zero();   // spostamento richiesto dall'MPC
  bool transfer_ok_ = true;      // cancello sullo stacco: il CoM e' sopra il piede d'appoggio
  double hold_t0_ = -1.0;        // istante in cui e' cominciata l'attesa (< 0 = non sta aspettando)
};
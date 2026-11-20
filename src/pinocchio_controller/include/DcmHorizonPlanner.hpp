#pragma once

// Riferimento del CoM "a orizzonte mobile" (sostituto provvisorio dell'MPC).
//
// A ogni aggiornamento:
//   1. dallo scheduler legge i segmenti dei prossimi secondi e costruisce lo ZMP di riferimento
//      (fermo sotto il piede d'appoggio in volo, trasferito da un piede all'altro in doppio appoggio);
//   2. calcola il DCM all'indietro su quell'orizzonte:  xi_i = zmp_i + (xi_{i+1} - zmp_i) e^{-w h};
//   3. avanza il CoM di riferimento di un passo verso il DCM:  c <- xi + (c - xi) e^{-w dt}.
// Il CoM parte dal suo valore attuale e non fa salti: l'orizzonte si sposta con il tempo.
// Quando ci sara' l'MPC prendera' il posto di questa classe con la stessa interfaccia.

#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Dense>

#include "GaitScheduler.hpp"

struct DcmHorizonParams
{
  double com_height = 0.65;   // altezza del CoM sopra il suolo [m]
  double zmp_dx = 0.035;      // ZMP rispetto alla caviglia, in avanti nel sistema del piede [m]
  double zmp_dy_in = 0.0;     // ZMP rispetto alla caviglia, verso l'interno [m]
  double h = 0.01;            // passo di campionamento dello ZMP nell'orizzonte [s]
  double g = 9.81;
  double tau_xi = 0.2;        // smorza i salti del piano (avvio, arresto, cambio di comando) [s]; 0 = off
};

class DcmHorizonPlanner
{
public:
  DcmHorizonParams params;

  // CoM iniziale (x,y), robot fermo
  void reset(const Eigen::Vector2d & c0)
  {
    c_ = c0;
    v_.setZero();
    a_.setZero();
    zmp_ = c0;
    hold_ = c0;
    delta_.setZero();
    ddelta_.setZero();
    have_prev_ = false;
    afterWalk_ = false;
    t_prev_ = -1.0;
    started_ = true;
  }

  // avanza il riferimento fino all'istante t
  void update(double t, const GaitScheduler & g)
  {
    if (!started_) {return;}
    if (t_prev_ < 0.0) {t_prev_ = t;}
    const double dt = t - t_prev_;
    t_prev_ = t;
    if (dt <= 0.0) {return;}

    const double w = std::sqrt(params.g / std::max(params.com_height, 0.2));
    const double h = params.h;
    const double e = std::exp(-w * h);

    // l'orizzonte e' quello che lo scheduler ha pronto
    double t_last = g.current().t1;
    if (!g.upcoming().empty()) {t_last = g.upcoming().back().t1;}
    const int n = std::max(static_cast<int>(std::ceil((t_last - t) / h)), 2) + 1;

    zs_.resize(n);
    xi_.resize(n);
    const SegKind ck = g.current().kind;
    if (ck == SegKind::Swing || ck == SegKind::Land || ck == SegKind::Final) {afterWalk_ = true;}
    // prima di aver camminato, in attesa il CoM resta dov'e' (lo ZMP di riferimento e' il CoM stesso);
    // dopo aver camminato, in attesa lo ZMP torna al centro dei piedi
    if (ck == SegKind::Stand && !afterWalk_) {hold_ = c_;}
    holdValid_ = (ck == SegKind::Stand || ck == SegKind::Shift) && !afterWalk_;
    for (int i = 0; i < n; ++i) {zs_[i] = zmpAt(g, t + i * h);}

    xi_[n - 1] = zs_[n - 1];
    for (int i = n - 2; i >= 0; --i) {xi_[i] = zs_[i] + (xi_[i + 1] - zs_[i]) * e;}

    // Salto del piano: quanto il DCM di adesso differisce da quello che il piano precedente
    // prevedeva per questo istante. Solo il salto viene smorzato, con un sistema del secondo ordine
    // criticamente smorzato (costante tau_xi): cosi' DCM, velocita' e accelerazione del riferimento
    // restano continui (niente gradino di accelerazione quando il piano cambia all'improvviso).
    // Quando il piano varia con continuita' lo ZMP del riferimento coincide con quello pianificato.
    const Eigen::Vector2d xi0 = xi_[0];
    Eigen::Vector2d xi_dot = w * (xi0 - zs_[0]);               // derivata del DCM secondo il piano
    if (params.tau_xi > 1e-6) {
      const double tau = params.tau_xi;
      if (have_prev_) {
        const Eigen::Vector2d pred = prev_xi0_ + w * (prev_xi0_ - prev_z0_) * dt;
        // la correzione evolve (delta'' = -2/tau delta' - delta/tau^2), poi assorbe il nuovo salto
        const double ee = std::exp(-dt / tau);
        const Eigen::Vector2d B = ddelta_ + delta_ / tau;
        const Eigen::Vector2d d1 = ee * (delta_ + B * dt);
        const Eigen::Vector2d dd1 = ee * (B - (delta_ + B * dt) / tau);
        delta_ = d1 - (xi0 - pred);
        ddelta_ = dd1 - w * (xi0 - pred);                      // salta anche la derivata del DCM del piano
      }
      xi_dot += ddelta_;
    } else {
      delta_.setZero();
      ddelta_.setZero();
    }
    prev_xi0_ = xi0;
    prev_z0_ = zs_[0];
    have_prev_ = true;
    const Eigen::Vector2d xi_t = xi0 + delta_;                 // DCM di riferimento

    // il CoM di riferimento avanza verso il DCM
    const double ed = std::exp(-w * dt);
    c_ = xi_t + (c_ - xi_t) * ed;
    v_ = w * (xi_t - c_);
    a_ = w * w * (c_ - xi_t) + w * xi_dot;                     // derivata di v
    zmp_ = c_ - a_ / (w * w);                                  // ZMP effettivo di questo riferimento
    zmp_plan_ = zs_[0];
  }

  const Eigen::Vector2d & com() const {return c_;}
  const Eigen::Vector2d & vcom() const {return v_;}
  const Eigen::Vector2d & acom() const {return a_;}
  const Eigen::Vector2d & zmp() const {return zmp_;}            // ZMP effettivo del riferimento
  const Eigen::Vector2d & zmpPlan() const {return zmp_plan_;}   // ZMP previsto dal piano
    // ZMP di riferimento di un segmento qualunque (serve all'MPC, che guarda segmenti futuri)
  Eigen::Vector2d zmpOfSegment(const GaitSeg & s, double tt) const {return zmpOfSeg(s, tt);}

private:
  // punto dove il piede foot sostiene il peso: caviglia + offset nel sistema del piede
  Eigen::Vector2d center(const GaitSeg & s, int foot) const
  {
    double sy;
    if (foot == 0) {
      sy = -1.0;      // sinistro: "interno" = -y
    } else {
      sy = 1.0;
    }
    const double c = std::cos(s.yaw[foot]), sn = std::sin(s.yaw[foot]);
    const double dx = params.zmp_dx, dy = sy * params.zmp_dy_in;
    return Eigen::Vector2d(
      s.pos[foot].x() + c * dx - sn * dy,
      s.pos[foot].y() + sn * dx + c * dy);
  }

  Eigen::Vector2d meanCenter(const GaitSeg & s) const {return 0.5 * (center(s, 0) + center(s, 1));}

  Eigen::Vector2d zmpOfSeg(const GaitSeg & s, double tt) const
  {
    double tau = 1.0;
    if (s.t1 > s.t0) {
      tau = std::min(std::max((tt - s.t0) / (s.t1 - s.t0), 0.0), 1.0);
    }
    const double t3 = tau * tau * tau;
    const double sp = 10 * t3 - 15 * t3 * tau + 6 * t3 * tau * tau;   // min-jerk

    Eigen::Vector2d z0, z1;
    switch (s.kind) {
      case SegKind::Stand:
        if (holdValid_) {
          return hold_;
        }
        return meanCenter(s);
      case SegKind::Shift:
        if (holdValid_) {
          z0 = hold_;
        } else {
          z0 = meanCenter(s);
        }
        z1 = center(s, 1 - s.lifting);
        break;
      case SegKind::Swing:
        return center(s, 1 - s.swing);
      case SegKind::Land:
        z0 = center(s, s.lifting);
        z1 = center(s, s.landed);
        break;
      case SegKind::Final:
        z0 = center(s, 1 - s.landed);
        z1 = meanCenter(s);
        break;
    }
    return z0 + (z1 - z0) * sp;
  }

  Eigen::Vector2d zmpAt(const GaitScheduler & g, double tt) const
  {
    const GaitSeg * s = &g.current();
    if (tt < s->t1) {return zmpOfSeg(*s, tt);}
    for (const GaitSeg & q : g.upcoming()) {
      s = &q;
      if (tt < q.t1) {break;}
    }
    return zmpOfSeg(*s, tt);
  }

  Eigen::Vector2d c_ = Eigen::Vector2d::Zero(), v_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d a_ = Eigen::Vector2d::Zero(), zmp_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d hold_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d zmp_plan_ = Eigen::Vector2d::Zero(), delta_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d ddelta_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d prev_xi0_ = Eigen::Vector2d::Zero(), prev_z0_ = Eigen::Vector2d::Zero();
  bool have_prev_ = false;
  bool afterWalk_ = false;
  std::vector<Eigen::Vector2d> zs_, xi_;
  double t_prev_ = -1.0;
  bool holdValid_ = false;
  bool started_ = false;
};
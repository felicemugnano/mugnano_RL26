#pragma once

// Generatore di camminata: dipende solo da Eigen.
//
//  - sequenza di passi in linea retta (piedi alternati, ultimo passo a piedi pari)
//  - riferimento di ZMP: fermo sotto il piede d'appoggio in appoggio singolo,
//    trasferito da un piede all'altro in doppio appoggio
//  - CoM dal modello a pendolo inverso lineare (LIPM) tramite il DCM:
//      xi = c + c_dot / w,   xi_dot = w (xi - zmp),   c_dot = -w (c - xi)
//    il DCM viene integrato all'indietro dalla condizione finale (robot fermo),
//    il CoM in avanti: la traiettoria e' dinamicamente coerente con lo ZMP.
//  - piede in volo: polinomio di quinto grado in x,y e campana in z
//
// Tutto viene precalcolato in plan(); sample(t) restituisce i riferimenti al tempo t.

#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Dense>

struct WalkParams
{
  int n_steps = 4;              // numero di passi (l'ultimo riporta i piedi pari)
  double step_length = 0.08;    // distanza tra due appoggi consecutivi [m]
  double step_height = 0.04;    // alzata massima del piede [m]
  double t_init = 1.0;          // spostamento iniziale del peso sul primo piede d'appoggio [s]
  double t_ss = 0.8;            // durata appoggio singolo [s]
  double t_ds = 0.3;            // durata doppio appoggio [s]
  double t_final = 1.0;         // ritorno finale del peso al centro [s]
  double t_settle = 1.0;        // attesa finale a ZMP fermo [s]
  double zmp_dx = 0.035;        // ZMP rispetto alla caviglia, in avanti [m] (centro della suola)
  double zmp_dy_in = 0.0;       // ZMP rispetto alla caviglia, verso l'interno [m]
  double com_height = 0.65;     // altezza del CoM sopra il suolo [m] (per w = sqrt(g/h))
  bool first_swing_left = false;
  double dt = 0.001;            // passo di campionamento interno [s]
  double g = 9.81;
  bool smooth_start = true;     // partenza senza gradino di velocita'
};

struct WalkFootRef
{
  Eigen::Vector3d p = Eigen::Vector3d::Zero();
  Eigen::Vector3d v = Eigen::Vector3d::Zero();
  Eigen::Vector3d a = Eigen::Vector3d::Zero();
  bool contact = true;
  double load = 1.0;       // 0..1: quota massima di carico ammessa (rampa in doppio appoggio)
  double phase = 0.0;   
};

struct WalkSample
{
  Eigen::Vector3d com = Eigen::Vector3d::Zero();
  Eigen::Vector3d vcom = Eigen::Vector3d::Zero();
  Eigen::Vector3d acom = Eigen::Vector3d::Zero();
  Eigen::Vector2d zmp = Eigen::Vector2d::Zero();
  WalkFootRef foot[2];          // 0 = sinistro, 1 = destro
  int step = 0;                 // indice del passo in corso (0 = fase iniziale)
  bool finished = false;
};

class WalkingPattern
{
public:
  bool planned() const {return !segs_.empty();}
  double duration() const {return T_;}

  // com0: CoM iniziale (fermo). pL, pR: posizione dei frame dei piedi (caviglie) a terra.
  void plan(
    const WalkParams & P, const Eigen::Vector3d & com0,
    const Eigen::Vector3d & pL, const Eigen::Vector3d & pR)
  {
    P_ = P;
    segs_.clear();
    com_z_ = com0.z();
    w_ = std::sqrt(P.g / std::max(P.com_height, 0.2));

    Eigen::Vector3d cur[2] = {pL, pR};
    const Eigen::Vector3d init[2] = {pL, pR};
    auto zmp_of = [&](int i) {
        // i = 0 sinistro (y > 0): "interno" = -y;  i = 1 destro: "interno" = +y
        const double sy = (i == 0) ? -1.0 : 1.0;
        return Eigen::Vector2d(cur[i].x() + P.zmp_dx, cur[i].y() + sy * P.zmp_dy_in);
      };

    int sw = P.first_swing_left ? 0 : 1;
    int st = 1 - sw;
    double t = 0.0;
    const int N = std::max(P.n_steps, 1);

    // fase iniziale: il peso va sul primo piede d'appoggio
    {
      Seg s;
      s.t0 = t; s.t1 = t + P.t_init; s.swing = -1;
      s.z0 = com0.head<2>(); s.z1 = zmp_of(st);
      s.pos[0] = cur[0]; s.pos[1] = cur[1];
      s.lifting = sw; s.landed = -1; s.step = 0;
      segs_.push_back(s); t = s.t1;
    }

    for (int k = 1; k <= N; ++k) {
      const double adv = (k < N) ? k * P.step_length : (N - 1) * P.step_length;
      Eigen::Vector3d to = cur[sw];
      to.x() = init[sw].x() + adv;

      Seg ss;                                   // appoggio singolo
      ss.t0 = t; ss.t1 = t + P.t_ss; ss.swing = sw;
      ss.z0 = zmp_of(st); ss.z1 = ss.z0;
      ss.pos[0] = cur[0]; ss.pos[1] = cur[1];
      ss.from = cur[sw]; ss.to = to; ss.step = k;
      segs_.push_back(ss); t = ss.t1;
      cur[sw] = to;

      Seg ds;                                   // doppio appoggio
      ds.swing = -1; ds.t0 = t; ds.step = k;
      ds.pos[0] = cur[0]; ds.pos[1] = cur[1];
      ds.z0 = zmp_of(st);
      ds.landed = sw;
      if (k < N) {
        ds.t1 = t + P.t_ds; ds.z1 = zmp_of(sw); ds.lifting = st;
      } else {
        ds.t1 = t + P.t_final; ds.z1 = 0.5 * (zmp_of(0) + zmp_of(1)); ds.lifting = -1;
      }
      segs_.push_back(ds); t = ds.t1;
      std::swap(sw, st);
    }
    // attesa finale a ZMP fermo: il CoM ha il tempo di raggiungere il centro
    {
      Seg s = segs_.back();
      s.t0 = t; s.t1 = t + P.t_settle; s.z0 = s.z1; s.landed = -1; s.lifting = -1;
      segs_.push_back(s); t = s.t1;
    }
    T_ = t;

    // --- campionamento dello ZMP, DCM all'indietro, CoM in avanti ---
    const int n = static_cast<int>(std::ceil(T_ / P.dt)) + 1;
    zmp_.resize(n); xi_.resize(n); c_.resize(n);
    for (int i = 0; i < n; ++i) {zmp_[i] = zmpAt(std::min(i * P.dt, T_));}
    const double e = std::exp(-w_ * P.dt);
      // passata all'indietro: dal robot fermo alla fine, ricava il punto di mira in ogni istante
      auto backward = [&]() {
          xi_[n - 1] = zmp_[n - 1];
          for (int i = n - 2; i >= 0; --i) {xi_[i] = zmp_[i] + (xi_[i + 1] - zmp_[i]) * e;}
        };
    backward();

    if (P.smooth_start) {
      // gobba di forma fissa, lunga quanto la fase iniziale
      const int nb = std::min(static_cast<int>(P.t_init / P.dt), n - 1);
      std::vector<double> b(n, 0.0), xb(n, 0.0);
      for (int i = 0; i < nb; ++i) {
        const double tau = static_cast<double>(i) / nb, q = tau * (1 - tau);
        b[i] = 64 * q * q * q;
      }
      // di quanto una gobba alta 1 sposta il punto di mira iniziale
      for (int i = n - 2; i >= 0; --i) {xb[i] = b[i] + (xb[i + 1] - b[i]) * e;}
      if (xb[0] > 1e-6) {
        // altezza che annulla la distanza iniziale tra punto di mira e CoM
        const Eigen::Vector2d A = (com0.head<2>() - xi_[0]) / xb[0];
        for (int i = 0; i < nb; ++i) {zmp_[i] += A * b[i];}
        backward();          // ricalcola con lo ZMP corretto
      }
    }
    c_[0] = com0.head<2>();
    for (int i = 0; i + 1 < n; ++i) {c_[i + 1] = xi_[i] + (c_[i] - xi_[i]) * e;}
  }

  WalkSample sample(double t) const
  {
    WalkSample out;
    if (segs_.empty()) {return out;}
    const double tc = std::min(std::max(t, 0.0), T_);
    out.finished = (t >= T_);

    // CoM (interpolazione lineare tra i campioni)
    const int n = static_cast<int>(c_.size());
    const double fi = tc / P_.dt;
    const int i0 = std::min(static_cast<int>(fi), n - 1);
    const int i1 = std::min(i0 + 1, n - 1);
    const double a = fi - i0;
    const Eigen::Vector2d c = (1 - a) * c_[i0] + a * c_[i1];
    const Eigen::Vector2d xi = (1 - a) * xi_[i0] + a * xi_[i1];
    const Eigen::Vector2d z = (1 - a) * zmp_[i0] + a * zmp_[i1];
    out.com << c.x(), c.y(), com_z_;
    out.vcom << w_ * (xi.x() - c.x()), w_ * (xi.y() - c.y()), 0.0;
    out.acom << w_ * w_ * (c.x() - z.x()), w_ * w_ * (c.y() - z.y()), 0.0;
    out.zmp = z;
    if (out.finished) {out.vcom.setZero(); out.acom.setZero();}

    // piedi
    const Seg & s = segAt(tc);
    out.step = s.step;
    const double tau = (s.t1 > s.t0) ? (tc - s.t0) / (s.t1 - s.t0) : 1.0;
    for (int k = 0; k < 2; ++k) {
      out.foot[k].p = s.pos[k];
      out.foot[k].contact = true;
      out.foot[k].load = 1.0;
    }
    if (s.swing >= 0) {
      const double T = s.t1 - s.t0;
      const double t2 = tau * tau, t3 = t2 * tau;
      const double sp = 10 * t3 - 15 * t3 * tau + 6 * t3 * t2;        // min-jerk
      const double sv = (30 * t2 - 60 * t3 + 30 * t2 * t2) / T;
      const double sa = (60 * tau - 180 * t2 + 120 * t3) / (T * T);
      const double b = tau * (1 - tau);
      const double hp = 64 * b * b * b;                               // campana 0..1..0
      const double hv = 192 * b * b * (1 - 2 * tau) / T;
      const double ha = 384 * b * ((1 - 2 * tau) * (1 - 2 * tau) - b) / (T * T);
      WalkFootRef & f = out.foot[s.swing];
      const Eigen::Vector3d d = s.to - s.from;
      f.p = s.from + d * sp;  f.p.z() += P_.step_height * hp;
      f.v = d * sv;           f.v.z() += P_.step_height * hv;
      f.a = d * sa;           f.a.z() += P_.step_height * ha;
      f.contact = false;
      f.load = 0.0;
      f.phase = tau;
    } else if (!out.finished) {
      if (s.lifting >= 0) {out.foot[s.lifting].load = 1.0 - tau;}
      if (s.landed >= 0) {out.foot[s.landed].load = tau;}
    }
    return out;
  }

private:
  struct Seg
  {
    double t0 = 0, t1 = 0;
    int swing = -1;                 // piede in volo (-1 = doppio appoggio)
    int lifting = -1, landed = -1;  // in doppio appoggio: piede che sta per alzarsi / appena atterrato
    int step = 0;
    Eigen::Vector2d z0, z1;         // ZMP a inizio e fine segmento
    Eigen::Vector3d pos[2];         // posizione dei piedi a terra nel segmento
    Eigen::Vector3d from, to;       // traiettoria del piede in volo
  };

  const Seg & segAt(double t) const
  {
    for (const Seg & s : segs_) {if (t < s.t1) {return s;}}
    return segs_.back();
  }

  Eigen::Vector2d zmpAt(double t) const
  {
    const Seg & s = segAt(t);
    double tau = (s.t1 > s.t0) ? (t - s.t0) / (s.t1 - s.t0) : 1.0;
    tau = std::min(std::max(tau, 0.0), 1.0);
    const double t3 = tau * tau * tau;
    const double sp = 10 * t3 - 15 * t3 * tau + 6 * t3 * tau * tau;
    return s.z0 + (s.z1 - s.z0) * sp;
  }

  WalkParams P_;
  std::vector<Seg> segs_;
  std::vector<Eigen::Vector2d> zmp_, xi_, c_;
  double T_ = 0.0, w_ = 3.9, com_z_ = 0.0;
};
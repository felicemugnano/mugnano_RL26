#pragma once

// MPC del pendolo lineare (LIPM) con retroazione dallo stato misurato e correzione dei passi.
// Per ogni asse (x, y, indipendenti) si risolve un QP sulle variabili
//     u = [ z_0 ... z_{N-1} , d ]
//   z_k : ZMP nell'intervallo k (costante a tratti, passo T)
//   d   : spostamento rigido dei prossimi appoggi rispetto alla geometria attuale dello scheduler

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <vector>
#include <Eigen/Dense>
#include <proxsuite/proxqp/dense/dense.hpp>

#include "GaitScheduler.hpp"
#include "DcmHorizonPlanner.hpp"

struct DcmMpcParams
{
  double T = 0.05;            // passo dell'MPC [s]
  int N = 32;                 // numero di passi (orizzonte T*N = 1.6 s)
  double period = 0.02;       // ogni quanto si risolve il QP [s]
  double feedback = 0.5;      // 0 = ignora la misura, 1 = riparte dalla misura
  double feedback_vel = 0.0;  // velocita': 0 = ignora la velocita' misurata (rumorosa), 1 = la usa tutta
  double w_zmp = 1.0;         // ZMP vicino al riferimento
  double w_dzmp = 0.3;        // variazione dello ZMP tra due passi
  double w_xi = 20.0;         // DCM vicino al nominale (ogni passo)
  double w_term = 200.0;      // DCM finale
  double w_shift = 5.0;       // spostamento totale dei passi
  double w_dshift = 1.0;      // variazione dello spostamento
  double sole_x_min = -0.03;  // suola utile rispetto alla caviglia [m]
  double sole_x_max = 0.09;
  double sole_y = 0.025;       // semi-larghezza laterale
  bool adjust = true;         // se false i passi non si spostano
  double foot_feedback = 1.0; // 0 = usa i piedi pianificati, 1 = usa i piedi misurati
  double max_foot_corr = 0.05; // correzione massima della posizione di un piede [m]
};

struct DcmMpcDebug
{
  double psi = 0.0;
  double z[2] = {0.0, 0.0};        // ZMP scelto (passo 0)
  double zr[2] = {0.0, 0.0};       // ZMP di riferimento (passo 0)
  double lo[2] = {0.0, 0.0};       // limiti della suola (passo 0)
  double hi[2] = {0.0, 0.0};
  double xi_err[2] = {0.0, 0.0};   // DCM misurato - DCM nominale
  double d[2] = {0.0, 0.0};        // spostamento scelto
  bool adjust = false;
  double dfoot[2][2] = {{0.0, 0.0}, {0.0, 0.0}};  // correzione del piede f, asse e (sistema MPC)
};

class DcmMpc
{
public:
  DcmMpcParams params;
  double com_height = 0.65;
  double g = 9.81;

  void reset(const Eigen::Vector2d & c0)
  {
    c_ = c0;
    v_.setZero();
    a_.setZero();
    zmp_ = c0;
    have_sol_ = false;
    t_last_ = -1e9;
    shift_cmd_.setZero();
    foot_valid_ = false;
  }

  const Eigen::Vector2d & com() const {return c_;}
  const Eigen::Vector2d & vcom() const {return v_;}
  const Eigen::Vector2d & acom() const {return a_;}
  const Eigen::Vector2d & zmp() const {return zmp_;}
  const Eigen::Vector2d & shiftCommand() const {return shift_cmd_;}
  double lastSolveMs() const {return solve_ms_;}
  int failures() const {return fails_;}
  const DcmMpcDebug & debug() const {return dbg_;}

    // posizioni misurate delle caviglie (mondo), da chiamare prima di update()
  void setFootMeasurement(const Eigen::Vector2d & pL, const Eigen::Vector2d & pR)
  {
    foot_meas_[0] = pL;
    foot_meas_[1] = pR;
    foot_valid_ = true;
  }

  // sched deve essere gia' aggiornato a t; nom e' il pianificatore nominale (ZMP di riferimento)
  void update(
    double t, GaitScheduler & sched, const DcmHorizonPlanner & nom,
    const Eigen::Vector2d & meas_c, const Eigen::Vector2d & meas_v, bool meas_valid)
  {
    if (t - t_last_ >= params.period || !have_sol_) {
      solve(t, sched, nom, meas_c, meas_v, meas_valid);
      t_last_ = t;
    }
    sample(t);
  }

private:
    // dati dell'orizzonte per un asse (indice k = passo dell'MPC)
  struct Axis
  {
    std::vector<double> zr;      // ZMP di riferimento
    std::vector<double> lo, hi;  // limiti della suola
    std::vector<double> s_z;     // di quanto si sposta zr se lo spostamento vale 1
    std::vector<double> s_lo, s_hi;  // idem per i limiti (0 o 1)
    std::vector<double> xin;     // DCM nominale (N+1 valori)
  };

    void buildReferences(
    double t, GaitScheduler & sched, const DcmHorizonPlanner & nom, Axis * ax,
    Eigen::Vector2d * dfoot) const
  {
    const int N = params.N;
    const double T = params.T;
    const double w = std::sqrt(g / std::max(com_height, 0.2));
    const double ee = std::exp(-w * T);
    const Eigen::Rotation2Dd Rw2h(-psi_);
    const Eigen::Rotation2Dd Rh2w(psi_);
    // lo spostamento "1" e' nelle direzioni del sistema ruotato, espresso nel mondo
    const Eigen::Vector2d one_w = Rh2w * Eigen::Vector2d(1.0, 1.0);

    for (int e = 0; e < 2; ++e) {
      ax[e].zr.assign(N, 0.0);
      ax[e].lo.assign(N, 0.0);
      ax[e].hi.assign(N, 0.0);
      ax[e].s_z.assign(N, 0.0);
      ax[e].s_lo.assign(N, 0.0);
      ax[e].s_hi.assign(N, 0.0);
      ax[e].xin.assign(N + 1, 0.0);
    }
    // correzione con la posizione misurata dei piedi che adesso sono a terra
    const GaitSeg & cur = sched.current();
    const double gf = std::min(std::max(params.foot_feedback, 0.0), 1.0);
    Eigen::Vector2d cur_pos[2];
    Eigen::Vector2d delta_w[2] = {Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()};
    for (int f = 0; f < 2; ++f) {
      cur_pos[f] = Eigen::Vector2d(cur.pos[f].x(), cur.pos[f].y());
      if (foot_valid_ && f != cur.swing) {
        Eigen::Vector2d d = foot_meas_[f] - cur_pos[f];
        const double n = d.norm();
        if (n > params.max_foot_corr) {d *= params.max_foot_corr / n;}
        delta_w[f] = gf * d;
      }
    }
    for (int f = 0; f < 2; ++f) {dfoot[f] = delta_w[f];}

    for (int k = 0; k < N; ++k) {
      const double tm = t + (k + 0.5) * T;                 // a meta' dell'intervallo
      GaitSeg sg = sched.segmentAt(tm);
      for (int f = 0; f < 2; ++f) {
        if (f == sg.swing) {continue;}
        const Eigen::Vector2d p(sg.pos[f].x(), sg.pos[f].y());
        if ((p - cur_pos[f]).norm() < 1e-6) {
          sg.pos[f].x() += delta_w[f].x();
          sg.pos[f].y() += delta_w[f].y();
        }
      }
      Eigen::Vector2d pos_h[2];
      for (int f = 0; f < 2; ++f) {
        pos_h[f] = Rw2h * Eigen::Vector2d(sg.pos[f].x(), sg.pos[f].y());
      }
      const Eigen::Vector2d z = Rw2h * nom.zmpOfSegment(sg, tm);

      // stessa cosa con i piedi traslati di 1 m: la differenza e' la sensibilita' allo spostamento
      GaitSeg sg1 = sg;
      for (int f = 0; f < 2; ++f) {
        if (sg.sh[f]) {
          sg1.pos[f].x() += one_w.x();
          sg1.pos[f].y() += one_w.y();
        }
      }
      const Eigen::Vector2d z1 = Rw2h * nom.zmpOfSegment(sg1, tm);

      for (int e = 0; e < 2; ++e) {
        ax[e].zr[k] = z[e];
        ax[e].s_z[k] = z1[e] - z[e];

        double lo_off, hi_off;
        if (e == 0) {
          lo_off = params.sole_x_min;
          hi_off = params.sole_x_max;
        } else {
          lo_off = -params.sole_y;
          hi_off = params.sole_y;
        }
        // piedi che sostengono il peso in questo segmento
        double lo = 1e9, hi = -1e9;
        int flo = 0, fhi = 0;
        for (int f = 0; f < 2; ++f) {
          if (f == sg.swing) {continue;}
          const double base = pos_h[f][e];
          if (base + lo_off < lo) {lo = base + lo_off; flo = f;}
          if (base + hi_off > hi) {hi = base + hi_off; fhi = f;}
        }
        ax[e].lo[k] = lo;
        ax[e].hi[k] = hi;
        if (sg.sh[flo]) {ax[e].s_lo[k] = 1.0;}
        if (sg.sh[fhi]) {ax[e].s_hi[k] = 1.0;}
      }
    }

    // DCM nominale: all'indietro dallo ZMP nominale, a partire dall'ultimo
    for (int e = 0; e < 2; ++e) {
      ax[e].xin[N] = ax[e].zr[N - 1];
      for (int k = N - 1; k >= 0; --k) {
        ax[e].xin[k] = ax[e].zr[k] + (ax[e].xin[k + 1] - ax[e].zr[k]) * ee;
      }
    }
  }

    void solve(
    double t, GaitScheduler & sched, const DcmHorizonPlanner & nom,
    const Eigen::Vector2d & meas_c, const Eigen::Vector2d & meas_v, bool meas_valid)
  {
    const int N = params.N;
    const double T = params.T;
    const double w = std::sqrt(g / std::max(com_height, 0.2));
    const double ch = std::cosh(w * T), sh = std::sinh(w * T);
    {
      const GaitSeg & sgh = sched.segmentAt(t + 0.5 * N * T);
      psi_ = 0.5 * (sgh.yaw[0] + sgh.yaw[1]);
    }
    const Eigen::Rotation2Dd Rw2h(-psi_);   // mondo -> MPC
    const Eigen::Rotation2Dd Rh2w(psi_);    // MPC -> mondo
    // 1. stato iniziale: riferimento precedente, corretto con la misura
    Eigen::Vector2d c0 = c_, v0 = v_;
    if (!have_sol_) {
      c0 = meas_c;
      v0.setZero();
    } else if (meas_valid) {
      const double a = std::min(std::max(params.feedback, 0.0), 1.0);
      const double b = std::min(std::max(params.feedback_vel, 0.0), 1.0);
      c0 = c_ + a * (meas_c - c_);
      v0 = v_ + b * (meas_v - v_);
    }
    c0 = Rw2h * c0;
    v0 = Rw2h * v0;

    // 2. riferimenti sull'orizzonte
    Axis ax[2];
    Eigen::Vector2d dfoot_w[2];
    buildReferences(t, sched, nom, ax, dfoot_w);

    // la correzione dei passi ha senso solo se nell'orizzonte c'e' un volo regolabile
    bool can_adjust = params.adjust;
    bool any = false;
    for (int k = 0; k < N; ++k) {
      if (ax[0].s_z[k] != 0.0 || ax[1].s_z[k] != 0.0) {any = true;}
    }
    if (!any) {can_adjust = false;}

    const Eigen::Vector2d sft = Rw2h * sched.shift();
    const double dmax = sched.params.max_shift;
    const auto t_start = std::chrono::steady_clock::now();

    Eigen::Vector2d d_sol = Eigen::Vector2d::Zero();
    sol_z_.assign(2, std::vector<double>(N, 0.0));

    // 3. un QP per asse
    for (int e = 0; e < 2; ++e) {
      const int n = N + 1;                       // z_0..z_{N-1}, d

      // predizione: c_k e v_k = parte libera + parte che dipende dagli z
      Eigen::MatrixXd Cc = Eigen::MatrixXd::Zero(N + 1, N);
      Eigen::MatrixXd Cv = Eigen::MatrixXd::Zero(N + 1, N);
      Eigen::VectorXd c_free(N + 1), v_free(N + 1);
      c_free[0] = c0[e];
      v_free[0] = v0[e];
      for (int k = 0; k < N; ++k) {
        c_free[k + 1] = ch * c_free[k] + sh / w * v_free[k];
        v_free[k + 1] = w * sh * c_free[k] + ch * v_free[k];
        for (int j = 0; j <= k; ++j) {
          const double cj = Cc(k, j), vj = Cv(k, j);
          Cc(k + 1, j) = ch * cj + sh / w * vj;
          Cv(k + 1, j) = w * sh * cj + ch * vj;
        }
        Cc(k + 1, k) += (1 - ch);
        Cv(k + 1, k) += -w * sh;
      }

      // costo: somma di residui pesati  wt * (m.u - rhs)^2
      Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n, n);
      Eigen::VectorXd gv = Eigen::VectorXd::Zero(n);
      auto addRes = [&](const Eigen::VectorXd & m, double rhs, double wt) {
          H += 2.0 * wt * m * m.transpose();
          gv += -2.0 * wt * rhs * m;
        };

      for (int k = 0; k < N; ++k) {
        // ZMP vicino al riferimento (che si sposta con d)
        Eigen::VectorXd m = Eigen::VectorXd::Zero(n);
        m[k] = 1.0;
        m[N] = -ax[e].s_z[k];
        addRes(m, ax[e].zr[k], params.w_zmp);
        // variazione dello ZMP tra due passi
        if (k > 0) {
          Eigen::VectorXd md = Eigen::VectorXd::Zero(n);
          md[k] = 1.0;
          md[k - 1] = -1.0;
          addRes(md, 0.0, params.w_dzmp);
        }
      }
      for (int k = 1; k <= N; ++k) {
        // DCM vicino al nominale; peso maggiore alla fine
        Eigen::VectorXd m = Eigen::VectorXd::Zero(n);
        m.head(N) = Cc.row(k).transpose() + Cv.row(k).transpose() / w;
        m[N] = -ax[e].s_z[k - 1];
        const double rhs = ax[e].xin[k] - (c_free[k] + v_free[k] / w);
        double wt = params.w_xi;
        if (k == N) {wt = params.w_term;}
        addRes(m, rhs, wt);
      }
      {
        // spostamento: totale (sft + d) piccolo, e poco diverso da quello applicato
        Eigen::VectorXd m = Eigen::VectorXd::Zero(n);
        m[N] = 1.0;
        addRes(m, -sft[e], params.w_shift);
        addRes(m, 0.0, params.w_dshift);
      }
      H += 1e-6 * Eigen::MatrixXd::Identity(n, n);

      // vincoli:  lo_k + s_lo d <= z_k   e   z_k <= hi_k + s_hi d   e   |sft + d| <= max_shift
      Eigen::MatrixXd Cm = Eigen::MatrixXd::Zero(2 * N + 1, n);
      Eigen::VectorXd lo = Eigen::VectorXd::Zero(2 * N + 1);
      Eigen::VectorXd up = Eigen::VectorXd::Zero(2 * N + 1);
      for (int k = 0; k < N; ++k) {
        Cm(k, k) = 1.0;
        Cm(k, N) = -ax[e].s_lo[k];
        lo[k] = ax[e].lo[k];
        up[k] = 1e9;
        Cm(N + k, k) = 1.0;
        Cm(N + k, N) = -ax[e].s_hi[k];
        lo[N + k] = -1e9;
        up[N + k] = ax[e].hi[k];
      }
      Cm(2 * N, N) = 1.0;
      if (can_adjust) {
        lo[2 * N] = -dmax - sft[e];
        up[2 * N] = dmax - sft[e];
      } else {
        lo[2 * N] = 0.0;
        up[2 * N] = 0.0;
      }

      proxsuite::proxqp::dense::QP<double> qp(n, 0, 2 * N + 1);
      qp.settings.eps_abs = 1e-6;
      qp.settings.verbose = false;
      qp.init(H, gv, std::nullopt, std::nullopt, Cm, lo, up);
      qp.solve();
      Eigen::VectorXd u = qp.results.x;
      if (qp.results.info.status != proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED) {
        ++fails_;                                   // ripiego: ZMP nominale nei limiti, nessuno spostamento
        for (int k = 0; k < N; ++k) {
          u[k] = std::min(std::max(ax[e].zr[k], ax[e].lo[k]), ax[e].hi[k]);
        }
        u[N] = 0.0;
      }
      for (int k = 0; k < N; ++k) {sol_z_[e][k] = u[k];}
      d_sol[e] = u[N];
      dbg_.z[e] = sol_z_[e][0];
      dbg_.zr[e] = ax[e].zr[0];
      dbg_.lo[e] = ax[e].lo[0];
      dbg_.hi[e] = ax[e].hi[0];
      dbg_.xi_err[e] = (c0[e] + v0[e] / w) - ax[e].xin[0];
      dbg_.d[e] = u[N];
    }
    for (int f = 0; f < 2; ++f) {
      const Eigen::Vector2d dh = Rw2h * dfoot_w[f];
      dbg_.dfoot[f][0] = dh.x();
      dbg_.dfoot[f][1] = dh.y();
    }
    dbg_.psi = psi_;
    dbg_.adjust = can_adjust;
    solve_ms_ = 1000.0 * std::chrono::duration<double>(
      std::chrono::steady_clock::now() - t_start).count();

    // 4. comando di spostamento allo scheduler
    if (params.adjust) {
      shift_cmd_ = Rh2w * (sft + d_sol);
      sched.setShiftCommand(shift_cmd_);
    }

    // 5. stati lungo la soluzione, per il campionamento a 1 kHz
    ts_ = t;
    xs_.assign(N + 1, Eigen::Matrix<double, 4, 1>::Zero());
    for (int e = 0; e < 2; ++e) {
      double c = c0[e], v = v0[e];
      for (int k = 0; k <= N; ++k) {
        xs_[k][e] = c;
        xs_[k][2 + e] = v;
        if (k < N) {
          const double z = sol_z_[e][k];
          const double cn = ch * c + sh / w * v + (1 - ch) * z;
          const double vn = w * sh * c + ch * v - w * sh * z;
          c = cn;
          v = vn;
        }
      }
    }
    have_sol_ = true;
  }

    // traiettoria del CoM all'istante t, dall'ultima soluzione
  void sample(double t)
  {
    const int N = params.N;
    const double T = params.T;
    const double w = std::sqrt(g / std::max(com_height, 0.2));

    double s = (t - ts_) / T;
    if (s < 0.0) {s = 0.0;}
    int k = static_cast<int>(std::floor(s));
    if (k > N - 1) {k = N - 1;}
    const double tau = std::min(t - ts_ - k * T, T);

    for (int e = 0; e < 2; ++e) {
      const double z = sol_z_[e][k];
      const double c0 = xs_[k][e], v0 = xs_[k][2 + e];
      const double chh = std::cosh(w * tau), shh = std::sinh(w * tau);
      c_[e] = z + (c0 - z) * chh + v0 / w * shh;
      v_[e] = w * (c0 - z) * shh + v0 * chh;
      a_[e] = w * w * (c_[e] - z);
      zmp_[e] = z;
    }
    const Eigen::Rotation2Dd Rh2w(psi_);
    c_ = Rh2w * c_;
    v_ = Rh2w * v_;
    a_ = Rh2w * a_;
    zmp_ = Rh2w * zmp_;
  }

  Eigen::Vector2d c_ = Eigen::Vector2d::Zero(), v_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d a_ = Eigen::Vector2d::Zero(), zmp_ = Eigen::Vector2d::Zero();
  Eigen::Vector2d shift_cmd_ = Eigen::Vector2d::Zero();
  std::vector<std::vector<double>> sol_z_;               // ZMP ottimo per asse e per passo
  std::vector<Eigen::Matrix<double, 4, 1>> xs_;          // stato lungo la soluzione (c, v)
  double ts_ = 0.0, t_last_ = -1e9, solve_ms_ = 0.0;
  bool have_sol_ = false;
  int fails_ = 0;
  double psi_ = 0.0;   // angolo del sistema di riferimento del MPC [rad]
  DcmMpcDebug dbg_;
  Eigen::Vector2d foot_meas_[2] = {Eigen::Vector2d::Zero(), Eigen::Vector2d::Zero()};
  bool foot_valid_ = false;
};
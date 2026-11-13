#pragma once
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <OsqpEigen/OsqpEigen.h>

#include <initializer_list>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

namespace wbc
{

using Vec12 = Eigen::Matrix<double, 12, 1>;

struct Task
{
  Eigen::MatrixXd J;     // nt x nv
  Eigen::VectorXd rhs;   // acc_des - Jdot*v   (nt)
  Eigen::VectorXd w;     // pesi per riga (nt)
};

struct Input
{
  // Dinamica
  Eigen::MatrixXd M;        // nv x nv
  Eigen::VectorXd h;        // nv  (Coriolis + gravita')
  Eigen::MatrixXd B;        // nv x na   B = [0_{6xna}; P], vedi buildSelection()
  Eigen::VectorXd tau_max;  // na

  // Contatti: Jc = [J_sx; J_dx] (12 x nv), LOCAL nel frame suola (origine al centro suola)
  Eigen::MatrixXd Jc;
  Eigen::VectorXd contact_rhs;  // 12: acc_des_contatto - Jdot*v (di solito -Jdot v - Kp e - Kd v)
  bool stance[2]{true, true};

  // Task impilati
  std::vector<Task> tasks;

  // Forza misurata (frame suola, compensata) -> costo soft sulla lambda dei piedi in stance
  Vec12 lambda_meas{Vec12::Zero()};
  bool use_force_feedback{false};
  double w_lambda_meas{1e-3};

  // Attrito e geometria piede (frame suola centrato sul poligono d'appoggio)
  double mu{0.5};
  double half_length{0.085};  // semi-lunghezza (x)
  double half_width{0.030};   // semi-larghezza (y)
  double fz_min{0.0};

  // Regolarizzazioni
  double reg_ddq{1e-5};
  double reg_tau{1e-5};
  double reg_lambda{1e-7};
};

// B = [0; P] con P che porta tau (ordine ros2_control) nell'ordine v di Pinocchio.
// ctrl_to_v[i] = indice in v del giunto i (RobotModel::ctrl_to_v_). Cosi' tau esce
// gia' nell'ordine dei comandi e non serve piu' tauPinToControl().
inline Eigen::MatrixXd buildSelection(int nv, const std::vector<int> & ctrl_to_v)
{
  Eigen::MatrixXd B = Eigen::MatrixXd::Zero(nv, ctrl_to_v.size());
  for (size_t i = 0; i < ctrl_to_v.size(); ++i) {B(ctrl_to_v[i], i) = 1.0;}
  return B;
}

class WholeBodyQP
{
public:
  bool solve(const Input & in, Eigen::VectorXd & tau, Vec12 & lambda_opt)
  {
    using Mat = Eigen::MatrixXd;
    using Vec = Eigen::VectorXd;
    constexpr double kInf = OsqpEigen::INFTY;
    constexpr int nc = 12;

    const int nv = in.M.rows();
    const int na = in.B.cols();
    if (in.M.cols() != nv || in.h.size() != nv || in.B.rows() != nv ||
      in.Jc.rows() != nc || in.Jc.cols() != nv || in.contact_rhs.size() != nc ||
      in.tau_max.size() != na || in.mu <= 0.0 || in.half_length <= 0.0 || in.half_width <= 0.0)
    {
      throw std::invalid_argument("WholeBodyQP: dimensioni o parametri non validi");
    }

    const int iq = 0, it = nv, il = nv + na;
    const int nz = nv + na + nc;
    const int ncon = nv + nc + 22 + nc + na;  // dinamica, contatto, attrito, box lambda, tau

    // ---------------- costo ----------------
    Mat H = Mat::Zero(nz, nz);
    Vec g = Vec::Zero(nz);

    for (const auto & t : in.tasks) {
      if (t.J.cols() != nv || t.rhs.size() != t.J.rows() || t.w.size() != t.J.rows()) {
        throw std::invalid_argument("WholeBodyQP: task con dimensioni incoerenti");
      }
      const Mat JtW = t.J.transpose() * t.w.asDiagonal();
      H.block(iq, iq, nv, nv) += JtW * t.J;
      g.segment(iq, nv) -= JtW * t.rhs;
    }
    H.block(iq, iq, nv, nv).diagonal().array() += in.reg_ddq;
    H.block(it, it, na, na).diagonal().array() += in.reg_tau;
    H.block(il, il, nc, nc).diagonal().array() += in.reg_lambda;

    if (in.use_force_feedback) {
      for (int f = 0; f < 2; ++f) {
        if (!in.stance[f]) {continue;}
        for (int k = 0; k < 6; ++k) {
          const int c = il + 6 * f + k;
          H(c, c) += in.w_lambda_meas;
          g(c) -= in.w_lambda_meas * in.lambda_meas(6 * f + k);
        }
      }
    }

    // ---------------- vincoli ----------------
    Mat A = Mat::Zero(ncon, nz);
    Vec lo = Vec::Zero(ncon), up = Vec::Zero(ncon);
    int row = 0;

    // dinamica: M ddq - B tau - Jc^T lambda = -h
    A.block(row, iq, nv, nv) = 0.5 * (in.M + in.M.transpose());
    A.block(row, it, nv, na) = -in.B;
    A.block(row, il, nv, nc) = -in.Jc.transpose();
    lo.segment(row, nv) = -in.h;
    up.segment(row, nv) = -in.h;
    row += nv;

    // contatto: stance -> Jc_f ddq = contact_rhs_f ; swing -> libero
    for (int f = 0; f < 2; ++f) {
      A.block(row, iq, 6, nv) = in.Jc.middleRows(6 * f, 6);
      if (in.stance[f]) {
        lo.segment(row, 6) = in.contact_rhs.segment(6 * f, 6);
        up.segment(row, 6) = in.contact_rhs.segment(6 * f, 6);
      } else {
        lo.segment(row, 6).setConstant(-kInf);
        up.segment(row, 6).setConstant(kInf);
      }
      row += 6;
    }

    // attrito + CoP + yaw, per piede (lambda = [fx fy fz mx my mz] nel frame suola)
    using Entry = std::pair<int, double>;
    auto addRow = [&](std::initializer_list<Entry> e, double l, double u)
      {
        for (const auto & p : e) {A(row, p.first) = p.second;}
        lo(row) = l;
        up(row) = u;
        ++row;
      };
    const double yaw_gain = in.mu * (in.half_length + in.half_width);
    for (int f = 0; f < 2; ++f) {
      const int l = il + 6 * f;
      addRow({{l + 2, 1.0}}, in.fz_min, kInf);
      addRow({{l + 0, -1.0}, {l + 2, in.mu}}, 0.0, kInf);
      addRow({{l + 0, 1.0}, {l + 2, in.mu}}, 0.0, kInf);
      addRow({{l + 1, -1.0}, {l + 2, in.mu}}, 0.0, kInf);
      addRow({{l + 1, 1.0}, {l + 2, in.mu}}, 0.0, kInf);
      addRow({{l + 3, -1.0}, {l + 2, in.half_width}}, 0.0, kInf);    // |mx| <= w fz
      addRow({{l + 3, 1.0}, {l + 2, in.half_width}}, 0.0, kInf);
      addRow({{l + 4, -1.0}, {l + 2, in.half_length}}, 0.0, kInf);   // |my| <= L fz
      addRow({{l + 4, 1.0}, {l + 2, in.half_length}}, 0.0, kInf);
      addRow({{l + 5, -1.0}, {l + 2, yaw_gain}}, 0.0, kInf);
      addRow({{l + 5, 1.0}, {l + 2, yaw_gain}}, 0.0, kInf);
    }

    // box su lambda: swing -> lambda = 0 (mantiene la struttura del problema)
    for (int f = 0; f < 2; ++f) {
      for (int k = 0; k < 6; ++k) {
        A(row, il + 6 * f + k) = 1.0;
        lo(row) = in.stance[f] ? -kInf : 0.0;
        up(row) = in.stance[f] ? kInf : 0.0;
        ++row;
      }
    }

    // limiti di coppia
    for (int i = 0; i < na; ++i) {
      A(row, it + i) = 1.0;
      lo(row) = -in.tau_max(i);
      up(row) = in.tau_max(i);
      ++row;
    }
    if (row != ncon) {throw std::runtime_error("WholeBodyQP: errore di assemblaggio");}

    // ---------------- OSQP ----------------
    const Eigen::SparseMatrix<double> Hs = toSparse(H, true);
    const Eigen::SparseMatrix<double> As = toSparse(A, false);

    if (!solver_ || nz_ != nz || ncon_ != ncon) {
      solver_ = std::make_unique<OsqpEigen::Solver>();
      solver_->settings()->setVerbosity(false);
      solver_->settings()->setWarmStart(true);
      solver_->settings()->setAbsoluteTolerance(1e-4);
      solver_->settings()->setRelativeTolerance(1e-4);
      solver_->settings()->setMaxIteration(4000);
      solver_->data()->setNumberOfVariables(nz);
      solver_->data()->setNumberOfConstraints(ncon);
      if (!solver_->data()->setHessianMatrix(Hs) || !solver_->data()->setGradient(g) ||
        !solver_->data()->setLinearConstraintsMatrix(As) ||
        !solver_->data()->setLowerBound(lo) || !solver_->data()->setUpperBound(up) ||
        !solver_->initSolver())
      {
        solver_.reset();
        return false;
      }
      nz_ = nz;
      ncon_ = ncon;
    } else {
      if (!solver_->updateHessianMatrix(Hs) || !solver_->updateGradient(g) ||
        !solver_->updateLinearConstraintsMatrix(As) || !solver_->updateBounds(lo, up))
      {
        return false;
      }
    }

    if (solver_->solveProblem() != OsqpEigen::ErrorExitFlag::NoError) {return false;}
    const auto st = solver_->getStatus();
    if (st != OsqpEigen::Status::Solved && st != OsqpEigen::Status::SolvedInaccurate) {
      return false;
    }

    const Vec z = solver_->getSolution();
    tau = z.segment(it, na);
    lambda_opt = z.segment(il, nc);
    return true;
  }

  void reset() {solver_.reset();}

private:
  static Eigen::SparseMatrix<double> toSparse(const Eigen::MatrixXd & m, bool upper_only)
  {
    std::vector<Eigen::Triplet<double>> t;
    t.reserve(static_cast<size_t>(m.size()));
    for (int i = 0; i < m.rows(); ++i) {
      for (int j = upper_only ? i : 0; j < m.cols(); ++j) {t.emplace_back(i, j, m(i, j));}
    }
    Eigen::SparseMatrix<double> s(m.rows(), m.cols());
    s.setFromTriplets(t.begin(), t.end());
    s.makeCompressed();
    return s;
  }

  std::unique_ptr<OsqpEigen::Solver> solver_;
  int nz_{-1}, ncon_{-1};
};

}  // namespace wbc
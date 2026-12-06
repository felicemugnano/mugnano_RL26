#include "MyQp.hpp"

#include <algorithm>
#include <iostream>
#include <pinocchio/spatial/explog.hpp>
#include <proxsuite/proxqp/dense/dense.hpp>

bool MyQp::solve(
  pinocchio_controller::RobotModel & robot,
  const std::vector<pinocchio::FrameIndex> & feet,
  const std::vector<pinocchio::FrameIndex> & hands,
  const QpTargets & T,
  Eigen::VectorXd & tau_output,
  Eigen::VectorXd & forza_out)
{
  using namespace proxsuite::proxqp;
  const QpParams & P = params;
  last_status = -1;

  const int nv = robot.nv();
  const int na = nv - 6;
  const int nfeet = static_cast<int>(feet.size());
  const int nhands = static_cast<int>(hands.size());

  //check sulla dimensione dei piedi
  if (static_cast<int>(T.foot_ref.size()) != nfeet || T.ddq_posture.size() != na ||
    T.tau_min.size() != na || T.tau_max.size() != na ||
    (!T.contact.empty() && static_cast<int>(T.contact.size()) != nfeet) ||
    (!T.load.empty() && static_cast<int>(T.load.size()) != nfeet) ||
    (T.w_posture.size() != 0 && T.w_posture.size() != na))
  {
    std::cerr << "MyQp: dimensioni dei target non coerenti\n";
    return false;
  }

  //check sulla dimensione delle mani(solo se è attico il task)
  bool hands_on = false;
  if (nhands > 0) {
    if (static_cast<int>(T.hand_ref.size()) == nhands &&
      static_cast<int>(T.hand_active.size()) == nhands)
    {
      hands_on = true;
    } else if (!T.hand_ref.empty() || !T.hand_active.empty()) {
      std::cerr << "MyQp: dimensioni dei target delle mani non coerenti\n";
      return false;
    }
  }

  // --- piedi a terra (ci) e piedi in volo (si) ---
  std::vector<int> ci, si;
  for (int k = 0; k < nfeet; ++k) {
    const bool in_contact = T.contact.empty() ? true : static_cast<bool>(T.contact[k]);
    (in_contact ? ci : si).push_back(k);
  }
  const int nc = static_cast<int>(ci.size());
  if (nc == 0) {
    std::cerr << "MyQp: nessun punto di contatto\n";
    return false;
  }
  const int nf = 6 * nc;
  const int nx = nv + nf;                 // x = [ddq ; f]

  const Eigen::MatrixXd & M = robot.M();
  const Eigen::VectorXd & h = robot.nle();
  const Eigen::VectorXd & v = robot.v();

  // --- Jacobiani dei link sottoposti a contatto (mani e piedi) ---
  pinocchio_controller::RobotModel::Matrix6x J(6, nv);
  std::vector<Eigen::MatrixXd> Jf(nfeet);
  std::vector<Eigen::MatrixXd> Jh(nhands);
  for (int k = 0; k < nfeet; ++k) {
    robot.frameJacobian(feet[k], J);
    Jf[k] = J;
  }
  if (hands_on) {
    for (int k = 0; k < nhands; ++k) {
      robot.frameJacobian(hands[k], J);
      Jh[k] = J;
    }
  }

  // --- J_dot dei link sottoposti a contatto (mani e piedi) ---
  std::vector<Eigen::Matrix<double, 6, 1>> Jdvf(nfeet);
  std::vector<Eigen::Matrix<double, 6, 1>> Jdvh(nhands);
  for (int k = 0; k < nfeet; ++k) {       // dopo i jacobiani: frameJdotV sovrascrive data_.a
    Jdvf[k] = robot.frameJdotV(feet[k]);
  }
  if (hands_on) {
    for (int k = 0; k < nhands; ++k) {
      Jdvh[k] = robot.frameJdotV(hands[k]);
    }
  }

  // errore di posa di un piede rispetto al riferimento
  auto pose_error = [&](int k) {
      Eigen::Matrix<double, 6, 1> e;
      const pinocchio::SE3 & oMf = robot.framePlacement(feet[k]);
      e.head<3>() = oMf.translation() - T.foot_ref[k].translation();
      e.tail<3>() = pinocchio::log3(oMf.rotation() * T.foot_ref[k].rotation().transpose());
      return e;
    };

  // --- Contatti: Jc, Jdv e correzione di Baumgarte (limitata) ---
  Eigen::MatrixXd Jc(nf, nv);
  Eigen::VectorXd Jdv(nf), a_c_des(nf);
  for (int j = 0; j < nc; ++j) {
    const int k = ci[j];
    Jc.middleRows<6>(6 * j) = Jf[k];
    Jdv.segment<6>(6 * j) = Jdvf[k];
    const Eigen::Matrix<double, 6, 1> a =
      -P.Kp_contact * pose_error(k) - P.Kd_contact * (Jf[k] * v);
    a_c_des.segment<6>(6 * j) = a.cwiseMax(-P.a_c_max).cwiseMin(P.a_c_max);
  }

  // --- Vincoli di uguaglianza A x = b ---
  const int ne = 6 + nf;
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(ne, nx);
  Eigen::VectorXd b(ne);
  // (1) dinamica della base
  A.block(0, 0, 6, nv) = M.topRows(6);
  A.block(0, nv, 6, nf) = -Jc.leftCols(6).transpose();
  b.head(6) = -h.head(6);
  // (2) piedi a terra fermi (con correzione dell'errore)
  A.block(6, 0, nf, nv) = Jc;
  b.tail(nf) = -Jdv + a_c_des;

  // --- Costo 0.5 xᵀ H x + gᵀ x ---
  Eigen::MatrixXd H = P.reg * Eigen::MatrixXd::Identity(nx, nx);
  Eigen::VectorXd g = Eigen::VectorXd::Zero(nx);

  // aggiunge al costo  0.5 * w * || Jt * ddq - a ||^2
  auto add_task = [&](const Eigen::MatrixXd & Jt, const Eigen::VectorXd & a, double w) {
      H.topLeftCorner(nv, nv).noalias() += w * Jt.transpose() * Jt;
      g.head(nv).noalias() -= w * Jt.transpose() * a;
    };

  // postura dei giunti
  for (int i = 0; i < na; ++i) {
    const double w = (T.w_posture.size() == na) ? T.w_posture(i) : P.w_posture;
    H(6 + i, 6 + i) += w;
    g(6 + i) -= w * T.ddq_posture(i);
  }
  // regolarizzazione delle forze
  for (int i = 0; i < nf; ++i) {H(nv + i, nv + i) += P.w_force;}

  // task CoM: Jcom*ddq + dJcom*v = a_com_des
  {
    const Eigen::Vector3d a_com_des = T.acom_ref + P.Kd_com * (T.vcom_ref - robot.comVel()) +
      P.Kp_com * (T.com_ref - robot.comPos());
    const Eigen::MatrixXd Jcom = robot.Jcom();
    add_task(Jcom, a_com_des - robot.comDriftJdotV(), P.w_com);
  }

  // task orientamento del tronco: alpha_world = R * ddq[3:6]
  {
    const Eigen::Matrix3d R = robot.baseRotation();
    const Eigen::Vector3d w_world = R * v.segment<3>(3);
    const Eigen::Vector3d e_rot = pinocchio::log3(T.R_base_ref * R.transpose());
    const Eigen::Vector3d alpha_des = P.Kp_rot * e_rot - P.Kd_rot * w_world;
    Eigen::MatrixXd Jrot = Eigen::MatrixXd::Zero(3, nv);
    Jrot.block<3, 3>(0, 3) = R;
    add_task(Jrot, alpha_des, P.w_rot);
  }

  // task dei piedi in volo: J*ddq + Jdot*v = a_ref + Kp*(p_ref - p) + Kd*(v_ref - v)
  for (int k : si) {
    Eigen::Matrix<double, 6, 1> vref = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> aref = Eigen::Matrix<double, 6, 1>::Zero();
    if (static_cast<int>(T.foot_vel.size()) == nfeet) {vref.head<3>() = T.foot_vel[k];}
    if (static_cast<int>(T.foot_acc.size()) == nfeet) {aref.head<3>() = T.foot_acc[k];}
    const Eigen::Matrix<double, 6, 1> a_des =
      aref - P.Kp_swing * pose_error(k) + P.Kd_swing * (vref - Jf[k] * v);
    add_task(Jf[k], a_des - Jdvf[k], P.w_swing);
  }


  // task delle mani: stessa legge del piede in volo, posa completa (posizione + orientamento)
  if (hands_on) {
    auto hand_error = [&](int k) {
        Eigen::Matrix<double, 6, 1> e;
        const pinocchio::SE3 & oMf = robot.framePlacement(hands[k]);
        e.head<3>() = oMf.translation() - T.hand_ref[k].translation();
        e.tail<3>() = pinocchio::log3(oMf.rotation() * T.hand_ref[k].rotation().transpose());
        return e;
      };
    for (int k = 0; k < nhands; ++k) {
      if (!T.hand_active[k]) {
        continue;
      }
      Eigen::Matrix<double, 6, 1> vref = Eigen::Matrix<double, 6, 1>::Zero();
      Eigen::Matrix<double, 6, 1> aref = Eigen::Matrix<double, 6, 1>::Zero();
      if (static_cast<int>(T.hand_vel.size()) == nhands) {vref.head<3>() = T.hand_vel[k];}
      if (static_cast<int>(T.hand_acc.size()) == nhands) {aref.head<3>() = T.hand_acc[k];}
      const Eigen::Matrix<double, 6, 1> e = hand_error(k);
      const Eigen::Matrix<double, 6, 1> vh = Jh[k] * v;
      Eigen::Matrix<double, 6, 1> a_des;
      a_des.head(3) = aref.head(3) - P.Kp_hand * e.head(3) + P.Kd_hand * (vref.head(3) - vh.head(3));
      a_des.tail(3) = aref.tail(3) - P.Kp_hand_rot * e.tail(3) + P.Kd_hand_rot * (vref.tail(3) - vh.tail(3));
      Eigen::Matrix<double,6,1> a_sat = a_des;
      a_sat.head(3) = a_des.head(3).cwiseMax(-P.a_hand_max).cwiseMin(P.a_hand_max);
      a_sat.tail(3) = a_des.tail(3).cwiseMax(-P.a_hand_max_rot).cwiseMin(P.a_hand_max_rot);
      const Eigen::Matrix<double, 6, 1> a_task = a_sat - Jdvh[k];
      Eigen::MatrixXd Jt = Jh[k];
      if (T.hand_dof_mask.size() == nv) {
        Jt = Jh[k] * T.hand_dof_mask.asDiagonal();
      }
      add_task(Jt.topRows(3), a_task.head(3), P.w_hand);          // posizione
      add_task(Jt.bottomRows(3), a_task.tail(3), P.w_hand_rot);   // orientamento
    }
  }


  // --- Disuguaglianze  l <= C x <= u ---
  const double INF = 1e20;
  const int rows_per_foot = 11;
  const int nin = rows_per_foot * nc + na;
  Eigen::MatrixXd C = Eigen::MatrixXd::Zero(nin, nx);
  Eigen::VectorXd l = Eigen::VectorXd::Constant(nin, -INF);
  Eigen::VectorXd u = Eigen::VectorXd::Zero(nin);

  const double d = P.sole_d;
  const int mask = P.debug_mask;

  for (int j = 0; j < nc; ++j) {
    const int c0 = nv + 6 * j;
    const int fx = c0, fy = c0 + 1, fz = c0 + 2, tz = c0 + 5;
    int r = rows_per_foot * j;
    const int r0 = r;

    // fmin <= fz <= fmin + load * fz_cap   (riga: -fz)
    const double load = T.load.empty() ? 1.0 : std::min(std::max(T.load[ci[j]], 0.0), 1.0);
    C(r, fz) = -1; u(r) = -P.fmin; l(r) = -(P.fmin + load * P.fz_cap); ++r;
    // attrito (piramide): ±fx - mu fz <= 0, ±fy - mu fz <= 0
    for (int s : {+1, -1}) {C(r, fx) = s; C(r, fz) = -P.mu; ++r;}
    for (int s : {+1, -1}) {C(r, fy) = s; C(r, fz) = -P.mu; ++r;}
    
    const Eigen::Matrix3d Rf = robot.framePlacement(feet[ci[j]]).rotation();
    auto addF = [&](int row, int i, double a) {   // a * componente locale i della forza
        for (int w = 0; w < 3; ++w) {C(row, c0 + w) += a * Rf(w, i);}
      };
    auto addM = [&](int row, int i, double a) {   // a * componente locale i del momento
        for (int w = 0; w < 3; ++w) {C(row, c0 + 3 + w) += a * Rf(w, i);}
      };
    addM(r, 1, -1.0); addF(r, 0, -d); C(r, fz) = -P.x_max; ++r;
    addM(r, 1, +1.0); addF(r, 0, +d); C(r, fz) = +P.x_min; ++r;
    addM(r, 0, +1.0); addF(r, 1, -d); C(r, fz) = -P.y_max; ++r;
    addM(r, 0, -1.0); addF(r, 1, +d); C(r, fz) = +P.y_min; ++r;
    // momento di imbardata (approssimazione lineare conservativa)
    for (int s : {+1, -1}) {C(r, tz) = s; C(r, fz) = -P.yaw_arm; ++r;}

    // DEBUG: disattiva gruppi di vincoli
    if (mask & 1) {u(r0) = INF;}
    if (mask & 2) {for (int q = 1; q <= 4; ++q) {u(r0 + q) = INF;}}
    if (mask & 4) {for (int q = 5; q <= 8; ++q) {u(r0 + q) = INF;}}
    if (mask & 8) {for (int q = 9; q <= 10; ++q) {u(r0 + q) = INF;}}
  }

  // limiti di coppia: tau = M_a ddq + h_a - Jc_aᵀ f
  const int rt = rows_per_foot * nc;
  C.block(rt, 0, na, nv) = M.bottomRows(na);
  C.block(rt, nv, na, nf) = -Jc.transpose().bottomRows(na);
  l.tail(na) = T.tau_min - h.tail(na);
  u.tail(na) = T.tau_max - h.tail(na);
  if (mask & 16) {u.tail(na).setConstant(INF); l.tail(na).setConstant(-INF);}

  if (!(H.allFinite() && g.allFinite() && A.allFinite() && b.allFinite() &&
    C.allFinite() && l.allFinite() && u.allFinite()))
  {
    std::cerr << "MyQp: dati del QP non finiti\n";
    return false;
  }

  // --- Risolvi ---
  dense::QP<double> qp(nx, ne, nin);
  qp.settings.eps_abs = 1e-6;
  qp.settings.verbose = false;
  qp.settings.max_iter = P.max_iter;
  qp.init(H, g, A, b, C, l, u);
  qp.solve();
  last_status = static_cast<int>(qp.results.info.status);
  if (qp.results.info.status != QPSolverOutput::PROXQP_SOLVED) {
    static int cnt = 0;
    if ((cnt++ % 500) == 0) {
      std::cerr << "MyQp: QP non risolto (status " << last_status << ")\n";
    }
    return false;
  }

  const Eigen::VectorXd ddq = qp.results.x.head(nv);
  const Eigen::VectorXd f = qp.results.x.segment(nv, nf);

  tau_output = (M * ddq + h - Jc.transpose() * f).tail(na);
  forza_out = Eigen::VectorXd::Zero(6 * nfeet);
  for (int j = 0; j < nc; ++j) {forza_out.segment<6>(6 * ci[j]) = f.segment<6>(6 * j);}
  return true;
}
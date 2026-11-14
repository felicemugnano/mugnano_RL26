#include "MyQp.hpp"

#include <iostream>
#include <pinocchio/spatial/explog.hpp>
#include <proxsuite/proxqp/dense/dense.hpp>

bool MyQp::solve(
  pinocchio_controller::RobotModel & robot,
  const std::vector<pinocchio::FrameIndex> & feet,
  const QpTargets & T,
  Eigen::VectorXd & tau_output,
  Eigen::VectorXd & forza_out)
{
  using namespace proxsuite::proxqp;
  const QpParams & P = params;

  const int nv = robot.nv();
  const int na = nv - 6;
  const int nc = static_cast<int>(feet.size());
  if (nc == 0) {
    std::cerr << "MyQp: nessun punto di contatto\n";
    return false;
  }
  const int nf = 6 * nc;
  const int nx = nv + nf;                 // x = [ddq ; f]

  if (static_cast<int>(T.foot_ref.size()) != nc || T.ddq_posture.size() != na ||
    T.tau_min.size() != na || T.tau_max.size() != na)
  {
    std::cerr << "MyQp: dimensioni dei target non coerenti\n";
    return false;
  }

  const Eigen::MatrixXd & M = robot.M();
  const Eigen::VectorXd & h = robot.nle();
  const Eigen::VectorXd & v = robot.v();

  // --- Jacobiano e Jdot*v dei piedi impilati (LOCAL_WORLD_ALIGNED) ---
  Eigen::MatrixXd Jc(nf, nv);
  Eigen::VectorXd Jdv(nf);
  pinocchio_controller::RobotModel::Matrix6x J(6, nv);
  for (int k = 0; k < nc; ++k) {
    robot.frameJacobian(feet[k], J);
    Jc.middleRows<6>(6 * k) = J;
  }
  for (int k = 0; k < nc; ++k) {          // dopo i jacobiani: frameJdotV sovrascrive data_.a
    Jdv.segment<6>(6 * k) = robot.frameJdotV(feet[k]);
  }

  // --- Errore di posa dei piedi rispetto al riferimento (Baumgarte) ---
  Eigen::VectorXd e_c(nf);
  for (int k = 0; k < nc; ++k) {
    const pinocchio::SE3 & oMf = robot.framePlacement(feet[k]);
    e_c.segment<3>(6 * k) = oMf.translation() - T.foot_ref[k].translation();
    e_c.segment<3>(6 * k + 3) =
      pinocchio::log3(oMf.rotation() * T.foot_ref[k].rotation().transpose());
  }
  const Eigen::VectorXd a_c_des = -P.Kp_contact * e_c - P.Kd_contact * (Jc * v);

  // --- Vincoli di uguaglianza A x = b ---
  const int ne = 6 + nf;
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(ne, nx);
  Eigen::VectorXd b(ne);
  // (1) dinamica della base
  A.block(0, 0, 6, nv) = M.topRows(6);
  A.block(0, nv, 6, nf) = -Jc.leftCols(6).transpose();
  b.head(6) = -h.head(6);
  // (2) piedi fermi (con correzione dell'errore)
  A.block(6, 0, nf, nv) = Jc;
  b.tail(nf) = -Jdv + a_c_des;

  // --- Costo 0.5 xᵀ H x + gᵀ x ---
  Eigen::MatrixXd H = P.reg * Eigen::MatrixXd::Identity(nx, nx);
  Eigen::VectorXd g = Eigen::VectorXd::Zero(nx);

  // postura dei giunti
  for (int i = 0; i < na; ++i) {
    H(6 + i, 6 + i) += P.w_posture;
    g(6 + i) = -P.w_posture * T.ddq_posture(i);
  }
  // regolarizzazione delle forze
  for (int i = 0; i < nf; ++i) {H(nv + i, nv + i) += P.w_force;}

  // task CoM: Jcom*ddq + dJcom*v = a_com_des
  {
    const Eigen::Vector3d c = robot.comPos();
    const Eigen::Vector3d vc = robot.comVel();
    const Eigen::Vector3d dJv_com = robot.comDriftJdotV();
    const Eigen::Vector3d a_com_des =
      T.acom_ref + P.Kd_com * (T.vcom_ref - vc) + P.Kp_com * (T.com_ref - c);

    Eigen::MatrixXd Jcom_x = Eigen::MatrixXd::Zero(3, nx);
    Jcom_x.leftCols(nv) = robot.Jcom();
    H.noalias() += P.w_com * Jcom_x.transpose() * Jcom_x;
    g.noalias() -= P.w_com * Jcom_x.transpose() * (a_com_des - dJv_com);
  }

  // task orientamento del tronco: alpha_world = R * ddq[3:6]
  {
    const Eigen::Matrix3d R = robot.baseRotation();
    const Eigen::Vector3d w_world = R * v.segment<3>(3);
    const Eigen::Vector3d e_rot = pinocchio::log3(T.R_base_ref * R.transpose());
    const Eigen::Vector3d alpha_des = P.Kp_rot * e_rot - P.Kd_rot * w_world;

    Eigen::MatrixXd Jrot_x = Eigen::MatrixXd::Zero(3, nx);
    Jrot_x.block<3, 3>(0, 3) = R;
    H.noalias() += P.w_rot * Jrot_x.transpose() * Jrot_x;
    g.noalias() -= P.w_rot * Jrot_x.transpose() * alpha_des;
  }

  // --- Disuguaglianze  l <= C x <= u ---
  const double INF = 1e20;
  const int rows_per_foot = 11;
  const int nin = rows_per_foot * nc + na;
  Eigen::MatrixXd C = Eigen::MatrixXd::Zero(nin, nx);
  Eigen::VectorXd l = Eigen::VectorXd::Constant(nin, -INF);
  Eigen::VectorXd u = Eigen::VectorXd::Zero(nin);

  const double d = P.sole_d;
  const double lx = 0.5 * (P.x_max - P.x_min);
  const double ly = 0.5 * (P.y_max - P.y_min);

  for (int k = 0; k < nc; ++k) {
    const int c0 = nv + 6 * k;
    const int fx = c0, fy = c0 + 1, fz = c0 + 2, tx = c0 + 3, ty = c0 + 4, tz = c0 + 5;
    int r = rows_per_foot * k;

    // fz >= fmin
    C(r, fz) = -1; u(r) = -P.fmin; ++r;
    // attrito (piramide): ±fx - mu fz <= 0, ±fy - mu fz <= 0
    for (int s : {+1, -1}) {C(r, fx) = s; C(r, fz) = -P.mu; ++r;}
    for (int s : {+1, -1}) {C(r, fy) = s; C(r, fz) = -P.mu; ++r;}
    // CoP dentro la suola. Il wrench e' al frame della caviglia, d sopra la suola:
    //   x_cop = -(ty + d fx)/fz in [x_min, x_max],  y_cop = (tx - d fy)/fz in [y_min, y_max]
    C(r, ty) = -1; C(r, fx) = -d; C(r, fz) = -P.x_max; ++r;
    C(r, ty) = +1; C(r, fx) = +d; C(r, fz) = +P.x_min; ++r;
    C(r, tx) = +1; C(r, fy) = -d; C(r, fz) = -P.y_max; ++r;
    C(r, tx) = -1; C(r, fy) = +d; C(r, fz) = +P.y_min; ++r;
    // momento di imbardata (approssimazione lineare conservativa)
    for (int s : {+1, -1}) {C(r, tz) = s; C(r, fz) = -P.mu * (lx + ly); ++r;}
  }

  // limiti di coppia: tau = M_a ddq + h_a - Jc_aᵀ f
  const int rt = rows_per_foot * nc;
  C.block(rt, 0, na, nv) = M.bottomRows(na);
  C.block(rt, nv, na, nf) = -Jc.transpose().bottomRows(na);
  l.tail(na) = T.tau_min - h.tail(na);
  u.tail(na) = T.tau_max - h.tail(na);

   // --- Controllo di finitezza ---
  if (!(H.allFinite() && g.allFinite() && A.allFinite() && b.allFinite() &&
    C.allFinite() && l.allFinite() && u.allFinite()))
  {
    std::cerr << "MyQp: dati del QP non finiti\n";
    return false;
  }

  // --- Risolvi, con diagnosi dei gruppi di vincoli ---
  const Eigen::VectorXd u0 = u, l0 = l;
  const int SOLVED = static_cast<int>(QPSolverOutput::PROXQP_SOLVED);

  auto apply_mask = [&](int mask) {
    u = u0; l = l0;
    for (int k = 0; k < nc; ++k) {
      const int r0 = rows_per_foot * k;
      if (mask & 1) {u(r0) = INF;}                                      // fz >= fmin
      if (mask & 2) {for (int j = 1; j <= 4; ++j) {u(r0 + j) = INF;}}   // attrito
      if (mask & 4) {for (int j = 5; j <= 8; ++j) {u(r0 + j) = INF;}}   // CoP
      if (mask & 8) {for (int j = 9; j <= 10; ++j) {u(r0 + j) = INF;}}  // yaw
    }
    if (mask & 16) {u.tail(na).setConstant(INF); l.tail(na).setConstant(-INF);}  // coppie
  };

  auto run = [&](int mask, Eigen::VectorXd & xout, const std::vector<int> & relax = {}) -> int {
    apply_mask(mask);
    for (int j : relax) {u(rt + j) = INF; l(rt + j) = -INF;}   // rilassa i limiti di quei giunti
    dense::QP<double> q(nx, ne, nin);
    q.settings.eps_abs = 1e-6;
    q.settings.verbose = false;
    q.settings.max_iter = 50;
    q.settings.max_iter_in = 20;
    q.init(H, g, A, b, C, l, u);
    q.solve();
    xout = q.results.x;
    return static_cast<int>(q.results.info.status);
  };

  Eigen::VectorXd x;
  const int st = run(P.debug_mask, x);
  if (st != SOLVED) {
    static int cnt = 0;
    if ((cnt++ % 500) == 0) {std::cerr << "MyQp: QP non risolto (status " << st << ")\n";}
    return false;
  }

  const Eigen::VectorXd ddq = x.head(nv);
  const Eigen::VectorXd f = x.segment(nv, nf);
  tau_output = (M * ddq + h - Jc.transpose() * f).tail(na);
  forza_out = f;
  return true;
}
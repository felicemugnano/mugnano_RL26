#pragma once
// ============================================================================
// Elaborazione della forza misurata ai piedi del G1
//
// Il sensore FT sta sul giunto ankle_roll: misura nel frame del link ankle_roll
// (= frame del piede) il wrench scambiato attraverso il giunto. Per darlo al QP
// serve il wrench di CONTATTO col suolo, nel frame della suola. Quindi:
//   1) si toglie il peso del piede (0.608 kg, CoM in r_com) [inerzia trascurata]
//   2) si trasporta dal frame del giunto al centro della suola
//   3) si filtra
// ============================================================================

#include <Eigen/Dense>
#include <algorithm>

namespace wbc
{

// Geometria dal tuo URDF (frame ankle_roll_link):
//  - sfere di collisione x in [-0.05, 0.12], y in +-(0.025..0.03), z = -0.03, r = 0.005
//  - centro suola  = (0.035, 0, -0.035)
//  - semi-dimensioni ~ (0.085 + 0.005) x (0.030 + 0.005) -> usa un margine (0.085, 0.030)
struct FootGeometry
{
  Eigen::Vector3d p_sole{0.035, 0.0, -0.035};      // origine giunto -> centro suola
  Eigen::Vector3d r_com{0.026505, 0.0, -0.016425};  // CoM del link piede
  double mass{0.608};
};

// ft = [fx fy fz tx ty tz] misurato (frame piede)
// R_wf = orientamento del piede nel mondo (da Pinocchio: oMf.rotation())
// sign = +1 se il sensore e' child->parent, -1 se parent->child.
//        CALIBRA: a robot sospeso (piede libero) il wrench compensato deve dare ~0;
//        a robot in piedi la somma dei due fz compensati deve dare ~ m_tot*g.
inline Eigen::Matrix<double, 6, 1> ankleFtToSole(
  const Eigen::Matrix<double, 6, 1> & ft, const Eigen::Matrix3d & R_wf, double sign,
  const FootGeometry & geo = FootGeometry())
{
  const Eigen::Vector3d g_f = R_wf.transpose() * Eigen::Vector3d(0.0, 0.0, -9.81);
  const Eigen::Vector3d F = sign * ft.head<3>() - geo.mass * g_f;                       // forza del suolo
  const Eigen::Vector3d M_o = sign * ft.tail<3>() - geo.r_com.cross(geo.mass * g_f);    // momento in O
  const Eigen::Vector3d M_c = M_o - geo.p_sole.cross(F);                                // momento nella suola
  Eigen::Matrix<double, 6, 1> w;
  w << F, M_c;
  return w;
}

// Filtro passa-basso del primo ordine (fc ~ 30-50 Hz a 1 kHz)
struct LowPass
{
  Eigen::Matrix<double, 6, 1> y{Eigen::Matrix<double, 6, 1>::Zero()};
  bool init{false};
  const Eigen::Matrix<double, 6, 1> & update(const Eigen::Matrix<double, 6, 1> & x, double dt, double fc)
  {
    const double a = dt / (dt + 1.0 / (2.0 * M_PI * fc));
    if (!init) {y = x; init = true;} else {y += a * (x - y);}
    return y;
  }
};

// Contatto effettivo = schedule (gait) AND sensore, con isteresi.
// Il sensore serve soprattutto a CONFERMARE il touchdown (non staccare lo swing prima
// che l'altro piede sia davvero carico) e a rilevare un piede che ha perso il carico.
struct ContactEstimator
{
  double fz_on{40.0};   // [N] sopra -> contatto
  double fz_off{15.0};  // [N] sotto -> perso
  bool in_contact{false};

  bool update(double fz_filtered)
  {
    if (!in_contact && fz_filtered > fz_on) {in_contact = true;}
    else if (in_contact && fz_filtered < fz_off) {in_contact = false;}
    return in_contact;
  }
};

// CoP dal wrench di suola: x = -my/fz, y = mx/fz (frame suola). Utile per log/ankle strategy.
inline bool copFromWrench(const Eigen::Matrix<double, 6, 1> & w, Eigen::Vector2d & cop, double fz_min = 10.0)
{
  if (w(2) < fz_min) {return false;}
  cop << -w(4) / w(2), w(3) / w(2);
  return true;
}

// Correzione di CoM dalla forza totale misurata (anello integrale lento).
// F_meas_world = somma delle forze di contatto nel mondo, ddc_nom = accelerazione CoM voluta.
// Se la forza misurata e' minore di quella necessaria a produrre ddc_nom, il robot sta
// accelerando meno del voluto (errore di massa/modello): si compensa a monte del QP.
struct ComForceCorrection
{
  double ki{0.5};        // [1/s] tienilo basso
  double leak{0.5};      // [1/s]
  double max_corr{1.0};  // [m/s^2]
  Eigen::Vector3d corr{Eigen::Vector3d::Zero()};

  Eigen::Vector3d update(
    const Eigen::Vector3d & ddc_nom, const Eigen::Vector3d & F_meas_world, double mass, double dt)
  {
    const Eigen::Vector3d F_des = mass * (ddc_nom - Eigen::Vector3d(0.0, 0.0, -9.81));
    const Eigen::Vector3d e = (F_des - F_meas_world) / mass;
    corr += dt * (ki * e - leak * corr);
    for (int i = 0; i < 3; ++i) {corr[i] = std::clamp(corr[i], -max_corr, max_corr);}
    return ddc_nom + corr;
  }
};

}  // namespace wbc
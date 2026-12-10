#include "GraspServer.hpp"

#include <cmath>
#include <pinocchio/spatial/explog.hpp>

GraspServer::GraspServer(
  rclcpp::Node * node, pinocchio_controller::RobotModel & robot,
  const std::vector<pinocchio::FrameIndex> & hands, const GraspHooks & hooks)
: node_(node), robot_(robot), hands_(hands), hooks_(hooks)
{
  attach_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/g1/grasp/attach", 10);
  detach_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/g1/grasp/detach", 10);
  state_sub_ = node_->create_subscription<std_msgs::msg::String>("/g1/grasp/state", 10,
    [this](const std_msgs::msg::String & m) {detachable_state_ = m.data;});

  server_ = rclcpp_action::create_server<Grasp>(
    node_, "grasp_box",
    std::bind(&GraspServer::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
    std::bind(&GraspServer::handleCancel, this, std::placeholders::_1),
    std::bind(&GraspServer::handleAccepted, this, std::placeholders::_1));

  release_server_ = rclcpp_action::create_server<Release>(
    node_, "release_box",
    std::bind(&GraspServer::handleReleaseGoal, this,
    std::placeholders::_1, std::placeholders::_2),
    std::bind(&GraspServer::handleReleaseCancel, this, std::placeholders::_1),
    std::bind(&GraspServer::handleReleaseAccepted, this, std::placeholders::_1));
}

bool GraspServer::busy() const
{
  return phase_ != Phase::IDLE;
}

// ------------------------------------------------------------------- action server
rclcpp_action::GoalResponse GraspServer::handleGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const Grasp::Goal> goal)
{
  if (phase_ != Phase::IDLE) {
    RCLCPP_WARN(node_->get_logger(), "presa gia' in corso: goal rifiutato");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->box_pose.header.frame_id != "odom") {
    RCLCPP_WARN(node_->get_logger(), "la posa del pacco deve essere in 'odom'");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse GraspServer::handleCancel(const std::shared_ptr<GoalHandleGrasp>)
{
  // prima dell'aggancio si puo' annullare; dopo no: il carico sparirebbe di colpo
  if (phase_ == Phase::PREGRASP || phase_ == Phase::CLOSE) {
    return rclcpp_action::CancelResponse::ACCEPT;
  }
  return rclcpp_action::CancelResponse::REJECT;
}

void GraspServer::handleAccepted(const std::shared_ptr<GoalHandleGrasp> gh)
{
  const auto goal = gh->get_goal();
  const auto & p = goal->box_pose.pose;

  box_size_ = Eigen::Vector3d(goal->box_size.x, goal->box_size.y, goal->box_size.z);
  box_mass_ = goal->box_mass;

  // il marker e' sulla faccia superiore: centro = marker - meta' altezza.
  // Dell'orientamento del marker uso solo l'imbardata.
  Eigen::Quaterniond qm(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  const Eigen::Matrix3d Rm = qm.normalized().toRotationMatrix();
  const double box_yaw = std::atan2(Rm(1, 0), Rm(0, 0));
  box_w_ = pinocchio::SE3(
    Eigen::AngleAxisd(box_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix(),
    Eigen::Vector3d(p.position.x, p.position.y, p.position.z - 0.5 * box_size_.z()));

  gh_ = gh;
  setPhase(Phase::PREGRASP);
  RCLCPP_INFO(node_->get_logger(), "presa: pacco in (%.3f, %.3f, %.3f)",
    box_w_.translation().x(), box_w_.translation().y(), box_w_.translation().z());
}

// ------------------------------------------------------------ action server rilascio
rclcpp_action::GoalResponse GraspServer::handleReleaseGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const Release::Goal> goal)
{
  if (phase_ != Phase::IDLE) {
    RCLCPP_WARN(node_->get_logger(), "rilascio rifiutato: operazione gia' in corso");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (!carrying_ || detachable_state_ != "attached") {
    RCLCPP_WARN(node_->get_logger(), "rilascio rifiutato: il robot non tiene nessun pacco");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (goal->lower_dz < 0.0 || goal->lower_dz > 0.40) {
    RCLCPP_WARN(node_->get_logger(), "rilascio rifiutato: lower_dz deve stare tra 0 e 0.40 m");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse GraspServer::handleReleaseCancel(
  const std::shared_ptr<GoalHandleRelease>)
{
  // a meta' rilascio non si torna indietro: il pacco e' gia' stato spostato o staccato
  return rclcpp_action::CancelResponse::REJECT;
}

void GraspServer::handleReleaseAccepted(const std::shared_ptr<GoalHandleRelease> gh)
{
  release_lower_dz_ = gh->get_goal()->lower_dz;
  gh_release_ = gh;
  setPhase(Phase::RELEASE_FORWARD);
  RCLCPP_INFO(node_->get_logger(), "rilascio: abbasso il pacco di %.3f m", release_lower_dz_);
}

// chiude il goal di rilascio
void GraspServer::endRelease(bool success, const std::string & message)
{
  auto res = std::make_shared<Release::Result>();
  res->success = success;
  res->message = message;
  if (success) {
    gh_release_->succeed(res);
    RCLCPP_INFO(node_->get_logger(), "rilascio riuscito: %s", message.c_str());
  } else {
    gh_release_->abort(res);
    RCLCPP_ERROR(node_->get_logger(), "rilascio fallito: %s", message.c_str());
  }
  gh_release_.reset();
  setPhase(Phase::IDLE);
}

// posa attuale della scatola: e' saldata all'avambraccio dx, quindi la ricavo da li'
pinocchio::SE3 GraspServer::currentBoxPose()
{
  const pinocchio::SE3 oMe = robot_.framePlacement(robot_.frameId(payload_frame_));
  return oMe * payload_fMp_;
}

// macchina a stati del rilascio: abbassa, stacca, apre le mani
void GraspServer::updateRelease(double t, const pinocchio::SE3 & oMp, double base_yaw)
{
  double err = 0.0;
  if (phase_started_) {
    err = handError();
  }

  // feedback a 10 Hz
  if (t - last_fb_t_ > 0.1) {
    auto fb = std::make_shared<Release::Feedback>();
    fb->phase = phaseName();
    gh_release_->publish_feedback(fb);
    last_fb_t_ = t;
  }

  if (phase_ == Phase::RELEASE_FORWARD) {
    if (!phase_started_) {
      // sblocco le braccia e porto il pacco in avanti, alla stessa quota
      hooks_.unlock_arms();
      const pinocchio::SE3 oMb = currentBoxPose();
      const pinocchio::SE3 oMr = robot_.framePlacement(hands_[1]);
      const pinocchio::SE3 oMl = robot_.framePlacement(hands_[0]);
      bMr_ = oMb.inverse() * oMr;
      rMl_ = oMr.inverse() * oMl;
      pinocchio::SE3 box_fwd = oMb;
      const Eigen::Vector3d fwd(std::cos(base_yaw), std::sin(base_yaw), 0.0);
      box_fwd.translation() += release_forward_ * fwd;
      startMoveBox(box_fwd, 2.0, t, oMp);
      return;
    }
    if (t - phase_t0_ > move_dur_ && err < tol_) {
      setPhase(Phase::RELEASE_LOWER);
    } else if (t - phase_t0_ > move_dur_ + extra_time_) {
      RCLCPP_WARN(node_->get_logger(),
        "rilascio: avanzamento incompleto (err %.3f m), abbasso comunque", err);
      setPhase(Phase::RELEASE_LOWER);
    }

  } else if (phase_ == Phase::RELEASE_LOWER) {
    if (!phase_started_) {
      hooks_.unlock_arms();
      const pinocchio::SE3 oMb = currentBoxPose();
      const pinocchio::SE3 oMr = robot_.framePlacement(hands_[1]);
      const pinocchio::SE3 oMl = robot_.framePlacement(hands_[0]);
      bMr_ = oMb.inverse() * oMr;
      rMl_ = oMr.inverse() * oMl;
      pinocchio::SE3 box_down = oMb;
      box_down.translation().z() -= release_lower_dz_;     // discesa MASSIMA
      double dur = release_lower_dz_ / 0.06;               // circa 6 cm/s di media
      if (dur < 3.0) {
        dur = 3.0;
      }
      startMoveBox(box_down, dur, t, oMp);
      prev_box_z_ = oMb.translation().z();
      prev_box_t_ = t;
      return;
    }
    // contatto: la scatola smette di scendere mentre il comando scende ancora
    if (t - prev_box_t_ > 0.1) {
      const double z_box = currentBoxPose().translation().z();
      const double vz = (z_box - prev_box_z_) / (t - prev_box_t_);
      const double s = (t - phase_t0_) / move_dur_;
      prev_box_z_ = z_box;
      prev_box_t_ = t;
      if (s > 0.2 && s < 0.8 && vz > -0.015) {
        // fermo le mani dove sono, poi stacco subito
        const pinocchio::SE3 pMo = oMp.inverse();
        for (int k = 0; k < 2; ++k) {
          target_w_[k] = robot_.framePlacement(hands_[k]);
          hooks_.move_hand(k, pMo * target_w_[k], 0.3, t, oMp);
        }
        RCLCPP_INFO(node_->get_logger(),
          "rilascio: contatto rilevato, pacco a z=%.3f (vz=%.3f m/s)", z_box, vz);
        setPhase(Phase::RELEASE_DETACH);
        return;
      }
    }
    if (t - phase_t0_ > move_dur_ && err < tol_) {
      RCLCPP_WARN(node_->get_logger(), "rilascio: nessun contatto entro lower_dz, stacco in aria");
      setPhase(Phase::RELEASE_DETACH);
    } else if (t - phase_t0_ > move_dur_ + extra_time_) {
      RCLCPP_WARN(node_->get_logger(), "rilascio: mani bloccate (err %.3f m), stacco", err);
      setPhase(Phase::RELEASE_DETACH);
    }
  }
  

  else if (phase_ == Phase::RELEASE_DETACH) {
    if (!phase_started_) {
      phase_t0_ = t;
      last_detach_t_ = -1.0;
      phase_started_ = true;
    }
    if (detachable_state_ == "detached") {
      robot_.clearPayload();
      carrying_ = false;
      hooks_.unlock_wrists();
      hooks_.set_hand_rot_weight(5.0);
      RCLCPP_INFO(node_->get_logger(), "rilascio: pacco staccato, massa modello %.3f kg",
        robot_.mass());
      setPhase(Phase::RELEASE_OPEN);
    } else if (t - phase_t0_ > 3.0) {
      endRelease(false, "stacco non confermato (stato: '" + detachable_state_ + "')");
    } else if (t - last_detach_t_ > 0.5) {
      detach_pub_->publish(std_msgs::msg::Empty());
      last_detach_t_ = t;
    }

  } else if (phase_ == Phase::RELEASE_OPEN) {
    if (!phase_started_) {
      // ogni mano si allontana di lato dalla scatola e sale un po'
      const Eigen::Vector3d left(-std::sin(base_yaw), std::cos(base_yaw), 0.0);
      const pinocchio::SE3 pMo = oMp.inverse();
      for (int k = 0; k < 2; ++k) {
        double side = 1.0;
        if (k == 1) {
          side = -1.0;
        }
        pinocchio::SE3 tgt = robot_.framePlacement(hands_[k]);
        tgt.translation() += side * release_open_ * left + Eigen::Vector3d(0.0, 0.0, 0.05);
        target_w_[k] = tgt;
        hooks_.move_hand(k, pMo * tgt, 2.0, t, oMp);
      }
      move_dur_ = 2.0;
      phase_t0_ = t;
      phase_started_ = true;
      return;
    }
    if (t - phase_t0_ > move_dur_) {
      setPhase(Phase::RELEASE_HOME);
    }
  } else if (phase_ == Phase::RELEASE_HOME) {
    if (!phase_started_) {
      // le mani tornano dov'erano a inizio presa (relative al bacino)
      for (int k = 0; k < 2; ++k) {
        target_w_[k] = oMp * hand_home_p_[k];
        hooks_.move_hand(k, hand_home_p_[k], 3.0, t, oMp);
      }
      move_dur_ = 3.0;
      phase_t0_ = t;
      phase_started_ = true;
      return;
    }
    if (t - phase_t0_ > move_dur_ + 0.5) {
      hooks_.lock_arms();      // braccia ferme in posa di riposo per la camminata
      endRelease(true, "pacco rilasciato, braccia a riposo");
    }
  }
}

// ------------------------------------------------------------------ supporto
void GraspServer::setPhase(Phase p)
{
  phase_ = p;
  phase_started_ = false;
}

std::string GraspServer::phaseName() const
{
  if (phase_ == Phase::PREGRASP) {return "pre-presa";}
  if (phase_ == Phase::CLOSE) {return "chiusura";}
  if (phase_ == Phase::ATTACH) {return "aggancio";}
  if (phase_ == Phase::LOAD) {return "carico";}
  if (phase_ == Phase::LIFT) {return "sollevamento";}
  if (phase_ == Phase::CHEST) {return "al busto";}
  if (phase_ == Phase::RELEASE_LOWER) {return "abbassamento";}
  if (phase_ == Phase::RELEASE_DETACH) {return "stacco";}
  if (phase_ == Phase::RELEASE_OPEN) {return "apertura mani";}
  if (phase_ == Phase::LEVEL) {return "livellamento";}
  if (phase_ == Phase::RELEASE_FORWARD) {return "avanzamento pacco";}
  if (phase_ == Phase::RELEASE_HOME) {return "braccia a riposo";}
  return "ferma";
}

// target della mano k (0 = sx, 1 = dx): di lato al pacco lungo l'asse laterale del robot,
// a distanza 'gap' dalla faccia, 'dz' sopra il centro; orientamento = quello di inizio presa
pinocchio::SE3 GraspServer::target(int k, double gap, double dz, double base_yaw) const
{
  const Eigen::Vector3d left(-std::sin(base_yaw), std::cos(base_yaw), 0.0);
  double side = 1.0;
  if (k == 1) {
    side = -1.0;
  }
  pinocchio::SE3 tgt = hand_start_pose_[k];
  tgt.translation() = box_w_.translation() +
    side * (0.5 * box_size_.y() + gap) * left + Eigen::Vector3d(0.0, 0.0, dz);
  return tgt;
}

// avvia il movimento di entrambe le mani verso i target della fase
void GraspServer::startMove(
  double gap, double dz, double duration, double t, const pinocchio::SE3 & oMp, double base_yaw)
{
  const pinocchio::SE3 pMo = oMp.inverse();
  for (int k = 0; k < 2; ++k) {
    target_w_[k] = target(k, gap, dz, base_yaw);
    hooks_.move_hand(k, pMo * target_w_[k], duration, t, oMp);
  }
  move_dur_ = duration;
  phase_t0_ = t;
  phase_started_ = true;
}

// errore massimo delle mani rispetto al target finale del movimento in corso
double GraspServer::handError()
{
  double err = 0.0;
  for (int k = 0; k < 2; ++k) {
    const double e =
      (robot_.framePlacement(hands_[k]).translation() - target_w_[k].translation()).norm();
    if (e > err) {
      err = e;
    }
  }
  return err;
}

// chiude il goal; se non e' un successo ferma le mani dove sono (nessuno scatto)
void GraspServer::end(
  bool success, bool canceled, const std::string & message, double t, const pinocchio::SE3 & oMp)
{
  auto res = std::make_shared<Grasp::Result>();
  res->success = success;
  res->message = message;
  if (success) {
    gh_->succeed(res);
    RCLCPP_INFO(node_->get_logger(), "presa riuscita: %s", message.c_str());
  } else {
    hooks_.unlock_wrists();
    hooks_.set_hand_rot_weight(5.0);
    const pinocchio::SE3 pMo = oMp.inverse();
    for (int k = 0; k < 2; ++k) {
      hooks_.move_hand(k, pMo * robot_.framePlacement(hands_[k]), 0.5, t, oMp);
    }
    if (canceled) {
      gh_->canceled(res);
      RCLCPP_WARN(node_->get_logger(), "presa annullata: %s", message.c_str());
    } else {
      gh_->abort(res);
      RCLCPP_ERROR(node_->get_logger(), "presa fallita: %s", message.c_str());
    }
  }
  gh_.reset();
  setPhase(Phase::IDLE);
}

// il DetachableJoint parte agganciato: lo stacco finche' non risulta staccato
void GraspServer::initialDetach(double t)
{
  if (initial_detach_done_) {
    return;
  }
  if (detachable_state_ == "detached") {
    initial_detach_done_ = true;
    RCLCPP_INFO(node_->get_logger(), "DetachableJoint staccato all'avvio");
    return;
  }
  if (t - last_detach_t_ > 1.0) {
    detach_pub_->publish(std_msgs::msg::Empty());
    last_detach_t_ = t;
  }
}

// muove le mani in modo che la SCATOLA vada in box_target
// (bMr_ e rMl_ sono le relazioni scatola-mano dx e mano dx-mano sx salvate all'aggancio)
void GraspServer::startMoveBox(
  const pinocchio::SE3 & box_target, double duration, double t, const pinocchio::SE3 & oMp)
{
  const pinocchio::SE3 pMo = oMp.inverse();
  target_w_[1] = box_target * bMr_;
  target_w_[0] = target_w_[1] * rMl_;
  for (int k = 0; k < 2; ++k) {
    hooks_.move_hand(k, pMo * target_w_[k], duration, t, oMp);
  }
  move_dur_ = duration;
  phase_t0_ = t;
  phase_started_ = true;
}

// log di controllo durante il sollevamento: rotazione della mano dx rispetto al target
// e quota dello spigolo piu' basso della scatola (il piano del tavolo e' a 0.600 m)
void GraspServer::logLift(double t)
{
  if (t - last_dbg_t_ < 0.2) {
    return;
  }
  const pinocchio::SE3 oMr = robot_.framePlacement(hands_[1]);
  const double rot_err = pinocchio::log3(
    oMr.rotation().transpose() * target_w_[1].rotation()).norm();
  // posa VERA della scatola: e' saldata all'avambraccio, non alla mano
  const pinocchio::SE3 oMb = currentBoxPose();
  // inclinazione = angolo tra l'asse verticale della scatola e la verticale del mondo
  double cz = oMb.rotation()(2, 2);
  if (cz > 1.0) {cz = 1.0;}
  const double tilt = std::acos(cz);
  double z_min = 1.0e9;
  for (int i = 0; i < 4; ++i) {
    double sx = 0.5 * box_size_.x();
    double sy = 0.5 * box_size_.y();
    if (i == 1 || i == 3) {sx = -sx;}
    if (i == 2 || i == 3) {sy = -sy;}
    const Eigen::Vector3d spigolo =
      oMb.act(Eigen::Vector3d(sx, sy, -0.5 * box_size_.z()));
    if (spigolo.z() < z_min) {z_min = spigolo.z();}
  }
  RCLCPP_INFO(node_->get_logger(),
    "lift: rot mano dx %.1f deg | inclinazione pacco %.1f deg | spigolo basso z=%.3f",
    rot_err * 57.2958, tilt * 57.2958, z_min);
  last_dbg_t_ = t;
}

// ------------------------------------------------------------- macchina a stati
void GraspServer::update(
  double t, const pinocchio::SE3 & oMp, const Eigen::Vector3d & base_pos, double base_yaw)
{
  initialDetach(t);

  if (phase_ == Phase::IDLE) {
    // durante il trasporto controllo che il pacco resti dritto
    if (carrying_ && t - last_dbg_t_ > 0.2) {
      // pitch firmato di una rotazione (indipendente dall'imbardata)
      auto pitch = [](const Eigen::Matrix3d & R) {
          return std::atan2(-R(2, 0), std::sqrt(R(0, 0) * R(0, 0) + R(1, 0) * R(1, 0))) * 57.2958;
        };
      const Eigen::Matrix3d Rb = currentBoxPose().rotation();
      const Eigen::Matrix3d Rt = robot_.framePlacement(robot_.frameId("torso_link")).rotation();
      const Eigen::Matrix3d Rp = oMp.rotation();
      RCLCPP_INFO(node_->get_logger(),
        "trasporto: pacco %.1f | bacino %.1f | torso-bacino %.1f | pacco-torso %.1f deg",
        pitch(Rb), pitch(Rp), pitch(Rp.transpose() * Rt), pitch(Rt.transpose() * Rb));
      last_dbg_t_ = t;
    }
    return;
  }
  // fasi del rilascio: hanno il loro goal handle
  if (phase_ == Phase::RELEASE_FORWARD || phase_ == Phase::RELEASE_LOWER ||
    phase_ == Phase::RELEASE_DETACH || phase_ == Phase::RELEASE_OPEN ||
    phase_ == Phase::RELEASE_HOME)
  {
    if (gh_release_) {
      updateRelease(t, oMp, base_yaw);
    }
    return;
  }
  if (!gh_) {
    return;
  }
  if (gh_->is_canceling()) {
    end(false, true, "annullata in " + phaseName(), t, oMp);
    return;
  }

  double err = 0.0;
  if (phase_started_) {
    err = handError();
  }

  // feedback a 10 Hz
  if (t - last_fb_t_ > 0.1) {
    auto fb = std::make_shared<Grasp::Feedback>();
    fb->phase = phaseName();
    fb->hand_error = err;
    gh_->publish_feedback(fb);
    last_fb_t_ = t;
  }

  if (phase_ == Phase::PREGRASP) {
    if (!phase_started_) {
      for (int k = 0; k < 2; ++k) {
        hand_start_pose_[k] = robot_.framePlacement(hands_[k]);
        hand_home_p_[k] = oMp.inverse() * hand_start_pose_[k];
      }
      // controllo di portata: pacco nel frame del robot (avanti, laterale)
      const double dxw = box_w_.translation().x() - base_pos.x();
      const double dyw = box_w_.translation().y() - base_pos.y();
      const double fwd = std::cos(base_yaw) * dxw + std::sin(base_yaw) * dyw;
      const double lat = -std::sin(base_yaw) * dxw + std::cos(base_yaw) * dyw;
      RCLCPP_INFO(node_->get_logger(), "presa: pacco a %.3f m avanti, %.3f m di lato", fwd, lat);
      if (fwd < reach_min_ || fwd > reach_max_ || std::abs(lat) > lat_max_) {
        end(false, false, "pacco fuori portata (avanti " + std::to_string(fwd) +
          " m, di lato " + std::to_string(lat) + " m)", t, oMp);
        return;
      }
      hooks_.unlock_arms();
      hooks_.unlock_wrists();
      for (int k = 0; k < 2; ++k) {
        hand_start_pose_[k] = robot_.framePlacement(hands_[k]);
      }
      startMove(gap_pre_, grasp_dz_, 5.0, t, oMp, base_yaw);
      return;
    }
    if (t - phase_t0_ > move_dur_ && err < tol_pre_) {
      setPhase(Phase::CLOSE);
    } else if (t - phase_t0_ > move_dur_ + extra_time_) {
      end(false, false, "mani non arrivate in pre-presa", t, oMp);
    }

  } else if (phase_ == Phase::CLOSE) {
    if (!phase_started_) {
      startMove(gap_close_, grasp_dz_, 3.0, t, oMp, base_yaw);
      return;
    }
    if (t - phase_t0_ > move_dur_ && err < tol_) {
      setPhase(Phase::ATTACH);
    } else if (t - phase_t0_ > move_dur_ + extra_time_) {
      end(false, false, "mani non arrivate alle facce", t, oMp);
    }

  } else if (phase_ == Phase::ATTACH) {
    if (!phase_started_) {
      phase_t0_ = t;
      last_attach_t_ = -1.0;
      phase_started_ = true;
    }
    if (detachable_state_ == "attached" || skip_attach_) {
      const pinocchio::SE3 oMr = robot_.framePlacement(hands_[1]);
      const pinocchio::SE3 oMl = robot_.framePlacement(hands_[0]);
      const pinocchio::SE3 oMe = robot_.framePlacement(robot_.frameId(payload_frame_));
      // relazioni fisse dall'aggancio in poi
      payload_fMp_ = oMe.inverse() * box_w_;   // scatola vista dall'avambraccio dx
      bMr_ = box_w_.inverse() * oMr;            // mano dx vista dalla scatola
      rMl_ = oMr.inverse() * oMl;               // mano sx vista dalla mano dx
      robot_.setPayload(payload_frame_, payload_fMp_, box_mass_, box_size_);
      carrying_ = true;
      RCLCPP_INFO(node_->get_logger(), "payload impostato: massa modello %.3f kg", robot_.mass());

      // le mani restano esattamente dove sono, con l'orientamento attuale
      const pinocchio::SE3 pMo = oMp.inverse();
      target_w_[1] = oMr;
      target_w_[0] = oMl;
      hooks_.move_hand(1, pMo * oMr, 0.5, t, oMp);
      hooks_.move_hand(0, pMo * oMl, 0.5, t, oMp);
      
      //hooks_.set_hand_rot_weight(80.0);
      setPhase(Phase::LOAD);
    } else if (t - phase_t0_ > 3.0) {
      end(false, false, "aggancio non confermato (stato: '" + detachable_state_ + "')", t, oMp);
    } else if (t - last_attach_t_ > 0.5) {
      attach_pub_->publish(std_msgs::msg::Empty());
      last_attach_t_ = t;
    }

  } else if (phase_ == Phase::LOAD) {
    if (!phase_started_) {
      phase_t0_ = t;
      phase_started_ = true;
    }
    if (t - phase_t0_ > 0.3) {
      setPhase(Phase::LIFT);
    }

  } else if (phase_ == Phase::LIFT) {
    if (!phase_started_) {
      pinocchio::SE3 box_up = box_w_;
      box_up.translation().z() += lift_dz_;
      const Eigen::Vector3d fwd(std::cos(base_yaw), std::sin(base_yaw), 0.0);
      box_up.translation() -= lift_back_ * fwd;
      box_lift_target_ = box_up;
      startMoveBox(box_up, 4.0, t, oMp);
      return;
    }
    logLift(t);
    if (t - phase_t0_ > move_dur_ && err < tol_) {
      if (use_level_) {
        box_cmd_ = box_lift_target_;
        level_iter_ = 0;
        level_prev_R_ = currentBoxPose().rotation();
        level_prev_t_ = t;
        level_w_ = 0.0;
        level_check_t_ = t;
        level_zsum_.setZero();
        level_win_t0_ = t;
        setPhase(Phase::LEVEL);
      } else {
        // livellamento disattivato: blocco le braccia e chiudo la presa
        hooks_.lock_arms();
        double cz = currentBoxPose().rotation()(2, 2);
        if (cz > 1.0) {
          cz = 1.0;
        }
        end(true, false, "pacco sollevato (senza livellamento), inclinazione " +
          std::to_string(std::acos(cz) * 57.2958) + " deg", t, oMp);
      }
    }
    else if (t - phase_t0_ > move_dur_ + extra_time_) {
      end(false, false, "sollevamento non completato (pacco agganciato)", t, oMp);
    }

  } else if (phase_ == Phase::LEVEL) {     
    // velocità angolare filtrata del pacco, a ogni ciclo
    const Eigen::Matrix3d Rb = currentBoxPose().rotation();
    const double dt = t - level_prev_t_;
    if (dt > 1e-6) {
      const double w = pinocchio::log3(level_prev_R_.transpose() * Rb).norm() / dt;
      level_w_ = 0.95 * level_w_ + 0.05 * w;
    }
    level_prev_R_ = Rb;
    level_prev_t_ = t;

    // 1) correzione in corso + assestamento: non misuro
    if (t - level_check_t_ < level_move_dur_ + level_settle_) {
      level_zsum_.setZero();
      level_win_t0_ = t;
      return;
    }
    // 2) media dell'asse verticale del pacco sulla finestra
    level_zsum_ += Rb.col(2);
    if (t - level_win_t0_ < level_win_) {
      return;
    }
    const Eigen::Vector3d zm = level_zsum_.normalized();
    double cz = zm.z();
    if (cz > 1.0) {
      cz = 1.0;
    }
    const double tilt = std::acos(cz);
    const bool fermo = level_w_ < level_w_tol_;
    RCLCPP_INFO(node_->get_logger(),
      "livellamento %d: inclinazione media %.1f deg, vel %.1f deg/s",
      level_iter_, tilt * 57.2958, level_w_ * 57.2958);

    // 3) dritto (o iterazioni finite): blocco solo da fermo
    if (tilt < level_tol_ || level_iter_ >= level_max_iter_) {
      const double t_max = level_move_dur_ + level_settle_ + level_win_ + level_wait_max_;
      if (fermo || t - level_check_t_ > t_max) {
        hooks_.lock_arms();
        end(true, false, "pacco sollevato, inclinazione finale " +
          std::to_string(tilt * 57.2958) + " deg", t, oMp);
        return;
      }
      // dritto ma ancora in movimento: nuova finestra, nessuna correzione
      level_zsum_.setZero();
      level_win_t0_ = t;
      return;
    }

    // 4) correzione lenta sull'errore medio
    Eigen::Vector3d axis = zm.cross(Eigen::Vector3d::UnitZ());
    axis.normalize();
    const Eigen::Matrix3d Rc = Eigen::AngleAxisd(level_gain_ * tilt, axis).toRotationMatrix();
    box_cmd_.rotation() = Rc * box_cmd_.rotation();
    startMoveBox(box_cmd_, level_move_dur_, t, oMp);
    level_iter_++;
    level_check_t_ = t;

  } else if (phase_ == Phase::CHEST) {          // <- questa } chiude LEVEL
    end(false, false, "fase 'al busto' non prevista", t, oMp);
  }                                             // <- chiude CHEST (ultimo ramo)
}                                               // <- chiude la funzione update()
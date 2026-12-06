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
    hooks_.set_hand_rot_weight(50.0);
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
  // posa attuale della scatola: e' rigida con la mano dx finche' i polsi sono bloccati
  const pinocchio::SE3 oMb = oMr * bMr_.inverse();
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
    "lift: rot mano dx %.1f deg | spigolo basso pacco z=%.3f (tavolo 0.600)",
    rot_err * 57.2958, z_min);
  last_dbg_t_ = t;
}

// ------------------------------------------------------------- macchina a stati
void GraspServer::update(
  double t, const pinocchio::SE3 & oMp, const Eigen::Vector3d & base_pos, double base_yaw)
{
  initialDetach(t);

  if (phase_ == Phase::IDLE || !gh_) {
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
      RCLCPP_INFO(node_->get_logger(), "payload impostato: massa modello %.3f kg", robot_.mass());

      // le mani restano esattamente dove sono, con l'orientamento attuale
      const pinocchio::SE3 pMo = oMp.inverse();
      target_w_[1] = oMr;
      target_w_[0] = oMl;
      hooks_.move_hand(1, pMo * oMr, 0.5, t, oMp);
      hooks_.move_hand(0, pMo * oMl, 0.5, t, oMp);
      hooks_.lock_wrists();
      hooks_.set_hand_rot_weight(10.0);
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
      startMoveBox(box_up, 4.0, t, oMp);
      return;
    }
    logLift(t);
    if (t - phase_t0_ > move_dur_ && err < tol_) {
      // da qui la scatola e' tenuta dagli angoli delle braccia (PD rigido nel controller),
      // non piu' dal task cartesiano delle mani
      hooks_.lock_arms();
      end(true, false, "pacco sollevato e braccia bloccate", t, oMp);
    } else if (t - phase_t0_ > move_dur_ + extra_time_) {
      end(false, false, "sollevamento non completato (pacco agganciato)", t, oMp);
    }

  } else if (phase_ == Phase::CHEST) {
    // fase non usata: la presa si chiude dopo il sollevamento
    end(false, false, "fase 'al busto' non prevista", t, oMp);
  }
}
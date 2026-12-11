#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cctype>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "g1_msgs_for_walk/action/deliver_package.hpp"
#include "g1_msgs_for_walk/action/grasp_box.hpp"
#include "g1_msgs_for_walk/action/release_box.hpp"

using namespace std::chrono_literals;

// Missione di consegna:
//   1. camera del mondo (marker in map) -> Nav2 fino a ~1 m dal pacco, ripianificando
//      periodicamente sulla posa aggiornata del marker
//   2. avvicinamento finale solo lungo X con la camera della testa (marker in odom)
//   3. presa (GraspBox) -> Nav2 fino alla destinazione -> rilascio (ReleaseBox) -> (ritorno)
class DeliveryManager : public rclcpp::Node
{
public:
  using Deliver = g1_msgs_for_walk::action::DeliverPackage;
  using GoalHandleDeliver = rclcpp_action::ServerGoalHandle<Deliver>;
  using Nav = nav2_msgs::action::NavigateToPose;
  using Grasp = g1_msgs_for_walk::action::GraspBox;
  using Release = g1_msgs_for_walk::action::ReleaseBox;
  using PoseStamped = geometry_msgs::msg::PoseStamped;

  static constexpr int CAM_WORLD = 0;   // camera fissa nel mondo, marker in map
  static constexpr int CAM_HEAD = 1;    // camera sulla testa, marker in odom

  DeliveryManager()
  : Node("delivery_manager"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    // Posizione di atterraggio pacco
    declare_parameter("drop_table_center_x", -1.0);
    declare_parameter("drop_table_center_y", 9.0);
    declare_parameter("drop_table_half_x", 1.0);
    declare_parameter("drop_table_half_y", 1.0);
    declare_parameter("drop_standoff", 1.0);   // distanza robot-faccia del tavolo [m]

    // navigazione verso il pacco
    approach_dx_ = declare_parameter<double>("approach_offset_x", 0.8);      // [m] in map
    approach_dy_ = declare_parameter<double>("approach_offset_y", 0.0);      // [m] in map
    replan_period_ = declare_parameter<double>("replan_period", 2.0);        // [s]
    replan_min_shift_ = declare_parameter<double>("replan_min_shift", 0.05); // [m]
    replan_stop_dist_ = declare_parameter<double>("replan_stop_dist", 0.4);  // [m] distanza residua

    
    // marker
    n_samples_ = declare_parameter<int>("marker_samples", 10);
    marker_timeout_ = declare_parameter<double>("marker_timeout", 5.0);      // [s]
    marker_frame_[CAM_WORLD] = declare_parameter<std::string>("marker_frame", "map");
    marker_frame_[CAM_HEAD] = declare_parameter<std::string>("head_marker_frame", "odom");

    // presa e rilascio
    use_grasp_ = declare_parameter<bool>("use_grasp", true);                 // false = simulata
    box_mass_ = declare_parameter<double>("box_mass", 0.5);
    box_size_ = declare_parameter<double>("box_size", 0.2);
    lower_height_ = declare_parameter<double>("release_lower_height", 0.30);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");

    // avvicinamento finale lungo X
    final_dist_ = declare_parameter<double>("final_distance", 0.3);         // [m] pacco davanti
    final_tol_ = declare_parameter<double>("final_tolerance", 0.05);         // [m]
    final_kp_ = declare_parameter<double>("final_kp", 0.5);                  // [1/s]
    final_vmax_ = declare_parameter<double>("final_vmax", 0.08);             // [m/s]
    final_timeout_ = declare_parameter<double>("final_timeout", 40.0);       // [s]
    final_settle_ = declare_parameter<double>("final_settle", 2.0);          // [s] fermo prima della presa
    final_lat_max_ = declare_parameter<double>("final_lat_max", 0.05);       // [m] solo avviso
    

    // avvcinamento finale lungo Y (laterale)
    final_lat_tol_ = declare_parameter<double>("final_lat_tolerance", 0.05);  // [m]
    final_kp_lat_ = declare_parameter<double>("final_kp_lat", 0.5);           // [1/s]
    final_vymax_ = declare_parameter<double>("final_vymax", 0.05);            // [m/s]

    // allontanamento post grasp lungo x
    retreat_dist_ = declare_parameter<double>("retreat_distance", 0.6);   // [m]
    retreat_v_ = declare_parameter<double>("retreat_speed", 0.08);        // [m/s]
    retreat_timeout_ = declare_parameter<double>("retreat_timeout", 30.0); // [s]

    drop_point_dist_ = declare_parameter<double>("drop_point_distance", 0.98);  // [m] dalla destinazione al punto di posa

    for (int c = 0; c < 2; ++c) {
      last_marker_time_[c] = rclcpp::Time(0, 0, RCL_ROS_TIME);
    }

    world_sub_ = create_subscription<PoseStamped>(
      declare_parameter<std::string>("marker_topic", "/aruco_single/pose"), 10,
      [this](const PoseStamped & m) {markerCallback(m, CAM_WORLD);});
    head_sub_ = create_subscription<PoseStamped>(
      declare_parameter<std::string>("head_marker_topic", "/aruco_single_d435/pose"), 10,
      [this](const PoseStamped & m) {markerCallback(m, CAM_HEAD);});

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(
      declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel"), 10);

    nav_client_ = rclcpp_action::create_client<Nav>(this, "navigate_to_pose");
    grasp_client_ = rclcpp_action::create_client<Grasp>(this, "grasp_box");
    release_client_ = rclcpp_action::create_client<Release>(this, "release_box");

    server_ = rclcpp_action::create_server<Deliver>(
      this, "deliver_package",
      std::bind(&DeliveryManager::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&DeliveryManager::handleCancel, this, std::placeholders::_1),
      std::bind(&DeliveryManager::handleAccepted, this, std::placeholders::_1));

    if (use_grasp_) {
      RCLCPP_INFO(get_logger(), "delivery_manager pronto (presa reale)");
    } else {
      RCLCPP_INFO(get_logger(), "delivery_manager pronto (presa SIMULATA)");
    }
  }

private:
  // ------------------------------------------------------------------ marker
  void markerCallback(const PoseStamped & msg, int cam)
  {
    if (msg.header.frame_id != marker_frame_[cam]) {
      return;
    }
    std::lock_guard<std::mutex> lock(marker_mutex_);
    marker_buf_[cam].push_back(msg);
    while (static_cast<int>(marker_buf_[cam].size()) > n_samples_) {
      marker_buf_[cam].erase(marker_buf_[cam].begin());
    }
    last_marker_time_[cam] = now();
  }

  void clearMarkers(int cam)
  {
    std::lock_guard<std::mutex> lock(marker_mutex_);
    marker_buf_[cam].clear();
  }

  // media degli ultimi n_samples campioni; false se pochi o vecchi
  bool boxPose(int cam, PoseStamped & out)
  {
    std::lock_guard<std::mutex> lock(marker_mutex_);
    if (static_cast<int>(marker_buf_[cam].size()) < n_samples_) {
      return false;
    }
    if ((now() - last_marker_time_[cam]).seconds() > marker_timeout_) {
      return false;
    }
    out = marker_buf_[cam].back();          // orientamento: ultimo campione
    double sx = 0.0;
    double sy = 0.0;
    double sz = 0.0;
    for (const auto & m : marker_buf_[cam]) {
      sx += m.pose.position.x;
      sy += m.pose.position.y;
      sz += m.pose.position.z;
    }
    const double n = static_cast<double>(marker_buf_[cam].size());
    out.pose.position.x = sx / n;
    out.pose.position.y = sy / n;
    out.pose.position.z = sz / n;
    return true;
  }

  // ultimo campione, se non piu' vecchio di max_age secondi
  bool latestMarker(int cam, PoseStamped & out, double max_age)
  {
    std::lock_guard<std::mutex> lock(marker_mutex_);
    if (marker_buf_[cam].empty()) {
      return false;
    }
    if ((now() - last_marker_time_[cam]).seconds() > max_age) {
      return false;
    }
    out = marker_buf_[cam].back();
    return true;
  }

  // ------------------------------------------------------------ action server
  rclcpp_action::GoalResponse handleGoal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Deliver::Goal> goal)
  {
    if (busy_) {
      RCLCPP_WARN(get_logger(), "missione gia' in corso: goal rifiutato");
      return rclcpp_action::GoalResponse::REJECT;
    }
    geometry_msgs::msg::PoseStamped check;
    if (!destinationFromName(goal->destination, check)) {
      RCLCPP_WARN(get_logger(), "destinazione '%s' non valida: usa RIGHT o BOTTOM",
        goal->destination.c_str());
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleDeliver>)
  {
    RCLCPP_INFO(get_logger(), "richiesta di annullamento della missione");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handleAccepted(const std::shared_ptr<GoalHandleDeliver> gh)
  {
    busy_ = true;
    // la missione dura minuti: gira in un thread separato, cosi' l'executor resta libero
    // di ricevere feedback e risultati delle action che chiamiamo
    std::thread{[this, gh]() {execute(gh);}}.detach();
  }


    // "RIGHT"/"BOTTOM" -> posa di arrivo davanti al tavolo di consegna (frame map)
  bool destinationFromName(const std::string & name, geometry_msgs::msg::PoseStamped & out)
  {
    std::string n = name;
    for (auto & c : n) {
      c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    const double cx = get_parameter("drop_table_center_x").as_double();
    const double cy = get_parameter("drop_table_center_y").as_double();
    const double hx = get_parameter("drop_table_half_x").as_double();
    const double hy = get_parameter("drop_table_half_y").as_double();
    const double d = get_parameter("drop_standoff").as_double();

    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
    if (n == "BOTTOM") {
      x = cx - hx - d;        // sotto il tavolo (-x)
      y = cy;
      yaw = 0.0;              // guarda verso il tavolo (+x)
    } else if (n == "RIGHT") {
      x = cx;
      y = cy - hy - d;        // a destra del tavolo (-y)
      yaw = 0.5 * M_PI;       // guarda verso il tavolo (+y)
    } else {
      return false;
    }
    out.header.frame_id = "map";
    out.header.stamp = now();
    out.pose.position.x = x;
    out.pose.position.y = y;
    out.pose.position.z = 0.0;
    out.pose.orientation.x = 0.0;
    out.pose.orientation.y = 0.0;
    out.pose.orientation.z = std::sin(0.5 * yaw);
    out.pose.orientation.w = std::cos(0.5 * yaw);
    return true;
  }

  // ---------------------------------------------------------------- missione
  void execute(const std::shared_ptr<GoalHandleDeliver> gh)
  {
    const auto goal = gh->get_goal();
    auto fb = std::make_shared<Deliver::Feedback>();
    auto result = std::make_shared<Deliver::Result>();
    std::string msg;

    // 0. posa di partenza in map (per il ritorno con Nav2)
    publishPhase(gh, fb, "posa di partenza");
    PoseStamped home;
    if (!robotPose("map", home)) {
      finish(gh, result, false, "posa del robot non disponibile (TF map -> " + base_frame_ + ")");
      return;
    }

    // 1. Nav2 fino a ~1 m dal pacco, ripianificando sulla posa aggiornata del marker
    if (!navigateToBox(gh, fb, msg)) {
      finish(gh, result, false, msg);
      return;
    }

    stopRobot(1.0);

    // 2. avvicinamento finale lungo X con la camera della testa
    if (!finalApproach(gh, fb, msg, nullptr, true)) {
      finish(gh, result, false, msg);
      return;
    }

    

    // 3. posa precisa del pacco a robot fermo (camera testa, gia' in odom)
    publishPhase(gh, fb, "misura pacco (camera testa)");
    clearMarkers(CAM_HEAD);
    PoseStamped box_head;
    if (!waitBoxPose(CAM_HEAD, box_head, gh)) {
      finish(gh, result, false, "pacco non visto dalla camera della testa");
      return;
    }
    PoseStamped box_odom;
    if (!toFrame(box_head, "odom", box_odom, msg)) {   // il GraspServer vuole 'odom'
      finish(gh, result, false, msg);
      return;
    }
    RCLCPP_INFO(get_logger(), "pacco per la presa in odom (%.3f, %.3f, %.3f)",
      box_odom.pose.position.x, box_odom.pose.position.y, box_odom.pose.position.z);

    // 4. presa
    if (!grasp(box_odom, gh, fb, msg)) {
      finish(gh, result, false, msg);
      return;
    }

    stopRobot(2.0);

    // 4b. passo indietro: da attaccato al tavolo Nav2 non riesce a pianificare
    if (!retreat(gh, fb, msg)) {
      finish(gh, result, false, msg);
      return;
    }

    stopRobot(1.0);

    // 5. navigazione verso la destinazione
    geometry_msgs::msg::PoseStamped dest;
    destinationFromName(goal->destination, dest);
    if (!navigate(dest, "navigazione verso la destinazione", gh, fb, msg)) {
      finish(gh, result, false, msg);
      return;
    }

    stopRobot(1.0);

    // 5b. ultimo tratto verso il tavolo: stessa funzione della presa, punto fisso, senza y
    PoseStamped drop_pt = dest;
    const double yaw_d = yawOf(drop_pt.pose.orientation);
    drop_pt.pose.position.x += drop_point_dist_ * std::cos(yaw_d);
    drop_pt.pose.position.y += drop_point_dist_ * std::sin(yaw_d);
    RCLCPP_INFO(get_logger(), "punto di posa in map (%.2f, %.2f)",
      drop_pt.pose.position.x, drop_pt.pose.position.y);
    if (!finalApproach(gh, fb, msg, &drop_pt, false)) {
      finish(gh, result, false, msg);
      return;
    }

    // 6. rilascio
    if (!release(gh, fb, msg)) {
      finish(gh, result, false, msg);
      return;
    }


    if (!retreat(gh, fb, msg)) {
      finish(gh, result, false, msg);
      return;
    }

    stopRobot(1.0);

    // 7. ritorno (facoltativo)
    if (goal->return_home) {
      if (!navigate(home, "ritorno", gh, fb, msg)) {
        finish(gh, result, false, "pacco consegnato, ma ritorno fallito: " + msg);
        return;
      }
    }

    finish(gh, result, true, "pacco consegnato");
  }

  // ------------------------------------------------------------------ fasi
  // invia un goal a Nav2 e restituisce il suo handle (nullptr se non accettato)
  rclcpp_action::ClientGoalHandle<Nav>::SharedPtr sendNavGoal(
    const PoseStamped & target, const std::string & phase,
    const std::shared_ptr<GoalHandleDeliver> & gh, std::shared_ptr<Deliver::Feedback> fb)
  {
    Nav::Goal nav_goal;
    nav_goal.pose = target;
    nav_goal.pose.header.stamp = now();
    auto opts = rclcpp_action::Client<Nav>::SendGoalOptions();
    opts.feedback_callback =
      [this, gh, fb, phase](rclcpp_action::ClientGoalHandle<Nav>::SharedPtr,
        const std::shared_ptr<const Nav::Feedback> f) {
        nav_remaining_ = f->distance_remaining;
        fb->phase = phase;
        fb->distance_remaining = f->distance_remaining;
        gh->publish_feedback(fb);
      };
    auto fut = nav_client_->async_send_goal(nav_goal, opts);
    if (fut.wait_for(5s) != std::future_status::ready) {
      return nullptr;
    }
    return fut.get();
  }

  // Nav2 verso il punto a ~1 m dal pacco; ogni replan_period_ rilegge il marker e,
  // se il punto si e' spostato, aggiorna il goal (Nav2 sostituisce quello in corso)
  bool navigateToBox(
    const std::shared_ptr<GoalHandleDeliver> & gh, std::shared_ptr<Deliver::Feedback> fb,
    std::string & msg)
  {
    const std::string phase = "navigazione verso il pacco";
    publishPhase(gh, fb, phase);
    if (!nav_client_->wait_for_action_server(5s)) {
      msg = phase + ": action server non disponibile";
      return false;
    }

    PoseStamped box;
    if (!waitBoxPose(CAM_WORLD, box, gh)) {
      msg = "pacco non visto dalla camera esterna";
      return false;
    }
    PoseStamped target = approachPose(box);
    RCLCPP_INFO(get_logger(), "pacco in (%.2f, %.2f) -> avvicinamento in (%.2f, %.2f)",
      box.pose.position.x, box.pose.position.y, target.pose.position.x, target.pose.position.y);

    nav_remaining_ = 1.0e9;
    auto nav_gh = sendNavGoal(target, phase, gh, fb);
    if (!nav_gh) {
      msg = phase + ": goal rifiutato";
      return false;
    }
    auto res_future = nav_client_->async_get_result(nav_gh);
    auto last_replan = now();

    while (rclcpp::ok()) {
      if (res_future.wait_for(100ms) == std::future_status::ready) {
        const auto wrapped = res_future.get();
        if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED) {
          return true;
        }
        msg = phase + ": fallita";
        return false;
      }
      if (gh->is_canceling()) {
        nav_client_->async_cancel_goal(nav_gh);
        msg = phase + ": missione annullata";
        return false;
      }

      // ripianificazione periodica
      if ((now() - last_replan).seconds() < replan_period_) {
        continue;
      }
      last_replan = now();
      if (nav_remaining_ < replan_stop_dist_) {
        continue;                       // quasi arrivato: non disturbo Nav2
      }
      PoseStamped b;
      if (!boxPose(CAM_WORLD, b)) {
        continue;                       // marker non disponibile: tengo il goal attuale
      }
      const PoseStamped nt = approachPose(b);
      const double shift = std::hypot(
        nt.pose.position.x - target.pose.position.x,
        nt.pose.position.y - target.pose.position.y);
      if (shift < replan_min_shift_) {
        continue;
      }
      auto new_gh = sendNavGoal(nt, phase, gh, fb);
      if (!new_gh) {
        RCLCPP_WARN(get_logger(), "ripianificazione: nuovo goal non accettato, tengo il precedente");
        continue;
      }
      RCLCPP_INFO(get_logger(),
        "ripianificazione: pacco in (%.2f, %.2f), goal spostato di %.3f m -> (%.2f, %.2f)",
        b.pose.position.x, b.pose.position.y, shift, nt.pose.position.x, nt.pose.position.y);
      target = nt;
      nav_gh = new_gh;
      // il goal vecchio viene interrotto da Nav2: da qui aspetto solo quello nuovo
      res_future = nav_client_->async_get_result(nav_gh);
    }
    msg = phase + ": nodo in chiusura";
    return false;
  }

  // Nav2 verso una posa fissa (destinazione, ritorno)
  bool navigate(
    const PoseStamped & target, const std::string & phase,
    const std::shared_ptr<GoalHandleDeliver> & gh, std::shared_ptr<Deliver::Feedback> fb,
    std::string & msg)
  {
    publishPhase(gh, fb, phase);
    Nav::Goal nav_goal;
    nav_goal.pose = target;
    nav_goal.pose.header.stamp = now();

    auto opts = rclcpp_action::Client<Nav>::SendGoalOptions();
    opts.feedback_callback =
      [gh, fb, phase](rclcpp_action::ClientGoalHandle<Nav>::SharedPtr,
        const std::shared_ptr<const Nav::Feedback> f) {
        fb->phase = phase;
        fb->distance_remaining = f->distance_remaining;
        gh->publish_feedback(fb);
      };
    return runAction<Nav>(nav_client_, nav_goal, opts, gh, phase, msg);
  }

  // fixed_target == nullptr: segue il marker della testa (in odom)
  // fixed_target != nullptr: va verso quel punto fisso (nel suo frame, es. map)
  // lateral == false: corregge solo la distanza in avanti, la y non conta
  bool finalApproach(
    const std::shared_ptr<GoalHandleDeliver> & gh, std::shared_ptr<Deliver::Feedback> fb,
    std::string & msg, const PoseStamped * fixed_target, bool lateral)
  {
    if (fixed_target != nullptr) {
      publishPhase(gh, fb, "avvicinamento al punto di posa");
    } else {
      publishPhase(gh, fb, "avvicinamento finale al pacco");
    }
    cancelNavigation();     // cmd_vel deve essere solo nostro
    const auto t0 = now();
    int ok_count = 0;
    double lat = 0.0;
    double fwd = 0.0;

    while (rclcpp::ok()) {
      if (gh->is_canceling()) {
        stopRobot(0.5);
        msg = "avvicinamento finale: missione annullata";
        return false;
      }
      if ((now() - t0).seconds() > final_timeout_) {
        stopRobot(0.5);
        msg = "avvicinamento finale: tempo scaduto (pacco a " + std::to_string(fwd) + " m)";
        return false;
      }

      PoseStamped box;
      PoseStamped robot;
      bool meas_ok = false;
      if (fixed_target != nullptr) {
        box = *fixed_target;
        meas_ok = robotPose(fixed_target->header.frame_id, robot);
      } else {
        meas_ok = latestMarker(CAM_HEAD, box, 0.5) && robotPose(marker_frame_[CAM_HEAD], robot);
      }
      if (!meas_ok) {
        cmd_pub_->publish(geometry_msgs::msg::Twist());
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "avvicinamento: misura non disponibile (marker o TF), attendo");
        std::this_thread::sleep_for(50ms);
        continue;
      }

      // pacco nel frame del robot
      const double yaw = yawOf(robot.pose.orientation);
      const double dx = box.pose.position.x - robot.pose.position.x;
      const double dy = box.pose.position.y - robot.pose.position.y;
      fwd = std::cos(yaw) * dx + std::sin(yaw) * dy;
      lat = -std::sin(yaw) * dx + std::cos(yaw) * dy;

      const double err = fwd - final_dist_;
      const bool x_ok = std::abs(err) < final_tol_;
      bool y_ok = std::abs(lat) < final_lat_tol_;
      if (!lateral) {
        y_ok = true;              // y non controllata: niente vy, conta solo la distanza
      }

      if (x_ok && y_ok) {
        ok_count++;
      } else {
        ok_count = 0;
      }
      if (ok_count >= 10) {          // 0.5 s con entrambi gli errori in tolleranza
        break;
      }

      // avanti/indietro
      double vx = final_kp_ * err;
      if (vx > final_vmax_) {
        vx = final_vmax_;
      }
      if (vx < -final_vmax_) {
        vx = -final_vmax_;
      }
      if (x_ok) {
        vx = 0.0;
      }
      // laterale: lat > 0 = pacco a sinistra -> vy > 0 (sinistra nel frame del robot)
      double vy = final_kp_lat_ * lat;
      if (vy > final_vymax_) {
        vy = final_vymax_;
      }
      if (vy < -final_vymax_) {
        vy = -final_vymax_;
      }
      if (y_ok) {
        vy = 0.0;
      }
      geometry_msgs::msg::Twist cmd;
      cmd.linear.x = vx;
      cmd.linear.y = vy;
      cmd_pub_->publish(cmd);

      fb->phase = "avvicinamento finale";
      fb->distance_remaining = static_cast<float>(err);
      gh->publish_feedback(fb);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "avvicinamento: avanti %.3f m (target %.2f), laterale %.3f m, vx %.3f vy %.3f m/s",
        fwd, final_dist_, lat, vx, vy);

      std::this_thread::sleep_for(50ms);
    }

    stopRobot(final_settle_);
    RCLCPP_INFO(get_logger(), "avvicinamento finito: pacco a %.3f m, laterale %.3f m", fwd, lat);
     if (lateral && std::abs(lat) > final_lat_max_) {
      RCLCPP_WARN(get_logger(), "pacco spostato di lato di %.3f m: la presa potrebbe fallire", lat);
    }
    return true;
  }


  // annulla eventuali goal Nav2 ancora attivi prima di comandare cmd_vel a mano
  void cancelNavigation()
  {
    auto fut = nav_client_->async_cancel_all_goals();
    if (fut.wait_for(2s) != std::future_status::ready) {
      RCLCPP_WARN(get_logger(), "annullamento Nav2: nessuna risposta");
    } else if (!fut.get()->goals_canceling.empty()) {
      RCLCPP_WARN(get_logger(), "Nav2 aveva ancora %zu goal attivi: annullati",
        fut.get()->goals_canceling.size());
    }
    stopRobot(1.0);         // tempo a Nav2 per smettere di pubblicare
  }

  // passo indietro in linea retta, misurato in odom, per uscire dall'ostacolo del tavolo
  bool retreat(
    const std::shared_ptr<GoalHandleDeliver> & gh, std::shared_ptr<Deliver::Feedback> fb,
    std::string & msg)
  {
    publishPhase(gh, fb, "allontanamento dal tavolo");
    cancelNavigation();     // cmd_vel deve essere solo nostro
    PoseStamped start;
    if (!robotPose("odom", start)) {
      msg = "allontanamento: posa del robot non disponibile";
      return false;
    }
    const auto t0 = now();
    while (rclcpp::ok()) {
      if (gh->is_canceling()) {
        stopRobot(0.5);
        msg = "allontanamento: missione annullata";
        return false;
      }
      if ((now() - t0).seconds() > retreat_timeout_) {
        stopRobot(0.5);
        msg = "allontanamento: tempo scaduto";
        return false;
      }
      PoseStamped p;
      if (!robotPose("odom", p)) {
        cmd_pub_->publish(geometry_msgs::msg::Twist());
        std::this_thread::sleep_for(50ms);
        continue;
      }
      const double d = std::hypot(
        p.pose.position.x - start.pose.position.x,
        p.pose.position.y - start.pose.position.y);
      if (d >= retreat_dist_) {
        break;
      }
      geometry_msgs::msg::Twist cmd;
      cmd.linear.x = -retreat_v_;
      cmd_pub_->publish(cmd);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "allontanamento: %.2f / %.2f m", d, retreat_dist_);
      std::this_thread::sleep_for(50ms);
    }
    stopRobot(final_settle_);
    return true;
  }

  bool grasp(
    const PoseStamped & box_odom, const std::shared_ptr<GoalHandleDeliver> & gh,
    std::shared_ptr<Deliver::Feedback> fb, std::string & msg)
  {
    publishPhase(gh, fb, "presa");
    if (!use_grasp_) {
      std::this_thread::sleep_for(2s);        // presa simulata
      return !gh->is_canceling();
    }
    Grasp::Goal g;
    g.box_pose = box_odom;
    g.box_mass = box_mass_;
    g.box_size.x = box_size_;
    g.box_size.y = box_size_;
    g.box_size.z = box_size_;
    auto opts = rclcpp_action::Client<Grasp>::SendGoalOptions();
    opts.feedback_callback =
      [gh, fb](rclcpp_action::ClientGoalHandle<Grasp>::SharedPtr,
        const std::shared_ptr<const Grasp::Feedback> f) {
        fb->phase = "presa: " + f->phase;
        fb->distance_remaining = 0.0F;
        gh->publish_feedback(fb);
      };
    return runAction<Grasp>(grasp_client_, g, opts, gh, "presa", msg);
  }

  bool release(
    const std::shared_ptr<GoalHandleDeliver> & gh, std::shared_ptr<Deliver::Feedback> fb,
    std::string & msg)
  {
    publishPhase(gh, fb, "rilascio");
    if (!use_grasp_) {
      std::this_thread::sleep_for(2s);        // rilascio simulato
      return !gh->is_canceling();
    }
    Release::Goal r;
    r.lower_dz = lower_height_;
    auto opts = rclcpp_action::Client<Release>::SendGoalOptions();
    opts.feedback_callback =
      [gh, fb](rclcpp_action::ClientGoalHandle<Release>::SharedPtr,
        const std::shared_ptr<const Release::Feedback> f) {
        fb->phase = "rilascio: " + f->phase;
        fb->distance_remaining = 0.0F;
        gh->publish_feedback(fb);
      };
    return runAction<Release>(release_client_, r, opts, gh, "rilascio", msg);
  }

  // invia un goal a un'action, attende il risultato, inoltra l'annullamento della missione
  template<typename ActionT>
  bool runAction(
    typename rclcpp_action::Client<ActionT>::SharedPtr client,
    const typename ActionT::Goal & goal,
    const typename rclcpp_action::Client<ActionT>::SendGoalOptions & opts,
    const std::shared_ptr<GoalHandleDeliver> & gh, const std::string & phase, std::string & msg)
  {
    if (!client->wait_for_action_server(5s)) {
      msg = phase + ": action server non disponibile";
      return false;
    }
    auto gh_future = client->async_send_goal(goal, opts);
    if (gh_future.wait_for(5s) != std::future_status::ready) {
      msg = phase + ": nessuna risposta all'invio del goal";
      return false;
    }
    auto sub_gh = gh_future.get();
    if (!sub_gh) {
      msg = phase + ": goal rifiutato";
      return false;
    }
    auto res_future = client->async_get_result(sub_gh);
    while (res_future.wait_for(100ms) != std::future_status::ready) {
      if (gh->is_canceling()) {
        client->async_cancel_goal(sub_gh);
        msg = phase + ": missione annullata";
        return false;
      }
      if (!rclcpp::ok()) {
        msg = phase + ": nodo in chiusura";
        return false;
      }
    }
    const auto wrapped = res_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED) {
      msg = phase + ": fallita";
      if (wrapped.result) {
        msg = msg + extraMessage(wrapped.result);
      }
      return false;
    }
    return true;
  }

  // motivo del fallimento, per le action che lo riportano
  std::string extraMessage(const std::shared_ptr<Grasp::Result> & r)
  {
    return " (" + r->message + ")";
  }
  std::string extraMessage(const std::shared_ptr<Release::Result> & r)
  {
    return " (" + r->message + ")";
  }
  std::string extraMessage(const std::shared_ptr<Nav::Result> &)
  {
    return "";
  }

  // ------------------------------------------------------------ supporto
  // pubblica velocita' nulla per 'seconds' secondi (il walker torna in doppio appoggio)
  void stopRobot(double seconds)
  {
    const auto t0 = now();
    while (rclcpp::ok() && (now() - t0).seconds() < seconds) {
      cmd_pub_->publish(geometry_msgs::msg::Twist());
      std::this_thread::sleep_for(50ms);
    }
  }

  static double yawOf(const geometry_msgs::msg::Quaternion & q)
  {
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  bool toFrame(const PoseStamped & in, const std::string & frame, PoseStamped & out, std::string & msg)
  {
    PoseStamped q = in;
    q.header.stamp = rclcpp::Time(0);         // TF piu' recente
    try {
      out = tf_buffer_.transform(q, frame, tf2::durationFromSec(1.0));
    } catch (const tf2::TransformException & e) {
      msg = "TF " + in.header.frame_id + " -> " + frame + ": " + e.what();
      return false;
    }
    return true;
  }

  // posa del robot (base_frame_) nel frame richiesto
  bool robotPose(const std::string & frame, PoseStamped & out)
  {
    try {
      const auto tf = tf_buffer_.lookupTransform(frame, base_frame_, tf2::TimePointZero, 2s);
      out.header.frame_id = frame;
      out.header.stamp = now();
      out.pose.position.x = tf.transform.translation.x;
      out.pose.position.y = tf.transform.translation.y;
      out.pose.position.z = 0.0;
      out.pose.orientation = tf.transform.rotation;
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "TF: %s", e.what());
      return false;
    }
  }

  bool waitBoxPose(int cam, PoseStamped & box, const std::shared_ptr<GoalHandleDeliver> & gh)
  {
    const auto t0 = now();
    while ((now() - t0).seconds() < marker_timeout_) {
      if (boxPose(cam, box)) {
        return true;
      }
      if (gh->is_canceling() || !rclcpp::ok()) {
        return false;
      }
      std::this_thread::sleep_for(100ms);
    }
    return false;
  }

  // punto a (approach_dx_, approach_dy_) dal pacco, con il robot orientato verso il pacco
  PoseStamped approachPose(const PoseStamped & box)
  {
    PoseStamped p;
    p.header.frame_id = "map";
    p.header.stamp = now();
    p.pose.position.x = box.pose.position.x + approach_dx_;
    p.pose.position.y = box.pose.position.y + approach_dy_;
    p.pose.position.z = 0.0;
    double yaw = 0.0;
    if (std::abs(approach_dx_) > 1e-6 || std::abs(approach_dy_) > 1e-6) {
      yaw = std::atan2(-approach_dy_, -approach_dx_);
    }
    p.pose.orientation.z = std::sin(0.5 * yaw);
    p.pose.orientation.w = std::cos(0.5 * yaw);
    return p;
  }

  void publishPhase(
    const std::shared_ptr<GoalHandleDeliver> & gh, std::shared_ptr<Deliver::Feedback> fb,
    const std::string & phase)
  {
    fb->phase = phase;
    fb->distance_remaining = 0.0F;
    gh->publish_feedback(fb);
    RCLCPP_INFO(get_logger(), "fase: %s", phase.c_str());
  }

  void finish(
    const std::shared_ptr<GoalHandleDeliver> & gh, std::shared_ptr<Deliver::Result> result,
    bool success, const std::string & message)
  {
    result->success = success;
    result->message = message;
    if (success) {
      gh->succeed(result);
      RCLCPP_INFO(get_logger(), "missione completata: %s", message.c_str());
    } else if (gh->is_canceling()) {
      gh->canceled(result);
      RCLCPP_WARN(get_logger(), "missione annullata: %s", message.c_str());
    } else {
      gh->abort(result);
      RCLCPP_ERROR(get_logger(), "missione fallita: %s", message.c_str());
    }
    busy_ = false;
  }

  // parametri: navigazione verso il pacco
  double approach_dx_{1.0};
  double approach_dy_{0.0};
  double replan_period_{2.0};
  double replan_min_shift_{0.05};
  double replan_stop_dist_{0.4};

  // parametri: marker
  int n_samples_{10};
  double marker_timeout_{5.0};
  std::array<std::string, 2> marker_frame_;

  // parametri: presa e rilascio
  bool use_grasp_{true};
  double box_mass_{0.5};
  double box_size_{0.2};
  double lower_height_{0.30};
  std::string base_frame_;

  // parametri: avvicinamento finale
  double final_dist_{0.30};
  double final_tol_{0.02};
  double final_kp_{0.5};
  double final_vmax_{0.08};
  double final_timeout_{40.0};
  double final_settle_{2.0};
  double final_lat_max_{0.05};
  double final_lat_tol_{0.02};
  double final_kp_lat_{0.5};
  double final_vymax_{0.05};


  double retreat_dist_{0.6};
  double retreat_v_{0.08};
  double retreat_timeout_{30.0};

  double drop_point_dist_{0.75};

  // stato
  std::atomic<bool> busy_{false};
  std::atomic<double> nav_remaining_{1.0e9};
  std::mutex marker_mutex_;
  std::array<std::vector<PoseStamped>, 2> marker_buf_;
  std::array<rclcpp::Time, 2> last_marker_time_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<PoseStamped>::SharedPtr world_sub_;
  rclcpp::Subscription<PoseStamped>::SharedPtr head_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp_action::Client<Nav>::SharedPtr nav_client_;
  rclcpp_action::Client<Grasp>::SharedPtr grasp_client_;
  rclcpp_action::Client<Release>::SharedPtr release_client_;
  rclcpp_action::Server<Deliver>::SharedPtr server_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DeliveryManager>());
  rclcpp::shutdown();
  return 0;
}
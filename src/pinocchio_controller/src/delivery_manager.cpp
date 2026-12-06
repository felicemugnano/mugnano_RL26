#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "g1_msgs_for_walk/action/deliver_package.hpp"
#include "g1_msgs_for_walk/action/grasp_box.hpp"
#include "g1_msgs_for_walk/action/release_box.hpp"

using namespace std::chrono_literals;

// Missione di consegna: partenza -> pacco -> presa -> destinazione -> rilascio -> (ritorno).
// E' un action server (DeliverPackage) e un client di NavigateToPose, GraspBox e ReleaseBox.
class DeliveryManager : public rclcpp::Node
{
public:
  using Deliver = g1_msgs_for_walk::action::DeliverPackage;
  using GoalHandleDeliver = rclcpp_action::ServerGoalHandle<Deliver>;
  using Nav = nav2_msgs::action::NavigateToPose;
  using Grasp = g1_msgs_for_walk::action::GraspBox;
  using Release = g1_msgs_for_walk::action::ReleaseBox;

  DeliveryManager()
  : Node("delivery_manager"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    approach_dx_ = declare_parameter<double>("approach_offset_x", 0.6);   // [m] mondo
    approach_dy_ = declare_parameter<double>("approach_offset_y", 0.0);   // [m] mondo
    n_samples_ = declare_parameter<int>("marker_samples", 10);
    marker_timeout_ = declare_parameter<double>("marker_timeout", 5.0);  // [s]
    use_grasp_ = declare_parameter<bool>("use_grasp", false);            // false = presa simulata
    box_mass_ = declare_parameter<double>("box_mass", 0.5);
    box_size_ = declare_parameter<double>("box_size", 0.3);
    lower_height_ = declare_parameter<double>("release_lower_height", 0.05);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");

    marker_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      declare_parameter<std::string>("marker_topic", "/aruco_single/pose"), 10,
      std::bind(&DeliveryManager::markerCallback, this, std::placeholders::_1));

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
  void markerCallback(const geometry_msgs::msg::PoseStamped & msg)
  {
    if (msg.header.frame_id != "odom") {
      return;
    }
    std::lock_guard<std::mutex> lock(marker_mutex_);
    marker_buf_.push_back(msg);
    while (static_cast<int>(marker_buf_.size()) > n_samples_) {
      marker_buf_.erase(marker_buf_.begin());
    }
    last_marker_time_ = now();
  }

  // media degli ultimi campioni del marker; false se non ci sono dati recenti
  bool boxPose(geometry_msgs::msg::PoseStamped & out)
  {
    std::lock_guard<std::mutex> lock(marker_mutex_);
    if (static_cast<int>(marker_buf_.size()) < n_samples_) {
      return false;
    }
    if ((now() - last_marker_time_).seconds() > marker_timeout_) {
      return false;
    }
    out = marker_buf_.back();               // orientamento: ultimo campione
    double sx = 0.0;
    double sy = 0.0;
    double sz = 0.0;
    for (const auto & m : marker_buf_) {
      sx += m.pose.position.x;
      sy += m.pose.position.y;
      sz += m.pose.position.z;
    }
    const double n = static_cast<double>(marker_buf_.size());
    out.pose.position.x = sx / n;
    out.pose.position.y = sy / n;
    out.pose.position.z = sz / n;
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
    if (goal->destination.header.frame_id != "map") {
      RCLCPP_WARN(get_logger(), "la destinazione deve essere nel frame 'map'");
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

  // ---------------------------------------------------------------- missione
  void execute(const std::shared_ptr<GoalHandleDeliver> gh)
  {
    const auto goal = gh->get_goal();
    auto fb = std::make_shared<Deliver::Feedback>();
    auto result = std::make_shared<Deliver::Result>();

    // 0. posa di partenza (per il ritorno)
    publishPhase(gh, fb, "posa di partenza");
    geometry_msgs::msg::PoseStamped home;
    if (!robotPose(home)) {
      finish(gh, result, false, "posa del robot non disponibile (TF map -> " + base_frame_ + ")");
      return;
    }

    // 1. posa del pacco
    publishPhase(gh, fb, "localizzazione pacco");
    geometry_msgs::msg::PoseStamped box;
    if (!waitBoxPose(box, gh)) {
      finish(gh, result, false, "pacco non visto dalla camera esterna");
      return;
    }
    geometry_msgs::msg::PoseStamped box_query = box;
    box_query.header.stamp = rclcpp::Time(0);       // usa la TF piu' recente
    geometry_msgs::msg::PoseStamped box_map;
    try {
     box_map = tf_buffer_.transform(box_query, "map", tf2::durationFromSec(1.0));
    } catch (const tf2::TransformException & e) {
      finish(gh, result, false, std::string("TF odom -> map: ") + e.what());
      return;
    }
    const geometry_msgs::msg::PoseStamped approach = approachPose(box_map);
    RCLCPP_INFO(get_logger(), "pacco in (%.2f, %.2f) -> avvicinamento in (%.2f, %.2f)",
      box_map.pose.position.x, box_map.pose.position.y,
      approach.pose.position.x, approach.pose.position.y);

    // 2. navigazione verso il pacco
    std::string msg;
    if (!navigate(approach, "navigazione verso il pacco", gh, fb, msg)) {
      finish(gh, result, false, msg);
      return;
    }

    // 3. presa
    if (!grasp(box, gh, fb, msg)) {
      finish(gh, result, false, msg);
      return;
    }

    // 4. navigazione verso la destinazione
    if (!navigate(goal->destination, "navigazione verso la destinazione", gh, fb, msg)) {
      finish(gh, result, false, msg);
      return;
    }

    // 5. rilascio
    if (!release(gh, fb, msg)) {
      finish(gh, result, false, msg);
      return;
    }

    // 6. ritorno (facoltativo)
    if (goal->return_home) {
      if (!navigate(home, "ritorno", gh, fb, msg)) {
        finish(gh, result, false, "pacco consegnato, ma ritorno fallito: " + msg);
        return;
      }
    }

    finish(gh, result, true, "pacco consegnato");
  }

  // ------------------------------------------------------------------ fasi
  bool navigate(
    const geometry_msgs::msg::PoseStamped & target, const std::string & phase,
    const std::shared_ptr<GoalHandleDeliver> & gh, std::shared_ptr<Deliver::Feedback> fb,
    std::string & msg)
  {
    publishPhase(gh, fb, phase);
    Nav::Goal nav_goal;
    nav_goal.pose = target;
    nav_goal.pose.header.stamp = now();

    auto opts = rclcpp_action::Client<Nav>::SendGoalOptions();
    opts.feedback_callback =
      [this, gh, fb, phase](rclcpp_action::ClientGoalHandle<Nav>::SharedPtr,
        const std::shared_ptr<const Nav::Feedback> f) {
        fb->phase = phase;
        fb->distance_remaining = f->distance_remaining;
        gh->publish_feedback(fb);
      };
    return runAction<Nav>(nav_client_, nav_goal, opts, gh, phase, msg);
  }

  bool grasp(
    const geometry_msgs::msg::PoseStamped & box, const std::shared_ptr<GoalHandleDeliver> & gh,
    std::shared_ptr<Deliver::Feedback> fb, std::string & msg)
  {
    publishPhase(gh, fb, "presa");
    if (!use_grasp_) {
      std::this_thread::sleep_for(2s);        // presa simulata
      return !gh->is_canceling();
    }
    Grasp::Goal g;
    g.box_pose = box;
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
    r.lower_height = lower_height_;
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
      return false;
    }
    return true;
  }

  // ------------------------------------------------------------ supporto
  bool robotPose(geometry_msgs::msg::PoseStamped & out)
  {
    try {
      const auto tf = tf_buffer_.lookupTransform("map", base_frame_, tf2::TimePointZero, 2s);
      out.header.frame_id = "map";
      out.header.stamp = now();
      out.pose.position.x = tf.transform.translation.x;
      out.pose.position.y = tf.transform.translation.y;
      out.pose.position.z = 0.0;
      out.pose.orientation = tf.transform.rotation;
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_ERROR(get_logger(), "TF: %s", e.what());
      return false;
    }
  }

  bool waitBoxPose(geometry_msgs::msg::PoseStamped & box, const std::shared_ptr<GoalHandleDeliver> & gh)
  {
    const auto t0 = now();
    while ((now() - t0).seconds() < marker_timeout_) {
      if (boxPose(box)) {
        return true;
      }
      if (gh->is_canceling() || !rclcpp::ok()) {
        return false;
      }
      std::this_thread::sleep_for(100ms);
    }
    return false;
  }

  // punto davanti al pacco, con il robot orientato verso il pacco
  geometry_msgs::msg::PoseStamped approachPose(const geometry_msgs::msg::PoseStamped & box)
  {
    geometry_msgs::msg::PoseStamped p;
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

  // parametri
  double approach_dx_{0.6};
  double approach_dy_{0.0};
  int n_samples_{10};
  double marker_timeout_{5.0};
  bool use_grasp_{false};
  double box_mass_{0.5};
  double box_size_{0.3};
  double lower_height_{0.05};
  std::string base_frame_;

  // stato
  std::atomic<bool> busy_{false};
  std::mutex marker_mutex_;
  std::vector<geometry_msgs::msg::PoseStamped> marker_buf_;
  rclcpp::Time last_marker_time_{0, 0, RCL_ROS_TIME};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr marker_sub_;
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
#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <Eigen/Dense>


#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include "pinocchio_modello_robot.hpp"
#include "MyQp.hpp"

using namespace pinocchio_controller;
using FloatArray = std_msgs::msg::Float64MultiArray;
using namespace std::chrono_literals;

class G1PubSub : public rclcpp::Node
{
public:
  G1PubSub()
  : Node("pinocchio_controller_node")
  {
    declare_parameter("cmd_interface", "effort");  // position, velocity, effort
    declare_parameter("Kp", 5.0);
    declare_parameter("end_position_x", 0.0);
    declare_parameter("end_position_y", 0.0);
    declare_parameter("end_position_z", -0.1);
    get_parameter("cmd_interface", cmd_interface_);
    get_parameter("Kp", Kp_);
    get_parameter("end_position_x", end_position_x_);
    get_parameter("end_position_y", end_position_y_);
    get_parameter("end_position_z", end_position_z_);
    declare_parameter("use_qp", true);
    declare_parameter("qp_debug_mask", 0);
    use_qp_ = get_parameter("use_qp").as_bool();
    qp_.params.debug_mask = get_parameter("qp_debug_mask").as_int();

    if (!(cmd_interface_ == "position" || cmd_interface_ == "velocity" ||
      cmd_interface_ == "effort"))
    {
      RCLCPP_ERROR(get_logger(), "cmd_interface non valida: usa 'position', 'velocity' o 'effort'");
      throw std::runtime_error("invalid cmd_interface");
    }

    // 29 giunti attuati del G1, nell'ordine dei comandi
    joint_names_ = {
      "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
      "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
      "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
      "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
      "waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
      "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
      "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
      "left_wrist_yaw_joint",
      "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
      "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
      "right_wrist_yaw_joint"};

    const std::vector<std::string> frame_names = {
      "left_ankle_roll_link", "right_ankle_roll_link", "left_wrist_yaw_link", "right_wrist_yaw_link"};

    // robot_description: nodo ausiliario separato, cosi' non serve shared_ptr(this)
    auto helper = std::make_shared<rclcpp::Node>("pinocchio_param_helper");
    auto client = std::make_shared<rclcpp::SyncParametersClient>(helper, "robot_state_publisher");
    while (!client->wait_for_service(1s)) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(get_logger(), "Interrotto durante l'attesa di robot_state_publisher");
        throw std::runtime_error("interrupted");
      }
      RCLCPP_INFO(get_logger(), "robot_state_publisher non disponibile, riprovo...");
    }
    const auto params = client->get_parameters({"robot_description"});
    if (params.empty() || params[0].as_string().empty()) {
      RCLCPP_ERROR(get_logger(), "Impossibile leggere 'robot_description'");
      throw std::runtime_error("no robot_description");
    }

    if (!robot_.load(params[0].as_string(), true, joint_names_, frame_names)) {
      RCLCPP_ERROR(get_logger(), "RobotModel::load fallito");
      throw std::runtime_error("load failed");
    }
    RCLCPP_INFO(get_logger(), "Modello Pinocchio del G1 caricato da robot_description");

    // Braccio destro per l'IK
    if (!robot_.setIKJoints({
        "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
        "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
        "right_wrist_yaw_joint"}))
    {
      throw std::runtime_error("setIKJoints failed");
    }
    right_hand_id_ = robot_.frameId("right_wrist_yaw_link");
    


    nj_ = robot_.nActuated();  // 29
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      name_to_idx_[joint_names_[i]] = i;
    }

     feet_ = {robot_.frameId("left_ankle_roll_link"), robot_.frameId("right_ankle_roll_link")};

    tau_lim_pin_ = Eigen::VectorXd::Zero(nj_);
    for (int i = 0; i < nj_; ++i) {
      tau_lim_pin_[robot_.ctrlToV()[i] - 6] = robot_.effortLimits()[i];   // ordine Pinocchio
    }
    tau_last_ = Eigen::VectorXd::Zero(nj_);
    declare_parameter("com_shift_x", 0.0);     // spostamento in avanti del CoM [m], a rampa
    get_parameter("com_shift_x", com_shift_x_);

    
    q_joints_ = Eigen::VectorXd::Zero(nj_);
    dq_joints_ = Eigen::VectorXd::Zero(nj_);
    tau_cmd_ = Eigen::VectorXd::Zero(nj_);
    desired_commands_.assign(nj_, 0.0);


    Kp_vec_ = Eigen::VectorXd::Zero(nj_);
    Kd_vec_ = Eigen::VectorXd::Zero(nj_);

    for (int i = 0; i < nj_; ++i) {
      const std::string & n = joint_names_[i];
      if (n.find("knee") != std::string::npos)          { Kp_vec_[i] = 170.0; Kd_vec_[i] = 5.0; }
      else if (n.find("hip") != std::string::npos)      { Kp_vec_[i] = 120.0; Kd_vec_[i] = 3.0; }
      else if (n.find("ankle") != std::string::npos)    { Kp_vec_[i] = 50.0;  Kd_vec_[i] = 2.0; }
      else if (n.find("waist") != std::string::npos)    { Kp_vec_[i] = 150.0; Kd_vec_[i] = 4.0; }
      else if (n.find("shoulder_yaw") != std::string::npos) { Kp_vec_[i] = 30.0; Kd_vec_[i] = 0.1; }
      else if (n.find("shoulder") != std::string::npos)     { Kp_vec_[i] = 30.0; Kd_vec_[i] = 0.1; }  // pitch e roll
      else if (n.find("elbow") != std::string::npos)        { Kp_vec_[i] = 40.0; Kd_vec_[i] = 0.5; }
      else if (n.find("wrist") != std::string::npos)        { Kp_vec_[i] = 6.0;  Kd_vec_[i] = 0.03; }
      else                                              { Kp_vec_[i] = 2.0;   Kd_vec_[i] = 0.02; }
      }


    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      std::bind(&G1PubSub::joint_state_callback, this, std::placeholders::_1));
    
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/robot_position_in_world", 10,
      std::bind(&G1PubSub::robot_position_in_world_callback, this, std::placeholders::_1));
    

    std::string topic = "/effort_controller/commands";
    if (cmd_interface_ == "position") {topic = "/position_controller/commands";}
    if (cmd_interface_ == "velocity") {topic = "/velocity_controller/commands";}
    cmd_pub_ = create_publisher<FloatArray>(topic, 10);

    timer_ = create_wall_timer(1ms, std::bind(&G1PubSub::control_loop, this));
    RCLCPP_INFO(get_logger(), "Nodo pronto, attendo /joint_states ...");


  }

private:
  void joint_state_callback(const sensor_msgs::msg::JointState & msg)
  {
    // /joint_states non garantisce l'ordine: mappa per nome
    for (size_t k = 0; k < msg.name.size(); ++k) {
      const auto it = name_to_idx_.find(msg.name[k]);
      if (it == name_to_idx_.end()) {continue;}
      if (k < msg.position.size()) {q_joints_[it->second] = msg.position[k];}
      if (k < msg.velocity.size()) {dq_joints_[it->second] = msg.velocity[k];}
    }
    joint_state_available_ = true;
  }


  void robot_position_in_world_callback(const nav_msgs::msg::Odometry & msg)
{
  const auto & p = msg.pose.pose.position;
  const auto & q = msg.pose.pose.orientation;
  const auto & v = msg.twist.twist.linear;
  const auto & w = msg.twist.twist.angular;

  base_pos_ = {p.x, p.y, p.z};
  base_quat_ = Eigen::Quaterniond(q.w, q.x, q.y, q.z);
  base_quat_.normalize();

  const Eigen::Vector3d lin(v.x, v.y, v.z), ang(w.x, w.y, w.z);
  const bool valid = lin.allFinite() && ang.allFinite() &&
    lin.norm() < 10.0 && ang.norm() < 30.0;
  if (valid) {
    base_lin_vel_ = lin;
    base_ang_vel_ = ang;
  }   // altrimenti tengo l'ultima velocita' valida

  odom_available_ = true;
}


  /*void control_loop()
  {
    if (!joint_state_available_) {return;}
    if (!odom_available_) {return;}

    robot_.setState(base_pos_, base_quat_, base_lin_vel_, base_ang_vel_,q_joints_, dq_joints_);
    const Eigen::Vector3d com = robot_.com();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "CoM: x=%.3f y=%.3f z=%.3f", com.x(), com.y(), com.z());
    robot_.update();
    

    if (!initialized_) {
      init_hand_pose_ = robot_.forwardKinematics(q_joints_, right_hand_id_);
      q_cmd_ = q_joints_;
      t0_ = now();
      initialized_ = true;
    }

    const double t = (now() - t0_).seconds();
    const double s = std::min(t / 3.0, 1.0);            // rampa di 2 s
    Eigen::Vector3d target_position = init_hand_pose_.translation();   
    target_position.z() += s*0.2;
    
   
    const pinocchio::SE3 target(
          init_hand_pose_.rotation(),
          target_position
      );
    time_ = this->get_clock()->now();
    const auto res = robot_.inverseKinematics(right_hand_id_, target, q_cmd_);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000, "IK: converged=%d err=%.4f it=%d",
      res.converged, res.error_norm, res.iterations);
      
    if (cmd_interface_ == "position") {
      for (int i = 0; i < nj_; ++i) {desired_commands_[i] = q_cmd_[i];}
    } else if (cmd_interface_ == "velocity") {
      std::fill(desired_commands_.begin(), desired_commands_.end(), 0.0);
    } else {
      Eigen::VectorXd tau = Kp_vec_.cwiseProduct(q_cmd_ - q_joints_) - Kd_vec_.cwiseProduct(dq_joints_)+ robot_.staticTorques(feet);;
      tau = tau.cwiseMax(-robot_.effortLimits()).cwiseMin(robot_.effortLimits());
      for (int i = 0; i < nj_; ++i) {desired_commands_[i] = tau[i];}
    }


    FloatArray msg;
    msg.data = desired_commands_;
    cmd_pub_->publish(msg);
  }*/


  void control_loop()
{
  if (!joint_state_available_ || !odom_available_) {return;}

  robot_.setState(base_pos_, base_quat_, base_lin_vel_, base_ang_vel_, q_joints_, dq_joints_);
  robot_.update();

  if (!initialized_) {
  init_hand_pose_ = robot_.forwardKinematics(q_joints_, right_hand_id_);
  q_cmd_ = q_joints_;
  com0_ = robot_.comPos();
  R0_ = robot_.baseRotation();
  foot_ref_.clear();
  for (const auto id : feet_) {foot_ref_.push_back(robot_.framePlacement(id));}
    t0_ = now();
    initialized_ = true;
  }


  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "CoM: x=%.3f y=%.3f z=%.3f",
    robot_.comPos().x(), robot_.comPos().y(), robot_.comPos().z());

  const double t = (now() - t0_).seconds();
  const double s = std::min(t / 3.0, 1.0);

  // --- IK del braccio destro ---
  Eigen::Vector3d target_position = init_hand_pose_.translation();
  target_position.z() += s * 0.2;
  target_position.x() += s * 0.2;
  target_position.y() += s * -0.1;
  const pinocchio::SE3 target(init_hand_pose_.rotation(), target_position);
  const auto res = robot_.inverseKinematics(right_hand_id_, target, q_cmd_);
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "IK: converged=%d err=%.4f it=%d",
    res.converged, res.error_norm, res.iterations);

  if (cmd_interface_ == "position") {
    for (int i = 0; i < nj_; ++i) {desired_commands_[i] = q_cmd_[i];}
  } else if (cmd_interface_ == "velocity") {
    std::fill(desired_commands_.begin(), desired_commands_.end(), 0.0);
  } else {
    RCLCPP_INFO_ONCE(get_logger(), "nj=%d q_cmd=%ld q=%ld dq=%ld lim=%ld ctrl=%zu",
    nj_, (long)q_cmd_.size(), (long)q_joints_.size(), (long)dq_joints_.size(),
    (long)tau_lim_pin_.size(), robot_.ctrlToV().size());
    // postura: accelerazioni desiderate (ordine Pinocchio)
    QpTargets T;
    T.ddq_posture = Eigen::VectorXd::Zero(nj_);
    for (int i = 0; i < nj_; ++i) {
      const int p = robot_.ctrlToV()[i] - 6;
      T.ddq_posture[p] = Kp_acc_ * (q_cmd_[i] - q_joints_[i]) - Kd_acc_ * dq_joints_[i];
    }
    T.com_ref = com0_;
    T.com_ref.x() += s * com_shift_x_;
    T.R_base_ref = R0_;
    T.foot_ref = foot_ref_;
    T.tau_min = -tau_lim_pin_;
    T.tau_max = tau_lim_pin_;

    Eigen::VectorXd tau_pin, f;
    Eigen::VectorXd tau_ctrl = Eigen::VectorXd::Zero(nj_);   // DEVE essere dimensionato
    const bool ok = use_qp_ && qp_.solve(robot_, feet_, T, tau_pin, f);

    if (ok) {
      robot_.tauPinToControl(tau_pin, tau_ctrl);
      tau_last_ = tau_ctrl;
      if (f.size() >= 12) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
          "fz sinistro=%.1f destro=%.1f", f[2], f[8]);
      }
    } else {
      // fallback: PD + gravita'
      tau_ctrl = Kp_vec_.cwiseProduct(q_cmd_ - q_joints_) - Kd_vec_.cwiseProduct(dq_joints_) +
        robot_.staticTorques(feet_);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "QP fallito: uso PD + gravita'");
    }
    tau_ctrl = tau_ctrl.cwiseMax(-robot_.effortLimits()).cwiseMin(robot_.effortLimits());
    for (int i = 0; i < nj_; ++i) {desired_commands_[i] = tau_ctrl[i];}
  }

  FloatArray msg;
  msg.data = desired_commands_;
  cmd_pub_->publish(msg);
}

  RobotModel robot_;
  MyQp qp_; 
  std::vector<std::string> joint_names_;
  std::unordered_map<std::string, size_t> name_to_idx_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<FloatArray>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  Eigen::VectorXd q_joints_, dq_joints_, q_cmd_, tau_cmd_;
  Eigen::VectorXd dq_cmd, ddq_cmd;
  std::vector<double> desired_commands_;
  pinocchio::SE3 init_hand_pose_;
  pinocchio::FrameIndex right_hand_id_{0};

  Eigen::Vector3d base_pos_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond base_quat_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d base_lin_vel_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d base_ang_vel_ = Eigen::Vector3d::Zero();
  bool odom_available_{false};
  std::vector<pinocchio::FrameIndex> feet_;
  std::vector<pinocchio::SE3> foot_ref_;
  Eigen::Vector3d com0_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R0_ = Eigen::Matrix3d::Identity();
  Eigen::VectorXd tau_lim_pin_, tau_last_;
  double com_shift_x_{0.0};
  double Kp_acc_{100.0}, Kd_acc_{20.0}; 

  int nj_{0};
  bool joint_state_available_{false};
  bool initialized_{false};
  std::string cmd_interface_;
  double Kp_{5.0};
  double end_position_x_{0.0};
  double end_position_y_{0.0};
  double end_position_z_{0.0};
  Eigen::VectorXd Kp_vec_, Kd_vec_;
  rclcpp::Time t0_;
  rclcpp::Time time_;
  bool use_qp_{true};
  int odom_count_{0};
  
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<G1PubSub>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("pinocchio_controller_node"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
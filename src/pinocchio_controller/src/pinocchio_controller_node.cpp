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

#include "pinocchio_modello_robot.hpp"

using namespace pinocchio_controller;
using FloatArray = std_msgs::msg::Float64MultiArray;
using namespace std::chrono_literals;

class G1PubSub : public rclcpp::Node
{
public:
  G1PubSub()
  : Node("pinocchio_controller_node")
  {
    declare_parameter("cmd_interface", "position");  // position, velocity, effort
    declare_parameter("Kp", 5.0);
    declare_parameter("end_position_x", 0.0);
    declare_parameter("end_position_y", 0.0);
    declare_parameter("end_position_z", -0.1);
    get_parameter("cmd_interface", cmd_interface_);
    get_parameter("Kp", Kp_);
    get_parameter("end_position_x", end_position_x_);
    get_parameter("end_position_y", end_position_y_);
    get_parameter("end_position_z", end_position_z_);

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
    q_joints_ = Eigen::VectorXd::Zero(nj_);
    dq_joints_ = Eigen::VectorXd::Zero(nj_);
    tau_cmd_ = Eigen::VectorXd::Zero(nj_);
    desired_commands_.assign(nj_, 0.0);

    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      std::bind(&G1PubSub::joint_state_callback, this, std::placeholders::_1));

    std::string topic = "/effort_controller/commands";
    if (cmd_interface_ == "position") {topic = "/position_controller/commands";}
    if (cmd_interface_ == "velocity") {topic = "/velocity_controller/commands";}
    cmd_pub_ = create_publisher<FloatArray>(topic, 10);

    timer_ = create_wall_timer(10ms, std::bind(&G1PubSub::control_loop, this));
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

  void control_loop()
  {
    if (!joint_state_available_) {return;}

    // TODO: base flottante da odometria/simulatore; per ora ferma all'identita'
    robot_.setState(
      Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity(),
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), q_joints_, dq_joints_);
    robot_.update();

    if (!initialized_) {
      init_hand_pose_ = robot_.framePlacement(right_hand_id_);
      q_cmd_ = q_joints_;
      initialized_ = true;
      RCLCPP_INFO_STREAM(
        get_logger(), "Posa iniziale mano destra: " <<
          init_hand_pose_.translation().transpose());
    }
    
    Eigen::Vector3d target_position = init_hand_pose_.translation();

      target_position.z() += 0.50;  // Alza la mano di 10 cm

      const pinocchio::SE3 target(
          init_hand_pose_.rotation(),
          target_position
      );
    const auto res = robot_.inverseKinematics(right_hand_id_, target, q_cmd_);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000, "IK: converged=%d err=%.4f it=%d",
      res.converged, res.error_norm, res.iterations);
    


    if (cmd_interface_ == "position") {
      for (int i = 0; i < nj_; ++i) {desired_commands_[i] = q_cmd_[i];}
    } else if (cmd_interface_ == "velocity") {
      std::fill(desired_commands_.begin(), desired_commands_.end(), 0.0);
    } else {
      // tau_cmd_ va riempito con la legge di controllo, nell'ordine dei comandi
      for (int i = 0; i < nj_; ++i) {desired_commands_[i] = tau_cmd_[i];}
    }

    FloatArray msg;
    msg.data = desired_commands_;
    cmd_pub_->publish(msg);
  }

  RobotModel robot_;
  std::vector<std::string> joint_names_;
  std::unordered_map<std::string, size_t> name_to_idx_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Publisher<FloatArray>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  Eigen::VectorXd q_joints_, dq_joints_, q_cmd_, tau_cmd_;
  std::vector<double> desired_commands_;
  pinocchio::SE3 init_hand_pose_;
  pinocchio::FrameIndex right_hand_id_{0};

  int nj_{0};
  bool joint_state_available_{false};
  bool initialized_{false};
  std::string cmd_interface_;
  double Kp_{5.0};
  double end_position_x_{0.0};
  double end_position_y_{0.0};
  double end_position_z_{0.0};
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
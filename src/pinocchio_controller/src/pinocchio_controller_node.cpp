#include <algorithm>
#include <cmath>
#include <chrono>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>
#include <Eigen/Dense>


#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/wrench.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include "pinocchio_modello_robot.hpp"
#include "MyQp.hpp"
#include "Walker.hpp"
#include "HandTrajectory.hpp"
#include "GraspServer.hpp"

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
    get_parameter("cmd_interface", cmd_interface_);
    get_parameter("Kp", Kp_);
    declare_parameter("use_qp", true);
    declare_parameter("use_mpc", true);
    declare_parameter("mpc_adjust", true);
    declare_parameter("mpc_feedback", 1.0);
    declare_parameter("mpc_feedback_vel", 1.0);
    declare_parameter("mpc_foot_feedback", 1.0);
    

    // --- camminata ---
    declare_parameter("walk", true);          // true = cammina dopo walk_delay secondi
    declare_parameter("walk_delay", 3.0);      // attesa in piedi prima di partire [s]
    declare_parameter("step_length", 0.25);    // [m]
    declare_parameter("step_height", 0.04 );    // [m]
    declare_parameter("t_ss", 0.6);            // appoggio singolo [s]
    declare_parameter("t_ds", 0.6);            // doppio appoggio [s]
    declare_parameter("use_contact_sensor", true);
    
    use_qp_ = get_parameter("use_qp").as_bool();
    use_contact_sensor_ = get_parameter("use_contact_sensor").as_bool();
    walk_enabled_ = get_parameter("walk").as_bool();
    walk_delay_ = get_parameter("walk_delay").as_double();

    walk_.sched.params.step_height = get_parameter("step_height").as_double();
    walk_.sched.params.t_ss = get_parameter("t_ss").as_double();
    walk_.sched.params.t_ds = get_parameter("t_ds").as_double();        
    walk_.use_mpc = get_parameter("use_mpc").as_bool();
    walk_.mpc.params.adjust = get_parameter("mpc_adjust").as_bool();
    walk_.mpc.params.feedback = get_parameter("mpc_feedback").as_double();
    walk_.mpc.params.feedback_vel = get_parameter("mpc_feedback_vel").as_double();
    walk_.mpc.params.foot_feedback = get_parameter("mpc_foot_feedback").as_double();
    walk_.sched.params.width = 0.18;
    walk_.sched.params.max_step_y = 0.03;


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
      "left_ankle_roll_link", "right_ankle_roll_link", "left_wrist_yaw_link", "right_wrist_yaw_link",
      "left_rubber_hand", "right_rubber_hand", "right_elbow_link"};
    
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

    nj_ = robot_.nActuated();  // 29
    for (size_t i = 0; i < joint_names_.size(); ++i) {
      name_to_idx_[joint_names_[i]] = i;
    }


    /* Testing delle funzioni SetPayload e clearPayload
    const double m0 = robot_.mass();      // o il nome del tuo getter
    const pinocchio::SE3 fMp(Eigen::Matrix3d::Identity(), Eigen::Vector3d(0.15, 0.0, 0.0));
    const bool ok = robot_.setPayload("right_rubber_hand", fMp, 0.5, Eigen::Vector3d(0.3, 0.3, 0.3));
    const double m1 = robot_.mass();
    robot_.clearPayload();
    const double m2 = robot_.mass();
    RCLCPP_INFO(get_logger(), "payload ok=%d  m0=%.3f  m1=%.3f  m2=%.3f", ok, m0, m1, m2);*/
    
    

    // Braccio destro per l'IK
    if (!robot_.setIKJoints({
        "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
        "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
        "right_wrist_yaw_joint"}))
    {
      throw std::runtime_error("setIKJoints failed");
    }
    right_hand_id_ = robot_.frameId("right_wrist_yaw_link");
    const std::vector<std::string> right_arm = {
      "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
      "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint",
      "right_wrist_yaw_joint"};
    const std::vector<std::string> left_arm = {
      "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
      "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint",
      "left_wrist_yaw_joint"};


    

    feet_ = {robot_.frameId("left_ankle_roll_link"), robot_.frameId("right_ankle_roll_link")};
    hands_ = {robot_.frameId("left_rubber_hand"), robot_.frameId("right_rubber_hand")};

    
    for (const auto & name : right_arm) {
      const auto it = std::find(joint_names_.begin(), joint_names_.end(), name);
      if (it != joint_names_.end()) {
        const size_t i = static_cast<size_t>(std::distance(joint_names_.begin(), it));
        right_arm_idx_.push_back(robot_.ctrlToV()[i] - 6);
        arm_ctrl_idx_.push_back(static_cast<int>(i));
        arm_post_idx_.push_back(robot_.ctrlToV()[i] - 6);
        if (name.find("wrist") != std::string::npos) {
          wrist_ctrl_idx_.push_back(static_cast<int>(i));
          wrist_post_idx_.push_back(robot_.ctrlToV()[i] - 6);
        }
      }
    }

    for (const auto & name : left_arm) {
      const auto it = std::find(joint_names_.begin(), joint_names_.end(), name);
      if (it != joint_names_.end()) {
        const size_t i = static_cast<size_t>(std::distance(joint_names_.begin(), it));
        left_arm_idx_.push_back(robot_.ctrlToV()[i] - 6);
        arm_ctrl_idx_.push_back(static_cast<int>(i));
        arm_post_idx_.push_back(robot_.ctrlToV()[i] - 6);
        if (name.find("wrist") != std::string::npos) {
          wrist_ctrl_idx_.push_back(static_cast<int>(i));
          wrist_post_idx_.push_back(robot_.ctrlToV()[i] - 6);
        }
      }
    }

    hand_dof_mask_ = Eigen::VectorXd::Zero(robot_.nv());
    //for (int i = 0; i < 6; ++i) {hand_dof_mask_(i) = 1.0;}
    for (int idx : left_arm_idx_) {hand_dof_mask_(idx + 6) = 1.0;}
    for (int idx : right_arm_idx_) {hand_dof_mask_(idx + 6) = 1.0;}
    for (const char * w : {/*"waist_yaw_joint", "waist_roll_joint", */"waist_pitch_joint"}) {
      const auto it = std::find(joint_names_.begin(), joint_names_.end(), w);
      if (it != joint_names_.end()) {
        const size_t i = static_cast<size_t>(std::distance(joint_names_.begin(), it));
        hand_dof_mask_(robot_.ctrlToV()[i]) = 1.0;
      }
    }


    tau_lim_pin_ = Eigen::VectorXd::Zero(nj_);
    for (int i = 0; i < nj_; ++i) {
      tau_lim_pin_[robot_.ctrlToV()[i] - 6] = robot_.effortLimits()[i];   // ordine Pinocchio
    }
    tau_last_ = Eigen::VectorXd::Zero(nj_);

    // peso della postura per giunto (ordine Pinocchio): basso sulle gambe, che devono
    // essere libere di seguire CoM e piedi
    w_post_pin_ = Eigen::VectorXd::Ones(nj_);
    for (int i = 0; i < nj_; ++i) {
      const std::string & n = joint_names_[i];
      const bool leg = n.find("hip") != std::string::npos ||
        n.find("knee") != std::string::npos || n.find("ankle") != std::string::npos;
      if (leg) {w_post_pin_[robot_.ctrlToV()[i] - 6] = 0.05;}
    }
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

    left_sensor_foot = create_subscription<geometry_msgs::msg::Wrench>(
      "/force_torque/left_foot", 10,
      std::bind(&G1PubSub::left_sensor_foot_callback, this, std::placeholders::_1));

    right_sensor_foot = create_subscription<geometry_msgs::msg::Wrench>(
      "/force_torque/right_foot", 10,
      std::bind(&G1PubSub::right_sensor_foot_callback, this, std::placeholders::_1));

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&G1PubSub::cmd_sub_callback, this, std::placeholders::_1));  

    
    std::string topic = "/effort_controller/commands";
    if (cmd_interface_ == "position") {topic = "/position_controller/commands";}
    if (cmd_interface_ == "velocity") {topic = "/velocity_controller/commands";}
    cmd_pub_ = create_publisher<FloatArray>(topic, 10);
    

    GraspHooks hooks;
    hooks.move_hand = std::bind(&G1PubSub::startHandMove, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3,
      std::placeholders::_4, std::placeholders::_5);
    hooks.lock_arms = [this]() {
        for (int i : arm_ctrl_idx_) {q_cmd_[i] = q_joints_[i];}
        hand_move_active_[0] = false;
        hand_move_active_[1] = false;
        arms_locked_ = true;
      };
    hooks.unlock_arms = [this]() {arms_locked_ = false;};
    hooks.set_hand_rot_weight = [this](double w) {qp_.params.w_hand_rot = w;};
    hooks.lock_wrists = [this]() {
        // solo i polsi del braccio DESTRO (i primi 3): la scatola e' sul braccio dx,
        // la mano sx resta libera di orientarsi e non sovravincola il QP
        for (size_t j = 0; j < 3; ++j) {
          q_cmd_[wrist_ctrl_idx_[j]] = q_joints_[wrist_ctrl_idx_[j]];
          hand_dof_mask_(wrist_post_idx_[j] + 6) = 0.0;
        }
        wrists_locked_ = true;
      };
    hooks.unlock_wrists = [this]() {
        for (int p : wrist_post_idx_) {hand_dof_mask_(p + 6) = 1.0;}
        wrists_locked_ = false;
      };
    grasp_ = std::make_unique<GraspServer>(this, robot_, hands_, hooks);

    timer_ = create_wall_timer(2ms, std::bind(&G1PubSub::control_loop, this));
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
    updateStamp(rclcpp::Time(msg.header.stamp).seconds());
    joint_state_available_ = true;
  }


  void robot_position_in_world_callback(const nav_msgs::msg::Odometry & msg)
  {
    const auto & p = msg.pose.pose.position;
    const auto & q = msg.pose.pose.orientation;
    const Eigen::Vector3d pos(p.x, p.y, p.z);
    Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
    quat.normalize();
    const double stamp = rclcpp::Time(msg.header.stamp).seconds();

    // velocita' = differenza tra questa posa e la precedente, divisa per il tempo trascorso
    if (have_prev_pose_ && stamp > prev_stamp_) {
      const double dt = stamp - prev_stamp_;
      const Eigen::Vector3d lin = (pos - prev_pos_) / dt;
      const Eigen::AngleAxisd aa(quat * prev_quat_.inverse());
      const Eigen::Vector3d ang = aa.axis() * aa.angle() / dt;
      if (lin.allFinite() && ang.allFinite() && lin.norm() < 10.0 && ang.norm() < 30.0) {
        base_lin_vel_ = lin;
        base_ang_vel_ = ang;
      }
    }
    prev_pos_ = pos;
    prev_quat_ = quat;
    prev_stamp_ = stamp;
    have_prev_pose_ = true;

    base_pos_ = pos;
    base_quat_ = quat;
    updateStamp(stamp);
    odom_available_ = true;
  }

  void updateContact(int k, double fz)
  {
    // soglia diversa a seconda dello stato attuale (isteresi)
    const bool candidate = foot_contact_[k] ? (fz > F_OFF_) : (fz > F_ON_);
    if (candidate == foot_contact_[k]) {contact_count_[k] = 0; return;}
    if (++contact_count_[k] >= N_CONFIRM_) {
      foot_contact_[k] = candidate;
      contact_count_[k] = 0;
      /*RCLCPP_INFO(get_logger(), "SENSORE %s: %s (fz=%.1f)",
        k == 0 ? "sx" : "dx", candidate ? "A TERRA" : "IN ARIA", fz);*/
    }
  }

  void left_sensor_foot_callback(const geometry_msgs::msg::Wrench & msg)
    {
      foot_force_[0] = {msg.force.x, msg.force.y, msg.force.z};
      foot_torque_[0] = {msg.torque.x, msg.torque.y, msg.torque.z};   // sinistro
      ft_available_[0] = true;
      updateContact(0, msg.force.z);   //piede sinistro

    }

  void right_sensor_foot_callback(const geometry_msgs::msg::Wrench & msg)
    {
      foot_force_[1] = {msg.force.x, msg.force.y, msg.force.z};
      foot_torque_[1] = {msg.torque.x, msg.torque.y, msg.torque.z};   // destro
      ft_available_[1] = true;
      updateContact(1, msg.force.z);   //piede destro
    }

  void cmd_sub_callback(const geometry_msgs::msg::Twist & msg)
  {
    cmd_.vx = msg.linear.x;
    cmd_.vy = msg.linear.y;
    cmd_.wz = msg.angular.z;
    cmd_stamp_ = t_last_;
  }

  bool Center_of_Pressure_Ankle(int k, double d, double & cx, double & cy) const
  {
    const double fz = foot_force_[k][2];
    if (fz < 30.0) {return false;}
    cx = -(foot_torque_[k][1] + d * foot_force_[k][0]) / fz;
    cy =  (foot_torque_[k][0] - d * foot_force_[k][1]) / fz;
    return true;
  }

  // Tempo del controllo: quello dei messaggi del simulatore (se valorizzato), cosi' la
  // camminata resta sincronizzata anche se la simulazione non gira in tempo reale.
  void updateStamp(double s) {if (s > stamp_) {stamp_ = s;}}
  double timeNow() {return (stamp_ > 0.0) ? stamp_ : now().seconds();}

    // avvia un movimento della mano destra dalla posa ATTUALE a 'to'
  void startHandMove(int k, const pinocchio::SE3 & to_p, double duration, double t_now, const pinocchio::SE3 & oMp)
  {
    hand_from_[k] = oMp.inverse() * robot_.framePlacement(hands_[k]);
    hand_to_[k] = to_p;
    hand_t0_[k] = t_now;
    hand_T_[k] = duration;
    hand_move_active_[k] = true;
  }

  static pinocchio::SE3 planFrame(const QpTargets & T)
  {
    const double yaw = std::atan2(T.R_base_ref(1, 0), T.R_base_ref(0, 0));
    return pinocchio::SE3(
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix(), T.com_ref);
  }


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
      t0_s_ = timeNow();
      initialized_ = true;
    }

    /*RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "CoM: x=%.3f y=%.3f z=%.3f",
      robot_.comPos().x(), robot_.comPos().y(), robot_.comPos().z());*/
    

    

    const double t = timeNow() - t0_s_;
    const double s = std::min(t / 3.0, 1.0);

    /* --- IK del braccio destro ---
    Eigen::Vector3d target_position = init_hand_pose_.translation();
    //target_position.z() += s * 0.2;
    //target_position.x() += s * 0.2;
    //target_position.y() += s * -0.1;
    const pinocchio::SE3 target(init_hand_pose_.rotation(), target_position);
    const auto res = robot_.inverseKinematics(right_hand_id_, target, q_cmd_)*/
    /*RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "IK: converged=%d err=%.4f it=%d",
      res.converged, res.error_norm, res.iterations);*/

    if (cmd_interface_ == "position") {
      for (int i = 0; i < nj_; ++i) {desired_commands_[i] = q_cmd_[i];}
    } else if (cmd_interface_ == "velocity") {
      std::fill(desired_commands_.begin(), desired_commands_.end(), 0.0);
    } else {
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
      T.w_posture = w_post_pin_;


      if (walk_enabled_ && !walk_.started() && t >= walk_delay_) {
        walk_.dcm.params.com_height = T.com_ref.z() -
            (0.5 * (foot_ref_[0].translation().z() + foot_ref_[1].translation().z()) -
            qp_.params.sole_d);
        // MPC: per la prima prova acceso, senza spostamento dei passi
        walk_.start(t, T.com_ref, foot_ref_);
      }
      t_last_ = t;
      VelocityCommand c = cmd_;
      if (t - cmd_stamp_ > cmd_timeout_ || grasp_->busy()) {
        c = VelocityCommand();
      }
      walk_.setCommand(c);

      // misura del CoM per la retroazione dell'MPC
      const Eigen::Vector3d com_meas = robot_.comPos();
      walk_.setMeasurement(t, com_meas);

      const bool sensor_ok = use_contact_sensor_ && ft_available_[0] && ft_available_[1];
      const bool * sensed = nullptr;
      if (sensor_ok) {
        sensed = foot_contact_;
      }
      walk_.update(t, robot_, feet_, foot_ref_, T, sensed);


      const pinocchio::SE3 oMp = planFrame(T);
      const Eigen::Matrix3d Rb_yaw = base_quat_.toRotationMatrix();
      grasp_->update(t, oMp, base_pos_, std::atan2(Rb_yaw(1, 0), Rb_yaw(0, 0)));


      // --- task delle mani ---
      if (hand_move_active_[0] || hand_move_active_[1]) {
        T.hand_ref.resize(2);
        T.hand_dof_mask = hand_dof_mask_;
        T.hand_active.resize(2);
        T.hand_vel.resize(2);
        T.hand_acc.resize(2);
        const Eigen::Vector3d w_yaw(0.0, 0.0, c.wz);      // rotazione COMANDATA, non misurata
        for (int k = 0; k < 2; ++k) {
          if (hand_move_active_[k]) {
            const HandSample hs = minJerkHand(hand_from_[k], hand_to_[k], t - hand_t0_[k], hand_T_[k]);
            const pinocchio::SE3 ref_w = oMp * hs.pose;
            const Eigen::Vector3d r = ref_w.translation() - T.com_ref;
            T.hand_ref[k] = ref_w;
            T.hand_active[k] = true;
            T.hand_vel[k] = oMp.rotation() * hs.vel + T.vcom_ref + w_yaw.cross(r);
            T.hand_acc[k] = oMp.rotation() * hs.acc + T.acom_ref;
          } else {
            T.hand_ref[k] = robot_.framePlacement(hands_[k]);
            T.hand_active[k] = false;
            T.hand_vel[k] = Eigen::Vector3d::Zero();
            T.hand_acc[k] = Eigen::Vector3d::Zero();
          }
        }
        if (hand_move_active_[0]) {
          for (int idx : left_arm_idx_) {
            T.w_posture(idx) = 0.05;
            T.ddq_posture(idx) = -Kd_acc_ * robot_.v()(idx + 6);   // solo smorzamento
          }
        }
        if (hand_move_active_[1]) {
          for (int idx : right_arm_idx_) {
            T.w_posture(idx) = 0.05;
            T.ddq_posture(idx) = -Kd_acc_ * robot_.v()(idx + 6);   // solo smorzamento
          }
        }
        if (wrists_locked_) {
          for (size_t j = 0; j < 3; ++j) { 
            const int p = wrist_post_idx_[j];
            const int i = wrist_ctrl_idx_[j];
            T.w_posture(p) = 20.0;
            T.ddq_posture(p) = Kp_wrist_ * (q_cmd_[i] - q_joints_[i]) - Kd_wrist_ * dq_joints_[i];
          }
        }
        const double err_l = 1000.0 *
          (robot_.framePlacement(hands_[0]).translation() - T.hand_ref[0].translation()).norm();
        const double err_r = 1000.0 *
          (robot_.framePlacement(hands_[1]).translation() - T.hand_ref[1].translation()).norm();
        const Eigen::Vector3d com_err = robot_.comPos() - T.com_ref;
                // DEBUG: giunti e coppie del braccio destro durante i movimenti delle mani
        if (hand_move_active_[1] && t - t_dbg_arm_ > 0.2) {
          t_dbg_arm_ = t;
          RCLCPP_INFO(get_logger(),
            "braccio dx q[deg]: sp %.0f %.0f %.0f | gom %.0f | polso %.0f %.0f %.0f | vita_p %.0f",
            q_joints_[22] * 57.2958, q_joints_[23] * 57.2958, q_joints_[24] * 57.2958,
            q_joints_[25] * 57.2958, q_joints_[26] * 57.2958, q_joints_[27] * 57.2958,
            q_joints_[28] * 57.2958, q_joints_[14] * 57.2958);
          RCLCPP_INFO(get_logger(),
            "braccio dx tau[Nm]: sp %.1f %.1f %.1f | gom %.1f | polso %.1f %.1f %.1f",
            tau_last_[22], tau_last_[23], tau_last_[24], tau_last_[25],
            tau_last_[26], tau_last_[27], tau_last_[28]);
        }
        /*RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
          "mani sx=%.1f dx=%.1f mm | errore CoM x=%.1f y=%.1f mm",
          err_l, err_r, 1000.0 * com_err.x(), 1000.0 * com_err.y());*/
      }

      // --- braccia bloccate dopo il sollevamento ---
      // fuori dal blocco delle mani: lock_arms spegne i task mano, e con loro il blocco dei polsi.
      // Qui tengo FERMI gli angoli di spalla, gomito e polso con un PD rigido e peso alto,
      // cosi' la scatola (saldata all'avambraccio) resta ferma rispetto al busto.
      if (arms_locked_) {
        double err_max = 0.0;
        for (size_t j = 0; j < arm_ctrl_idx_.size(); ++j) {
          const int i = arm_ctrl_idx_[j];
          const int p = arm_post_idx_[j];
          T.w_posture(p) = 10.0;
          T.ddq_posture(p) = Kp_arm_hold_ * (q_cmd_[i] - q_joints_[i]) - Kd_arm_hold_ * dq_joints_[i];
          const double e = std::abs(q_cmd_[i] - q_joints_[i]);
          if (e > err_max) {
            err_max = e;
          }
        }
        /*RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
          "braccia bloccate: errore giunti max %.2f deg", err_max * 180.0 / M_PI);*/
      }

      // log dei piedi durante presa e trasporto
      if (hand_move_active_[0] || hand_move_active_[1] || arms_locked_) {
        double lx = 0.0, ly = 0.0, rx = 0.0, ry = 0.0;
        const bool okL = Center_of_Pressure_Ankle(0, qp_.params.sole_d, lx, ly);
        const bool okR = Center_of_Pressure_Ankle(1, qp_.params.sole_d, rx, ry);
        const Eigen::Matrix3d Rb = robot_.baseRotation();
        const double pitch = std::asin(-Rb(2, 0));
        /*RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 100,
          "piedi: CoP L x=%.3f(%d) R x=%.3f(%d) | fz L=%.0f R=%.0f | beccheggio bacino=%.1f deg",
          lx, okL, rx, okR, foot_force_[0].z(), foot_force_[1].z(), pitch * 180.0 / M_PI);*/
      }

      static double t_log = 0.0;
      /*if (t - t_log >= 0.1) {
        t_log = t;
        RCLCPP_INFO(get_logger(),
          "t=%.2f seg=%d state=%d,%d zmp=(%.3f,%.3f) com_ref=(%.3f,%.3f) com=(%.3f,%.3f) "
          "err=(%.3f,%.3f) shift=(%.3f,%.3f)",
          t, static_cast<int>(walk_.segment().kind), walk_.footState(0), walk_.footState(1),
          walk_.zmp(R).x(), walk_.zmp().y(), T.com_ref.x(), T.com_ref.y(),
          com_meas.x(), com_meas.y(), com_meas.x() - T.com_ref.x(), com_meas.y() - T.com_ref.y(),
          walk_.shift().x(), walk_.shift().y());
        double lx = 0, ly = 0, rx = 0, ry = 0;
        const bool okL = Center_of_Pressure_Ankle(0, qp_.params.sole_d, lx, ly);
        const bool okR = Center_of_Pressure_Ankle(1, qp_.params.sole_d, rx, ry);
        RCLCPP_INFO(get_logger(), "cop L=(%.3f,%.3f)%d R=(%.3f,%.3f)%d", lx, ly, okL, rx, ry, okR);
        RCLCPP_INFO(get_logger(), "mpc=%d solve=%.2fms fail=%d",
          static_cast<int>(walk_.use_mpc), walk_.mpc.lastSolveMs(), walk_.mpc.failures());
        auto rpy = [](const Eigen::Matrix3d & R) {
            return Eigen::Vector3d(std::atan2(R(2, 1), R(2, 2)), std::asin(-R(2, 0)), std::atan2(R(1, 0), R(0, 0)));
          };
        const Eigen::Vector3d eL = rpy(robot_.framePlacement(feet_[0]).rotation());
        const Eigen::Vector3d eR = rpy(robot_.framePlacement(feet_[1]).rotation());
        RCLCPP_INFO(get_logger(), "foot rpy L=(%.2f,%.2f,%.2f) R=(%.2f,%.2f,%.2f)",
          eL.x(), eL.y(), eL.z(), eR.x(), eR.y(), eR.z());
        
        const Eigen::Vector3d pL = robot_.framePlacement(feet_[0]).translation();
        const Eigen::Vector3d pR = robot_.framePlacement(feet_[1]).translation();
        const GaitSeg & gs = walk_.sched.current();
        RCLCPP_INFO(Rget_logger(),
          "feet real L=(%.3f,%.3f) R=(%.3f,%.3f) plan L=(%.3f,%.3f) R=(%.3f,%.3f)",
          pL.x(), pL.y(), pR.x(), pR.y(),
          gs.pos[0].x(), gs.pos[0].y(), gs.pos[1].x(), gs.pos[1].y());
        RCLCPP_INFO(get_logger(), "fz meas L=%.0f R=%.0f", foot_force_[0].z(), foot_force_[1].z());


        
        const DcmMpcDebug & dbg = walk_.mpc.debug();
        RCLCPP_INFO(get_logger(),
          "mpcdbg psi=%.3f z=(%.3f,%.3f) zr=(%.3f,%.3f) lo=(%.3f,%.3f) hi=(%.3f,%.3f) "
          "xierr=(%.3f,%.3f) d=(%.3f,%.3f) adj=%d",
          dbg.psi, dbg.z[0], dbg.z[1], dbg.zr[0], dbg.zr[1], dbg.lo[0], dbg.lo[1],
          dbg.hi[0], dbg.hi[1], dbg.xi_err[0], dbg.xi_err[1], dbg.d[0], dbg.d[1],
          static_cast<int>(dbg.adjust));
        RCLCPP_INFO(get_logger(), "dfoot L=(%.3f,%.3f) R=(%.3f,%.3f)",
          dbg.dfoot[0][0], dbg.dfoot[0][1], dbg.dfoot[1][0], dbg.dfoot[1][1]);
        
      }

      const DcmMpcDebug & dbg = walk_.mpc.debug();
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 100,
          "mpc: zmp x=%.3f [lo=%.3f hi=%.3f] | errore DCM x=%.3f | adj=%d fail=%d",
          dbg.z[0], dbg.lo[0], dbg.hi[0], dbg.xi_err[0],
          static_cast<int>(dbg.adjust), walk_.mpc.failures());
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 100,
          "mpc: zmp=(%.3f,%.3f) lo=(%.3f,%.3f) hi=(%.3f,%.3f) | errore DCM=(%.3f,%.3f) | adj=%d",
          dbg.z[0], dbg.z[1], dbg.lo[0], dbg.lo[1], dbg.hi[0], dbg.hi[1],
          dbg.xi_err[0], dbg.xi_err[1], static_cast<int>(dbg.adjust));*/

      Eigen::VectorXd tau_pin, f;
      Eigen::VectorXd tau_ctrl = Eigen::VectorXd::Zero(nj_);   // DEVE essere dimensionato

      const auto tq0 = std::chrono::steady_clock::now();
      const bool ok = use_qp_ && qp_.solve(robot_, feet_, hands_, T, tau_pin, f);

      if (ok) {
        robot_.tauPinToControl(tau_pin, tau_ctrl);
        tau_last_ = tau_ctrl;
      } else if (walk_.started()) {
        // in camminata il PD + gravita' su due piedi sarebbe sbagliato: tengo l'ultima coppia valida
        tau_ctrl = tau_last_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "QP fallito (status %d): tengo l'ultima coppia", qp_.last_status);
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

  // Parametri per Pinocchio (cinematica e dinamica del modello)
  RobotModel robot_;
  MyQp qp_; 
  Walker walk_;
  std::vector<std::string> joint_names_;
  std::unordered_map<std::string, size_t> name_to_idx_;

  // Sottoscrizioni e Timer Publisher
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr left_sensor_foot;
  rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr right_sensor_foot;
  rclcpp::Publisher<FloatArray>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;


  // Velocità giunti, accellerazioni e coppie I/O
  Eigen::VectorXd q_joints_, dq_joints_, q_cmd_, tau_cmd_;
  Eigen::VectorXd dq_cmd, ddq_cmd;
  std::vector<double> desired_commands_;
  int nj_{0};
  bool joint_state_available_{false};
  bool initialized_{false};
  std::string cmd_interface_;
  double cmd_stamp_ = -1e9, t_last_ = 0.0, cmd_timeout_ = 0.5;
  VelocityCommand cmd_;
  Eigen::VectorXd tau_lim_pin_, tau_last_;
  const double F_ON_ = 30.0, F_OFF_ = 15.0;   // soglie [N]
  const int N_CONFIRM_ = 3;                   // campioni consecutivi
  

  // Membri per task centro di Massa e camminata
  Eigen::Vector3d base_pos_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond base_quat_ = Eigen::Quaterniond::Identity();
  Eigen::Vector3d base_lin_vel_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d base_ang_vel_ = Eigen::Vector3d::Zero();
  bool odom_available_{false};
  Eigen::Vector3d com0_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d R0_ = Eigen::Matrix3d::Identity();
  double com_shift_x_{0.0};
  Eigen::Vector3d prev_pos_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond prev_quat_ = Eigen::Quaterniond::Identity();
  double prev_stamp_{0.0};
  bool have_prev_pose_{false};


  // Membri per task Piedi e camminata
  std::vector<pinocchio::FrameIndex> feet_;
  std::vector<pinocchio::SE3> foot_ref_;
  int prev_foot_state_[2] = {0, 0};
  bool use_contact_sensor_{false};
  Eigen::Vector3d foot_force_[2] = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};  // 0 = sx, 1 = dx
  Eigen::Vector3d foot_torque_[2] = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  bool ft_available_[2] = {false, false};
  bool foot_contact_[2] = {true, true};   // stato rilevato dal sensore: 0 = sx, 1 = dx
  int contact_count_[2] = {0, 0};
  bool walk_enabled_{false};
  double walk_delay_{3.0};


  // Membri per task Mani
  std::vector<pinocchio::FrameIndex> hands_;
  std::vector<int> right_arm_idx_;
  std::vector<int> left_arm_idx_;
  pinocchio::SE3 hand_from_[2], hand_to_[2];
  double hand_t0_[2] = {0.0, 0.0};
  double hand_T_[2] = {3.0, 3.0};
  bool hand_move_active_[2] = {false, false};
  pinocchio::SE3 init_hand_pose_;
  pinocchio::FrameIndex right_hand_id_{0};
  std::unique_ptr<GraspServer> grasp_;
  Eigen::VectorXd hand_dof_mask_;

  // Debug
  double t_dbg_arm_{0.0};
  

  // Locking mani
  std::vector<int> arm_ctrl_idx_;      // indici di controllo (ordine joint_names_) di entrambe le braccia
  bool arms_locked_{false};
  std::vector<int> wrist_ctrl_idx_;    // indici di controllo (ordine joint_names_) dei 6 polsi
  std::vector<int> wrist_post_idx_;    // indici di postura (ctrlToV - 6) dei 6 polsi
  bool wrists_locked_{false};
  double Kp_wrist_{400.0}, Kd_wrist_{40.0};   // polsi bloccati: piu' rigidi della postura normale
  std::vector<int> arm_post_idx_;
  double Kp_arm_hold_{400.0};
  double Kd_arm_hold_{40.0};

  // Parametri di controllo
  double Kp_acc_{100.0}, Kd_acc_{20.0};
  double Kp_{5.0};
  Eigen::VectorXd Kp_vec_, Kd_vec_;


  // Ottimizzazione QP ed MPC
  bool use_qp_{true};
  bool use_mpc{true};
  bool mpc_adjust{true};
  double mpc_feedback{0.0};
  double mpc_feedback_vel{0.0};
  Eigen::VectorXd w_post_pin_;


  // Timing
  double stamp_{0.0};
  double t0_s_{0.0};
  rclcpp::Time t0_;
  rclcpp::Time time_;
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
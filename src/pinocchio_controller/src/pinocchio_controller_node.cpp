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
#include "g1_msgs_for_walk/msg/footstep.hpp"
#include "g1_msgs_for_walk/msg/footstep_array.hpp"
#include "g1_msgs_for_walk/srv/plan_footsteps.hpp"
#include "g1_msgs_for_walk/action/walking_feedback.hpp"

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
    declare_parameter("use_qp", true);
    declare_parameter("use_mpc", true);
    declare_parameter("mpc_adjust", true);
    declare_parameter("mpc_feedback", 1.0);
    declare_parameter("mpc_feedback_vel", 0.0);

    // --- camminata ---
    declare_parameter("walk", true);          // true = cammina dopo walk_delay secondi
    declare_parameter("walk_delay", 3.0);      // attesa in piedi prima di partire [s]
    declare_parameter("n_steps", 40);
    declare_parameter("step_length", 0.25);    // [m]
    declare_parameter("step_height", 0.04 );    // [m]
    declare_parameter("t_ss", 0.8);            // appoggio singolo [s]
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

    // --- IK del braccio destro ---
    Eigen::Vector3d target_position = init_hand_pose_.translation();
    //target_position.z() += s * 0.2;
    //target_position.x() += s * 0.2;
    //target_position.y() += s * -0.1;
    const pinocchio::SE3 target(init_hand_pose_.rotation(), target_position);
    const auto res = robot_.inverseKinematics(right_hand_id_, target, q_cmd_);
    /*RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "IK: converged=%d err=%.4f it=%d",
      res.converged, res.error_norm, res.iterations);*/

    if (cmd_interface_ == "position") {
      for (int i = 0; i < nj_; ++i) {desired_commands_[i] = q_cmd_[i];}
    } else if (cmd_interface_ == "velocity") {
      std::fill(desired_commands_.begin(), desired_commands_.end(), 0.0);
    } else {
      /*RCLCPP_INFO_ONCE(get_logger(), "nj=%d q_cmd=%ld q=%ld dq=%ld lim=%ld ctrl=%zu",
      nj_, (long)q_cmd_.size(), (long)q_joints_.size(), (long)dq_joints_.size(),
      (long)tau_lim_pin_.size(), robot_.ctrlToV().size());*/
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
      if (t - cmd_stamp_ > cmd_timeout_) {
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

      static double t_log = 0.0;
      if (t - t_log >= 0.1) {
        t_log = t;
        RCLCPP_INFO(get_logger(),
          "t=%.2f seg=%d state=%d,%d zmp=(%.3f,%.3f) com_ref=(%.3f,%.3f) com=(%.3f,%.3f) "
          "err=(%.3f,%.3f) shift=(%.3f,%.3f)",
          t, static_cast<int>(walk_.segment().kind), walk_.footState(0), walk_.footState(1),
          walk_.zmp().x(), walk_.zmp().y(), T.com_ref.x(), T.com_ref.y(),
          com_meas.x(), com_meas.y(), com_meas.x() - T.com_ref.x(), com_meas.y() - T.com_ref.y(),
          walk_.shift().x(), walk_.shift().y());
        double lx = 0, ly = 0, rx = 0, ry = 0;
        const bool okL = Center_of_Pressure_Ankle(0, qp_.params.sole_d, lx, ly);
        const bool okR = Center_of_Pressure_Ankle(1, qp_.params.sole_d, rx, ry);
        /*RCLCPP_INFO(get_logger(), "cop L=(%.3f,%.3f)%d R=(%.3f,%.3f)%d", lx, ly, okL, rx, ry, okR);
        */RCLCPP_INFO(get_logger(), "mpc=%d solve=%.2fms fail=%d",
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
        RCLCPP_INFO(get_logger(),
          "feet real L=(%.3f,%.3f) R=(%.3f,%.3f) plan L=(%.3f,%.3f) R=(%.3f,%.3f)",
          pL.x(), pL.y(), pR.x(), pR.y(),
          gs.pos[0].x(), gs.pos[0].y(), gs.pos[1].x(), gs.pos[1].y());
        RCLCPP_INFO(get_logger(), "fz meas L=%.0f R=%.0f", foot_force_[0].z(), foot_force_[1].z());

        const double q_ar_L = q_joints_[name_to_idx_.at("left_ankle_roll_joint")];
        const double q_ar_R = q_joints_[name_to_idx_.at("right_ankle_roll_joint")];
        const Eigen::Matrix3d Rb2 = robot_.baseRotation();
        const double pelvis_roll = std::atan2(Rb2(2, 1), Rb2(2, 2));
        RCLCPP_INFO(get_logger(), "ankle roll L=%.2f R=%.2f pelvis roll=%.2f", q_ar_L, q_ar_R, pelvis_roll);
              
      }

      /*RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "QUOTE caviglia sx=%.3f dx=%.3f | rif sx=%.3f dx=%.3f | base z=%.3f | CoM z=%.3f rif=%.3f",
      robot_.framePlacement(feet_[0]).translation().z(),
      robot_.framePlacement(feet_[1]).translation().z(),
      foot_ref_[0].translation().z(), foot_ref_[1].translation().z(),
      base_pos_.z(), robot_.comPos().z(), T.com_ref.z());*/

      /*stampa ogni cambio di stato dei piedi
      for (int k = 0; k < 2; ++k) {
        const int st = walk_.footState(k);
        if (st != prev_foot_state_[k]) {
          static const char * names[4] = {"a terra", "in volo", "TOCCO IN ANTICIPO", "IN ATTESA DEL SUOLO"};
          RCLCPP_INFO(get_logger(), "PIEDE %s: %s (fz=%.1f)",
            k == 0 ? "sx" : "dx", names[st], foot_force_[k].z());
          prev_foot_state_[k] = st;
        }
      }

      if (ft_available_[0] && ft_available_[1]) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 50,
          "FORZA sx=(%.1f %.1f %.1f) dx=(%.1f %.1f %.1f) | piano sx=%d dx=%d",
          foot_force_[0].x(), foot_force_[0].y(), foot_force_[0].z(),
          foot_force_[1].x(), foot_force_[1].y(), foot_force_[1].z(),
          T.contact.empty() ? 1 : (int)T.contact[0], T.contact.empty() ? 1 : (int)T.contact[1]);
      }*/

      /*if (walk_.started()) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
          "passo %d%s | CoM ref=(%.3f %.3f) | contatti sx=%d dx=%d",
          walk_.last().step, walk_.finished(t) ? " (finita)" : "",
          T.com_ref.x(), T.com_ref.y(), (int)T.contact[0], (int)T.contact[1]);
      }*/

      Eigen::VectorXd tau_pin, f;
      Eigen::VectorXd tau_ctrl = Eigen::VectorXd::Zero(nj_);   // DEVE essere dimensionato

      const auto tq0 = std::chrono::steady_clock::now();
      const bool ok = use_qp_ && qp_.solve(robot_, feet_, T, tau_pin, f);
      /*const double qp_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tq0).count();
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "QP: %.2f ms", qp_ms);*/

      if (ok) {
        robot_.tauPinToControl(tau_pin, tau_ctrl);
        tau_last_ = tau_ctrl;
        if (f.size() >= 12) {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "fz sinistro=%.1f destro=%.1f", f[2], f[8]);
        }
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

      // debug a 0.777
      /*if (walk_.started() && ok && f.size() >= 12) {
        const Eigen::Matrix3d Rb = robot_.baseRotation();
        const double pitch = std::asin(-Rb(2, 0)), roll = std::atan2(Rb(2, 1), Rb(2, 2));
        const Eigen::Vector3d ce = robot_.comPos() - T.com_ref;
        double cop[2][2] = {{0, 0}, {0, 0}};
        for (int k = 0; k < 2; ++k) {
          const double fz = foot_force_[k].z();
          if (fz > 30.0) {cop[k][0] = -foot_torque_[k].y() / fz; cop[k][1] = foot_torque_[k].x() / fz;}
        }
        (get_logger(), *get_clock(), 50,
          "DIAG passo=%d c=%d%d | errCoM=(%.3f %.3f %.3f) | roll=%.3f pitch=%.3f | "
          "fz mis=(%.0f %.0f) qp=(%.0f %.0f) | CoP sx=(%.3f %.3f) dx=(%.3f %.3f) | cav z=(%.3f %.3f)",
          walk_.last().step, (int)T.contact[0], (int)T.contact[1], ce.x(), ce.y(), ce.z(), roll, pitch,
          foot_force_[0].z(), foot_force_[1].z(), f[2], f[8],
          cop[0][0], cop[0][1], cop[1][0], cop[1][1],
          robot_.framePlacement(feet_[0]).translation().z(),
          robot_.framePlacement(feet_[1]).translation().z());
      }*/

      tau_ctrl = tau_ctrl.cwiseMax(-robot_.effortLimits()).cwiseMin(robot_.effortLimits());
      for (int i = 0; i < nj_; ++i) {desired_commands_[i] = tau_ctrl[i];}
    }

    FloatArray msg;
    msg.data = desired_commands_;
    cmd_pub_->publish(msg);
  }

  RobotModel robot_;
  MyQp qp_; 
  Walker walk_;

  std::vector<std::string> joint_names_;
  std::unordered_map<std::string, size_t> name_to_idx_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr left_sensor_foot;
  rclcpp::Subscription<geometry_msgs::msg::Wrench>::SharedPtr right_sensor_foot;
  rclcpp::Publisher<FloatArray>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;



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
  bool use_contact_sensor_{false};
  int prev_foot_state_[2] = {0, 0};

  Eigen::Vector3d foot_force_[2] = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};  // 0 = sx, 1 = dx
  Eigen::Vector3d foot_torque_[2] = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  bool ft_available_[2] = {false, false};
  bool foot_contact_[2] = {true, true};   // stato rilevato dal sensore: 0 = sx, 1 = dx
  int contact_count_[2] = {0, 0};
  const double F_ON_ = 30.0, F_OFF_ = 15.0;   // soglie [N]
  const int N_CONFIRM_ = 3;                   // campioni consecutivi
  double cmd_stamp_ = -1e9, t_last_ = 0.0, cmd_timeout_ = 0.5;
  VelocityCommand cmd_;

  int nj_{0};
  bool joint_state_available_{false};
  bool initialized_{false};
  std::string cmd_interface_;
  double Kp_{5.0};
  Eigen::VectorXd Kp_vec_, Kd_vec_;
  rclcpp::Time t0_;
  rclcpp::Time time_;
  bool use_qp_{true};
  bool use_mpc{true};
  bool mpc_adjust{true};
  double mpc_feedback{0.0};
  double mpc_feedback_vel{0.0};


  Eigen::Vector3d prev_pos_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond prev_quat_ = Eigen::Quaterniond::Identity();
  double prev_stamp_{0.0};
  bool have_prev_pose_{false};

  
  bool walk_enabled_{false};
  double walk_delay_{3.0};
  Eigen::VectorXd w_post_pin_;
  double stamp_{0.0};
  double t0_s_{0.0};
  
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
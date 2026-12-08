#pragma once

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <pinocchio/spatial/se3.hpp>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "g1_msgs_for_walk/action/grasp_box.hpp"
#include "g1_msgs_for_walk/action/release_box.hpp"

#include "pinocchio_modello_robot.hpp"

// Funzioni del controller che la presa deve poter chiamare
struct GraspHooks
{
  // avvia il movimento della mano k verso 'to_p' (espresso nel frame oMp) in 'duration' s
  std::function<void(int, const pinocchio::SE3 &, double, double, const pinocchio::SE3 &)> move_hand;
  // blocca le braccia in spazio giunti e spegne il task cartesiano delle mani
  std::function<void()> lock_arms;
  // sblocca le braccia: le guida di nuovo il task delle mani
  std::function<void()> unlock_arms;
  std::function<void(double)> set_hand_rot_weight;
  std::function<void()> lock_wrists;
  std::function<void()> unlock_wrists;
};

// Action server GraspBox + macchina a stati della presa + DetachableJoint.
// Le callback dell'action girano nello stesso executor del ciclo di controllo:
// vengono eseguite una dopo l'altra, quindi non servono mutex.
class GraspServer
{
public:
  using Grasp = g1_msgs_for_walk::action::GraspBox;
  using GoalHandleGrasp = rclcpp_action::ServerGoalHandle<Grasp>;
    using Release = g1_msgs_for_walk::action::ReleaseBox;
  using GoalHandleRelease = rclcpp_action::ServerGoalHandle<Release>;

  GraspServer(
    rclcpp::Node * node, pinocchio_controller::RobotModel & robot,
    const std::vector<pinocchio::FrameIndex> & hands, const GraspHooks & hooks);

  // da chiamare a ogni ciclo di controllo, dopo robot.update()
  void update(double t, const pinocchio::SE3 & oMp, const Eigen::Vector3d & base_pos, double base_yaw);

  bool busy() const;

private:
  enum class Phase {IDLE, PREGRASP, CLOSE, ATTACH, LOAD, LIFT,LEVEL, CHEST,  
    RELEASE_FORWARD, RELEASE_LOWER, RELEASE_DETACH, RELEASE_OPEN, RELEASE_HOME};

  // action server
  rclcpp_action::GoalResponse handleGoal(const rclcpp_action::GoalUUID &, std::shared_ptr<const Grasp::Goal> goal);
  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleGrasp>);
  void handleAccepted(const std::shared_ptr<GoalHandleGrasp> gh);

  rclcpp_action::GoalResponse handleReleaseGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const Release::Goal> goal);
  rclcpp_action::CancelResponse handleReleaseCancel(const std::shared_ptr<GoalHandleRelease>);
  void handleReleaseAccepted(const std::shared_ptr<GoalHandleRelease> gh);
  void endRelease(bool success, const std::string & message);
  pinocchio::SE3 currentBoxPose();
  void updateRelease(double t, const pinocchio::SE3 & oMp, double base_yaw);

  // macchina a stati
  void setPhase(Phase p);
  std::string phaseName() const;
  pinocchio::SE3 target(int k, double gap, double dz, double base_yaw) const;
  void startMove(double gap, double dz, double duration, double t, const pinocchio::SE3 & oMp,
    double base_yaw);
  double handError();
  void end(bool success, bool canceled, const std::string & message, double t,
    const pinocchio::SE3 & oMp);
  void startMoveBox(const pinocchio::SE3 & box_target, double duration, double t,
    const pinocchio::SE3 & oMp);
  void logLift(double t);
  void initialDetach(double t);

  rclcpp::Node * node_;
  pinocchio_controller::RobotModel & robot_;
  std::vector<pinocchio::FrameIndex> hands_;     // {sinistra, destra}
  GraspHooks hooks_;

  // parametri
  const double gap_pre_{0.03};
  const double gap_close_{0.03};
  const double lift_dz_{0.10};
  const double tol_pre_{0.09};
  const double tol_{0.09};
  double grasp_dz_{0.0};
  const double carry_fwd_{0.30};
  const double carry_dz_{0.10};
  
  // stato della presa

  const double extra_time_{4.0};     // [s] tempo concesso oltre la durata del movimento
  const double reach_min_{0.25};     // [m] pacco troppo vicino sotto questa distanza
  const double reach_max_{0.45};     // [m] pacco troppo lontano oltre questa distanza
  const double lat_max_{0.1};       // [m] spostamento laterale massimo ammesso
  const std::string payload_frame_{"right_wrist_yaw_link"};   


  std::shared_ptr<GoalHandleGrasp> gh_;
  Phase phase_{Phase::IDLE};
  bool phase_started_{false};
  double phase_t0_{0.0};
  double move_dur_{0.0};
  double last_fb_t_{0.0};
  pinocchio::SE3 box_w_;                       // centro del pacco nel mondo (odom)
  Eigen::Vector3d box_size_{0.2, 0.2, 0.2};
  double box_mass_{0.5};
  pinocchio::SE3 hand_start_pose_[2];          // posa delle mani a inizio presa (orientamento)
  pinocchio::SE3 target_w_[2];                 // target finali correnti delle mani (mondo)
  pinocchio::SE3 payload_fMp_;                 // pacco rispetto alla mano destra

  pinocchio::SE3 bMr_;                 // mano destra rispetto alla scatola (all'aggancio)
  pinocchio::SE3 rMl_;                 // mano sinistra rispetto alla destra (all'aggancio)
  double lift_back_{0.06}; 
  
  // DetachableJoint
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr attach_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr detach_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  std::string detachable_state_;
  bool initial_detach_done_{false};
  double last_detach_t_{-10.0};
  double last_attach_t_{-1.0};

  rclcpp_action::Server<Grasp>::SharedPtr server_;
  

  // Rilascio il pacco:porto in avanti, abbasso le mani, stacco il DetachableJoint, apro le mani
  rclcpp_action::Server<Release>::SharedPtr release_server_;
  std::shared_ptr<GoalHandleRelease> gh_release_;
  bool carrying_{false};
  double release_lower_dz_{0.0};
  double release_open_{0.08};   // di quanto si allontana ogni mano dopo lo stacco [m]
  double prev_box_z_{0.0};
  double prev_box_t_{0.0};
  double release_forward_{0.06};      // [m] avanzamento del pacco prima di abbassarlo
  pinocchio::SE3 hand_home_p_[2];     // mani a inizio presa, nel frame del bacino

  // Livellamento del pacco
  pinocchio::SE3 box_lift_target_;     // posa del pacco chiesta dal sollevamento
  pinocchio::SE3 box_cmd_;             // posa comandata durante il livellamento (corretta via via)
  int level_iter_{0};
  double level_check_t_{0.0};
  double level_tol_{0.035};            // 2 gradi
  int level_max_iter_{6};
  Eigen::Vector3d level_zsum_{Eigen::Vector3d::Zero()};
  double level_win_t0_{0.0};
  const double level_move_dur_{2.0};   // durata di ogni correzione [s]
  const double level_settle_{0.5};     // assestamento prima di misurare [s]
  const double level_win_{2.0};        // finestra di media [s]
  const double level_gain_{0.5};

  // Debug
  bool skip_attach_{false};
  double last_dbg_t_{0.0};
  bool use_level_{false};



  Eigen::Matrix3d level_prev_R_{Eigen::Matrix3d::Identity()};
  double level_prev_t_{0.0};
  double level_w_{0.0};                 // velocità angolare filtrata del pacco [rad/s]
  const double level_w_tol_{0.05};      // "fermo" sotto ~3 deg/s
  const double level_wait_max_{3.0};    // attesa massima che si fermi [s]
  

};

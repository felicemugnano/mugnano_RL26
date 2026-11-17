#pragma once

#include <memory>
#include <vector>

#include <Eigen/Dense>
#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include "g1_msgs_for_walk/srv/plan_footsteps.hpp"


struct FootPose
{
  Eigen::Vector3d p = Eigen::Vector3d::Zero();   // caviglia [m]
  double yaw = 0.0;                              // [rad]
};

struct PlannedStep
{
  int foot = 1;                                  // 0 = sinistro, 1 = destro
  FootPose pose;
  std::vector<Eigen::Vector2d> safe_region;      // vertici del poligono convesso
};

struct PlannerParams
{
  double step_length = 0.15;
  double max_yaw_step = 0.35;
  double safe_dx = 0.05;
  double safe_dy = 0.03;
  bool first_swing_left = false;
};

struct PathPoint
{
  Eigen::Vector2d p = Eigen::Vector2d::Zero();
  double yaw = 0.0;
  double s = 0.0;                                // lunghezza percorsa [m]
};


// Nodo per pianificare sequenza di passi che faranno i piedi

class FootstepPlannerNode : public rclcpp::Node
{
public:
  FootstepPlannerNode();

private:
  using PlanFootsteps = g1_msgs_for_walk::srv::PlanFootsteps;

  void onPlan(
    const std::shared_ptr<PlanFootsteps::Request> req,
    std::shared_ptr<PlanFootsteps::Response> res);

  PlannerParams readParams() const;
  FootPose toFootPose(const geometry_msgs::msg::Pose & pose) const;

  std::vector<PathPoint> hermitePath(
    const Eigen::Vector2d & p0, double yaw0,
    const Eigen::Vector2d & p1, double yaw1, int n) const;

  std::vector<PlannedStep> stepsAlongPath(
    const PlannerParams & P, const std::vector<PathPoint> & path,
    const FootPose & left, const FootPose & right) const;

  std::vector<PlannedStep> planToGoal(
    const PlannerParams & P, const FootPose & left, const FootPose & right,
    const Eigen::Vector2d & goal_p, double goal_yaw) const;

  rclcpp::Service<PlanFootsteps>::SharedPtr srv_;
};
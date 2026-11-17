

#include <algorithm>
#include <cmath>
#include <string>

#include <geometry_msgs/msg/point32.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "planner_footstep.hpp"

// ---------------------------------------------------------------- costruttore
FootstepPlannerNode::FootstepPlannerNode() : Node("footstep_planner")
{
  declare_parameter("step_length", 0.15);
  declare_parameter("max_yaw_step", 0.35);
  declare_parameter("safe_dx", 0.05);
  declare_parameter("safe_dy", 0.03);
  declare_parameter("first_swing_left", false);
  declare_parameter("frame_id", std::string("world"));

  srv_ = create_service<PlanFootsteps>(
    "plan_footsteps",
    std::bind(&FootstepPlannerNode::onPlan, this,
              std::placeholders::_1, std::placeholders::_2));
  RCLCPP_INFO(get_logger(), "Servizio plan_footsteps pronto");
}

// ---------------------------------------------------------------- parametri
PlannerParams FootstepPlannerNode::readParams() const
{
  PlannerParams P;
  P.step_length = get_parameter("step_length").as_double();
  P.max_yaw_step = get_parameter("max_yaw_step").as_double();
  P.safe_dx = get_parameter("safe_dx").as_double();
  P.safe_dy = get_parameter("safe_dy").as_double();
  P.first_swing_left = get_parameter("first_swing_left").as_bool();
  return P;
}

// ---------------------------------------------------------------- conversione
FootPose FootstepPlannerNode::toFootPose(const geometry_msgs::msg::Pose & pose) const
{
  FootPose f;
  f.p = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  f.yaw = tf2::getYaw(pose.orientation);
  return f;
}

// ---------------------------------------------------------------- servizio
void FootstepPlannerNode::onPlan(
  const std::shared_ptr<PlanFootsteps::Request> req,
  std::shared_ptr<PlanFootsteps::Response> res)
{
  const PlannerParams P = readParams();

  const FootPose left = toFootPose(req->left_foot);
  const FootPose right = toFootPose(req->right_foot);
  const Eigen::Vector2d goal_p(req->goal.position.x, req->goal.position.y);
  const double goal_yaw = tf2::getYaw(req->goal.orientation);

  const std::vector<PlannedStep> steps = planToGoal(P, left, right, goal_p, goal_yaw);

  if (steps.empty()) {
    res->success = false;
    res->message = "nessun appoggio generato";
    return;
  }

  res->footsteps.header.stamp = now();
  res->footsteps.header.frame_id = get_parameter("frame_id").as_string();
  for (const PlannedStep & s : steps) {
    g1_msgs_for_walk::msg::Footstep m;
    m.foot = static_cast<int8_t>(s.foot);
    m.pose.position.x = s.pose.p.x();
    m.pose.position.y = s.pose.p.y();
    m.pose.position.z = s.pose.p.z();
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, s.pose.yaw);
    m.pose.orientation.x = q.x();
    m.pose.orientation.y = q.y();
    m.pose.orientation.z = q.z();
    m.pose.orientation.w = q.w();
    for (const Eigen::Vector2d & v : s.safe_region) {
      geometry_msgs::msg::Point32 pt;
      pt.x = static_cast<float>(v.x());
      pt.y = static_cast<float>(v.y());
      pt.z = 0.0f;
      m.safe_region.points.push_back(pt);
    }
    res->footsteps.steps.push_back(m);
  }
  res->success = true;
  res->message = "ok";
}


std::vector<PathPoint> FootstepPlannerNode::hermitePath(
  const Eigen::Vector2d & p0, double yaw0,
  const Eigen::Vector2d & p1, double yaw1, int n) const
{
  std::vector<PathPoint> path;
  const double L = (p1 - p0).norm();
  if (L < 1e-6 || n < 2) {
    return path;
  }

  const Eigen::Vector2d m0 = L * Eigen::Vector2d(std::cos(yaw0), std::sin(yaw0));
  const Eigen::Vector2d m1 = L * Eigen::Vector2d(std::cos(yaw1), std::sin(yaw1));

  path.reserve(n);
  double arc = 0.0;
  for (int i = 0; i < n; ++i) {
    const double u = static_cast<double>(i) / (n - 1);
    const double u2 = u * u;
    const double u3 = u2 * u;

    const double h00 = 2 * u3 - 3 * u2 + 1;
    const double h10 = u3 - 2 * u2 + u;
    const double h01 = -2 * u3 + 3 * u2;
    const double h11 = u3 - u2;

    const double d00 = 6 * u2 - 6 * u;
    const double d10 = 3 * u2 - 4 * u + 1;
    const double d01 = -6 * u2 + 6 * u;
    const double d11 = 3 * u2 - 2 * u;

    PathPoint q;
    q.p = h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1;
    const Eigen::Vector2d dp = d00 * p0 + d10 * m0 + d01 * p1 + d11 * m1;
    q.yaw = std::atan2(dp.y(), dp.x());
    if (i > 0) {
      arc += (q.p - path.back().p).norm();
    }
    q.s = arc;
    path.push_back(q);
  }
  return path;
}

std::vector<PlannedStep> FootstepPlannerNode::stepsAlongPath(
  const PlannerParams & P, const std::vector<PathPoint> & path,
  const FootPose & left, const FootPose & right) const
{
  std::vector<PlannedStep> steps;
  if (path.size() < 2) {
    return steps;
  }

  const double z_ground = 0.5 * (left.p.z() + right.p.z());
  double width = (left.p.head<2>() - right.p.head<2>()).norm();
  if (width < 0.05) {
    width = 0.2;
  }
  const double half = 0.5 * width;
  const double S = path.back().s;

  auto wrap = [](double a) {return std::atan2(std::sin(a), std::cos(a));};

  // punto del percorso alla distanza d'arco a
  auto pointAt = [&](double a) -> const PathPoint & {
      auto it = std::lower_bound(
        path.begin(), path.end(), a,
        [](const PathPoint & q, double v) {return q.s < v;});
      if (it == path.end()) {
        --it;
      }
      return *it;
    };

  // massima rotazione tra due appoggi consecutivi, se i passi sono K
  auto maxYawStep = [&](int K) {
      double last = path.front().yaw;
      double m = 0.0;
      for (int j = 1; j <= K; ++j) {
        const double y = pointAt(S * j / K).yaw;
        m = std::max(m, std::fabs(wrap(y - last)));
        last = y;
      }
      return m;
    };

  int K = std::max(1, static_cast<int>(std::ceil(S / P.step_length)));
  while (maxYawStep(K) > P.max_yaw_step && K < 500) {
    ++K;
  }

  int foot;
  if (P.first_swing_left) {
    foot = 0;
  } else {
    foot = 1;
  }

  for (int j = 1; j <= K + 1; ++j) {
    const double a = S * std::min(j, K) / K;      // l'ultimo passo ripete la distanza del penultimo
    const PathPoint & c = pointAt(a);
    double side;
    if (foot == 0) {
      side = 1.0;
    } else {
      side = -1.0;
    }
    const double cy = std::cos(c.yaw);
    const double sy = std::sin(c.yaw);

    PlannedStep st;
    st.foot = foot;
    st.pose.p = Eigen::Vector3d(c.p.x() - side * half * sy, c.p.y() + side * half * cy, z_ground);
    st.pose.yaw = c.yaw;

    const Eigen::Vector2d center = st.pose.p.head<2>();
    const double qx[4] = {1.0, -1.0, -1.0, 1.0};
    const double qy[4] = {1.0, 1.0, -1.0, -1.0};
    for (int k = 0; k < 4; ++k) {
      const double dx = qx[k] * P.safe_dx;
      const double dy = qy[k] * P.safe_dy;
      st.safe_region.push_back(center + Eigen::Vector2d(cy * dx - sy * dy, sy * dx + cy * dy));
    }
    steps.push_back(st);
    foot = 1 - foot;
  }
  return steps;
}

std::vector<PlannedStep> FootstepPlannerNode::planToGoal(
  const PlannerParams & P, const FootPose & left, const FootPose & right,
  const Eigen::Vector2d & goal_p, double goal_yaw) const
{
  (void)P;
  const Eigen::Vector2d p0 = 0.5 * (left.p.head<2>() + right.p.head<2>());
  const double yaw0 = 0.5 * (left.yaw + right.yaw);

  const std::vector<PathPoint> path = hermitePath(p0, yaw0, goal_p, goal_yaw, 2000);
  if (path.empty()) {
    return {};
  }
  RCLCPP_INFO(get_logger(),
    "percorso: %zu punti, primo (%.3f, %.3f) yaw %.3f, ultimo (%.3f, %.3f) yaw %.3f, lunghezza %.3f",
    path.size(), path.front().p.x(), path.front().p.y(), path.front().yaw,
    path.back().p.x(), path.back().p.y(), path.back().yaw, path.back().s);
  return stepsAlongPath(P, path, left, right);
  
}

// ---------------------------------------------------------------- main
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FootstepPlannerNode>());
  rclcpp::shutdown();
  return 0;
}


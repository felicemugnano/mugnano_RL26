#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"

class OdomPelvisTf : public rclcpp::Node
{
public:
  OdomPelvisTf()
  : Node("odom_pelvis_tf")
  {
    const std::string input_topic =
      declare_parameter<std::string>("input_topic", "/robot_position_in_world");
    footprint_frame_ = declare_parameter<std::string>("footprint_frame", "base_footprint");

    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      input_topic, 10,
      std::bind(&OdomPelvisTf::callback, this, std::placeholders::_1));
  }

private:
  void callback(const nav_msgs::msg::Odometry & msg)
  {
    const auto & p = msg.pose.pose.position;
    const auto & o = msg.pose.pose.orientation;

    // rotazione completa del pelvis
    tf2::Quaternion q(o.x, o.y, o.z, o.w);
    q.normalize();

    // yaw da solo
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    tf2::Quaternion q_yaw;
    q_yaw.setRPY(0.0, 0.0, yaw);

    // rotazione relativa = roll e pitch (yaw tolto)
    const tf2::Quaternion q_rel = q_yaw.inverse() * q;

    // odom -> base_footprint : x, y, yaw ; z = 0
    geometry_msgs::msg::TransformStamped foot;
    foot.header.stamp = msg.header.stamp;
    foot.header.frame_id = msg.header.frame_id;      // odom
    foot.child_frame_id = footprint_frame_;
    foot.transform.translation.x = p.x;
    foot.transform.translation.y = p.y;
    foot.transform.translation.z = 0.0;
    foot.transform.rotation.x = q_yaw.x();
    foot.transform.rotation.y = q_yaw.y();
    foot.transform.rotation.z = q_yaw.z();
    foot.transform.rotation.w = q_yaw.w();

    // base_footprint -> pelvis : quota, roll, pitch
    geometry_msgs::msg::TransformStamped pel;
    pel.header.stamp = msg.header.stamp;
    pel.header.frame_id = footprint_frame_;
    pel.child_frame_id = msg.child_frame_id;         // pelvis
    pel.transform.translation.x = 0.0;
    pel.transform.translation.y = 0.0;
    pel.transform.translation.z = p.z;
    pel.transform.rotation.x = q_rel.x();
    pel.transform.rotation.y = q_rel.y();
    pel.transform.rotation.z = q_rel.z();
    pel.transform.rotation.w = q_rel.w();

    broadcaster_->sendTransform({foot, pel});
  }

  std::string footprint_frame_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomPelvisTf>());
  rclcpp::shutdown();
  return 0;
}
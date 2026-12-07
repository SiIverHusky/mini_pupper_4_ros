// SPDX-License-Identifier: Apache-2.0
#include "mini_pupper_4_nav_plugins/map_progress_checker.hpp"

#include <memory>
#include <string>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"

namespace mini_pupper_4_nav_plugins
{

void MapProgressChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name)
{
  SimpleProgressChecker::initialize(parent, plugin_name);
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("MapProgressChecker: failed to lock the node");
  }
  logger_ = node->get_logger().get_child(plugin_name);
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".global_frame", rclcpp::ParameterValue(std::string("map")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".robot_base_frame", rclcpp::ParameterValue(std::string("base_link")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".max_pose_age", rclcpp::ParameterValue(2.0));
  node->get_parameter(plugin_name + ".global_frame", global_frame_);
  node->get_parameter(plugin_name + ".robot_base_frame", robot_base_frame_);
  node->get_parameter(plugin_name + ".max_pose_age", max_pose_age_);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  // its own thread: the listener doesn't depend on the controller server's executor
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node, true);
  RCLCPP_INFO(
    logger_, "MapProgressChecker: progress measured in %s -> %s (%.2f m in %.1f s)",
    global_frame_.c_str(), robot_base_frame_.c_str(), radius_, time_allowance_.seconds());
}

bool MapProgressChecker::check(geometry_msgs::msg::PoseStamped & /*current_pose*/)
{
  geometry_msgs::msg::TransformStamped t;
  try {
    // the latest pose, without waiting: this runs in the controller's loop
    t = tf_buffer_->lookupTransform(global_frame_, robot_base_frame_, tf2::TimePointZero);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "MapProgressChecker: no %s -> %s transform (%s); progress not checked",
      global_frame_.c_str(), robot_base_frame_.c_str(), e.what());
    reset();   // the time allowance starts again once the pose is back
    return true;
  }
  // a chain of static transforms comes back stamped 0: it has no age
  const bool is_static = t.header.stamp.sec == 0 && t.header.stamp.nanosec == 0;
  const double age =
    is_static ? 0.0 : (clock_->now() - rclcpp::Time(t.header.stamp, clock_->get_clock_type())).seconds();
  if (age > max_pose_age_) {
    // a frozen pose would look like a robot that doesn't move
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "MapProgressChecker: the %s -> %s pose is %.1f s old; progress not checked",
      global_frame_.c_str(), robot_base_frame_.c_str(), age);
    reset();
    return true;
  }
  geometry_msgs::msg::PoseStamped pose;
  pose.header = t.header;
  pose.pose.position.x = t.transform.translation.x;
  pose.pose.position.y = t.transform.translation.y;
  pose.pose.position.z = t.transform.translation.z;
  pose.pose.orientation = t.transform.rotation;
  return SimpleProgressChecker::check(pose);
}

}  // namespace mini_pupper_4_nav_plugins

PLUGINLIB_EXPORT_CLASS(mini_pupper_4_nav_plugins::MapProgressChecker, nav2_core::ProgressChecker)

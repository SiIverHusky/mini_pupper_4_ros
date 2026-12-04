// SPDX-License-Identifier: Apache-2.0
#ifndef MINI_PUPPER_4_NAV_PLUGINS__MAP_PROGRESS_CHECKER_HPP_
#define MINI_PUPPER_4_NAV_PLUGINS__MAP_PROGRESS_CHECKER_HPP_

#include <memory>
#include <string>

#include "nav2_controller/plugins/simple_progress_checker.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace mini_pupper_4_nav_plugins
{

// Nav2's SimpleProgressChecker (same parameters: required_movement_radius, movement_time_allowance), but on the robot's
// pose in global_frame (default "map"), looked up from TF, instead of the pose the controller server passes in. The
// controller server passes its local costmap's pose, which is in "odom"; a legged robot's odometry integrates the walk it
// was commanded, so a robot walking in place or held by an obstacle keeps "moving" there and never fails the check.
// SLAM's map pose does not move in that case. If the transform can't be looked up the check passes (no failure from
// a TF hiccup) and says so in the log, at most every 5 s; so does a pose older than max_pose_age (s, default 2.0).
// Extra parameters: global_frame, robot_base_frame, max_pose_age.
class MapProgressChecker : public nav2_controller::SimpleProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name) override;
  bool check(geometry_msgs::msg::PoseStamped & current_pose) override;

private:
  std::string global_frame_;
  std::string robot_base_frame_;
  double max_pose_age_{2.0};
  rclcpp::Logger logger_{rclcpp::get_logger("MapProgressChecker")};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace mini_pupper_4_nav_plugins

#endif  // MINI_PUPPER_4_NAV_PLUGINS__MAP_PROGRESS_CHECKER_HPP_

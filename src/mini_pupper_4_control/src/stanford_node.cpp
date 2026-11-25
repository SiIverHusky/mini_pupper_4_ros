#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "mini_pupper_4_control/stanford_gait_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

using namespace std::chrono_literals;

namespace mini_pupper_4_control
{

class StanfordNode : public rclcpp::Node
{
public:
  StanfordNode()
  : Node("stanford_locomotion"),
    last_command_time_(now()),
    command_timeout_(declare_parameter<double>("command_timeout", 0.5))
  {
    const auto topic = declare_parameter<std::string>(
      "trajectory_topic", "/joint_trajectory_controller/joint_trajectory");
    publisher_ = create_publisher<trajectory_msgs::msg::JointTrajectory>(topic, 10);
    command_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist & msg) {
        if (
          !std::isfinite(msg.linear.x) || !std::isfinite(msg.linear.y) ||
          !std::isfinite(msg.angular.z))
        {
          RCLCPP_WARN(get_logger(), "Non-finite velocity command; returning to stand.");
          command_.fill(0.0F);
          walking_ = false;
          return;
        }
        command_[0] = static_cast<float>(msg.linear.x);
        command_[1] = static_cast<float>(msg.linear.y);
        command_[2] = static_cast<float>(msg.angular.z);
        last_command_time_ = now();
      });
    timer_ = create_timer(15ms, [this]() {tick();});

    RCLCPP_INFO(
      get_logger(),
      "Stanford trot ready. Send geometry_msgs/Twist to cmd_vel; limits are +/-0.2 m/s and +/-2 rad/s.");
  }

private:
  bool moving() const
  {
    return std::abs(command_[0]) > 0.002F || std::abs(command_[1]) > 0.002F ||
           std::abs(command_[2]) > 0.02F;
  }

  void tick()
  {
    const auto elapsed = now() - last_command_time_;
    if (elapsed.seconds() < 0.0) {
      last_command_time_ = now();
    }
    if (elapsed.seconds() < 0.0 || elapsed.seconds() > command_timeout_) {
      command_.fill(0.0F);
      if (walking_) {
        RCLCPP_INFO(get_logger(), "Velocity command timed out; returning to the calibrated stand.");
      }
      walking_ = false;
    }

    StanfordGaitController::JointPositions positions;
    if (moving()) {
      if (!walking_) {
        gait_.reset();
        walking_ = true;
        RCLCPP_INFO(get_logger(), "Starting Stanford trot from the calibrated stand.");
      }
      positions = gait_.step(command_[0], command_[1], command_[2]);
    } else if (walking_) {
      // Firmware behavior: an explicit zero command after walking steps in place.
      positions = gait_.step(0.0F, 0.0F, 0.0F);
    } else {
      positions = gait_.stand_positions();
    }

    trajectory_msgs::msg::JointTrajectory message;
    message.header.stamp = now();
    message.joint_names.reserve(StanfordGaitController::kJointCount);
    for (const char * name : StanfordGaitController::joint_names()) {
      message.joint_names.emplace_back(name);
    }
    trajectory_msgs::msg::JointTrajectoryPoint point;
    point.positions.assign(positions.begin(), positions.end());
    point.time_from_start = rclcpp::Duration(15ms);
    message.points.push_back(std::move(point));
    publisher_->publish(message);
  }

  StanfordGaitController gait_;
  std::array<float, 3> command_{};
  rclcpp::Time last_command_time_;
  double command_timeout_;
  bool walking_{false};
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mini_pupper_4_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mini_pupper_4_control::StanfordNode>());
  rclcpp::shutdown();
  return 0;
}

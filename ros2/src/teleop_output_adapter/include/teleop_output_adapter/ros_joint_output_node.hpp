#ifndef TELEOP_OUTPUT_ADAPTER__ROS_JOINT_OUTPUT_NODE_HPP_
#define TELEOP_OUTPUT_ADAPTER__ROS_JOINT_OUTPUT_NODE_HPP_

#include <cstdint>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "teleop_interfaces/msg/hand_joint_targets.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace teleop_output_adapter
{

enum class RosOutputType
{
  JointState,
  Ros2ControlForward,
  Ros2ControlTrajectory,
};

/**
 * Composable Node that converts internal HandJointTargets into standard ROS 2
 * joint command messages (sensor_msgs/JointState, Float64MultiArray, or
 * JointTrajectory) for any retargeted robot hand model.
 */
class RosJointOutputNode : public rclcpp::Node
{
public:
  explicit RosJointOutputNode(const rclcpp::NodeOptions & options);

private:
  void on_targets(teleop_interfaces::msg::HandJointTargets::ConstSharedPtr msg);
  static RosOutputType parse_output_type(const std::string & type_str);

  std::string target_topic_;
  std::string output_topic_;
  std::string output_type_str_;
  RosOutputType output_type_{RosOutputType::JointState};
  std::int32_t horizon_sec_{0};
  std::uint32_t horizon_nanosec_{10000000};

  rclcpp::CallbackGroup::SharedPtr cb_group_;
  rclcpp::Subscription<teleop_interfaces::msg::HandJointTargets>::SharedPtr sub_targets_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_joint_state_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_forward_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr pub_trajectory_;
};

}  // namespace teleop_output_adapter

#endif  // TELEOP_OUTPUT_ADAPTER__ROS_JOINT_OUTPUT_NODE_HPP_

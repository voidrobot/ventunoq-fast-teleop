#include "teleop_output_adapter/ros_joint_output_node.hpp"

#include <functional>
#include <memory>
#include <stdexcept>
#include <utility>

#include "rclcpp_components/register_node_macro.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

namespace teleop_output_adapter
{

RosOutputType RosJointOutputNode::parse_output_type(const std::string & type_str)
{
  if (type_str == "joint_state") {
    return RosOutputType::JointState;
  }
  if (type_str == "ros2_control_forward") {
    return RosOutputType::Ros2ControlForward;
  }
  if (type_str == "ros2_control_trajectory") {
    return RosOutputType::Ros2ControlTrajectory;
  }
  throw std::invalid_argument(
    "Unsupported ros_output_type: '" + type_str +
    "' (expected 'joint_state', 'ros2_control_forward', or 'ros2_control_trajectory')");
}

RosJointOutputNode::RosJointOutputNode(const rclcpp::NodeOptions & options)
: Node("ros_joint_output_node", options)
{
  target_topic_ = this->declare_parameter<std::string>("target_topic", "hand_joint_targets");
  output_topic_ = this->declare_parameter<std::string>("output_topic", "joint_targets");
  output_type_str_ = this->declare_parameter<std::string>("ros_output_type", "joint_state");
  output_type_ = parse_output_type(output_type_str_);
  const auto horizon_ms = this->declare_parameter<std::int64_t>("trajectory_horizon_ms", 10);
  if (horizon_ms <= 0 || horizon_ms > 1000) {
    throw std::invalid_argument(
      "trajectory_horizon_ms out of range [1, 1000]: " + std::to_string(horizon_ms));
  }
  horizon_sec_ = static_cast<std::int32_t>(horizon_ms / 1000);
  horizon_nanosec_ = static_cast<std::uint32_t>((horizon_ms % 1000) * 1000000);

  auto qos = rclcpp::SensorDataQoS().keep_last(4).reliable();
  switch (output_type_) {
    case RosOutputType::JointState:
      pub_joint_state_ = this->create_publisher<sensor_msgs::msg::JointState>(output_topic_, qos);
      break;
    case RosOutputType::Ros2ControlForward:
      pub_forward_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(output_topic_, qos);
      break;
    case RosOutputType::Ros2ControlTrajectory:
      pub_trajectory_ =
        this->create_publisher<trajectory_msgs::msg::JointTrajectory>(output_topic_, qos);
      break;
  }

  cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;
  sub_targets_ = this->create_subscription<teleop_interfaces::msg::HandJointTargets>(
    target_topic_, qos,
    std::bind(&RosJointOutputNode::on_targets, this, std::placeholders::_1),
    sub_opts);

  RCLCPP_INFO(
    this->get_logger(),
    "RosJointOutputNode initialized (sub=%s, pub=%s, type=%s)",
    target_topic_.c_str(), output_topic_.c_str(), output_type_str_.c_str());
}

void RosJointOutputNode::on_targets(
  teleop_interfaces::msg::HandJointTargets::ConstSharedPtr msg)
{
  switch (output_type_) {
    case RosOutputType::JointState: {
        auto out = std::make_unique<sensor_msgs::msg::JointState>();
        out->header = msg->header;
        out->name = msg->joint_names;
        out->position = msg->positions;
        pub_joint_state_->publish(std::move(out));
        break;
      }
    case RosOutputType::Ros2ControlForward: {
        auto out = std::make_unique<std_msgs::msg::Float64MultiArray>();
        out->data = msg->positions;
        pub_forward_->publish(std::move(out));
        break;
      }
    case RosOutputType::Ros2ControlTrajectory: {
        auto out = std::make_unique<trajectory_msgs::msg::JointTrajectory>();
        out->header = msg->header;
        out->joint_names = msg->joint_names;
        trajectory_msgs::msg::JointTrajectoryPoint pt;
        pt.positions = msg->positions;
        pt.time_from_start.sec = horizon_sec_;
        pt.time_from_start.nanosec = horizon_nanosec_;
        out->points.push_back(std::move(pt));
        pub_trajectory_->publish(std::move(out));
        break;
      }
  }
}

}  // namespace teleop_output_adapter

RCLCPP_COMPONENTS_REGISTER_NODE(teleop_output_adapter::RosJointOutputNode)

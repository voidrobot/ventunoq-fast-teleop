#ifndef TELEOP_OUTPUT_ADAPTER__VISUALIZER_OUTPUT_NODE_HPP_
#define TELEOP_OUTPUT_ADAPTER__VISUALIZER_OUTPUT_NODE_HPP_

#include <cstdint>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "teleop_interfaces/msg/hand_joint_targets.hpp"

namespace teleop_output_adapter
{

/**
 * Composable Node that subscribes to HandJointTargets and streams compact
 * JSON telemetry packets over a non-blocking connected POSIX UDP socket
 * for the host 3D hand visualizer.
 */
class VisualizerOutputNode : public rclcpp::Node
{
public:
  explicit VisualizerOutputNode(const rclcpp::NodeOptions & options);
  ~VisualizerOutputNode() override;

  VisualizerOutputNode(const VisualizerOutputNode &) = delete;
  VisualizerOutputNode & operator=(const VisualizerOutputNode &) = delete;

private:
  void on_targets(teleop_interfaces::msg::HandJointTargets::ConstSharedPtr msg);
  static void append_json_escaped(std::string & out, const std::string & s);

  std::string target_topic_;
  std::string udp_target_;
  int fd_{-1};
  std::uint64_t seq_{0};
  std::uint64_t drop_count_{0};
  std::string payload_buf_;

  rclcpp::CallbackGroup::SharedPtr cb_group_;
  rclcpp::Subscription<teleop_interfaces::msg::HandJointTargets>::SharedPtr sub_targets_;
};

}  // namespace teleop_output_adapter

#endif  // TELEOP_OUTPUT_ADAPTER__VISUALIZER_OUTPUT_NODE_HPP_

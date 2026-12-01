#ifndef TELEOP_DETECTION__FRAME_INPUT_ADAPTER_HPP_
#define TELEOP_DETECTION__FRAME_INPUT_ADAPTER_HPP_

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/header.hpp"
#include "teleop_detection/hand_pose_backend.hpp"

namespace teleop_detection
{

enum class InputTransport
{
  QirpDma,
  Standard,
};

InputTransport parse_input_transport(const std::string & value);
const char * input_transport_name(InputTransport t) noexcept;

class IFrameInputAdapter
{
public:
  using Callback = std::function<void(
    const std_msgs::msg::Header &,
    const FrameView &,
    const FrameView &,
    const StereoCalibration &,
    const FrameView *,
    const ColorGuideCalibration *)>;

  virtual ~IFrameInputAdapter() = default;
  virtual std::uint64_t dropped_frames() const noexcept = 0;
};

struct FrameInputAdapterConfig
{
  InputTransport transport{InputTransport::Standard};
  std::string left_topic;
  std::string right_topic;
  std::string left_info_topic;
  std::string right_info_topic;
  std::string color_topic;
  std::string color_info_topic;
  bool enable_color_guide{true};
  int frame_stride{1};
  bool lazy_dmabuf_cpu_sync{false};
};

std::unique_ptr<IFrameInputAdapter> create_frame_input_adapter(
  rclcpp::Node & node,
  const FrameInputAdapterConfig & cfg,
  const rclcpp::QoS & qos,
  const rclcpp::SubscriptionOptions & sub_opts,
  IFrameInputAdapter::Callback cb);

}  // namespace teleop_detection

#endif  // TELEOP_DETECTION__FRAME_INPUT_ADAPTER_HPP_

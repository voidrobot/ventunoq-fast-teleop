#include "teleop_output_adapter/visualizer_output_node.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/ip.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <algorithm>
#include <functional>
#include <stdexcept>

#include "rclcpp_components/register_node_macro.hpp"

namespace teleop_output_adapter
{

VisualizerOutputNode::VisualizerOutputNode(const rclcpp::NodeOptions & options)
: Node("visualizer_output_node", options)
{
  target_topic_ = this->declare_parameter<std::string>("target_topic", "hand_joint_targets");
  udp_target_ = this->declare_parameter<std::string>("udp_target", "");

  if (udp_target_.empty()) {
    throw std::invalid_argument(
      "VisualizerOutputNode requires non-empty 'udp_target' parameter (e.g. '192.168.50.15:9870')");
  }

  const auto colon = udp_target_.rfind(':');
  if (colon == std::string::npos || colon == 0 || colon + 1 >= udp_target_.size()) {
    throw std::invalid_argument(
      "Invalid udp_target: '" + udp_target_ + "' (expected '<host_or_ip>:<port>')");
  }
  const std::string host = udp_target_.substr(0, colon);
  const std::string port_str = udp_target_.substr(colon + 1);
  int port_val = 0;
  try {
    std::size_t pos = 0;
    port_val = std::stoi(port_str, &pos);
    if (pos != port_str.size()) {
      throw std::invalid_argument("Trailing characters in port");
    }
  } catch (...) {
    throw std::invalid_argument("Invalid UDP port in udp_target: '" + udp_target_ + "'");
  }
  if (port_val <= 0 || port_val > 65535) {
    throw std::invalid_argument("UDP port out of range [1, 65535]: '" + udp_target_ + "'");
  }

  struct addrinfo hints {};
  hints.ai_family = AF_INET;
  hints.ai_socktype = SOCK_DGRAM;
  hints.ai_protocol = IPPROTO_UDP;
  struct addrinfo * res = nullptr;
  const int gai_rc = ::getaddrinfo(host.c_str(), port_str.c_str(), &hints, &res);
  if (gai_rc != 0 || res == nullptr) {
    throw std::runtime_error(
      "Failed to resolve udp_target '" + udp_target_ + "': " + ::gai_strerror(gai_rc));
  }

  fd_ = ::socket(res->ai_family, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, res->ai_protocol);
  if (fd_ < 0) {
    const int err = errno;
    ::freeaddrinfo(res);
    throw std::runtime_error(
      "Failed to create UDP socket: " + std::string(std::strerror(err)));
  }

  // Ultra-low-latency socket options (best-effort where kernel/privilege dependent).
  const int tos_dscp_ef = 0xB8;  // DSCP EF (46) -> Wi-Fi WMM AC_VO / L3 low-delay queue
  (void)::setsockopt(fd_, IPPROTO_IP, IP_TOS, &tos_dscp_ef, sizeof(tos_dscp_ef));

  const int so_prio = 6;  // Highest non-CAP_NET_ADMIN Linux socket priority
  (void)::setsockopt(fd_, SOL_SOCKET, SO_PRIORITY, &so_prio, sizeof(so_prio));

  const int pmtudisc = IP_PMTUDISC_DO;  // Do-Not-Fragment for compact ~500 B datagrams
  (void)::setsockopt(fd_, IPPROTO_IP, IP_MTU_DISCOVER, &pmtudisc, sizeof(pmtudisc));

  const int sndbuf = 16384;  // Compact egress buffer to prevent bufferbloat
  (void)::setsockopt(fd_, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

  if (::connect(fd_, res->ai_addr, res->ai_addrlen) < 0) {
    const int err = errno;
    ::freeaddrinfo(res);
    ::close(fd_);
    fd_ = -1;
    throw std::runtime_error(
      "Failed to connect UDP socket to '" + udp_target_ + "': " + std::string(std::strerror(err)));
  }
  ::freeaddrinfo(res);

  payload_buf_.reserve(1024);

  cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = cb_group_;

  auto qos = rclcpp::SensorDataQoS().keep_last(4).reliable();
  sub_targets_ = this->create_subscription<teleop_interfaces::msg::HandJointTargets>(
    target_topic_, qos,
    std::bind(&VisualizerOutputNode::on_targets, this, std::placeholders::_1),
    sub_opts);

  RCLCPP_INFO(
    this->get_logger(),
    "VisualizerOutputNode initialized (sub=%s, target=%s, connected-UDP, DSCP=EF, non-blocking)",
    target_topic_.c_str(), udp_target_.c_str());
}

VisualizerOutputNode::~VisualizerOutputNode()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

void VisualizerOutputNode::on_targets(
  teleop_interfaces::msg::HandJointTargets::ConstSharedPtr msg)
{
  if (fd_ < 0) {
    return;
  }
  ++seq_;
  const std::int64_t stamp_ns =
    static_cast<std::int64_t>(msg->header.stamp.sec) * 1000000000LL +
    static_cast<std::int64_t>(msg->header.stamp.nanosec);
  const double vision_ms = std::isfinite(msg->vision_ms) ? static_cast<double>(msg->vision_ms) : 0.0;
  const double retarget_ms =
    std::isfinite(msg->retarget_ms) ? static_cast<double>(msg->retarget_ms) : 0.0;

  payload_buf_.clear();
  char num_buf[256];
  auto append_fmt = [&](int n) {
    if (n > 0) {
      const std::size_t len = std::min<std::size_t>(
        static_cast<std::size_t>(n), sizeof(num_buf) - 1);
      payload_buf_.append(num_buf, len);
    }
  };

  append_fmt(std::snprintf(
    num_buf, sizeof(num_buf),
    "{\"seq\":%" PRIu64 ",\"stamp_ns\":%" PRId64 ",\"hand_config\":\"",
    seq_, stamp_ns));
  append_json_escaped(payload_buf_, msg->hand_config);

  append_fmt(std::snprintf(
    num_buf, sizeof(num_buf),
    "\",\"vision_ms\":%.3f,\"retarget_ms\":%.3f,\"joint_names\":[",
    vision_ms, retarget_ms));

  for (std::size_t i = 0; i < msg->joint_names.size(); ++i) {
    if (i > 0) {
      payload_buf_.push_back(',');
    }
    payload_buf_.push_back('"');
    append_json_escaped(payload_buf_, msg->joint_names[i]);
    payload_buf_.push_back('"');
  }

  payload_buf_.append("],\"qpos\":[");
  for (std::size_t i = 0; i < msg->positions.size(); ++i) {
    if (i > 0) {
      payload_buf_.push_back(',');
    }
    const double v = std::isfinite(msg->positions[i]) ? msg->positions[i] : 0.0;
    append_fmt(std::snprintf(num_buf, sizeof(num_buf), "%.6f", v));
  }
  payload_buf_.append("]}");

  const ssize_t sent = ::send(
    fd_, payload_buf_.data(), payload_buf_.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
  if (sent < 0) {
    const int err = errno;
    ++drop_count_;
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "VisualizerOutputNode UDP send failed (errno=%d: %s, drops=%" PRIu64 ")",
      err, std::strerror(err), drop_count_);
  }
}

void VisualizerOutputNode::append_json_escaped(std::string & out, const std::string & s)
{
  for (char c : s) {
    if (c == '"' || c == '\\') {
      out.push_back('\\');
    }
    if (static_cast<unsigned char>(c) >= 0x20) {
      out.push_back(c);
    }
  }
}

}  // namespace teleop_output_adapter

RCLCPP_COMPONENTS_REGISTER_NODE(teleop_output_adapter::VisualizerOutputNode)

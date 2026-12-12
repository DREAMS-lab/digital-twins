#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include <builtin_interfaces/msg/time.hpp>
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "kestrel_event_camera/event_model.hpp"
#include "kestrel_event_camera/msg/event_array.hpp"

namespace
{
using EventArray = kestrel_event_camera::msg::EventArray;
using SteadyClock = std::chrono::steady_clock;
constexpr std::int64_t ns_per_second = 1000000000;

struct Config
{
  std::string gz_topic, frame_id;
  double on, off;
  std::size_t max_events;
  std::int64_t max_gap_ns;
};

Config read_config(rclcpp::Node & node)
{
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  Config config;
  config.gz_topic = node.declare_parameter<std::string>("gz_topic", "/kestrel/evk4/render", startup);
  config.frame_id = node.declare_parameter<std::string>(
    "frame_id", "x500_gimbal_0/camera_link/camera", startup);
  config.on = node.declare_parameter("on_threshold", 0.2, startup);
  config.off = node.declare_parameter("off_threshold", 0.2, startup);
  const auto max_events = node.declare_parameter<std::int64_t>("max_events", 500000, startup);
  config.max_gap_ns = node.declare_parameter<std::int64_t>("max_gap_ns", 100000000, startup);
  if (config.frame_id.empty() || config.gz_topic.empty()) {
    throw std::invalid_argument("frame_id and gz_topic must not be empty");
  }
  if (!std::isfinite(config.on) || config.on <= 0 ||
    !std::isfinite(config.off) || config.off <= 0)
  {
    throw std::invalid_argument("on_threshold and off_threshold must be positive and finite");
  }
  // Both the CDR sequence length and an event's offset are 32-bit unsigned.
  constexpr auto limit = std::numeric_limits<std::uint32_t>::max();
  if (max_events <= 0 || max_events > limit || config.max_gap_ns <= 0 || config.max_gap_ns > limit) {
    throw std::invalid_argument("max_events and max_gap_ns must be in [1, 4294967295]");
  }
  config.max_events = static_cast<std::size_t>(max_events);
  return config;
}

const char * invalid_image(const gz::msgs::Image & image)
{
  if (image.pixel_format_type() != gz::msgs::L_INT8) {
    return "expected gz.msgs.L_INT8, not RGB or another pixel format";
  }
  constexpr auto limit = std::numeric_limits<std::uint16_t>::max();
  if (!image.width() || image.width() > limit || !image.height() || image.height() > limit) {
    return "dimensions must fit nonzero uint16 width and height";
  }
  if (image.step() < image.width() ||
    static_cast<std::uint64_t>(image.step()) * image.height() != image.data().size())
  {
    return "invalid mono row stride or data length (expected step * height bytes)";
  }
  if (!image.has_header() || !image.header().has_stamp()) {
    return "missing simulation timestamp";
  }
  const auto & stamp = image.header().stamp();
  if (stamp.sec() < 0 || stamp.sec() > std::numeric_limits<std::int32_t>::max() ||
    stamp.nsec() < 0 || stamp.nsec() >= ns_per_second)
  {
    return "simulation timestamp is out of range";
  }
  return nullptr;
}

builtin_interfaces::msg::Time sim_time(std::int64_t ns)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<std::int32_t>(ns / ns_per_second);
  t.nanosec = static_cast<std::uint32_t>(ns % ns_per_second);
  return t;
}

// GZ transport calls this on its own thread, not the ROS executor. Keep the
// callback state independent of the node's lifetime, including a late callback
// already copied by transport when it unsubscribes.
class Receiver
{
public:
  Receiver(rclcpp::Node & node, const Config & config)
  : logger_(node.get_logger()), frame_id_(config.frame_id),
    model_(config.on, config.off, config.max_events, config.max_gap_ns),
    publisher_(node.create_publisher<EventArray>("/kestrel/camera/events", rclcpp::SensorDataQoS()))
  {}

  void stop()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopped_ = true;
  }

  void receive(const gz::msgs::Image & image)
  {
    const auto arrival = SteadyClock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopped_) {
      return;
    }
    ++sample_index_;
    if (const auto * error = invalid_image(image)) {
      model_.reset();  // Do not interpolate across an invalid sample.
      last_stamp_ = -1;
      RCLCPP_WARN_THROTTLE(logger_, throttle_clock_, 5000, "Dropping Gazebo image: %s", error);
      return;
    }
    try {
      const auto & stamp = image.header().stamp();
      const auto end_ns = stamp.sec() * ns_per_second + stamp.nsec();
      auto batch = model_.process(reinterpret_cast<const std::uint8_t *>(image.data().data()),
          image.width(), image.height(), image.step(), end_ns);
      EventArray output;
      output.header.stamp = sim_time(batch.start_ns);
      output.header.frame_id = frame_id_;
      output.end_stamp = sim_time(end_ns);
      output.width = static_cast<std::uint16_t>(image.width());
      output.height = static_cast<std::uint16_t>(image.height());
      output.x = std::move(batch.x);
      output.y = std::move(batch.y);
      output.polarity = std::move(batch.polarity);
      output.dt_ns = std::move(batch.dt_ns);
      output.truncated = batch.truncated;
      // The model preserves unchanged pixels on a duplicate stamp. It is a
      // zero-duration heartbeat, not a whole-image reference reset.
      const bool duplicate = end_ns == last_stamp_ &&
        image.width() == last_width_ && image.height() == last_height_;
      output.reset = batch.start_ns == end_ns && !duplicate;
      output.sample_index = sample_index_;
      output.arrival_elapsed_ns = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(arrival - start_).count());
      publisher_->publish(output);
      last_stamp_ = end_ns;
      last_width_ = image.width();
      last_height_ = image.height();
    } catch (const std::exception & e) {
      model_.reset();
      last_stamp_ = -1;
      RCLCPP_ERROR_THROTTLE(logger_, throttle_clock_, 5000, "Dropping event interval: %s", e.what());
    }
  }

private:
  rclcpp::Logger logger_;
  rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};
  std::string frame_id_;
  kestrel_event_camera::EventModel model_;
  rclcpp::Publisher<EventArray>::SharedPtr publisher_;
  const SteadyClock::time_point start_{SteadyClock::now()};
  std::mutex mutex_;
  std::uint64_t sample_index_{0};
  std::int64_t last_stamp_{-1};
  std::uint32_t last_width_{0}, last_height_{0};
  bool stopped_{false};
};
}  // namespace

int main(int argc, char ** argv)
{
  int result = 0;
  try {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("kestrel_event_camera");
    const Config config = read_config(*node);
    auto receiver = std::make_shared<Receiver>(*node, config);
    std::weak_ptr<Receiver> weak = receiver;
    auto context = node->get_node_base_interface()->get_context();
    // Drain any in-flight publish before SIGINT/shutdown invalidates ROS.
    const auto handle = context->add_pre_shutdown_callback([weak]() {
        if (auto state = weak.lock()) {state->stop();}
      });
    gz::transport::Node transport;
    if (!transport.Subscribe<gz::msgs::Image>(config.gz_topic, [weak](const gz::msgs::Image & image) {
        if (auto state = weak.lock()) {state->receive(image);}
      }))
    {
      throw std::runtime_error("could not subscribe to Gazebo image topic " + config.gz_topic);
    }
    RCLCPP_INFO(node->get_logger(), "Listening for L_INT8 on Gazebo topic %s", config.gz_topic.c_str());
    rclcpp::spin(node);
    receiver->stop();
    transport.Unsubscribe(config.gz_topic);  // never hold the receiver mutex here
    context->remove_pre_shutdown_callback(handle);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "kestrel_event_camera: %s\n", e.what());
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}

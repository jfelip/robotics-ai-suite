// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "rpp_render_publisher/render_image_publisher.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <utility>
#include <vector>

#include "std_msgs/msg/header.hpp"

namespace rpp_render_publisher
{

namespace
{

constexpr std::size_t kQueueDepth = 10;  // Same as the rclpy publishers of the render node.

void fill_camera_info(sensor_msgs::msg::CameraInfo & info, const CameraSpec & spec)
{
  info.header.frame_id = spec.frame_id;
  info.width = spec.width;
  info.height = spec.height;
  info.k = {spec.fx, 0.0, spec.cx, 0.0, spec.fy, spec.cy, 0.0, 0.0, 1.0};
  info.p = {spec.fx, 0.0, spec.cx, 0.0, 0.0, spec.fy, spec.cy, 0.0, 0.0, 0.0, 1.0, 0.0};
  info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  info.distortion_model = "plumb_bob";
  info.d = {0.0, 0.0, 0.0, 0.0, 0.0};
}

std::string topic_param_prefix(const std::string & topic)
{
  std::string name = (!topic.empty() && topic[0] == '/') ? topic.substr(1) : topic;
  std::replace(name.begin(), name.end(), '/', '.');
  return name;
}

// image_transport takes the plugins of a base topic from `<topic>.enable_pub_plugins`, with the
// topic's dots in place of its slashes. Its values are plugin names such as
// `image_transport/raw`. Declaring it first restricts the plugins of that topic.
void allow_transports(
  rclcpp::Node & node, const std::string & topic, const std::vector<std::string> & transports)
{
  node.declare_parameter<std::vector<std::string>>(
    topic_param_prefix(topic) + ".enable_pub_plugins", transports);
}

template<typename T>
void configure_plugin_param(rclcpp::Node & node, const std::string & name, const T & value)
{
  if (node.has_parameter(name)) {
    node.set_parameter(rclcpp::Parameter(name, value));
  } else {
    node.declare_parameter<T>(name, value);
  }
}

void stamp(std_msgs::msg::Header & header, int32_t sec, uint32_t nsec)
{
  header.stamp.sec = sec;
  header.stamp.nanosec = nsec;
}

}  // namespace

RenderImagePublisher::Stream::Stream(
  image_transport::ImageTransport & image_transport, const std::string & topic_name,
  uint32_t width, uint32_t height, const std::string & encoding, uint32_t bytes_per_pixel,
  const std::string & frame_id)
: topic(topic_name),
  frame_bytes(static_cast<std::size_t>(width) * height * bytes_per_pixel)
{
  msg_.header.frame_id = frame_id;
  msg_.height = height;
  msg_.width = width;
  msg_.encoding = encoding;
  msg_.is_bigendian = 0;
  msg_.step = width * bytes_per_pixel;
  msg_.data.resize(frame_bytes);
  pending_.resize(frame_bytes);

  it_pub_ = image_transport.advertise(topic, kQueueDepth);
  worker_ = std::thread(&Stream::run, this);
}

RenderImagePublisher::Stream::~Stream()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
}

bool RenderImagePublisher::Stream::has_subscribers() const
{
  // Counts the raw and the compressed subscribers of the image_transport publisher.
  return it_pub_.getNumSubscribers() > 0;
}

void RenderImagePublisher::Stream::submit(
  const uint8_t * data, std::size_t size, int32_t sec, uint32_t nsec)
{
  if (size != frame_bytes) {
    throw std::invalid_argument("frame size mismatch on " + topic);
  }
  // Latest frame wins: a frame arriving while the worker publishes replaces the pending one.
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::memcpy(pending_.data(), data, size);
    pending_sec_ = sec;
    pending_nsec_ = nsec;
    has_pending_ = true;
  }
  cv_.notify_one();
}

void RenderImagePublisher::Stream::run()
{
  while (true) {
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this] {return has_pending_ || stop_;});
      if (stop_ && !has_pending_) {
        return;
      }
      // Hand the pending buffer to the message and take its storage back as the next pending one.
      msg_.data.swap(pending_);
      stamp(msg_.header, pending_sec_, pending_nsec_);
      has_pending_ = false;
    }
    if (has_subscribers()) {
      it_pub_.publish(msg_);
    }
  }
}

RenderImagePublisher::RenderImagePublisher(
  const std::string & node_name, const std::string & topic_prefix, int jpeg_quality,
  int png_level, const std::string & color_transport, const std::string & depth_transport,
  const std::string & depth_format)
: topic_prefix_(topic_prefix),
  jpeg_quality_(jpeg_quality),
  png_level_(png_level),
  color_transport_(color_transport),
  depth_transport_(depth_transport),
  depth_format_(depth_format)
{
  if (color_transport_ != "raw" && color_transport_ != "compressed") {
    throw std::invalid_argument(
      "color_transport must be 'raw' or 'compressed', got: " + color_transport_);
  }
  if (depth_transport_ != "raw" && depth_transport_ != "compressedDepth") {
    throw std::invalid_argument(
      "depth_transport must be 'raw' or 'compressedDepth', got: " + depth_transport_);
  }
  if (depth_format_ != "rvl" && depth_format_ != "png") {
    throw std::invalid_argument(
      "depth_format must be 'rvl' or 'png', got: " + depth_format_);
  }

  // A private context keeps this publisher independent of rclpy's global context.
  context_ = std::make_shared<rclcpp::Context>();
  context_->init(0, nullptr);
  rclcpp::NodeOptions options;
  options.context(context_);
  options.use_global_arguments(false);
  node_ = std::make_shared<rclcpp::Node>(node_name, options);

  image_transport_ = std::make_unique<image_transport::ImageTransport>(node_);
}

RenderImagePublisher::~RenderImagePublisher()
{
  cameras_.clear();  // Streams stop their workers before the node goes away.
}

std::string RenderImagePublisher::image_topic(
  const std::string & name, const std::string & stream) const
{
  return topic_prefix_ + "/" + name + "/" + stream + "/image_raw";
}

void RenderImagePublisher::add_camera(const CameraSpec & spec, bool color, bool depth)
{
  if (cameras_.count(spec.name) > 0) {
    throw std::invalid_argument("camera already added: " + spec.name);
  }
  auto cam = std::make_unique<Camera>();
  cam->spec = spec;
  fill_camera_info(cam->info, spec);

  if (color) {
    const std::string topic = image_topic(spec.name, "color");
    const std::string plugin =
      (color_transport_ == "compressed") ? "image_transport/compressed" : "image_transport/raw";
    allow_transports(*node_, topic, {plugin});
    cam->color = std::make_unique<Stream>(
      *image_transport_, topic, spec.width, spec.height, "rgb8", 3, spec.frame_id);
    if (color_transport_ == "compressed") {
      configure_plugin_param<int64_t>(
        *node_, topic_param_prefix(topic) + ".compressed.jpeg_quality", jpeg_quality_);
    }
    cam->color_info_pub = node_->create_publisher<sensor_msgs::msg::CameraInfo>(
      "/" + spec.name + "/color/camera_info", kQueueDepth);
  }
  if (depth) {
    const std::string topic = image_topic(spec.name, "depth");
    const std::string plugin =
      (depth_transport_ == "compressedDepth") ? "image_transport/compressedDepth"
                                              : "image_transport/raw";
    allow_transports(*node_, topic, {plugin});
    cam->depth = std::make_unique<Stream>(
      *image_transport_, topic, spec.width, spec.height, "16UC1", 2, spec.frame_id);
    if (depth_transport_ == "compressedDepth") {
      const std::string prefix = topic_param_prefix(topic) + ".compressedDepth.";
      configure_plugin_param<std::string>(*node_, prefix + "format", depth_format_);
      configure_plugin_param<int64_t>(*node_, prefix + "png_level", png_level_);
    }
    cam->depth_info_pub = node_->create_publisher<sensor_msgs::msg::CameraInfo>(
      "/" + spec.name + "/depth/camera_info", kQueueDepth);
  }
  cameras_.emplace(spec.name, std::move(cam));
}

void RenderImagePublisher::publish_color(
  const std::string & name, const uint8_t * data, std::size_t size, int32_t sec, uint32_t nsec)
{
  Camera & cam = camera(name);
  if (!cam.color) {
    throw std::invalid_argument("color stream not enabled: " + name);
  }
  cam.color->submit(data, size, sec, nsec);
  if (cam.color_info_pub->get_subscription_count() > 0) {
    stamp(cam.info.header, sec, nsec);
    cam.color_info_pub->publish(cam.info);
  }
}

void RenderImagePublisher::publish_depth(
  const std::string & name, const uint16_t * data, std::size_t count, int32_t sec, uint32_t nsec)
{
  Camera & cam = camera(name);
  if (!cam.depth) {
    throw std::invalid_argument("depth stream not enabled: " + name);
  }
  cam.depth->submit(reinterpret_cast<const uint8_t *>(data), count * 2, sec, nsec);
  if (cam.depth_info_pub->get_subscription_count() > 0) {
    stamp(cam.info.header, sec, nsec);
    cam.depth_info_pub->publish(cam.info);
  }
}

bool RenderImagePublisher::has_color_subscribers(const std::string & name) const
{
  const Camera & cam = camera(name);
  return cam.color && cam.color->has_subscribers();
}

bool RenderImagePublisher::has_depth_subscribers(const std::string & name) const
{
  const Camera & cam = camera(name);
  return cam.depth && cam.depth->has_subscribers();
}

RenderImagePublisher::Camera & RenderImagePublisher::camera(const std::string & name)
{
  auto it = cameras_.find(name);
  if (it == cameras_.end()) {
    throw std::out_of_range("unknown camera: " + name);
  }
  return *it->second;
}

const RenderImagePublisher::Camera & RenderImagePublisher::camera(const std::string & name) const
{
  auto it = cameras_.find(name);
  if (it == cameras_.end()) {
    throw std::out_of_range("unknown camera: " + name);
  }
  return *it->second;
}

}  // namespace rpp_render_publisher

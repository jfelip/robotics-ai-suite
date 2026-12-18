// SPDX-FileCopyrightText: (C) 2026 Intel Corporation
//
// SPDX-License-Identifier: Apache-2.0

#pragma once

// ShmFramePublisher: producer for the neutral SharedMemoryRegion and
// SharedMemoryFrame topic pair. Any image producer (simulation, replay, tests,
// or external republishers) can use it to feed the SHM consumers in this
// workspace, which subscribe with ShmFrameSubscriber. The wire protocol is
// SharedMemoryRegion's.

#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "rpp_camera_msgs/msg/shared_memory_frame.hpp"
#include "rpp_camera_msgs/msg/shared_memory_region.hpp"
#include "rpp_camera_shm/shared_memory_region.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace rpp_camera_shm
{

/// Publishes images on `<base_topic>/shm/region` and `<base_topic>/shm/frame`.
/// The region is created on the first image and recreated when its size or
/// pixel format changes.
class ShmFramePublisher
{
public:
  ShmFramePublisher(
    rclcpp::Node * node, const std::string & base_topic, std::uint32_t n_slots = 4U,
    std::uint8_t stream_type = 0U, std::string socket_dir = "")
  : node_(node),
    base_topic_(base_topic),
    n_slots_(n_slots),
    stream_type_(stream_type),
    socket_dir_(std::move(socket_dir))
  {
    if (n_slots_ == 0U) {
      throw std::invalid_argument("n_slots must be positive");
    }
    region_pub_ = node_->create_publisher<rpp_camera_msgs::msg::SharedMemoryRegion>(
      base_topic_ + "/shm/region",
      rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local());
    frame_pub_ = node_->create_publisher<rpp_camera_msgs::msg::SharedMemoryFrame>(
      base_topic_ + "/shm/frame",
      rclcpp::QoS(rclcpp::KeepLast(10)).best_effort().durability_volatile());
  }

  /// Number of frame-topic subscribers.
  std::size_t get_subscription_count() const {return frame_pub_->get_subscription_count();}

  /// Create and latch the region for images shaped like `image` without
  /// publishing a frame. Consumers drop frames that arrive before their
  /// region, so callers that need the first frame delivered prepare first.
  void prepare(const sensor_msgs::msg::Image & image)
  {
    const std::string pixel_format = pixel_format_for(image.encoding);
    if (pixel_format.empty()) {
      throw std::invalid_argument("unsupported image encoding for SHM: " + image.encoding);
    }
    const std::uint32_t row_bytes = row_bytes_for(image);
    if (!region_ || width_ != image.width || height_ != image.height ||
      pixel_format_ != pixel_format)
    {
      create_region(image, pixel_format, row_bytes);
    }
  }

  /// Copy one image into the next free region slot and announce it.
  /// Supported encodings: 16UC1 (Z16), mono8 (Y8), rgb8, bgr8, rgba8, bgra8.
  void publish(const sensor_msgs::msg::Image & image)
  {
    prepare(image);
    if (image.is_bigendian || image.step < row_bytes_ ||
      image.data.size() < static_cast<std::size_t>(image.step) * image.height)
    {
      throw std::invalid_argument("malformed image for SHM publication");
    }

    const std::uint32_t slot_index = region_->next_write_slot();
    auto * slot = static_cast<std::uint8_t *>(region_->slot_ptr(slot_index));
    for (std::uint32_t row = 0; row < image.height; ++row) {
      std::memcpy(
        slot + static_cast<std::size_t>(row) * row_bytes_,
        image.data.data() + static_cast<std::size_t>(row) * image.step, row_bytes_);
    }
    region_->commit_write();

    rpp_camera_msgs::msg::SharedMemoryFrame frame;
    frame.header = image.header;
    frame.region_id = region_id_;
    frame.slot_index = slot_index;
    frame.frame_seq = frame_seq_++;
    frame.hw_stamp = image.header.stamp;
    frame_pub_->publish(frame);
  }

private:
  static std::uint32_t row_bytes_for(const sensor_msgs::msg::Image & image)
  {
    return image.width * static_cast<std::uint32_t>(
      sensor_msgs::image_encodings::numChannels(image.encoding) *
      sensor_msgs::image_encodings::bitDepth(image.encoding) / 8);
  }

  static std::string pixel_format_for(const std::string & encoding)
  {
    namespace enc = sensor_msgs::image_encodings;
    if (encoding == enc::TYPE_16UC1 || encoding == enc::MONO16) {
      return "Z16";
    }
    if (encoding == enc::MONO8) {
      return "Y8";
    }
    if (encoding == enc::RGB8 || encoding == enc::BGR8 || encoding == enc::RGBA8 ||
      encoding == enc::BGRA8)
    {
      return encoding;
    }
    return "";
  }

  void create_region(
    const sensor_msgs::msg::Image & image, const std::string & pixel_format,
    std::uint32_t row_bytes)
  {
    ++generation_;
    region_.reset();
    region_id_ = base_topic_ + "#" + std::to_string(generation_);

    SharedMemoryRegion::Config config;
    config.region_id = region_id_;
    config.n_slots = n_slots_;
    config.slot_size = row_bytes * image.height;
    config.socket_dir = socket_dir_;
    region_ = std::make_unique<SharedMemoryRegion>(config, node_->get_logger());
    if (!region_->allocate()) {
      region_.reset();
      throw std::runtime_error("cannot allocate SHM region " + region_id_);
    }
    width_ = image.width;
    height_ = image.height;
    row_bytes_ = row_bytes;
    pixel_format_ = pixel_format;
    frame_seq_ = 0U;

    rpp_camera_msgs::msg::SharedMemoryRegion descriptor;
    descriptor.header = image.header;
    descriptor.region_id = region_id_;
    descriptor.n_slots = n_slots_;
    descriptor.slot_size = config.slot_size;
    descriptor.width = image.width;
    descriptor.height = image.height;
    descriptor.stride = row_bytes;
    descriptor.pixel_format = pixel_format;
    descriptor.stream_type = pixel_format == "Z16" ? 1U : stream_type_;
    descriptor.socket_path = region_->socket_path();
    region_pub_->publish(descriptor);
    RCLCPP_INFO(
      node_->get_logger(), "SHM region %s: %ux%u %s at %s", base_topic_.c_str(), image.width,
      image.height, pixel_format.c_str(), descriptor.socket_path.c_str());
  }

  rclcpp::Node * node_;
  std::string base_topic_;
  std::uint32_t n_slots_;
  std::uint8_t stream_type_;
  std::string socket_dir_;
  rclcpp::Publisher<rpp_camera_msgs::msg::SharedMemoryRegion>::SharedPtr region_pub_;
  rclcpp::Publisher<rpp_camera_msgs::msg::SharedMemoryFrame>::SharedPtr frame_pub_;
  std::unique_ptr<SharedMemoryRegion> region_;
  std::string region_id_;
  std::uint32_t width_{0U};
  std::uint32_t height_{0U};
  std::uint32_t row_bytes_{0U};
  std::string pixel_format_;
  std::uint32_t frame_seq_{0U};
  std::uint32_t generation_{0U};
};

}  // namespace rpp_camera_shm

// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_ROS__SHM_IMAGE_CONVERSIONS_HPP_
#define SEMANTIC_VISION_ROS__SHM_IMAGE_CONVERSIONS_HPP_

// Shared helpers that turn camera shared-memory slots, and sensor_msgs Images
// from the image transport, into owned ROS Images. Header-only so
// vision_infer_node and semantic_surflet_node reuse one copy of the
// pixel-format handling. Producer slots are recycled, so every conversion
// allocates a fresh output that the caller owns.

#include <cstdint>
#include <cstring>
#include <cv_bridge/cv_bridge.hpp>
#include <memory>
#include <opencv2/imgproc.hpp>
#include <rpp_camera_shm/shm_frame_subscriber.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <string>

namespace semantic_vision
{

// Strip a trailing "/image_raw" so the SHM region/frame topics share the
// producer's stream base (e.g. "/front_yn/color").
inline std::string shm_base_topic(std::string topic)
{
  const std::string suffix = "/image_raw";
  if (
    topic.size() >= suffix.size() &&
    topic.compare(topic.size() - suffix.size(), suffix.size(), suffix) == 0) {
    topic.erase(topic.size() - suffix.size());
  }
  return topic;
}

// Copy one shared-memory color slot into an owned RGB8 Image.
// Returns nullptr on an unsupported pixel format or a malformed slot.
inline sensor_msgs::msg::Image::SharedPtr shm_frame_to_rgb_image(
  const rpp_camera_msgs::msg::SharedMemoryFrame & frame, const rpp_camera_shm::ShmFrameView & view)
{
  if (view.data == nullptr || view.width == 0U || view.height == 0U) {
    return nullptr;
  }
  const int width = static_cast<int>(view.width);
  const int height = static_cast<int>(view.height);
  const std::string & format = view.pixel_format;
  cv::Mat rgb;
  try {
    if (format == "NV12" || format == "nv12") {
      const std::size_t step = view.stride > 0U ? view.stride : static_cast<std::size_t>(width);
      if (step * static_cast<std::size_t>(height) * 3U / 2U > view.size) {
        return nullptr;
      }
      const cv::Mat nv12(
        height * 3 / 2, width, CV_8UC1, const_cast<std::uint8_t *>(view.data), step);
      cv::cvtColor(nv12, rgb, cv::COLOR_YUV2RGB_NV12);
    } else if (format == "rgb8" || format == "RGB") {
      const std::size_t step =
        view.stride > 0U ? view.stride : static_cast<std::size_t>(width) * 3U;
      const cv::Mat src(height, width, CV_8UC3, const_cast<std::uint8_t *>(view.data), step);
      rgb = src.clone();
    } else if (format == "bgr8" || format == "BGR") {
      const std::size_t step =
        view.stride > 0U ? view.stride : static_cast<std::size_t>(width) * 3U;
      const cv::Mat src(height, width, CV_8UC3, const_cast<std::uint8_t *>(view.data), step);
      cv::cvtColor(src, rgb, cv::COLOR_BGR2RGB);
    } else if (format == "bgra8" || format == "bgra") {
      const std::size_t step =
        view.stride > 0U ? view.stride : static_cast<std::size_t>(width) * 4U;
      const cv::Mat src(height, width, CV_8UC4, const_cast<std::uint8_t *>(view.data), step);
      cv::cvtColor(src, rgb, cv::COLOR_BGRA2RGB);
    } else if (format == "rgba8" || format == "rgba") {
      const std::size_t step =
        view.stride > 0U ? view.stride : static_cast<std::size_t>(width) * 4U;
      const cv::Mat src(height, width, CV_8UC4, const_cast<std::uint8_t *>(view.data), step);
      cv::cvtColor(src, rgb, cv::COLOR_RGBA2RGB);
    } else if (format == "YUYV" || format == "yuv422_yuy2" || format == "yuv422") {
      const std::size_t step =
        view.stride > 0U ? view.stride : static_cast<std::size_t>(width) * 2U;
      const cv::Mat src(height, width, CV_8UC2, const_cast<std::uint8_t *>(view.data), step);
      cv::cvtColor(src, rgb, cv::COLOR_YUV2RGB_YUYV);
    } else {
      return nullptr;
    }
  } catch (const cv::Exception &) {
    return nullptr;
  }
  std_msgs::msg::Header header;
  header.stamp = frame.header.stamp;
  header.frame_id = frame.header.frame_id;
  return cv_bridge::CvImage(header, sensor_msgs::image_encodings::RGB8, rgb).toImageMsg();
}

// Copy one sensor_msgs color Image into an owned RGB8 Image, matching what
// shm_frame_to_rgb_image produces. Supports rgb8, bgr8, rgba8 and bgra8.
// Returns nullptr on any other encoding or a malformed message.
inline sensor_msgs::msg::Image::SharedPtr image_message_to_rgb_image(
  const sensor_msgs::msg::Image & message)
{
  if (message.width == 0U || message.height == 0U || message.data.empty()) {
    return nullptr;
  }
  const std::string & encoding = message.encoding;
  std::size_t channels = 0U;
  int conversion = -1;
  if (encoding == sensor_msgs::image_encodings::RGB8) {
    channels = 3U;
  } else if (encoding == sensor_msgs::image_encodings::BGR8) {
    channels = 3U;
    conversion = cv::COLOR_BGR2RGB;
  } else if (encoding == sensor_msgs::image_encodings::RGBA8) {
    channels = 4U;
    conversion = cv::COLOR_RGBA2RGB;
  } else if (encoding == sensor_msgs::image_encodings::BGRA8) {
    channels = 4U;
    conversion = cv::COLOR_BGRA2RGB;
  } else {
    return nullptr;
  }
  const std::size_t natural_step = static_cast<std::size_t>(message.width) * channels;
  const std::size_t step = message.step;
  if (
    step < natural_step || step * static_cast<std::size_t>(message.height) > message.data.size()) {
    return nullptr;
  }
  const int type = channels == 3U ? CV_8UC3 : CV_8UC4;
  cv::Mat rgb;
  try {
    const cv::Mat src(
      static_cast<int>(message.height), static_cast<int>(message.width), type,
      const_cast<std::uint8_t *>(message.data.data()), step);
    if (conversion < 0) {
      rgb = src.clone();
    } else {
      cv::cvtColor(src, rgb, conversion);
    }
  } catch (const cv::Exception &) {
    return nullptr;
  }
  std_msgs::msg::Header header;
  header.stamp = message.header.stamp;
  header.frame_id = message.header.frame_id;
  return cv_bridge::CvImage(header, sensor_msgs::image_encodings::RGB8, rgb).toImageMsg();
}

// Copy one shared-memory 16-bit depth slot into an owned 16UC1 Image.
// Returns nullptr on an unsupported pixel format or a malformed slot.
inline sensor_msgs::msg::Image::SharedPtr shm_frame_to_depth_image(
  const rpp_camera_msgs::msg::SharedMemoryFrame & frame, const rpp_camera_shm::ShmFrameView & view)
{
  if (view.data == nullptr || view.width == 0U || view.height == 0U) {
    return nullptr;
  }
  const std::string & format = view.pixel_format;
  if (!(format == "Z16" || format == "mono16" || format == "16UC1")) {
    return nullptr;
  }
  const std::uint32_t natural_step = view.width * 2U;
  const std::uint32_t src_stride = view.stride >= natural_step ? view.stride : natural_step;
  if (static_cast<std::size_t>(src_stride) * view.height > view.size) {
    return nullptr;
  }
  auto image = std::make_shared<sensor_msgs::msg::Image>();
  image->header.stamp = frame.header.stamp;
  image->header.frame_id = frame.header.frame_id;
  image->height = view.height;
  image->width = view.width;
  image->encoding = sensor_msgs::image_encodings::TYPE_16UC1;
  image->is_bigendian = 0U;
  image->step = natural_step;
  image->data.resize(static_cast<std::size_t>(natural_step) * view.height);
  for (std::uint32_t row = 0U; row < view.height; ++row) {
    std::memcpy(
      image->data.data() + static_cast<std::size_t>(row) * natural_step,
      view.data + static_cast<std::size_t>(row) * src_stride, natural_step);
  }
  return image;
}

// Copy one sensor_msgs 16-bit depth Image into an owned 16UC1 Image, matching
// shm_frame_to_depth_image. Accepts 16UC1 and mono16, little-endian only.
// Returns nullptr on any other encoding, byte order or a malformed message.
inline sensor_msgs::msg::Image::SharedPtr image_message_to_depth_image(
  const sensor_msgs::msg::Image & message)
{
  if (message.width == 0U || message.height == 0U || message.is_bigendian != 0U) {
    return nullptr;
  }
  const std::string & encoding = message.encoding;
  if (!(encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
        encoding == sensor_msgs::image_encodings::MONO16)) {
    return nullptr;
  }
  const std::size_t natural_step = static_cast<std::size_t>(message.width) * 2U;
  const std::size_t src_step = message.step;
  if (
    src_step < natural_step ||
    src_step * static_cast<std::size_t>(message.height) > message.data.size()) {
    return nullptr;
  }
  auto image = std::make_shared<sensor_msgs::msg::Image>();
  image->header.stamp = message.header.stamp;
  image->header.frame_id = message.header.frame_id;
  image->height = message.height;
  image->width = message.width;
  image->encoding = sensor_msgs::image_encodings::TYPE_16UC1;
  image->is_bigendian = 0U;
  image->step = static_cast<std::uint32_t>(natural_step);
  image->data.resize(natural_step * message.height);
  for (std::size_t row = 0U; row < message.height; ++row) {
    std::memcpy(
      image->data.data() + row * natural_step, message.data.data() + row * src_step, natural_step);
  }
  return image;
}

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_ROS__SHM_IMAGE_CONVERSIONS_HPP_

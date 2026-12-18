// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "ros_conversions.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace online_camera_calibration
{
namespace
{

struct EncodingLayout
{
  const char * name;
  int type;
  std::size_t bytes_per_pixel;
  /// cv::cvtColor code to BGR; negative when the data is already BGR.
  int to_bgr;
};

constexpr std::array<EncodingLayout, 4> kEncodings{{
  {"bgr8", CV_8UC3, 3, -1},
  {"rgb8", CV_8UC3, 3, cv::COLOR_RGB2BGR},
  {"bgra8", CV_8UC4, 4, cv::COLOR_BGRA2BGR},
  {"mono8", CV_8UC1, 1, cv::COLOR_GRAY2BGR},
}};

/// SHM pixel formats and the image encoding each one maps to. The producers name their
/// formats by ROS encoding ("Y8" is the SHM name of mono8), so the channel order is kept.
struct ShmFormat
{
  const char * pixel_format;
  const char * encoding;
  std::size_t bytes_per_pixel;
};

constexpr std::array<ShmFormat, 5> kShmFormats{{
  {"bgr8", "bgr8", 3},
  {"rgb8", "rgb8", 3},
  {"bgra8", "bgra8", 4},
  {"mono8", "mono8", 1},
  {"Y8", "mono8", 1},
}};

}  // namespace

std::int64_t to_nanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<std::int64_t>(stamp.sec) * 1'000'000'000LL + stamp.nanosec;
}

cv::Mat image_to_bgr(const sensor_msgs::msg::Image & image)
{
  const auto layout = std::find_if(kEncodings.begin(), kEncodings.end(), [&image](const auto & e) {
    return image.encoding == e.name;
  });
  if (layout == kEncodings.end()) {
    throw std::runtime_error("unsupported image encoding: " + image.encoding);
  }
  const auto minimum_step = static_cast<std::size_t>(image.width) * layout->bytes_per_pixel;
  const auto required_bytes = static_cast<std::size_t>(image.step) * image.height;
  if (
    image.width == 0 || image.height == 0 || image.step < minimum_step ||
    image.data.size() < required_bytes) {
    throw std::runtime_error("image data is empty or inconsistent with dimensions and step");
  }
  // The data is only read: cvtColor and clone copy it before it is used.
  const cv::Mat view(
    static_cast<int>(image.height), static_cast<int>(image.width), layout->type,
    const_cast<std::uint8_t *>(image.data.data()), image.step);
  cv::Mat bgr;
  if (layout->to_bgr < 0) {
    bgr = view.clone();
  } else {
    cv::cvtColor(view, bgr, layout->to_bgr);
  }
  return bgr;
}

std::string shm_base_topic(const std::string & image_topic)
{
  const std::string suffix = "/image_raw";
  if (
    image_topic.size() >= suffix.size() &&
    image_topic.compare(image_topic.size() - suffix.size(), suffix.size(), suffix) == 0)
  {
    return image_topic.substr(0, image_topic.size() - suffix.size());
  }
  return image_topic;
}

std::shared_ptr<sensor_msgs::msg::Image> shm_frame_to_image(
  const rpp_camera_msgs::msg::SharedMemoryFrame & frame, const rpp_camera_shm::ShmFrameView & view)
{
  const auto format = std::find_if(kShmFormats.begin(), kShmFormats.end(), [&view](const auto & f) {
    return view.pixel_format == f.pixel_format;
  });
  if (format == kShmFormats.end()) {
    throw std::runtime_error("unsupported SHM pixel format: " + view.pixel_format);
  }
  const auto width = static_cast<std::size_t>(view.width);
  const auto height = static_cast<std::size_t>(view.height);
  const auto row_bytes = width * format->bytes_per_pixel;
  // stride 0 is the ShmFrameView convention for packed rows.
  const auto stride = view.stride == 0 ? row_bytes : static_cast<std::size_t>(view.stride);
  if (
    view.data == nullptr || width == 0 || height == 0 || stride < row_bytes ||
    stride * height > view.size)
  {
    throw std::runtime_error("SHM slot is empty or inconsistent with its region descriptor");
  }
  // The slot is recycled by the producer, so the pixels are copied out before returning.
  auto image = std::make_shared<sensor_msgs::msg::Image>();
  image->header = frame.header;
  image->height = view.height;
  image->width = view.width;
  image->encoding = format->encoding;
  image->is_bigendian = 0;
  image->step = static_cast<std::uint32_t>(row_bytes);
  image->data.resize(row_bytes * height);
  for (std::size_t row = 0; row < height; ++row) {
    std::memcpy(image->data.data() + row * row_bytes, view.data + row * stride, row_bytes);
  }
  return image;
}

ImageMetadata image_metadata(const sensor_msgs::msg::Image & image)
{
  return {
    static_cast<int>(image.width), static_cast<int>(image.height), image.encoding,
    image.header.frame_id, to_nanoseconds(image.header.stamp)};
}

CameraInfoMetadata camera_info_metadata(const sensor_msgs::msg::CameraInfo & info)
{
  return {
    static_cast<int>(info.width),
    static_cast<int>(info.height),
    info.distortion_model,
    info.header.frame_id,
    to_nanoseconds(info.header.stamp),
    info.k[0],
    info.k[4],
    info.k[2],
    info.k[5]};
}

CameraIntrinsics camera_intrinsics(const sensor_msgs::msg::CameraInfo & info)
{
  CameraIntrinsics intrinsics;
  intrinsics.fx = info.k[0];
  intrinsics.fy = info.k[4];
  intrinsics.cx = info.k[2];
  intrinsics.cy = info.k[5];
  intrinsics.width = static_cast<int>(info.width);
  intrinsics.height = static_cast<int>(info.height);
  if (!info.d.empty()) {
    intrinsics.dist_coeffs = cv::Mat(info.d, true).reshape(1, 1);
  }
  return intrinsics;
}

Eigen::Isometry3d to_isometry(const geometry_msgs::msg::Transform & transform)
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() =
    Eigen::Vector3d(transform.translation.x, transform.translation.y, transform.translation.z);
  pose.linear() =
    Eigen::Quaterniond(
      transform.rotation.w, transform.rotation.x, transform.rotation.y, transform.rotation.z)
      .normalized()
      .toRotationMatrix();
  return pose;
}

geometry_msgs::msg::TransformStamped to_transform_stamped(
  const Eigen::Isometry3d & pose, const std::string & parent, const std::string & child,
  const builtin_interfaces::msg::Time & stamp)
{
  geometry_msgs::msg::TransformStamped message;
  message.header.stamp = stamp;
  message.header.frame_id = parent;
  message.child_frame_id = child;
  message.transform.translation.x = pose.translation().x();
  message.transform.translation.y = pose.translation().y();
  message.transform.translation.z = pose.translation().z();
  const Eigen::Quaterniond rotation(pose.linear());
  message.transform.rotation.x = rotation.x();
  message.transform.rotation.y = rotation.y();
  message.transform.rotation.z = rotation.z();
  message.transform.rotation.w = rotation.w();
  return message;
}

sensor_msgs::msg::Image to_image_message(const cv::Mat & bgr, const std_msgs::msg::Header & header)
{
  sensor_msgs::msg::Image message;
  message.header = header;
  message.height = static_cast<std::uint32_t>(bgr.rows);
  message.width = static_cast<std::uint32_t>(bgr.cols);
  message.encoding = "bgr8";
  message.step = static_cast<std::uint32_t>(bgr.step);
  message.data.assign(bgr.data, bgr.data + bgr.total() * bgr.elemSize());
  return message;
}

}  // namespace online_camera_calibration

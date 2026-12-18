// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef RPP_RENDER_PUBLISHER__RENDER_IMAGE_PUBLISHER_HPP_
#define RPP_RENDER_PUBLISHER__RENDER_IMAGE_PUBLISHER_HPP_

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "image_transport/image_transport.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace rpp_render_publisher
{

/// Intrinsics and frame of one simulated camera.
struct CameraSpec
{
  std::string name;
  std::string frame_id;
  uint32_t width;
  uint32_t height;
  double fx;
  double fy;
  double cx;
  double cy;
};

/// Publishes the color and depth streams of simulated cameras through image_transport.
///
/// Each stream is one image_transport publisher on its base topic
/// `<prefix>/<camera>/<stream>/image_raw` restricted to a single transport plugin:
/// - color: `raw` (default) or `compressed` (JPEG)
/// - depth: `raw` (default) or `compressedDepth` (RVL by default, or PNG)
///
/// Depth is left uncompressed by default because PNG compression is rarely worth its CPU cost;
/// enable `compressedDepth` with `rvl` when RVL is available on both ends of a network link.
///
/// Each stream has a worker thread that keeps only the latest frame and publishes it while
/// the stream has subscribers. The caller never waits for an encoder.
///
/// CameraInfo goes to `/<camera>/<stream>/camera_info`. Its content matches the rclpy transport.
class RenderImagePublisher
{
  public:
  RenderImagePublisher(
    const std::string & node_name, const std::string & topic_prefix = "",
    int jpeg_quality = 80, int png_level = 3,
    const std::string & color_transport = "raw",
    const std::string & depth_transport = "raw",
    const std::string & depth_format = "rvl");
  ~RenderImagePublisher();

  RenderImagePublisher(const RenderImagePublisher &) = delete;
  RenderImagePublisher & operator=(const RenderImagePublisher &) = delete;

  /// Create the streams of a camera; `color` and `depth` select them.
  void add_camera(const CameraSpec & spec, bool color, bool depth);

  /// Publish one rgb8 frame of `size` bytes (height * width * 3).
  void publish_color(
    const std::string & name, const uint8_t * data, std::size_t size,
    int32_t sec, uint32_t nsec);

  /// Publish one 16UC1 depth frame of `count` pixels (height * width).
  void publish_depth(
    const std::string & name, const uint16_t * data, std::size_t count,
    int32_t sec, uint32_t nsec);

  bool has_color_subscribers(const std::string & name) const;
  bool has_depth_subscribers(const std::string & name) const;

  /// Base topic of the image stream (`<prefix>/<camera>/<stream>/image_raw`).
  std::string image_topic(const std::string & name, const std::string & stream) const;

  private:
  /// One image stream: its image_transport publisher and the worker that publishes it.
  class Stream
  {
  public:
    Stream(
      image_transport::ImageTransport & image_transport, const std::string & topic,
      uint32_t width, uint32_t height, const std::string & encoding, uint32_t bytes_per_pixel,
      const std::string & frame_id);
    ~Stream();

    Stream(const Stream &) = delete;
    Stream & operator=(const Stream &) = delete;

    /// Copy a frame in; the worker publishes it.
    void submit(const uint8_t * data, std::size_t size, int32_t sec, uint32_t nsec);
    bool has_subscribers() const;

    std::string topic;
    std::size_t frame_bytes;

  private:
    void run();

    image_transport::Publisher it_pub_;
    sensor_msgs::msg::Image msg_;

    std::mutex mutex_;
    std::condition_variable cv_;
    std::vector<uint8_t> pending_;
    bool has_pending_{false};
    int32_t pending_sec_{0};
    uint32_t pending_nsec_{0};
    bool stop_{false};
    std::thread worker_;
  };

  struct Camera
  {
    CameraSpec spec;
    std::unique_ptr<Stream> color;
    std::unique_ptr<Stream> depth;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_pub;
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub;
    sensor_msgs::msg::CameraInfo info;
  };

  Camera & camera(const std::string & name);
  const Camera & camera(const std::string & name) const;

  std::string topic_prefix_;
  int jpeg_quality_;
  int png_level_;
  std::string color_transport_;
  std::string depth_transport_;
  std::string depth_format_;
  std::shared_ptr<rclcpp::Context> context_;
  std::shared_ptr<rclcpp::Node> node_;
  std::unique_ptr<image_transport::ImageTransport> image_transport_;
  std::map<std::string, std::unique_ptr<Camera>> cameras_;
};

}  // namespace rpp_render_publisher

#endif  // RPP_RENDER_PUBLISHER__RENDER_IMAGE_PUBLISHER_HPP_

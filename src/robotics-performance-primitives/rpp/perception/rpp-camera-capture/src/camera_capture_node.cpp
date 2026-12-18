// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <tf2_ros/static_transform_broadcaster.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <librealsense2/rs.hpp>
#include <memory>
#include <mutex>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <set>
#include <string>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <thread>
#include <vector>

#include "rpp_camera_capture/usb_camera_helpers.hpp"
#include "rpp_camera_msgs/msg/shared_memory_frame.hpp"
#include "rpp_camera_msgs/msg/shared_memory_region.hpp"
#include "rpp_camera_shm/shared_memory_region.hpp"

namespace rpp_camera_capture {

using rpp_camera_shm::SharedMemoryRegion;
using namespace std::chrono_literals;

constexpr const char * kDefaultSocketDir = "/run/rpp/camera_shm";
constexpr int kDefaultShmSlots = 16;
constexpr int kMinShmSlots = 2;
constexpr int kMaxShmSlots = 256;
constexpr int kDefaultFrameTimeoutMs = 10000;
constexpr int kMinFrameTimeoutMs = 1000;
constexpr int kMaxFrameTimeoutMs = 60000;
constexpr int kDefaultReconnectAttempts = 3;
constexpr int kMaxReconnectAttempts = 10;
constexpr int kPollIntervalMs = 250;
constexpr int kReconnectSleepTicks = 20;

struct UsbStream {
  std::unique_ptr<SharedMemoryRegion> region;
  rclcpp::Publisher<rpp_camera_msgs::msg::SharedMemoryRegion>::SharedPtr
      descriptor;
  rclcpp::Publisher<rpp_camera_msgs::msg::SharedMemoryFrame>::SharedPtr frames;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr images;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info;
  sensor_msgs::msg::CameraInfo calibration;
  std::string base;
  std::string encoding;
  uint32_t sequence = 0;
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t stride = 0;
  bool depth = false;
};

struct UsbCamera {
  explicit UsbCamera(rs2::context & context) : pipeline(context) {}
  std::string name;
  std::string serial;
  std::string model;
  std::string prefix;
  std::string frame_prefix;
  UsbProfile color_profile{};
  UsbProfile depth_profile{};
  bool enable_depth = true;
  bool started = false;
  rs2::pipeline pipeline;
  rs2::align align{RS2_STREAM_COLOR};
  UsbStream color;
  UsbStream depth;
  std::thread worker;
  double depth_scale = 0.001;
  double clock_offset_ms = 0.0;
  double last_hardware_ms = -1.0;
};

class UsbCameraNode final : public rclcpp::Node {
 public:
  UsbCameraNode() : Node("camera_capture"), broadcaster_(this) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    const auto backend =
        declare_parameter<std::string>("capture_backend", "usb", descriptor);
    if (backend != "usb") {
      throw std::invalid_argument(
          "rpp_camera_capture supports only capture_backend:=usb; "
          "for other camera transports use an external republisher");
    }
    const auto names = declare_parameter<std::vector<std::string>>(
        "camera_names", std::vector<std::string>{});
    if (names.empty()) {
      throw std::invalid_argument(
          "camera_names and per-camera serials are required");
    }
    socket_dir_ =
        declare_parameter<std::string>("socket_dir", kDefaultSocketDir);
    slots_ = declare_parameter<int>("shm_slots", kDefaultShmSlots);
    timeout_ms_ =
        declare_parameter<int>("frame_timeout_ms", kDefaultFrameTimeoutMs);
    retries_ =
        declare_parameter<int>("reconnect_attempts", kDefaultReconnectAttempts);
    publish_images_ = declare_parameter<bool>("publish_image_raw", true);
    if (slots_ < kMinShmSlots || slots_ > kMaxShmSlots ||
        timeout_ms_ < kMinFrameTimeoutMs || timeout_ms_ > kMaxFrameTimeoutMs ||
        retries_ < 0 || retries_ > kMaxReconnectAttempts ||
        !std::filesystem::path(socket_dir_).is_absolute()) {
      throw std::invalid_argument(
          "Invalid USB capture ring, timeout, retries or socket directory");
    }
    std::filesystem::create_directories(socket_dir_);
    std::set<std::string> roles;
    std::set<std::string> serials;
    for (const auto & name : names) {
      if (!std::regex_match(name, std::regex("[a-z][a-z0-9_]*")) ||
          !roles.insert(name).second) {
        throw std::invalid_argument("Invalid or duplicate camera role: " +
                                    name);
      }
      auto camera = std::make_unique<UsbCamera>(context_);
      camera->name = name;
      const auto param = "cameras." + name + ".";
      camera->serial = declare_parameter<std::string>(param + "serial", "");
      camera->model = declare_parameter<std::string>(
          param + "model", name == "wrist" ? "D405" : "D455");
      if (!std::regex_match(camera->serial, std::regex("[0-9]+")) ||
          !serials.insert(camera->serial).second) {
        throw std::invalid_argument(
            name + ": an explicit, unique SDK serial is required");
      }
      if (camera->model != "D455" && camera->model != "D405") {
        throw std::invalid_argument(name + ": expected model D455 or D405");
      }
      const bool wrist = name == "wrist";
      if (wrist != (camera->model == "D405")) {
        throw std::invalid_argument(
            "D405 must use the wrist role; exterior cameras must be D455");
      }
      camera->prefix = wrist ? "/d405/d405" : "/" + name;
      camera->frame_prefix = wrist ? "d405" : name;
      camera->color_profile = parse_usb_profile(declare_parameter<std::string>(
          param + "color_profile", wrist ? "424x240x30" : "1280x720x15"));
      camera->enable_depth =
          declare_parameter<bool>(param + "enable_depth", !wrist);
      camera->depth_profile = parse_usb_profile(declare_parameter<std::string>(
          param + "depth_profile", wrist ? "424x240x30" : "1280x720x15"));
      cameras_.push_back(std::move(camera));
    }
  }

  ~UsbCameraNode() override {
    stopping_ = true;
    for (auto & camera : cameras_) {
      if (camera->worker.joinable()) {
        camera->worker.join();
      }
      stop_camera(*camera);
    }
  }

  void start() {
    // Start sequentially, with first-frame readiness before opening the next
    // device.
    for (auto & camera : cameras_) {
      try {
        start_camera(*camera);
      } catch (const std::exception & error) {
        throw std::runtime_error(camera->name + " (SDK serial " +
                                 camera->serial + "): " + error.what());
      }
      camera->worker =
          std::thread([this, ptr = camera.get()] { capture(*ptr); });
    }
  }

  bool failed() const { return failed_; }

 private:
  void stop_camera(UsbCamera & camera) {
    if (camera.started) {
      try {
        camera.pipeline.stop();
      } catch (const rs2::error & error) {
        RCLCPP_ERROR(get_logger(), "%s: stop failed: %s", camera.name.c_str(),
                     error.what());
      }
      camera.started = false;
    }
  }

  sensor_msgs::msg::CameraInfo camera_info(
      const rs2::video_stream_profile & profile, const std::string & frame_id) {
    const auto intrinsics = profile.get_intrinsics();
    sensor_msgs::msg::CameraInfo info;
    info.header.frame_id = frame_id;
    info.width = intrinsics.width;
    info.height = intrinsics.height;
    if (intrinsics.model == RS2_DISTORTION_KANNALA_BRANDT4) {
      info.distortion_model = "equidistant";
      info.d.assign(intrinsics.coeffs, intrinsics.coeffs + 4);
    } else if (intrinsics.model == RS2_DISTORTION_NONE ||
               intrinsics.model == RS2_DISTORTION_BROWN_CONRADY ||
               intrinsics.model == RS2_DISTORTION_INVERSE_BROWN_CONRADY ||
               intrinsics.model == RS2_DISTORTION_MODIFIED_BROWN_CONRADY) {
      // Match realsense2_camera's CameraInfo convention for the Brown family.
      info.distortion_model = "plumb_bob";
      info.d.assign(5, 0.0);
      if (intrinsics.model != RS2_DISTORTION_NONE) {
        info.d.assign(intrinsics.coeffs, intrinsics.coeffs + 5);
      }
    } else {
      throw std::runtime_error(
          "Unsupported color distortion model for CameraInfo: " +
          std::string(rs2_distortion_to_string(intrinsics.model)));
    }
    info.k = {intrinsics.fx,
              0,
              intrinsics.ppx,
              0,
              intrinsics.fy,
              intrinsics.ppy,
              0,
              0,
              1};
    info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    info.p = {intrinsics.fx,
              0,
              intrinsics.ppx,
              0,
              0,
              intrinsics.fy,
              intrinsics.ppy,
              0,
              0,
              0,
              1,
              0};
    return info;
  }

  void configure_stream(UsbStream & stream, const UsbCamera & camera,
                        const sensor_msgs::msg::CameraInfo & info, bool depth) {
    stream.depth = depth;
    stream.base =
        camera.prefix + (depth ? "/aligned_depth_to_color" : "/color");
    stream.encoding = depth ? "16UC1" : "bgra8";
    stream.width = info.width;
    stream.height = info.height;
    stream.stride = info.width * (depth ? 2 : 4);
    stream.calibration = info;
    stream.sequence = 0;
    if (!stream.descriptor) {
      stream.descriptor =
          create_publisher<rpp_camera_msgs::msg::SharedMemoryRegion>(
              stream.base + "/shm/region",
              rclcpp::QoS(1).reliable().transient_local());
      stream.frames = create_publisher<rpp_camera_msgs::msg::SharedMemoryFrame>(
          stream.base + "/shm/frame", rclcpp::QoS(2).best_effort());
      stream.info = create_publisher<sensor_msgs::msg::CameraInfo>(
          stream.base + "/camera_info", rclcpp::SensorDataQoS());
      if (publish_images_) {
        stream.images = create_publisher<sensor_msgs::msg::Image>(
            stream.base + "/image_raw", rclcpp::SensorDataQoS());
      }
    }
    // New identity prevents delayed notifications from referring to a
    // replacement ring.
    const auto generation =
        std::chrono::steady_clock::now().time_since_epoch().count();
    SharedMemoryRegion::Config config;
    config.region_id = stream.base + "/" + std::to_string(generation);
    config.socket_dir = socket_dir_;
    config.n_slots = slots_;
    config.slot_size = stream.stride * stream.height;
    auto region = std::make_unique<SharedMemoryRegion>(config, get_logger());
    if (!region->allocate() ||
        std::filesystem::path(region->socket_path()).parent_path() !=
            socket_dir_) {
      throw std::runtime_error("Cannot allocate shared memory in " +
                               socket_dir_);
    }
    stream.region = std::move(region);
    rpp_camera_msgs::msg::SharedMemoryRegion descriptor;
    descriptor.header = info.header;
    descriptor.header.stamp = now();
    descriptor.region_id = stream.region->region_id();
    descriptor.n_slots = stream.region->n_slots();
    descriptor.slot_size = stream.region->slot_size();
    descriptor.width = stream.width;
    descriptor.height = stream.height;
    descriptor.stride = stream.stride;
    descriptor.pixel_format = depth ? "mono16" : "bgra8";
    descriptor.stream_type = depth ? 1 : 0;
    descriptor.socket_path = stream.region->socket_path();
    stream.descriptor->publish(descriptor);
  }

  void publish_transform(const UsbCamera & camera,
                         const rs2::pipeline_profile & profile) {
    tf2::Quaternion optical;
    optical.setRPY(-M_PI / 2, 0, -M_PI / 2);
    tf2::Quaternion rotation = optical;
    tf2::Vector3 translation(0, 0, 0);
    if (camera.enable_depth) {
      const auto extrinsics =
          profile.get_stream(RS2_STREAM_COLOR)
              .get_extrinsics_to(profile.get_stream(RS2_STREAM_DEPTH));
      const auto & r = extrinsics.rotation;
      tf2::Quaternion color_to_depth;
      tf2::Matrix3x3(r[0], r[3], r[6], r[1], r[4], r[7], r[2], r[5], r[8])
          .getRotation(color_to_depth);
      rotation = optical * color_to_depth;
      translation =
          tf2::quatRotate(optical, tf2::Vector3(extrinsics.translation[0],
                                                extrinsics.translation[1],
                                                extrinsics.translation[2]));
    }
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = now();
    transform.header.frame_id = camera.frame_prefix + "_link";
    transform.child_frame_id = camera.frame_prefix + "_color_optical_frame";
    transform.transform.translation.x = translation.x();
    transform.transform.translation.y = translation.y();
    transform.transform.translation.z = translation.z();
    transform.transform.rotation.x = rotation.x();
    transform.transform.rotation.y = rotation.y();
    transform.transform.rotation.z = rotation.z();
    transform.transform.rotation.w = rotation.w();
    std::lock_guard<std::mutex> lock(tf_mutex_);
    broadcaster_.sendTransform(transform);
  }

  void start_camera(UsbCamera & camera) {
    rs2::config config;
    config.enable_device(camera.serial);
    const auto & color = camera.color_profile;
    config.enable_stream(RS2_STREAM_COLOR, color.width, color.height,
                         RS2_FORMAT_BGRA8, color.fps);
    if (camera.enable_depth) {
      const auto & depth = camera.depth_profile;
      config.enable_stream(RS2_STREAM_DEPTH, depth.width, depth.height,
                           RS2_FORMAT_Z16, depth.fps);
    }
    // Resolve before start to reject wrong devices and unsupported profiles,
    // without fallback.
    const auto resolved = config.resolve(camera.pipeline);
    const auto device = resolved.get_device();
    const std::string model = device.get_info(RS2_CAMERA_INFO_NAME);
    if (model.find(camera.model) == std::string::npos) {
      throw std::runtime_error(camera.name + ": serial " + camera.serial +
                               " is " + model);
    }
    const auto profile = camera.pipeline.start(config);
    camera.started = true;
    if (camera.enable_depth) {
      camera.depth_scale =
          profile.get_device().first<rs2::depth_sensor>().get_depth_scale();
    }
    const auto info = camera_info(
        profile.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>(),
        camera.frame_prefix + "_color_optical_frame");
    configure_stream(camera.color, camera, info, false);
    if (camera.enable_depth) {
      configure_stream(camera.depth, camera, info, true);
    }
    camera.last_hardware_ms = -1.0;
    publish_transform(camera, profile);
    const auto frames = camera.pipeline.wait_for_frames(timeout_ms_);
    publish_frames(camera, frames);
    RCLCPP_INFO(get_logger(),
                "%s: %s serial=%s ready at %dx%dx%d; topic prefix=%s",
                camera.name.c_str(), model.c_str(), camera.serial.c_str(),
                color.width, color.height, color.fps, camera.prefix.c_str());
  }

  void publish_stream(UsbStream & stream, const rs2::video_frame & frame,
                      const rclcpp::Time & stamp,
                      const rclcpp::Time & hardware_stamp, double depth_scale,
                      float conversion_ms) {
    if (frame.get_width() != static_cast<int>(stream.width) ||
        frame.get_height() != static_cast<int>(stream.height) ||
        frame.get_bytes_per_pixel() != (stream.depth ? 2 : 4)) {
      throw std::runtime_error(stream.base + ": unexpected frame layout");
    }
    const auto slot = stream.region->next_write_slot();
    auto * destination = stream.region->slot_ptr(slot);
    const auto copy_start = std::chrono::steady_clock::now();
    copy_usb_rows(destination, frame.get_data(), stream.stride, stream.height,
                  frame.get_stride_in_bytes(), frame.get_data_size());
    if (stream.depth) {
      depth_to_millimetres(static_cast<uint16_t *>(destination),
                           static_cast<size_t>(stream.width) * stream.height,
                           depth_scale);
    }
    stream.region->commit_write();
    rpp_camera_msgs::msg::SharedMemoryFrame notification;
    notification.header.frame_id = stream.calibration.header.frame_id;
    notification.header.stamp = stamp;
    notification.hw_stamp = hardware_stamp;
    notification.region_id = stream.region->region_id();
    notification.slot_index = slot;
    notification.frame_seq = stream.sequence++;
    notification.convert_ms =
        conversion_ms + std::chrono::duration<float, std::milli>(
                            std::chrono::steady_clock::now() - copy_start)
                            .count();
    if (frame.supports_frame_metadata(RS2_FRAME_METADATA_ACTUAL_EXPOSURE)) {
      notification.exposure_us =
          frame.get_frame_metadata(RS2_FRAME_METADATA_ACTUAL_EXPOSURE);
    }
    if (frame.supports_frame_metadata(RS2_FRAME_METADATA_GAIN_LEVEL)) {
      notification.gain =
          frame.get_frame_metadata(RS2_FRAME_METADATA_GAIN_LEVEL);
    }
    stream.frames->publish(notification);
    stream.calibration.header = notification.header;
    stream.info->publish(stream.calibration);
    if (stream.images && stream.images->get_subscription_count() > 0) {
      sensor_msgs::msg::Image image;
      image.header = notification.header;
      image.width = stream.width;
      image.height = stream.height;
      image.encoding = stream.encoding;
      image.step = stream.stride;
      image.is_bigendian = false;
      const auto * bytes = static_cast<const uint8_t *>(destination);
      image.data.assign(bytes, bytes + stream.region->slot_size());
      stream.images->publish(std::move(image));
    }
  }

  void publish_frames(UsbCamera & camera, const rs2::frameset & input) {
    const auto begin = std::chrono::steady_clock::now();
    const auto frames = camera.enable_depth
                            ? camera.align.process(input).as<rs2::frameset>()
                            : input;
    const auto color = frames.get_color_frame();
    if (!color || (camera.enable_depth && !frames.get_depth_frame())) {
      throw std::runtime_error(camera.name + ": incomplete RGB-D frameset");
    }
    const auto stamp = now();
    const double hardware_ms = color.get_timestamp();
    if (camera.last_hardware_ms < 0.0 ||
        hardware_ms < camera.last_hardware_ms) {
      camera.clock_offset_ms = stamp.seconds() * 1000.0 - hardware_ms;
    }
    camera.last_hardware_ms = hardware_ms;
    const rclcpp::Time hardware_stamp(
        static_cast<int64_t>((hardware_ms + camera.clock_offset_ms) * 1e6),
        get_clock()->get_clock_type());
    const float align_ms = std::chrono::duration<float, std::milli>(
                               std::chrono::steady_clock::now() - begin)
                               .count();
    publish_stream(camera.color, color, stamp, hardware_stamp,
                   camera.depth_scale, align_ms);
    if (camera.enable_depth) {
      publish_stream(camera.depth, frames.get_depth_frame(), stamp,
                     hardware_stamp, camera.depth_scale, align_ms);
    }
  }

  void capture(UsbCamera & camera) {
    int failures = 0;
    while (!stopping_ && rclcpp::ok()) {
      try {
        if (!camera.started) {
          start_camera(camera);
        }
        rs2::frameset frames;
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::milliseconds(timeout_ms_);
        while (!camera.pipeline.try_wait_for_frames(&frames, kPollIntervalMs)) {
          if (stopping_ || !rclcpp::ok()) {
            return;
          }
          if (std::chrono::steady_clock::now() >= deadline) {
            throw std::runtime_error("Frame readiness timeout");
          }
        }
        publish_frames(camera, frames);
        failures = 0;
      } catch (const std::exception & error) {
        RCLCPP_ERROR(get_logger(), "%s: capture failed: %s (reconnect %d/%d)",
                     camera.name.c_str(), error.what(), failures + 1, retries_);
        stop_camera(camera);
        if (++failures > retries_) {
          failed_ = true;
          rclcpp::shutdown();
          return;
        }
        for (int tick = 0;
             tick < kReconnectSleepTicks && !stopping_ && rclcpp::ok();
             ++tick) {
          std::this_thread::sleep_for(100ms);
        }
      }
    }
  }

  rs2::context context_;
  tf2_ros::StaticTransformBroadcaster broadcaster_;
  std::mutex tf_mutex_;
  std::vector<std::unique_ptr<UsbCamera>> cameras_;
  std::atomic<bool> stopping_{false};
  std::atomic<bool> failed_{false};
  std::string socket_dir_;
  int slots_;
  int timeout_ms_;
  int retries_;
  bool publish_images_;
};

}  // namespace rpp_camera_capture

int main(int argc, char ** argv) {
  if (argc == 2 && std::string(argv[1]) == "--list-devices") {
    try {
      rs2::context context;
      for (const auto & device : context.query_devices()) {
        std::cout << device.get_info(RS2_CAMERA_INFO_NAME) << " serial="
                  << device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
        if (device.supports(RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR)) {
          std::cout << " USB="
                    << device.get_info(RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR);
        }
        std::cout << '\n';
      }
      return 0;
    } catch (const rs2::error & error) {
      std::cerr << "USB device enumeration failed: " << error.what() << '\n';
      return 1;
    }
  }
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<rpp_camera_capture::UsbCameraNode>();
    node->start();
    rclcpp::spin(node);
    result = node->failed() ? 1 : 0;
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("camera_capture"), "%s", error.what());
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}

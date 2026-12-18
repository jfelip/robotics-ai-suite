// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_ROS__VISION_INFER_NODE_H_
#define SEMANTIC_VISION_ROS__VISION_INFER_NODE_H_

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <image_transport/image_transport.hpp>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <semantic_vision_msgs/msg/vision_instance_array.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <string>
#include <vector>

#include "semantic_vision_core/class_manifest.h"
#include "semantic_vision_core/mask_eroder.h"
#include "semantic_vision_core/model_identity.h"
#include "semantic_vision_core/passthrough_temporal_fusion.h"
#include "semantic_vision_core/pipeline_config.h"
#include "semantic_vision_core/status.h"
#include "semantic_vision_core/yolo26_pipeline.h"
#include "semantic_vision_ros/vision_instance_converter.h"

namespace semantic_vision
{

class VisionInferNode final : public rclcpp::Node
{
public:
  static Status create(
    const rclcpp::NodeOptions & options, std::shared_ptr<VisionInferNode> & output);

  std::size_t published_frame_count() const;
  std::size_t failed_frame_count() const;

private:
  enum class SchedulingPolicy
  {
    kFreshRoundRobin = 0,
    kCaptureCohort = 1,
  };

  struct InferenceScheduleMetadata
  {
    std::uint64_t inference_run_id = 0U;
    std::uint32_t fresh_slot_count = 1U;
    std::uint32_t stale_slot_count = 0U;
    float capture_span_ms = 0.0F;
    std::uint32_t minimum_inference_interval_ms = 0U;
    SchedulingPolicy policy = SchedulingPolicy::kFreshRoundRobin;
    std::uint64_t capture_cohort_id = 0U;
    std::uint32_t capture_cohort_size = 0U;
    std::uint32_t capture_cohort_index = 0U;
    float capture_cohort_span_ms = 0.0F;
  };

  struct BufferedFrame
  {
    sensor_msgs::msg::Image::ConstSharedPtr message;
    std::chrono::steady_clock::time_point received_time;
    std::int64_t timestamp_ns = 0;
    std::uint64_t sequence = 0U;
  };

  struct StreamState
  {
    std::string input_topic;
    std::string output_topic;
    std::string selected_image_topic;
    VisionInstanceConverterConfig converter_config;
    std::unique_ptr<PassthroughTemporalFusion> fusion;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription;
    // Compressed input: the decoded image subscription of the transport.
    image_transport::Subscriber image_subscriber;
    rclcpp::Publisher<semantic_vision_msgs::msg::VisionInstanceArray>::SharedPtr publisher;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr selected_image_publisher;
    std::mutex buffer_mutex;
    sensor_msgs::msg::Image::ConstSharedPtr latest_message;
    std::deque<BufferedFrame> cohort_buffer;
    std::chrono::steady_clock::time_point latest_received_time;
    std::chrono::steady_clock::time_point last_submission_time;
    bool has_submission_time = false;
    std::uint64_t latest_sequence = 0U;
    std::uint64_t processed_sequence = 0U;
    std::int64_t last_received_timestamp_ns = -1;
    std::size_t estimated_source_frames_skipped = 0U;
    std::size_t overwritten_frame_count = 0U;
    std::size_t published_frame_count = 0U;
    std::size_t failed_frame_count = 0U;
    std::size_t received_frame_count = 0U;
  };

  struct AsyncFrameState
  {
    bool active = false;
    std::size_t stream_index = 0U;
    sensor_msgs::msg::Image::ConstSharedPtr message;
    std::chrono::steady_clock::time_point received_time;
    InferenceScheduleMetadata schedule;
  };

  struct ActiveCohort
  {
    bool active = false;
    std::uint64_t id = 0U;
    std::size_t next_member = 0U;
    std::vector<BufferedFrame> members;
    float capture_span_ms = 0.0F;
    std::uint32_t minimum_inference_interval_ms = 0U;
  };

  struct StreamSpec
  {
    std::string stream_id;
    std::string input_topic;
    std::string output_topic;
    std::string selected_image_topic;
  };

  explicit VisionInferNode(const rclcpp::NodeOptions & options);

  Status initialize();
  Status declare_and_validate_runtime_parameters(int & scheduler_period_ms);
  Status resolve_stream_specs(std::vector<StreamSpec> & specs);
  Status setup_streams(const std::vector<StreamSpec> & specs);
  void attach_stream_subscription(
    std::size_t index, const rclcpp::SubscriptionOptions & input_options);
  rcl_interfaces::msg::SetParametersResult on_set_parameters(
    const std::vector<rclcpp::Parameter> & parameters);
  void log_startup_summary(const PipelineConfig & pipeline_config) const;
  Status build_pipeline(
    const std::string & model_size, const std::string & precision, const std::string & device,
    int resolution, std::unique_ptr<Yolo26Pipeline> & pipeline, ModelIdentity & identity,
    PipelineConfig & config) const;
  Status timestamp_ns(const builtin_interfaces::msg::Time & stamp, std::int64_t & output) const;
  void receive_image(
    std::size_t stream_index, const sensor_msgs::msg::Image::ConstSharedPtr & message);
  void process_next_image();
  void process_next_async_image();
  void process_next_cohort();
  void complete_ready_async_frames();
  void drain_async_frames();
  void process_next_batch();
  void apply_requested_runtime_settings();
  bool stream_rate_eligible(
    const StreamState & stream, const std::chrono::steady_clock::time_point & now) const;
  void record_submission(StreamState & stream, const std::chrono::steady_clock::time_point & now);
  void process_image(
    std::size_t stream_index, const sensor_msgs::msg::Image::ConstSharedPtr & message,
    const std::chrono::steady_clock::time_point & received_time,
    InferenceScheduleMetadata schedule);
  bool try_start_capture_cohort(const std::chrono::steady_clock::time_point & now);
  void process_inference(
    std::size_t stream_index, const sensor_msgs::msg::Image::ConstSharedPtr & message,
    const std::chrono::steady_clock::time_point & received_time, InferenceResult & inference,
    const InferenceScheduleMetadata & schedule);
  void record_failure(std::size_t stream_index, const Status & status);

  std::unique_ptr<Yolo26Pipeline> pipeline_;
  VisionInstanceConverter converter_;
  MaskEroder mask_eroder_;
  VisionInstanceConverterConfig converter_defaults_;
  ClassManifest class_manifest_;
  PipelineConfig pipeline_defaults_;
  std::string active_model_size_;
  std::string active_precision_;
  std::string active_device_;
  std::string rgb_encoding_;
  std::string image_transport_;
  int active_imgsz_ = 640;
  std::uint64_t profile_generation_ = 1U;
  std::atomic<bool> processing_enabled_{true};
  std::atomic<int> mask_erosion_pixels_{0};
  std::atomic<int> requested_minimum_inference_interval_ms_{0};
  int active_minimum_inference_interval_ms_ = 0;
  std::atomic<int> requested_scheduling_policy_{
    static_cast<int>(SchedulingPolicy::kFreshRoundRobin)};
  SchedulingPolicy active_scheduling_policy_ = SchedulingPolicy::kFreshRoundRobin;
  std::atomic<double> requested_cohort_max_capture_span_ms_{50.0};
  double active_cohort_max_capture_span_ms_ = 50.0;
  std::atomic<int> requested_cohort_wait_timeout_ms_{1000};
  int active_cohort_wait_timeout_ms_ = 1000;
  ActiveCohort active_cohort_;
  std::chrono::steady_clock::time_point cohort_wait_start_;
  bool cohort_wait_started_ = false;
  std::uint64_t capture_cohort_count_ = 0U;
  std::uint64_t cohort_timeout_count_ = 0U;
  std::string inference_mode_;
  std::string temporal_policy_identity_;
  std::vector<std::unique_ptr<StreamState>> streams_;
  // Per-stream rpp_camera_shm::ShmFrameSubscriber (type-erased to keep the
  // header free of SHM includes); one entry per input stream in shm mode.
  // In image mode each stream's sensor_msgs::Image subscription is held in
  // StreamState::subscription instead.
  std::vector<std::shared_ptr<void>> shm_subscribers_;
  rclcpp::TimerBase::SharedPtr scheduler_timer_;
  rclcpp::CallbackGroup::SharedPtr input_callback_group_;
  rclcpp::CallbackGroup::SharedPtr inference_callback_group_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
  std::size_t next_stream_index_ = 0U;
  std::size_t next_batch_group_ = 0U;
  std::size_t inference_request_count_ = 1U;
  std::vector<AsyncFrameState> async_frames_;
  std::deque<std::size_t> async_submission_order_;
  int model_batch_size_ = 1;
  std::string batch_freshness_policy_;
  std::uint64_t inference_run_count_ = 0U;
  std::uint64_t batch_inference_count_ = 0U;
  std::uint64_t batch_partial_wait_cycle_count_ = 0U;
  std::uint64_t stale_slot_inference_count_ = 0U;
  double expected_frame_period_ms_ = 1000.0 / 30.0;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_ROS__VISION_INFER_NODE_H_

// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_ros/vision_infer_node.h"

#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cv_bridge/cv_bridge.hpp>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <set>
#include <string>
#include <vector>

#include "semantic_vision_core/inference_scheduler.h"
#include "semantic_vision_core/inference_types.h"
#include "semantic_vision_core/model_catalog.h"
#include "semantic_vision_core/pipeline_config.h"
#include "semantic_vision_core/temporal_types.h"
#include "semantic_vision_ros/shm_image_conversions.hpp"

namespace semantic_vision
{
namespace
{

std::string default_models_dir()
{
  const char * value = std::getenv("SEMANTIC_VISION_MODELS_DIR");
  return value == nullptr ? std::string() : std::string(value);
}

std::string default_class_manifest_path()
{
  const char * value = std::getenv("SEMANTIC_VISION_CLASS_MANIFEST");
  return value == nullptr ? std::string() : std::string(value);
}

std::string default_openvino_cache_dir()
{
  const char * value = std::getenv("SEMANTIC_VISION_OPENVINO_CACHE_DIR");
  return value == nullptr ? std::string() : std::string(value);
}

float process_max_rss_mb()
{
  struct rusage usage
  {
  };
  if (getrusage(RUSAGE_SELF, &usage) != 0 || usage.ru_maxrss < 0) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  return static_cast<float>(usage.ru_maxrss) / 1024.0F;
}

float process_current_rss_mb()
{
  std::ifstream stream("/proc/self/statm");
  long total_pages = 0L;
  long resident_pages = 0L;
  if (!(stream >> total_pages >> resident_pages) || resident_pages < 0L) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  const long page_size = sysconf(_SC_PAGESIZE);
  if (page_size <= 0L) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  return static_cast<float>(
    static_cast<double>(resident_pages) * static_cast<double>(page_size) / (1024.0 * 1024.0));
}

double process_cpu_time_s()
{
  struct rusage usage
  {
  };
  if (getrusage(RUSAGE_SELF, &usage) != 0) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return static_cast<double>(usage.ru_utime.tv_sec) +
         static_cast<double>(usage.ru_utime.tv_usec) / 1000000.0 +
         static_cast<double>(usage.ru_stime.tv_sec) +
         static_cast<double>(usage.ru_stime.tv_usec) / 1000000.0;
}

}  // namespace

VisionInferNode::VisionInferNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("semantic_vision_infer", options)
{
}

Status VisionInferNode::create(
  const rclcpp::NodeOptions & options, std::shared_ptr<VisionInferNode> & output)
{
  try {
    std::shared_ptr<VisionInferNode> node(new VisionInferNode(options));
    const Status status = node->initialize();
    if (!status.is_ok()) {
      return status;
    }
    output = node;
    return Status::ok();
  } catch (const std::exception & exception) {
    return Status::error(
      StatusCode::kInternalError,
      "cannot create semantic vision infer node: " + std::string(exception.what()));
  }
}

Status VisionInferNode::build_pipeline(
  const std::string & model_size, const std::string & precision, const std::string & device,
  int resolution, std::unique_ptr<Yolo26Pipeline> & pipeline, ModelIdentity & identity,
  PipelineConfig & config) const
{
  if (device != "CPU" && device != "GPU" && device != "NPU") {
    return Status::error(StatusCode::kInvalidArgument, "runtime device must be CPU, GPU, or NPU");
  }
  const ModelCatalog catalog(pipeline_defaults_.models_dir);
  Status status =
    catalog.identify(model_size, precision, model_batch_size_, resolution, resolution, identity);
  if (!status.is_ok()) {
    return status;
  }
  status = catalog.make_pipeline_config(identity, device, OutputMode::kInstances, config);
  if (!status.is_ok()) {
    return status;
  }
  config.confidence_threshold = pipeline_defaults_.confidence_threshold;
  config.openvino_cache_dir = pipeline_defaults_.openvino_cache_dir;
  config.mask_threshold = pipeline_defaults_.mask_threshold;
  config.class_count = pipeline_defaults_.class_count;
  config.enabled_classes = pipeline_defaults_.enabled_classes;
  config.request_count = inference_request_count_;
  config.allow_cpu_fallback = pipeline_defaults_.allow_cpu_fallback;
  status = Yolo26Pipeline::create(config, pipeline);
  if (status.is_ok()) {
    config.device = pipeline->selected_device();
  }
  return status;
}

Status VisionInferNode::declare_and_validate_runtime_parameters(int & scheduler_period_ms)
{
  constexpr int kMaxInferenceIntervalMs = 4000;
  constexpr double kMaxCohortCaptureSpanMs = 500.0;
  constexpr int kMinCohortWaitTimeoutMs = 1;
  constexpr int kMaxCohortWaitTimeoutMs = 15000;
  constexpr double kDefaultFramePeriodMs = 1000.0 / 30.0;

  // rgb_encoding and rgb_reliable are declared for launch/config compatibility;
  // inputs are normalized to RGB8 and SHM QoS is fixed by the producer.
  declare_parameter<std::string>("rgb_encoding", sensor_msgs::image_encodings::RGB8);
  rgb_encoding_ = sensor_msgs::image_encodings::RGB8;
  declare_parameter<bool>("rgb_reliable", false);

  image_transport_ = declare_parameter<std::string>("image_transport", "shm");
  if (
    image_transport_ != "shm" && image_transport_ != "image" && image_transport_ != "compressed") {
    return Status::error(
      StatusCode::kInvalidArgument, "image_transport must be shm, image or compressed");
  }

  pipeline_defaults_.models_dir =
    declare_parameter<std::string>("models_dir", default_models_dir());
  pipeline_defaults_.openvino_cache_dir =
    declare_parameter<std::string>("openvino_cache_dir", default_openvino_cache_dir());
  active_model_size_ = declare_parameter<std::string>("model_size", "n");
  active_precision_ =
    declare_parameter<std::string>("precision", pipeline_defaults_.model_precision);
  active_device_ = declare_parameter<std::string>("device", pipeline_defaults_.device);
  pipeline_defaults_.allow_cpu_fallback = declare_parameter<bool>("allow_cpu_fallback", false);
  inference_mode_ = declare_parameter<std::string>("inference_mode", "sequential");
  model_batch_size_ = declare_parameter<int>("batch_size", 1);

  const int configured_request_count = declare_parameter<int>("inference_request_count", 1);
  if (configured_request_count != 1 && configured_request_count != 2) {
    return Status::error(
      StatusCode::kInvalidArgument, "inference_request_count must be one or two");
  }
  if (inference_mode_ == "batch" && configured_request_count != 1) {
    return Status::error(
      StatusCode::kInvalidArgument, "batch mode requires inference_request_count=1");
  }
  inference_request_count_ = static_cast<std::size_t>(configured_request_count);

  const std::string configured_batch_freshness_policy =
    declare_parameter<std::string>("batch_freshness_policy", "wait_for_all_fresh");
  if (
    (inference_mode_ == "sequential" && model_batch_size_ != 1) ||
    (inference_mode_ == "batch" && model_batch_size_ != 2 && model_batch_size_ != 4) ||
    (inference_mode_ != "sequential" && inference_mode_ != "batch")) {
    return Status::error(
      StatusCode::kInvalidArgument,
      "inference_mode and batch_size must be sequential/1, batch/2 or batch/4");
  }
  if (configured_batch_freshness_policy != "wait_for_all_fresh") {
    return Status::error(
      StatusCode::kInvalidArgument, "batch_freshness_policy must be wait_for_all_fresh");
  }
  batch_freshness_policy_ =
    inference_mode_ == "batch" ? configured_batch_freshness_policy : "not_applicable";

  scheduler_period_ms = declare_parameter<int>("scheduler_period_ms", 1);
  if (scheduler_period_ms <= 0) {
    return Status::error(StatusCode::kInvalidArgument, "scheduler_period_ms must be positive");
  }
  expected_frame_period_ms_ =
    declare_parameter<double>("expected_frame_period_ms", kDefaultFramePeriodMs);
  if (!std::isfinite(expected_frame_period_ms_) || expected_frame_period_ms_ <= 0.0) {
    return Status::error(
      StatusCode::kInvalidArgument, "expected_frame_period_ms must be finite and positive");
  }

  pipeline_defaults_.input_width = declare_parameter<int>("imgsz", pipeline_defaults_.input_width);
  pipeline_defaults_.input_height = pipeline_defaults_.input_width;
  active_imgsz_ = pipeline_defaults_.input_width;
  pipeline_defaults_.confidence_threshold = static_cast<float>(declare_parameter<double>(
    "confidence_threshold", static_cast<double>(pipeline_defaults_.confidence_threshold)));
  pipeline_defaults_.mask_threshold = static_cast<float>(declare_parameter<double>(
    "mask_threshold", static_cast<double>(pipeline_defaults_.mask_threshold)));

  const int minimum_inference_interval_ms =
    declare_parameter<int>("minimum_inference_interval_ms", 0);
  if (
    minimum_inference_interval_ms < 0 || minimum_inference_interval_ms > kMaxInferenceIntervalMs) {
    return Status::error(
      StatusCode::kInvalidArgument, "minimum_inference_interval_ms must be in the range 0 to 4000");
  }
  requested_minimum_inference_interval_ms_.store(minimum_inference_interval_ms);
  active_minimum_inference_interval_ms_ = minimum_inference_interval_ms;

  const std::string scheduling_policy =
    declare_parameter<std::string>("scheduling_policy", "fresh_round_robin");
  if (scheduling_policy != "fresh_round_robin" && scheduling_policy != "capture_cohort") {
    return Status::error(
      StatusCode::kInvalidArgument,
      "scheduling_policy must be fresh_round_robin or capture_cohort");
  }
  if (inference_mode_ == "batch" && scheduling_policy == "capture_cohort") {
    return Status::error(
      StatusCode::kInvalidArgument, "capture_cohort requires sequential batch-one inference");
  }
  active_scheduling_policy_ = scheduling_policy == "capture_cohort"
                                ? SchedulingPolicy::kCaptureCohort
                                : SchedulingPolicy::kFreshRoundRobin;
  requested_scheduling_policy_.store(static_cast<int>(active_scheduling_policy_));

  const double cohort_max_capture_span_ms =
    declare_parameter<double>("cohort_max_capture_span_ms", 50.0);
  if (
    !std::isfinite(cohort_max_capture_span_ms) || cohort_max_capture_span_ms < 0.0 ||
    cohort_max_capture_span_ms > kMaxCohortCaptureSpanMs) {
    return Status::error(
      StatusCode::kInvalidArgument,
      "cohort_max_capture_span_ms must be finite and in the range 0 to 500");
  }
  active_cohort_max_capture_span_ms_ = cohort_max_capture_span_ms;
  requested_cohort_max_capture_span_ms_.store(cohort_max_capture_span_ms);

  const int cohort_wait_timeout_ms = declare_parameter<int>("cohort_wait_timeout_ms", 1000);
  if (
    cohort_wait_timeout_ms < kMinCohortWaitTimeoutMs ||
    cohort_wait_timeout_ms > kMaxCohortWaitTimeoutMs) {
    return Status::error(
      StatusCode::kInvalidArgument, "cohort_wait_timeout_ms must be in the range 1 to 15000");
  }
  active_cohort_wait_timeout_ms_ = cohort_wait_timeout_ms;
  requested_cohort_wait_timeout_ms_.store(cohort_wait_timeout_ms);

  const int mask_erosion_pixels = declare_parameter<int>("mask_erosion_pixels", 0);
  processing_enabled_.store(declare_parameter<bool>("processing_enabled", true));
  if (mask_erosion_pixels < 0 || mask_erosion_pixels > kMaximumMaskErosionPixels) {
    return Status::error(
      StatusCode::kInvalidArgument, "mask_erosion_pixels must be in the range 0 to 10");
  }
  mask_erosion_pixels_.store(mask_erosion_pixels);
  return Status::ok();
}

rcl_interfaces::msg::SetParametersResult VisionInferNode::on_set_parameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  constexpr std::int64_t kMaxInferenceIntervalMs = 4000;
  constexpr double kMaxCohortCaptureSpanMs = 500.0;
  constexpr std::int64_t kMinCohortWaitTimeoutMs = 1;
  constexpr std::int64_t kMaxCohortWaitTimeoutMs = 15000;

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  int requested_pixels = mask_erosion_pixels_.load();
  bool requested_processing_enabled = processing_enabled_.load();
  int requested_interval_ms = requested_minimum_inference_interval_ms_.load();
  int requested_policy = requested_scheduling_policy_.load();
  double requested_capture_span_ms = requested_cohort_max_capture_span_ms_.load();
  int requested_wait_timeout_ms = requested_cohort_wait_timeout_ms_.load();

  for (const rclcpp::Parameter & parameter : parameters) {
    const std::string & name = parameter.get_name();
    if (name == "processing_enabled") {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
        result.successful = false;
        result.reason = "processing_enabled must be a boolean";
        return result;
      }
      requested_processing_enabled = parameter.as_bool();
    } else if (name == "minimum_inference_interval_ms") {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        result.successful = false;
        result.reason = "minimum_inference_interval_ms must be an integer";
        return result;
      }
      const std::int64_t interval_ms = parameter.as_int();
      if (interval_ms < 0 || interval_ms > kMaxInferenceIntervalMs) {
        result.successful = false;
        result.reason = "minimum_inference_interval_ms must be in the range 0 to 4000";
        return result;
      }
      requested_interval_ms = static_cast<int>(interval_ms);
    } else if (name == "scheduling_policy") {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
        result.successful = false;
        result.reason = "scheduling_policy must be a string";
        return result;
      }
      const std::string value = parameter.as_string();
      if (value != "fresh_round_robin" && value != "capture_cohort") {
        result.successful = false;
        result.reason = "scheduling_policy must be fresh_round_robin or capture_cohort";
        return result;
      }
      if (inference_mode_ == "batch" && value == "capture_cohort") {
        result.successful = false;
        result.reason = "capture_cohort requires sequential batch-one inference";
        return result;
      }
      if (!streams_.empty() && streams_.size() != 3U && value == "capture_cohort") {
        result.successful = false;
        result.reason = "capture_cohort requires exactly three configured streams";
        return result;
      }
      requested_policy = value == "capture_cohort"
                           ? static_cast<int>(SchedulingPolicy::kCaptureCohort)
                           : static_cast<int>(SchedulingPolicy::kFreshRoundRobin);
    } else if (name == "cohort_max_capture_span_ms") {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
        result.successful = false;
        result.reason = "cohort_max_capture_span_ms must be a double";
        return result;
      }
      const double value = parameter.as_double();
      if (!std::isfinite(value) || value < 0.0 || value > kMaxCohortCaptureSpanMs) {
        result.successful = false;
        result.reason = "cohort_max_capture_span_ms must be in the range 0 to 500";
        return result;
      }
      requested_capture_span_ms = value;
    } else if (name == "cohort_wait_timeout_ms") {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        result.successful = false;
        result.reason = "cohort_wait_timeout_ms must be an integer";
        return result;
      }
      const std::int64_t value = parameter.as_int();
      if (value < kMinCohortWaitTimeoutMs || value > kMaxCohortWaitTimeoutMs) {
        result.successful = false;
        result.reason = "cohort_wait_timeout_ms must be in the range 1 to 15000";
        return result;
      }
      requested_wait_timeout_ms = static_cast<int>(value);
    } else if (name == "mask_erosion_pixels") {
      if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
        result.successful = false;
        result.reason = "mask_erosion_pixels must be an integer";
        return result;
      }
      const std::int64_t pixels = parameter.as_int();
      if (pixels < 0 || pixels > kMaximumMaskErosionPixels) {
        result.successful = false;
        result.reason = "mask_erosion_pixels must be in the range 0 to 10";
        return result;
      }
      requested_pixels = static_cast<int>(pixels);
    }
  }

  mask_erosion_pixels_.store(requested_pixels);
  requested_minimum_inference_interval_ms_.store(requested_interval_ms);
  requested_scheduling_policy_.store(requested_policy);
  requested_cohort_max_capture_span_ms_.store(requested_capture_span_ms);
  requested_cohort_wait_timeout_ms_.store(requested_wait_timeout_ms);
  const bool changed = requested_processing_enabled != processing_enabled_.load();
  processing_enabled_.store(requested_processing_enabled);
  if (changed) {
    for (const std::unique_ptr<StreamState> & stream : streams_) {
      const std::lock_guard<std::mutex> lock(stream->buffer_mutex);
      stream->latest_message.reset();
      stream->processed_sequence = stream->latest_sequence;
      stream->fusion->reset();
    }
    RCLCPP_INFO(
      get_logger(), "Inference processing %s", requested_processing_enabled ? "enabled" : "paused");
  }
  return result;
}

Status VisionInferNode::resolve_stream_specs(std::vector<StreamSpec> & specs)
{
  const std::string input_topic = declare_parameter<std::string>("input_topic", "");
  const std::string output_topic = declare_parameter<std::string>("output_topic", "");
  const std::vector<std::string> configured_stream_ids =
    declare_parameter<std::vector<std::string>>("stream_ids", std::vector<std::string>());
  const std::vector<std::string> configured_input_topics =
    declare_parameter<std::vector<std::string>>("input_topics", std::vector<std::string>());
  const std::vector<std::string> configured_output_topics =
    declare_parameter<std::vector<std::string>>("output_topics", std::vector<std::string>());
  const std::vector<std::string> configured_selected_image_topics =
    declare_parameter<std::vector<std::string>>(
      "selected_image_topics", std::vector<std::string>());

  const std::string default_stream_id = declare_parameter<std::string>("stream_id", "");
  converter_defaults_.stream_id = default_stream_id;
  converter_defaults_.source_profile =
    declare_parameter<std::string>("source_profile", "848x480x15");
  converter_defaults_.source_subsampling_factor =
    declare_parameter<int>("source_subsampling_factor", 1);
  converter_defaults_.downsampled = false;
  converter_defaults_.enable_masks = declare_parameter<bool>("enable_masks", true);

  specs.clear();
  const bool multi_stream_configured = !configured_stream_ids.empty() ||
                                       !configured_input_topics.empty() ||
                                       !configured_output_topics.empty();
  if (multi_stream_configured) {
    if (
      configured_stream_ids.empty() ||
      configured_stream_ids.size() != configured_input_topics.size() ||
      configured_stream_ids.size() != configured_output_topics.size()) {
      return Status::error(
        StatusCode::kInvalidArgument,
        "stream_ids, input_topics and output_topics must have equal nonzero size");
    }
    if (
      !configured_selected_image_topics.empty() &&
      configured_selected_image_topics.size() != configured_stream_ids.size()) {
      return Status::error(
        StatusCode::kInvalidArgument, "selected_image_topics must be empty or match stream_ids");
    }
    specs.reserve(configured_stream_ids.size());
    for (std::size_t index = 0U; index < configured_stream_ids.size(); ++index) {
      StreamSpec spec;
      spec.stream_id = configured_stream_ids[index];
      spec.input_topic = configured_input_topics[index];
      spec.output_topic = configured_output_topics[index];
      if (index < configured_selected_image_topics.size()) {
        spec.selected_image_topic = configured_selected_image_topics[index];
      }
      specs.push_back(std::move(spec));
    }
  } else {
    specs.push_back(StreamSpec{default_stream_id, input_topic, output_topic, std::string()});
  }

  std::set<std::string> unique_stream_ids;
  for (const StreamSpec & spec : specs) {
    if (
      spec.stream_id.empty() || spec.input_topic.empty() || spec.output_topic.empty() ||
      !unique_stream_ids.insert(spec.stream_id).second) {
      return Status::error(
        StatusCode::kInvalidArgument,
        "stream identities and topics must be nonempty and stream IDs unique");
    }
  }
  if (
    inference_mode_ == "batch" &&
    (specs.size() < static_cast<std::size_t>(model_batch_size_) ||
     specs.size() % static_cast<std::size_t>(model_batch_size_) != 0U)) {
    return Status::error(
      StatusCode::kInvalidArgument,
      "batch mode requires the stream count to be divisible by batch_size");
  }
  if (active_scheduling_policy_ == SchedulingPolicy::kCaptureCohort && specs.size() != 3U) {
    return Status::error(
      StatusCode::kInvalidArgument, "capture_cohort requires exactly three configured streams");
  }
  return Status::ok();
}

void VisionInferNode::attach_stream_subscription(
  std::size_t index, const rclcpp::SubscriptionOptions & input_options)
{
  constexpr int kWarnThrottleMs = 5000;
  constexpr std::size_t kShmPollPeriodMs = 10U;
  auto on_image_msg = [this, index](const sensor_msgs::msg::Image::ConstSharedPtr message) {
    const sensor_msgs::msg::Image::SharedPtr image = image_message_to_rgb_image(*message);
    if (image) {
      receive_image(index, image);
    } else {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarnThrottleMs,
        "stream %zu: dropped image from %s (unsupported or malformed; "
        "encoding '%s', expected rgb8, bgr8, rgba8 or bgra8)",
        index, streams_[index]->input_topic.c_str(), message->encoding.c_str());
    }
  };

  if (image_transport_ == "compressed") {
    streams_[index]->image_subscriber = image_transport::create_subscription(
      this, streams_[index]->input_topic, on_image_msg, "compressed",
      rclcpp::SensorDataQoS().keep_last(1).get_rmw_qos_profile(), input_options);
    return;
  }
  if (image_transport_ == "image") {
    streams_[index]->subscription = create_subscription<sensor_msgs::msg::Image>(
      streams_[index]->input_topic, rclcpp::SensorDataQoS().keep_last(1), on_image_msg,
      input_options);
    return;
  }
  const std::string shm_base = shm_base_topic(streams_[index]->input_topic);
  shm_subscribers_.push_back(std::make_shared<rpp_camera_shm::ShmFrameSubscriber>(
    this, shm_base + "/shm/region", shm_base + "/shm/frame",
    [this, index](
      const rpp_camera_msgs::msg::SharedMemoryFrame & frame,
      const rpp_camera_shm::ShmFrameView & view) {
      const sensor_msgs::msg::Image::SharedPtr image = shm_frame_to_rgb_image(frame, view);
      if (image) {
        receive_image(index, image);
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), kWarnThrottleMs,
          "stream %zu: dropped shm frame (format '%s')", index, view.pixel_format.c_str());
      }
    },
    kShmPollPeriodMs, input_options));
}

Status VisionInferNode::setup_streams(const std::vector<StreamSpec> & specs)
{
  input_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  inference_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions input_options;
  input_options.callback_group = input_callback_group_;
  streams_.reserve(specs.size());

  for (std::size_t index = 0U; index < specs.size(); ++index) {
    std::unique_ptr<StreamState> stream(new StreamState());
    stream->input_topic = specs[index].input_topic;
    stream->output_topic = specs[index].output_topic;
    stream->selected_image_topic = specs[index].selected_image_topic;
    stream->converter_config = converter_defaults_;
    stream->converter_config.stream_id = specs[index].stream_id;
    const Status status = stream->converter_config.validate();
    if (!status.is_ok()) {
      return status;
    }
    stream->fusion.reset(new PassthroughTemporalFusion());
    stream->publisher = create_publisher<semantic_vision_msgs::msg::VisionInstanceArray>(
      stream->output_topic, rclcpp::QoS(1));
    if (!stream->selected_image_topic.empty()) {
      stream->selected_image_publisher = create_publisher<sensor_msgs::msg::Image>(
        stream->selected_image_topic, rclcpp::QoS(2).reliable());
    }
    streams_.push_back(std::move(stream));
    attach_stream_subscription(index, input_options);
  }
  return Status::ok();
}

void VisionInferNode::log_startup_summary(const PipelineConfig & pipeline_config) const
{
  for (const std::unique_ptr<StreamState> & stream : streams_) {
    RCLCPP_INFO(
      get_logger(),
      "Semantic inference ready: input=%s transport=%s output=%s stream=%s "
      "model=%s device=%s precision=%s imgsz=%d confidence=%.6f "
      "mode=%s batch=%d requests=%zu freshness=%s masks=%s erosion=%d policy=%s",
      stream->input_topic.c_str(), image_transport_.c_str(), stream->output_topic.c_str(),
      stream->converter_config.stream_id.c_str(), pipeline_config.model_file.c_str(),
      pipeline_config.device.c_str(), pipeline_config.model_precision.c_str(),
      pipeline_config.input_width, static_cast<double>(pipeline_config.confidence_threshold),
      inference_mode_.c_str(), model_batch_size_, inference_request_count_,
      batch_freshness_policy_.c_str(), stream->converter_config.enable_masks ? "true" : "false",
      mask_erosion_pixels_.load(), temporal_policy_identity_.c_str());
  }
  RCLCPP_INFO(
    get_logger(), "Class manifest: id=%s sha256=%s active=[%s]",
    class_manifest_.manifest_id().c_str(), class_manifest_.fingerprint().c_str(),
    class_manifest_.enabled_names_text().c_str());
}

Status VisionInferNode::initialize()
{
  int scheduler_period_ms = 1;
  Status status = declare_and_validate_runtime_parameters(scheduler_period_ms);
  if (!status.is_ok()) {
    return status;
  }

  parameter_callback_handle_ = add_on_set_parameters_callback(
    std::bind(&VisionInferNode::on_set_parameters, this, std::placeholders::_1));

  pipeline_defaults_.output_mode = OutputMode::kInstances;
  const std::string class_manifest_path =
    declare_parameter<std::string>("class_manifest_path", default_class_manifest_path());
  status = ClassManifest::load(class_manifest_path, class_manifest_);
  if (!status.is_ok()) {
    return status;
  }
  async_frames_.resize(inference_request_count_);
  if (class_manifest_.class_count() != pipeline_defaults_.class_count) {
    return Status::error(
      StatusCode::kInvalidArgument, "class manifest count does not match the inference model");
  }
  pipeline_defaults_.enabled_classes = class_manifest_.enabled_mask();

  std::vector<StreamSpec> stream_specs;
  status = resolve_stream_specs(stream_specs);
  if (!status.is_ok()) {
    return status;
  }

  ModelIdentity model_identity;
  PipelineConfig pipeline_config;
  status = build_pipeline(
    active_model_size_, active_precision_, active_device_, active_imgsz_, pipeline_, model_identity,
    pipeline_config);
  if (!status.is_ok()) {
    return status;
  }
  active_model_size_ = model_size_name(model_identity.size);
  active_precision_ = model_precision_name(model_identity.precision);
  active_device_ = pipeline_config.device;
  active_imgsz_ = pipeline_config.input_width;
  converter_defaults_.model_name = pipeline_config.model_file;
  converter_defaults_.precision = active_precision_;
  converter_defaults_.device = active_device_;
  converter_defaults_.input_size = pipeline_config.input_width;
  temporal_policy_identity_ = "passthrough-v1";

  status = setup_streams(stream_specs);
  if (!status.is_ok()) {
    return status;
  }
  scheduler_timer_ = create_wall_timer(
    std::chrono::milliseconds(scheduler_period_ms),
    std::bind(&VisionInferNode::process_next_image, this), inference_callback_group_);

  log_startup_summary(pipeline_config);
  return Status::ok();
}

Status VisionInferNode::timestamp_ns(
  const builtin_interfaces::msg::Time & stamp, std::int64_t & output) const
{
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000U) {
    return Status::error(StatusCode::kInvalidArgument, "input image timestamp is invalid");
  }
  const std::int64_t seconds = static_cast<std::int64_t>(stamp.sec);
  if (
    seconds >
    (std::numeric_limits<std::int64_t>::max() - static_cast<std::int64_t>(stamp.nanosec)) /
      1000000000) {
    return Status::error(
      StatusCode::kInvalidArgument, "input image timestamp exceeds the supported range");
  }
  output = seconds * 1000000000 + static_cast<std::int64_t>(stamp.nanosec);
  return Status::ok();
}

void VisionInferNode::receive_image(
  std::size_t stream_index, const sensor_msgs::msg::Image::ConstSharedPtr & message)
{
  if (!processing_enabled_.load() || stream_index >= streams_.size()) {
    return;
  }
  const bool rgb_compatible = rgb_encoding_ == sensor_msgs::image_encodings::RGB8 &&
                              (message->encoding == sensor_msgs::image_encodings::RGB8 ||
                               message->encoding == sensor_msgs::image_encodings::BGR8 ||
                               message->encoding == sensor_msgs::image_encodings::BGRA8);
  if (!rgb_compatible && message->encoding != rgb_encoding_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Input image on stream %zu uses encoding %s; expected %s",
      stream_index, message->encoding.c_str(), rgb_encoding_.c_str());
    return;
  }
  StreamState & stream = *streams_[stream_index];
  const std::lock_guard<std::mutex> lock(stream.buffer_mutex);
  if (stream.received_frame_count < std::numeric_limits<std::size_t>::max()) {
    ++stream.received_frame_count;
  }
  std::int64_t source_timestamp_ns = 0;
  const bool valid_source_timestamp =
    timestamp_ns(message->header.stamp, source_timestamp_ns).is_ok();
  if (valid_source_timestamp) {
    if (
      stream.last_received_timestamp_ns >= 0 &&
      source_timestamp_ns > stream.last_received_timestamp_ns) {
      const double expected_period_ns = expected_frame_period_ms_ * 1000000.0;
      const double elapsed_periods =
        static_cast<double>(source_timestamp_ns - stream.last_received_timestamp_ns) /
        expected_period_ns;
      const std::size_t periods =
        static_cast<std::size_t>(std::max(1.0, std::round(elapsed_periods)));
      const std::size_t skipped = periods - 1U;
      if (
        skipped >
        std::numeric_limits<std::size_t>::max() - stream.estimated_source_frames_skipped) {
        stream.estimated_source_frames_skipped = std::numeric_limits<std::size_t>::max();
      } else {
        stream.estimated_source_frames_skipped += skipped;
      }
    }
    stream.last_received_timestamp_ns = source_timestamp_ns;
  }
  const bool cohort_requested =
    requested_scheduling_policy_.load() == static_cast<int>(SchedulingPolicy::kCaptureCohort);
  if (
    !cohort_requested && stream.latest_message &&
    stream.latest_sequence > stream.processed_sequence &&
    stream.overwritten_frame_count < std::numeric_limits<std::size_t>::max()) {
    ++stream.overwritten_frame_count;
  }
  stream.latest_message = message;
  stream.latest_received_time = std::chrono::steady_clock::now();
  if (stream.latest_sequence < std::numeric_limits<std::uint64_t>::max()) {
    ++stream.latest_sequence;
  }
  if (valid_source_timestamp && cohort_requested) {
    BufferedFrame frame;
    frame.message = message;
    frame.received_time = stream.latest_received_time;
    frame.timestamp_ns = source_timestamp_ns;
    frame.sequence = stream.latest_sequence;
    stream.cohort_buffer.push_back(std::move(frame));
    constexpr std::size_t kMaximumCohortBufferSize = 8U;
    while (stream.cohort_buffer.size() > kMaximumCohortBufferSize) {
      stream.cohort_buffer.pop_front();
      if (stream.overwritten_frame_count < std::numeric_limits<std::size_t>::max()) {
        ++stream.overwritten_frame_count;
      }
    }
  }
}

void VisionInferNode::apply_requested_runtime_settings()
{
  const int requested_interval_ms = requested_minimum_inference_interval_ms_.load();
  if (!active_cohort_.active && requested_interval_ms != active_minimum_inference_interval_ms_) {
    active_minimum_inference_interval_ms_ = requested_interval_ms;
    RCLCPP_INFO(
      get_logger(), "Minimum inference interval is now %d ms per stream",
      active_minimum_inference_interval_ms_);
  }
  if (!active_cohort_.active && async_submission_order_.empty()) {
    const SchedulingPolicy requested_policy =
      static_cast<SchedulingPolicy>(requested_scheduling_policy_.load());
    if (requested_policy != active_scheduling_policy_) {
      active_scheduling_policy_ = requested_policy;
      cohort_wait_started_ = false;
      if (active_scheduling_policy_ == SchedulingPolicy::kFreshRoundRobin) {
        for (const std::unique_ptr<StreamState> & stream : streams_) {
          const std::lock_guard<std::mutex> lock(stream->buffer_mutex);
          stream->cohort_buffer.clear();
        }
      }
      RCLCPP_INFO(
        get_logger(), "Scheduling policy is now %s",
        active_scheduling_policy_ == SchedulingPolicy::kCaptureCohort ? "capture_cohort"
                                                                      : "fresh_round_robin");
    }
    active_cohort_max_capture_span_ms_ = requested_cohort_max_capture_span_ms_.load();
    active_cohort_wait_timeout_ms_ = requested_cohort_wait_timeout_ms_.load();
  }
}

bool VisionInferNode::stream_rate_eligible(
  const StreamState & stream, const std::chrono::steady_clock::time_point & now) const
{
  if (active_minimum_inference_interval_ms_ == 0 || !stream.has_submission_time) {
    return true;
  }
  return now - stream.last_submission_time >=
         std::chrono::milliseconds(active_minimum_inference_interval_ms_);
}

void VisionInferNode::record_submission(
  StreamState & stream, const std::chrono::steady_clock::time_point & now)
{
  stream.last_submission_time = now;
  stream.has_submission_time = true;
}

void VisionInferNode::process_next_image()
{
  apply_requested_runtime_settings();
  if (!processing_enabled_.load()) {
    if (!async_submission_order_.empty()) {
      drain_async_frames();
    }
    active_cohort_ = ActiveCohort();
    cohort_wait_started_ = false;
    for (const std::unique_ptr<StreamState> & stream : streams_) {
      const std::lock_guard<std::mutex> lock(stream->buffer_mutex);
      stream->cohort_buffer.clear();
    }
    return;
  }
  if (requested_scheduling_policy_.load() != static_cast<int>(active_scheduling_policy_)) {
    if (active_cohort_.active) {
      process_next_cohort();
      return;
    }
    if (!async_submission_order_.empty()) {
      complete_ready_async_frames();
    }
    return;
  }
  if (inference_mode_ == "batch") {
    process_next_batch();
    return;
  }
  if (streams_.empty()) {
    return;
  }
  if (active_scheduling_policy_ == SchedulingPolicy::kCaptureCohort || active_cohort_.active) {
    process_next_cohort();
    return;
  }
  if (inference_request_count_ == 2U) {
    process_next_async_image();
    return;
  }
  const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
  std::vector<StreamSequenceState> states(streams_.size());
  for (std::size_t index = 0U; index < streams_.size(); ++index) {
    StreamState & stream = *streams_[index];
    const std::lock_guard<std::mutex> lock(stream.buffer_mutex);
    states[index].has_message = static_cast<bool>(stream.latest_message);
    states[index].latest_sequence = stream.latest_sequence;
    states[index].processed_sequence = stream.processed_sequence;
    states[index].rate_eligible = stream_rate_eligible(stream, now);
  }
  const std::size_t stream_index = select_round_robin_fresh_stream(states, next_stream_index_);
  if (stream_index == std::numeric_limits<std::size_t>::max()) {
    return;
  }
  StreamState & stream = *streams_[stream_index];
  sensor_msgs::msg::Image::ConstSharedPtr message;
  std::chrono::steady_clock::time_point received_time;
  {
    const std::lock_guard<std::mutex> lock(stream.buffer_mutex);
    message = stream.latest_message;
    received_time = stream.latest_received_time;
    stream.processed_sequence = stream.latest_sequence;
  }
  next_stream_index_ = (stream_index + 1U) % streams_.size();
  process_image(stream_index, message, received_time, InferenceScheduleMetadata());
}

void VisionInferNode::process_next_async_image()
{
  complete_ready_async_frames();
  if (!processing_enabled_.load()) {
    return;
  }
  for (std::size_t submission = 0U; submission < inference_request_count_; ++submission) {
    std::size_t slot = async_frames_.size();
    for (std::size_t candidate = 0U; candidate < async_frames_.size(); ++candidate) {
      if (!async_frames_[candidate].active) {
        slot = candidate;
        break;
      }
    }
    if (slot == async_frames_.size()) {
      return;
    }

    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    std::vector<StreamSequenceState> states(streams_.size());
    for (std::size_t index = 0U; index < streams_.size(); ++index) {
      StreamState & stream = *streams_[index];
      const std::lock_guard<std::mutex> lock(stream.buffer_mutex);
      states[index].has_message = static_cast<bool>(stream.latest_message);
      states[index].latest_sequence = stream.latest_sequence;
      states[index].processed_sequence = stream.processed_sequence;
      states[index].rate_eligible = stream_rate_eligible(stream, now);
    }
    const std::size_t stream_index = select_round_robin_fresh_stream(states, next_stream_index_);
    if (stream_index == std::numeric_limits<std::size_t>::max()) {
      return;
    }

    StreamState & stream = *streams_[stream_index];
    sensor_msgs::msg::Image::ConstSharedPtr message;
    std::chrono::steady_clock::time_point received_time;
    {
      const std::lock_guard<std::mutex> lock(stream.buffer_mutex);
      message = stream.latest_message;
      received_time = stream.latest_received_time;
      stream.processed_sequence = stream.latest_sequence;
    }
    next_stream_index_ = (stream_index + 1U) % streams_.size();

    cv_bridge::CvImageConstPtr converted;
    try {
      converted = cv_bridge::toCvShare(message, sensor_msgs::image_encodings::RGB8);
    } catch (const cv_bridge::Exception & exception) {
      record_failure(
        stream_index, Status::error(
                        StatusCode::kInvalidArgument,
                        "cannot convert input image to rgb8: " + std::string(exception.what())));
      continue;
    }

    Status status = pipeline_->start_async(slot, converted->image);
    if (!status.is_ok()) {
      record_failure(stream_index, status);
      continue;
    }
    record_submission(stream, now);

    AsyncFrameState & frame = async_frames_[slot];
    frame.active = true;
    frame.stream_index = stream_index;
    frame.message = message;
    frame.received_time = received_time;
    if (inference_run_count_ < std::numeric_limits<std::uint64_t>::max()) {
      ++inference_run_count_;
    }
    frame.schedule = InferenceScheduleMetadata();
    frame.schedule.inference_run_id = inference_run_count_;
    frame.schedule.minimum_inference_interval_ms =
      static_cast<std::uint32_t>(active_minimum_inference_interval_ms_);
    async_submission_order_.push_back(slot);
  }
}

void VisionInferNode::complete_ready_async_frames()
{
  while (!async_submission_order_.empty()) {
    const std::size_t slot = async_submission_order_.front();
    AsyncFrameState & frame = async_frames_[slot];
    bool ready = false;
    Status status = pipeline_->async_ready(slot, ready);
    if (!status.is_ok()) {
      record_failure(frame.stream_index, status);
      drain_async_frames();
      return;
    }
    if (!ready) {
      break;
    }

    InferenceResult inference;
    status = pipeline_->wait_async(slot, inference);
    async_submission_order_.pop_front();
    frame.active = false;
    if (!status.is_ok()) {
      record_failure(frame.stream_index, status);
    } else {
      process_inference(
        frame.stream_index, frame.message, frame.received_time, inference, frame.schedule);
    }
    frame.message.reset();
  }
}

bool VisionInferNode::try_start_capture_cohort(const std::chrono::steady_clock::time_point & now)
{
  if (streams_.size() != 3U) {
    return false;
  }
  for (const std::unique_ptr<StreamState> & stream : streams_) {
    if (!stream_rate_eligible(*stream, now)) {
      return false;
    }
  }

  std::vector<std::vector<BufferedFrame>> snapshots(streams_.size());
  std::vector<std::vector<CohortCandidate>> candidates(streams_.size());
  for (std::size_t stream_index = 0U; stream_index < streams_.size(); ++stream_index) {
    StreamState & stream = *streams_[stream_index];
    const std::lock_guard<std::mutex> lock(stream.buffer_mutex);
    snapshots[stream_index].assign(stream.cohort_buffer.begin(), stream.cohort_buffer.end());
    candidates[stream_index].reserve(stream.cohort_buffer.size());
    for (const BufferedFrame & frame : snapshots[stream_index]) {
      candidates[stream_index].push_back(CohortCandidate{frame.timestamp_ns, frame.sequence});
    }
  }
  const std::int64_t maximum_span_ns =
    static_cast<std::int64_t>(active_cohort_max_capture_span_ms_ * 1000000.0);
  const CohortSelection selection = select_newest_capture_cohort(candidates, maximum_span_ns);
  if (!selection.ready) {
    if (!cohort_wait_started_) {
      cohort_wait_started_ = true;
      cohort_wait_start_ = now;
    } else if (
      now - cohort_wait_start_ >= std::chrono::milliseconds(active_cohort_wait_timeout_ms_)) {
      if (cohort_timeout_count_ < std::numeric_limits<std::uint64_t>::max()) {
        ++cohort_timeout_count_;
      }
      cohort_wait_start_ = now;
      RCLCPP_WARN(
        get_logger(), "Capture cohort wait timed out after %d ms (count=%llu)",
        active_cohort_wait_timeout_ms_, static_cast<unsigned long long>(cohort_timeout_count_));
    }
    return false;
  }

  std::vector<BufferedFrame> members;
  members.reserve(streams_.size());
  for (std::size_t stream_index = 0U; stream_index < streams_.size(); ++stream_index) {
    StreamState & stream = *streams_[stream_index];
    const std::lock_guard<std::mutex> lock(stream.buffer_mutex);
    const std::uint64_t selected_sequence =
      candidates[stream_index][selection.candidate_indices[stream_index]].sequence;
    members.push_back(snapshots[stream_index][selection.candidate_indices[stream_index]]);
    stream.processed_sequence = std::max(stream.processed_sequence, selected_sequence);
    while (!stream.cohort_buffer.empty() &&
           stream.cohort_buffer.front().sequence <= selected_sequence) {
      if (
        stream.cohort_buffer.front().sequence < selected_sequence &&
        stream.overwritten_frame_count < std::numeric_limits<std::size_t>::max()) {
        ++stream.overwritten_frame_count;
      }
      stream.cohort_buffer.pop_front();
    }
  }

  if (capture_cohort_count_ < std::numeric_limits<std::uint64_t>::max()) {
    ++capture_cohort_count_;
  }
  active_cohort_.active = true;
  active_cohort_.id = capture_cohort_count_;
  active_cohort_.next_member = 0U;
  active_cohort_.members = std::move(members);
  active_cohort_.capture_span_ms =
    static_cast<float>(static_cast<double>(selection.capture_span_ns) / 1000000.0);
  active_cohort_.minimum_inference_interval_ms =
    static_cast<std::uint32_t>(active_minimum_inference_interval_ms_);
  cohort_wait_started_ = false;
  return true;
}

void VisionInferNode::process_next_cohort()
{
  if (inference_request_count_ == 2U) {
    complete_ready_async_frames();
  }
  if (active_cohort_.active && active_cohort_.next_member >= active_cohort_.members.size()) {
    if (!async_submission_order_.empty()) {
      return;
    }
    active_cohort_ = ActiveCohort();
    return;
  }
  const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
  if (!active_cohort_.active && !try_start_capture_cohort(now)) {
    return;
  }

  if (inference_request_count_ == 1U) {
    const std::size_t stream_index = active_cohort_.next_member;
    const BufferedFrame frame = active_cohort_.members[stream_index];
    InferenceScheduleMetadata schedule;
    schedule.policy = SchedulingPolicy::kCaptureCohort;
    schedule.capture_cohort_id = active_cohort_.id;
    schedule.capture_cohort_size = static_cast<std::uint32_t>(active_cohort_.members.size());
    schedule.capture_cohort_index = static_cast<std::uint32_t>(stream_index);
    schedule.capture_cohort_span_ms = active_cohort_.capture_span_ms;
    schedule.minimum_inference_interval_ms = active_cohort_.minimum_inference_interval_ms;
    ++active_cohort_.next_member;
    process_image(stream_index, frame.message, frame.received_time, schedule);
    return;
  }

  while (active_cohort_.next_member < active_cohort_.members.size()) {
    std::size_t slot = async_frames_.size();
    for (std::size_t candidate = 0U; candidate < async_frames_.size(); ++candidate) {
      if (!async_frames_[candidate].active) {
        slot = candidate;
        break;
      }
    }
    if (slot == async_frames_.size()) {
      return;
    }
    const std::size_t stream_index = active_cohort_.next_member;
    const BufferedFrame & member = active_cohort_.members[stream_index];
    cv_bridge::CvImageConstPtr converted;
    try {
      converted = cv_bridge::toCvShare(member.message, sensor_msgs::image_encodings::RGB8);
    } catch (const cv_bridge::Exception & exception) {
      record_failure(
        stream_index, Status::error(
                        StatusCode::kInvalidArgument,
                        "cannot convert cohort image to rgb8: " + std::string(exception.what())));
      ++active_cohort_.next_member;
      continue;
    }
    const Status status = pipeline_->start_async(slot, converted->image);
    if (!status.is_ok()) {
      record_failure(stream_index, status);
      ++active_cohort_.next_member;
      continue;
    }
    record_submission(*streams_[stream_index], now);
    if (inference_run_count_ < std::numeric_limits<std::uint64_t>::max()) {
      ++inference_run_count_;
    }
    AsyncFrameState & async_frame = async_frames_[slot];
    async_frame.active = true;
    async_frame.stream_index = stream_index;
    async_frame.message = member.message;
    async_frame.received_time = member.received_time;
    async_frame.schedule = InferenceScheduleMetadata();
    async_frame.schedule.inference_run_id = inference_run_count_;
    async_frame.schedule.policy = SchedulingPolicy::kCaptureCohort;
    async_frame.schedule.capture_cohort_id = active_cohort_.id;
    async_frame.schedule.capture_cohort_size =
      static_cast<std::uint32_t>(active_cohort_.members.size());
    async_frame.schedule.capture_cohort_index = static_cast<std::uint32_t>(stream_index);
    async_frame.schedule.capture_cohort_span_ms = active_cohort_.capture_span_ms;
    async_frame.schedule.minimum_inference_interval_ms =
      active_cohort_.minimum_inference_interval_ms;
    async_submission_order_.push_back(slot);
    ++active_cohort_.next_member;
  }
}

void VisionInferNode::drain_async_frames()
{
  const Status status = pipeline_->drain_async();
  if (!status.is_ok()) {
    RCLCPP_WARN(get_logger(), "Cannot drain asynchronous inference: %s", status.message().c_str());
  }
  for (AsyncFrameState & frame : async_frames_) {
    frame.active = false;
    frame.message.reset();
  }
  async_submission_order_.clear();
}

void VisionInferNode::process_next_batch()
{
  const std::size_t batch_size = static_cast<std::size_t>(model_batch_size_);
  if (streams_.empty() || batch_size == 0U) {
    return;
  }
  const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
  const std::size_t group_count = streams_.size() / batch_size;
  for (std::size_t offset = 0U; offset < group_count; ++offset) {
    const std::size_t group_index = (next_batch_group_ + offset) % group_count;
    const std::size_t first_stream = group_index * batch_size;
    std::vector<sensor_msgs::msg::Image::ConstSharedPtr> messages(batch_size);
    std::vector<std::chrono::steady_clock::time_point> received_times(batch_size);
    std::vector<std::uint64_t> selected_sequences(batch_size, 0U);
    std::vector<StreamSequenceState> states(batch_size);
    for (std::size_t slot = 0U; slot < batch_size; ++slot) {
      StreamState & stream = *streams_[first_stream + slot];
      const std::lock_guard<std::mutex> lock(stream.buffer_mutex);
      messages[slot] = stream.latest_message;
      received_times[slot] = stream.latest_received_time;
      selected_sequences[slot] = stream.latest_sequence;
      states[slot].has_message = static_cast<bool>(stream.latest_message);
      states[slot].latest_sequence = stream.latest_sequence;
      states[slot].processed_sequence = stream.processed_sequence;
      states[slot].rate_eligible = stream_rate_eligible(stream, now);
    }
    const StaticBatchFreshness freshness = evaluate_wait_for_all_fresh_batch(states);
    if (!freshness.ready) {
      if (
        freshness.fresh_slot_count > 0U &&
        batch_partial_wait_cycle_count_ < std::numeric_limits<std::uint64_t>::max()) {
        ++batch_partial_wait_cycle_count_;
      }
      continue;
    }
    std::vector<cv::Mat> images;
    std::vector<bool> valid_messages(batch_size, true);
    images.reserve(batch_size);
    for (std::size_t slot = 0U; slot < batch_size; ++slot) {
      if (!messages[slot]) {
        images.push_back(cv::Mat(
          pipeline_->config().input_height, pipeline_->config().input_width, CV_8UC3,
          cv::Scalar(0, 0, 0)));
        valid_messages[slot] = false;
        continue;
      }
      try {
        const cv_bridge::CvImageConstPtr converted =
          cv_bridge::toCvShare(messages[slot], sensor_msgs::image_encodings::RGB8);
        images.push_back(converted->image);
      } catch (const cv_bridge::Exception & exception) {
        images.push_back(cv::Mat(
          pipeline_->config().input_height, pipeline_->config().input_width, CV_8UC3,
          cv::Scalar(0, 0, 0)));
        valid_messages[slot] = false;
        record_failure(
          first_stream + slot,
          Status::error(
            StatusCode::kInvalidArgument,
            "cannot convert input image to rgb8: " + std::string(exception.what())));
      }
    }
    if (std::find(valid_messages.begin(), valid_messages.end(), false) != valid_messages.end()) {
      for (std::size_t slot = 0U; slot < batch_size; ++slot) {
        if (!valid_messages[slot]) {
          StreamState & stream = *streams_[first_stream + slot];
          const std::lock_guard<std::mutex> lock(stream.buffer_mutex);
          stream.processed_sequence = selected_sequences[slot];
        }
      }
      return;
    }
    for (std::size_t slot = 0U; slot < batch_size; ++slot) {
      StreamState & stream = *streams_[first_stream + slot];
      const std::lock_guard<std::mutex> lock(stream.buffer_mutex);
      stream.processed_sequence = selected_sequences[slot];
    }

    std::int64_t minimum_stamp_ns = std::numeric_limits<std::int64_t>::max();
    std::int64_t maximum_stamp_ns = std::numeric_limits<std::int64_t>::min();
    for (const sensor_msgs::msg::Image::ConstSharedPtr & message : messages) {
      std::int64_t stamp_ns = 0;
      if (message && timestamp_ns(message->header.stamp, stamp_ns).is_ok()) {
        minimum_stamp_ns = std::min(minimum_stamp_ns, stamp_ns);
        maximum_stamp_ns = std::max(maximum_stamp_ns, stamp_ns);
      }
    }
    InferenceScheduleMetadata schedule;
    if (inference_run_count_ < std::numeric_limits<std::uint64_t>::max()) {
      ++inference_run_count_;
    }
    if (batch_inference_count_ < std::numeric_limits<std::uint64_t>::max()) {
      ++batch_inference_count_;
    }
    schedule.inference_run_id = inference_run_count_;
    schedule.fresh_slot_count = static_cast<std::uint32_t>(batch_size);
    schedule.minimum_inference_interval_ms =
      static_cast<std::uint32_t>(active_minimum_inference_interval_ms_);
    if (minimum_stamp_ns <= maximum_stamp_ns) {
      schedule.capture_span_ms =
        static_cast<float>(static_cast<double>(maximum_stamp_ns - minimum_stamp_ns) / 1000000.0);
    }

    BatchInferenceResult batch_output;
    for (std::size_t slot = 0U; slot < batch_size; ++slot) {
      record_submission(*streams_[first_stream + slot], now);
    }
    const Status status = pipeline_->infer_batch(images, batch_output);
    if (!status.is_ok()) {
      for (std::size_t slot = 0U; slot < batch_size; ++slot) {
        if (valid_messages[slot]) {
          record_failure(first_stream + slot, status);
        }
      }
      return;
    }
    if (batch_output.results.size() != batch_size) {
      const Status invalid_result = Status::error(
        StatusCode::kInternalError, "batch inference result count does not match batch_size");
      for (std::size_t slot = 0U; slot < batch_size; ++slot) {
        if (valid_messages[slot]) {
          record_failure(first_stream + slot, invalid_result);
        }
      }
      return;
    }
    for (std::size_t slot = 0U; slot < batch_size; ++slot) {
      if (!valid_messages[slot]) {
        continue;
      }
      batch_output.results[slot].timings = batch_output.timings;
      process_inference(
        first_stream + slot, messages[slot], received_times[slot], batch_output.results[slot],
        schedule);
    }
    next_batch_group_ = (group_index + 1U) % group_count;
    return;
  }
}

void VisionInferNode::process_image(
  std::size_t stream_index, const sensor_msgs::msg::Image::ConstSharedPtr & message,
  const std::chrono::steady_clock::time_point & received_time, InferenceScheduleMetadata schedule)
{
  if (stream_index >= streams_.size()) {
    return;
  }
  cv_bridge::CvImageConstPtr converted;
  try {
    converted = cv_bridge::toCvShare(message, sensor_msgs::image_encodings::RGB8);
  } catch (const cv_bridge::Exception & exception) {
    record_failure(
      stream_index, Status::error(
                      StatusCode::kInvalidArgument,
                      "cannot convert input image to rgb8: " + std::string(exception.what())));
    return;
  }

  InferenceResult inference;
  if (inference_run_count_ < std::numeric_limits<std::uint64_t>::max()) {
    ++inference_run_count_;
  }
  schedule.inference_run_id = inference_run_count_;
  schedule.minimum_inference_interval_ms =
    static_cast<std::uint32_t>(active_minimum_inference_interval_ms_);
  record_submission(*streams_[stream_index], std::chrono::steady_clock::now());
  Status status = pipeline_->infer(converted->image, inference);
  if (!status.is_ok()) {
    record_failure(stream_index, status);
    return;
  }
  process_inference(stream_index, message, received_time, inference, schedule);
}

void VisionInferNode::process_inference(
  std::size_t stream_index, const sensor_msgs::msg::Image::ConstSharedPtr & message,
  const std::chrono::steady_clock::time_point & received_time, InferenceResult & inference,
  const InferenceScheduleMetadata & schedule)
{
  if (stream_index >= streams_.size()) {
    return;
  }
  StreamState & stream = *streams_[stream_index];
  std::int64_t stamp_ns = 0;
  Status status = timestamp_ns(message->header.stamp, stamp_ns);
  if (!status.is_ok()) {
    record_failure(stream_index, status);
    return;
  }
  const int mask_erosion_pixels = mask_erosion_pixels_.load();
  status = mask_eroder_.apply(mask_erosion_pixels, inference);
  if (!status.is_ok()) {
    record_failure(stream_index, status);
    return;
  }
  TemporalFusionResult temporal;
  status = stream.fusion->update(inference, temporal);
  if (!status.is_ok()) {
    record_failure(stream_index, status);
    return;
  }
  semantic_vision_msgs::msg::VisionInstanceArray output;
  status = converter_.convert(
    message->header, inference, temporal, class_manifest_, stream.converter_config, output);
  if (!status.is_ok()) {
    record_failure(stream_index, status);
    return;
  }
  const std::size_t next_published_frame_count =
    stream.published_frame_count < std::numeric_limits<std::size_t>::max()
      ? stream.published_frame_count + 1U
      : stream.published_frame_count;
  output.temporal_reset = false;
  {
    const std::lock_guard<std::mutex> lock(stream.buffer_mutex);
    output.received_frames = static_cast<std::uint64_t>(stream.received_frame_count);
    output.overwritten_frames = static_cast<std::uint64_t>(stream.overwritten_frame_count);
    output.estimated_source_frames_skipped =
      static_cast<std::uint64_t>(stream.estimated_source_frames_skipped);
  }
  output.published_frames = static_cast<std::uint64_t>(next_published_frame_count);
  output.failed_frames = static_cast<std::uint64_t>(stream.failed_frame_count);
  output.temporal_resets = 0U;
  output.operating_point_switches = 0U;
  output.inference_mode = inference_mode_;
  output.batch_size = static_cast<std::uint32_t>(model_batch_size_);
  output.batch_freshness_policy = batch_freshness_policy_;
  output.inference_run_id = schedule.inference_run_id;
  output.batch_fresh_slot_count = schedule.fresh_slot_count;
  output.batch_stale_slot_count = schedule.stale_slot_count;
  output.batch_capture_span_ms = schedule.capture_span_ms;
  output.batch_inferences = batch_inference_count_;
  output.batch_partial_wait_cycles = batch_partial_wait_cycle_count_;
  output.stale_slot_inferences = stale_slot_inference_count_;
  output.mask_erosion_pixels = static_cast<std::uint32_t>(mask_erosion_pixels);
  output.minimum_inference_interval_ms = schedule.minimum_inference_interval_ms;
  output.scheduling_policy =
    schedule.policy == SchedulingPolicy::kCaptureCohort ? "capture_cohort" : "fresh_round_robin";
  output.capture_cohort_id = schedule.capture_cohort_id;
  output.capture_cohort_size = schedule.capture_cohort_size;
  output.capture_cohort_index = schedule.capture_cohort_index;
  output.capture_cohort_span_ms = schedule.capture_cohort_span_ms;
  const double scheduler_wait_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - received_time)
      .count();
  output.scheduler_wait_ms = static_cast<float>(
    std::min(scheduler_wait_ms, static_cast<double>(std::numeric_limits<float>::max())));
  output.source_age_ms = static_cast<float>(
    std::max(0.0, static_cast<double>(get_clock()->now().nanoseconds() - stamp_ns) / 1000000.0));
  output.process_max_rss_mb = process_max_rss_mb();
  output.process_current_rss_mb = process_current_rss_mb();
  output.process_cpu_time_s = process_cpu_time_s();
  output.process_id = static_cast<std::uint32_t>(getpid());
  output.temporal_policy_identity = temporal_policy_identity_;
  if (stream.selected_image_publisher) {
    stream.selected_image_publisher->publish(*message);
  }
  stream.publisher->publish(output);
  stream.published_frame_count = next_published_frame_count;
}

void VisionInferNode::record_failure(std::size_t stream_index, const Status & status)
{
  if (stream_index >= streams_.size()) {
    return;
  }
  StreamState & stream = *streams_[stream_index];
  if (stream.failed_frame_count < std::numeric_limits<std::size_t>::max()) {
    ++stream.failed_frame_count;
  }
  RCLCPP_ERROR_THROTTLE(
    get_logger(), *get_clock(), 1000, "RGB Baseline v1 stream=%s dropped frame: %s",
    stream.converter_config.stream_id.c_str(), status.message().c_str());
}

std::size_t VisionInferNode::published_frame_count() const
{
  return streams_.empty() ? 0U : streams_[0]->published_frame_count;
}

std::size_t VisionInferNode::failed_frame_count() const
{
  return streams_.empty() ? 0U : streams_[0]->failed_frame_count;
}

}  // namespace semantic_vision

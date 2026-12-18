// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <future>
#include <memory>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rpp_camera_shm/shm_frame_publisher.hpp>
#include <semantic_vision_msgs/msg/vision_instance_array.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <string>
#include <thread>
#include <vector>

#include "model_test_support.h"
#include "semantic_vision_ros/vision_infer_node.h"

namespace
{

class RclcppGuard final
{
public:
  RclcppGuard()
  {
    if (!rclcpp::ok()) {
      std::filesystem::create_directories(SEMANTIC_VISION_TEST_LOG_DIR);
      setenv("ROS_LOG_DIR", SEMANTIC_VISION_TEST_LOG_DIR, 1);
      int argc = 0;
      char ** argv = nullptr;
      rclcpp::init(argc, argv);
    }
  }

  ~RclcppGuard()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

sensor_msgs::msg::Image make_image(std::int32_t seconds)
{
  sensor_msgs::msg::Image image;
  image.header.stamp.sec = seconds;
  image.header.frame_id = "test_camera";
  image.height = 48U;
  image.width = 64U;
  image.encoding = sensor_msgs::image_encodings::RGB8;
  image.is_bigendian = 0U;
  image.step = 64U * 3U;
  image.data.assign(static_cast<std::size_t>(image.step) * image.height, 0U);
  return image;
}

bool spin_until(
  rclcpp::Executor & executor, const std::function<bool()> & condition,
  std::chrono::milliseconds timeout)
{
  const std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::now() + timeout;
  while (!condition() && std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return condition();
}

// The node reads color from the SHM ingress; publish the region first so
// the consumer has mapped it before the first frame arrives.
std::shared_ptr<rpp_camera_shm::ShmFramePublisher> make_shm_publisher(
  rclcpp::Node * node, const std::string & base_topic)
{
  auto publisher = std::make_shared<rpp_camera_shm::ShmFramePublisher>(node, base_topic);
  publisher->prepare(make_image(0));
  return publisher;
}

void wait_for_regions(rclcpp::Executor & executor)
{
  spin_until(executor, []() { return false; }, std::chrono::milliseconds(300));
}

}  // namespace

TEST(VisionInferNodeTest, PublishesAndResetsOnBackwardTimestamp)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_MODELS_DIR);
  const RclcppGuard guard;
  const std::filesystem::path cache_root =
    std::filesystem::temp_directory_path() / "semantic_vision_node_openvino_cache";
  std::filesystem::remove_all(cache_root);
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {rclcpp::Parameter(
       "models_dir", semantic_vision_test::resolve_models_dir(SEMANTIC_VISION_TEST_MODELS_DIR)),
     rclcpp::Parameter("openvino_cache_dir", cache_root.string()),
     rclcpp::Parameter("class_manifest_path", std::string(SEMANTIC_VISION_TEST_CLASS_MANIFEST)),
     rclcpp::Parameter("input_topic", "/test/rgb"),
     rclcpp::Parameter("output_topic", "/test/instances"),
     rclcpp::Parameter("stream_id", "test_stream"), rclcpp::Parameter("device", "CPU"),
     rclcpp::Parameter("precision", "fp16"), rclcpp::Parameter("inference_request_count", 2),
     rclcpp::Parameter("enable_masks", false)});
  std::shared_ptr<semantic_vision::VisionInferNode> infer_node;
  const semantic_vision::Status create_status =
    semantic_vision::VisionInferNode::create(options, infer_node);
  ASSERT_TRUE(create_status.is_ok()) << create_status.message();
  EXPECT_TRUE(std::filesystem::is_directory(cache_root / "CPU"));
  const rcl_interfaces::msg::SetParametersResult erosion_result =
    infer_node->set_parameter(rclcpp::Parameter("mask_erosion_pixels", 3));
  EXPECT_TRUE(erosion_result.successful);
  const rcl_interfaces::msg::SetParametersResult invalid_erosion =
    infer_node->set_parameter(rclcpp::Parameter("mask_erosion_pixels", 11));
  EXPECT_FALSE(invalid_erosion.successful);
  const rcl_interfaces::msg::SetParametersResult interval_result =
    infer_node->set_parameter(rclcpp::Parameter("minimum_inference_interval_ms", 200));
  EXPECT_TRUE(interval_result.successful);
  const rcl_interfaces::msg::SetParametersResult invalid_interval =
    infer_node->set_parameter(rclcpp::Parameter("minimum_inference_interval_ms", 4001));
  EXPECT_FALSE(invalid_interval.successful);
  EXPECT_FALSE(
    infer_node->set_parameter(rclcpp::Parameter("scheduling_policy", "capture_cohort")).successful);
  EXPECT_FALSE(
    infer_node->set_parameter(rclcpp::Parameter("cohort_max_capture_span_ms", 501.0)).successful);
  EXPECT_FALSE(
    infer_node->set_parameter(rclcpp::Parameter("cohort_wait_timeout_ms", 0)).successful);

  const std::shared_ptr<rclcpp::Node> test_node =
    std::make_shared<rclcpp::Node>("vision_infer_test_client");
  const auto publisher = make_shm_publisher(test_node.get(), "/test/rgb");
  std::size_t received_count = 0U;
  semantic_vision_msgs::msg::VisionInstanceArray last_message;
  const rclcpp::Subscription<semantic_vision_msgs::msg::VisionInstanceArray>::SharedPtr
    subscription = test_node->create_subscription<semantic_vision_msgs::msg::VisionInstanceArray>(
      "/test/instances", rclcpp::QoS(10),
      [&received_count, &last_message](
        const semantic_vision_msgs::msg::VisionInstanceArray::ConstSharedPtr message) {
        ++received_count;
        last_message = *message;
      });
  (void)subscription;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(infer_node);
  executor.add_node(test_node);
  ASSERT_TRUE(spin_until(
    executor, [&publisher]() { return publisher->get_subscription_count() > 0U; },
    std::chrono::seconds(2)));
  wait_for_regions(executor);

  const auto pause_result =
    infer_node->set_parameter(rclcpp::Parameter("processing_enabled", false));
  ASSERT_TRUE(pause_result.successful);
  publisher->publish(make_image(9));
  EXPECT_FALSE(spin_until(
    executor, [&received_count]() { return received_count > 0U; }, std::chrono::milliseconds(300)));
  const auto resume_result =
    infer_node->set_parameter(rclcpp::Parameter("processing_enabled", true));
  ASSERT_TRUE(resume_result.successful);

  publisher->publish(make_image(1));
  ASSERT_TRUE(spin_until(
    executor, [&received_count]() { return received_count >= 1U; }, std::chrono::seconds(10)));
  EXPECT_EQ(last_message.stream_id, "test_stream");
  EXPECT_EQ(last_message.frame_id, "test_camera");
  EXPECT_EQ(last_message.header.stamp.sec, 1);
  EXPECT_EQ(last_message.mask_erosion_pixels, 3U);
  EXPECT_EQ(last_message.minimum_inference_interval_ms, 200U);
  EXPECT_EQ(last_message.scheduling_policy, "fresh_round_robin");
  EXPECT_EQ(last_message.capture_cohort_id, 0U);
  EXPECT_EQ(last_message.class_manifest_id, "coco80_robot_grasp_v1");
  EXPECT_EQ(last_message.class_manifest_sha256.size(), 64U);
  EXPECT_NE(last_message.temporal_policy_identity.find("passthrough-v1"), std::string::npos);
  EXPECT_EQ(last_message.received_frames, 1U);
  EXPECT_EQ(last_message.published_frames, 1U);
  EXPECT_EQ(last_message.failed_frames, 0U);
  EXPECT_FALSE(last_message.temporal_reset);
  ASSERT_TRUE(
    infer_node->set_parameter(rclcpp::Parameter("minimum_inference_interval_ms", 0)).successful);

  publisher->publish(make_image(0));
  ASSERT_TRUE(spin_until(
    executor, [&received_count]() { return received_count >= 2U; }, std::chrono::seconds(10)));
  EXPECT_EQ(last_message.header.stamp.sec, 0);
  EXPECT_EQ(last_message.received_frames, 2U);
  EXPECT_EQ(last_message.published_frames, 2U);
  EXPECT_FALSE(last_message.temporal_reset);
  EXPECT_EQ(last_message.temporal_resets, 0U);
  EXPECT_EQ(infer_node->published_frame_count(), 2U);
  EXPECT_EQ(infer_node->failed_frame_count(), 0U);

  publisher->publish(make_image(1));
  ASSERT_TRUE(spin_until(
    executor, [&received_count]() { return received_count >= 3U; }, std::chrono::seconds(10)));
  EXPECT_FALSE(last_message.temporal_reset);
  EXPECT_EQ(last_message.temporal_resets, 0U);
  EXPECT_EQ(last_message.received_frames, 3U);
  EXPECT_EQ(last_message.published_frames, 3U);

  executor.remove_node(test_node);
  executor.remove_node(infer_node);
  infer_node.reset();
  std::filesystem::remove_all(cache_root);
}

TEST(VisionInferNodeTest, SharesOnePipelineWithIndependentStreamState)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_MODELS_DIR);
  const RclcppGuard guard;
  rclcpp::NodeOptions options;
  options.parameter_overrides(
    {rclcpp::Parameter(
       "models_dir", semantic_vision_test::resolve_models_dir(SEMANTIC_VISION_TEST_MODELS_DIR)),
     rclcpp::Parameter("class_manifest_path", std::string(SEMANTIC_VISION_TEST_CLASS_MANIFEST)),
     rclcpp::Parameter("stream_ids", std::vector<std::string>{"stream_a", "stream_b"}),
     rclcpp::Parameter("input_topics", std::vector<std::string>{"/test/a/rgb", "/test/b/rgb"}),
     rclcpp::Parameter(
       "output_topics", std::vector<std::string>{"/test/a/instances", "/test/b/instances"}),
     rclcpp::Parameter(
       "selected_image_topics",
       std::vector<std::string>{"/test/a/selected_rgb", "/test/b/selected_rgb"}),
     rclcpp::Parameter("device", "CPU"), rclcpp::Parameter("precision", "fp16"),
     rclcpp::Parameter("inference_request_count", 2), rclcpp::Parameter("enable_masks", false)});
  std::shared_ptr<semantic_vision::VisionInferNode> infer_node;
  const semantic_vision::Status create_status =
    semantic_vision::VisionInferNode::create(options, infer_node);
  ASSERT_TRUE(create_status.is_ok()) << create_status.message();

  const std::shared_ptr<rclcpp::Node> test_node =
    std::make_shared<rclcpp::Node>("multi_stream_vision_infer_test_client");
  const auto publisher_a = make_shm_publisher(test_node.get(), "/test/a/rgb");
  const auto publisher_b = make_shm_publisher(test_node.get(), "/test/b/rgb");
  std::size_t received_a = 0U;
  std::size_t received_b = 0U;
  std::size_t selected_a = 0U;
  std::size_t selected_b = 0U;
  semantic_vision_msgs::msg::VisionInstanceArray last_a;
  semantic_vision_msgs::msg::VisionInstanceArray last_b;
  const auto subscription_a =
    test_node->create_subscription<semantic_vision_msgs::msg::VisionInstanceArray>(
      "/test/a/instances", rclcpp::QoS(10),
      [&received_a,
       &last_a](const semantic_vision_msgs::msg::VisionInstanceArray::ConstSharedPtr message) {
        ++received_a;
        last_a = *message;
      });
  const auto subscription_b =
    test_node->create_subscription<semantic_vision_msgs::msg::VisionInstanceArray>(
      "/test/b/instances", rclcpp::QoS(10),
      [&received_b,
       &last_b](const semantic_vision_msgs::msg::VisionInstanceArray::ConstSharedPtr message) {
        ++received_b;
        last_b = *message;
      });
  const auto selected_subscription_a = test_node->create_subscription<sensor_msgs::msg::Image>(
    "/test/a/selected_rgb", rclcpp::QoS(2).reliable(),
    [&selected_a](sensor_msgs::msg::Image::ConstSharedPtr) { ++selected_a; });
  const auto selected_subscription_b = test_node->create_subscription<sensor_msgs::msg::Image>(
    "/test/b/selected_rgb", rclcpp::QoS(2).reliable(),
    [&selected_b](sensor_msgs::msg::Image::ConstSharedPtr) { ++selected_b; });
  (void)subscription_a;
  (void)subscription_b;
  (void)selected_subscription_a;
  (void)selected_subscription_b;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(infer_node);
  executor.add_node(test_node);
  ASSERT_TRUE(spin_until(
    executor,
    [&publisher_a, &publisher_b]() {
      return publisher_a->get_subscription_count() > 0U &&
             publisher_b->get_subscription_count() > 0U;
    },
    std::chrono::seconds(2)));
  wait_for_regions(executor);

  publisher_a->publish(make_image(2));
  publisher_b->publish(make_image(2));
  ASSERT_TRUE(spin_until(
    executor,
    [&received_a, &received_b, &selected_a, &selected_b]() {
      return received_a >= 1U && received_b >= 1U && selected_a >= 1U && selected_b >= 1U;
    },
    std::chrono::seconds(10)));
  EXPECT_EQ(last_a.stream_id, "stream_a");
  EXPECT_EQ(last_b.stream_id, "stream_b");
  EXPECT_EQ(last_a.device, "CPU");
  EXPECT_EQ(last_b.device, "CPU");
  EXPECT_EQ(selected_a, 1U);
  EXPECT_EQ(selected_b, 1U);

  publisher_a->publish(make_image(1));
  sensor_msgs::msg::Image next_b = make_image(2);
  next_b.header.stamp.nanosec = 1U;
  publisher_b->publish(next_b);
  ASSERT_TRUE(spin_until(
    executor,
    [&received_a, &received_b, &selected_a, &selected_b]() {
      return received_a >= 2U && received_b >= 2U && selected_a >= 2U && selected_b >= 2U;
    },
    std::chrono::seconds(10)));
  EXPECT_FALSE(last_a.temporal_reset);
  EXPECT_EQ(last_a.temporal_resets, 0U);
  EXPECT_FALSE(last_b.temporal_reset);
  EXPECT_EQ(last_b.temporal_resets, 0U);
  EXPECT_EQ(last_a.published_frames, 2U);
  EXPECT_EQ(last_b.published_frames, 2U);
  EXPECT_EQ(selected_a, 2U);
  EXPECT_EQ(selected_b, 2U);

  executor.remove_node(test_node);
  executor.remove_node(infer_node);
}

TEST(VisionInferNodeTest, BatchModeWaitsForEveryFreshStream)
{
  SKIP_WITHOUT_MODELS(SEMANTIC_VISION_TEST_BATCH_MODELS_DIR);
  const RclcppGuard guard;
  rclcpp::NodeOptions options;
  options.parameter_overrides({
    rclcpp::Parameter(
      "models_dir",
      semantic_vision_test::resolve_models_dir(SEMANTIC_VISION_TEST_BATCH_MODELS_DIR)),
    rclcpp::Parameter("class_manifest_path", std::string(SEMANTIC_VISION_TEST_CLASS_MANIFEST)),
    rclcpp::Parameter("stream_ids", std::vector<std::string>{"batch_a", "batch_b"}),
    rclcpp::Parameter(
      "input_topics", std::vector<std::string>{"/test/batch_a/rgb", "/test/batch_b/rgb"}),
    rclcpp::Parameter(
      "output_topics",
      std::vector<std::string>{"/test/batch_a/instances", "/test/batch_b/instances"}),
    rclcpp::Parameter("device", "CPU"),
    rclcpp::Parameter("precision", "fp16"),
    rclcpp::Parameter("inference_mode", "batch"),
    rclcpp::Parameter("batch_size", 2),
    rclcpp::Parameter("enable_masks", false),
  });
  std::shared_ptr<semantic_vision::VisionInferNode> infer_node;
  const semantic_vision::Status create_status =
    semantic_vision::VisionInferNode::create(options, infer_node);
  ASSERT_TRUE(create_status.is_ok()) << create_status.message();

  const std::shared_ptr<rclcpp::Node> test_node =
    std::make_shared<rclcpp::Node>("batch_vision_infer_test_client");
  const auto publisher_a = make_shm_publisher(test_node.get(), "/test/batch_a/rgb");
  const auto publisher_b = make_shm_publisher(test_node.get(), "/test/batch_b/rgb");
  std::size_t received_a = 0U;
  std::size_t received_b = 0U;
  semantic_vision_msgs::msg::VisionInstanceArray last_a;
  semantic_vision_msgs::msg::VisionInstanceArray last_b;
  const auto subscription_a =
    test_node->create_subscription<semantic_vision_msgs::msg::VisionInstanceArray>(
      "/test/batch_a/instances", rclcpp::QoS(10),
      [&received_a,
       &last_a](const semantic_vision_msgs::msg::VisionInstanceArray::ConstSharedPtr message) {
        ++received_a;
        last_a = *message;
      });
  const auto subscription_b =
    test_node->create_subscription<semantic_vision_msgs::msg::VisionInstanceArray>(
      "/test/batch_b/instances", rclcpp::QoS(10),
      [&received_b,
       &last_b](const semantic_vision_msgs::msg::VisionInstanceArray::ConstSharedPtr message) {
        ++received_b;
        last_b = *message;
      });
  (void)subscription_a;
  (void)subscription_b;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(infer_node);
  executor.add_node(test_node);
  ASSERT_TRUE(spin_until(
    executor,
    [&publisher_a, &publisher_b]() {
      return publisher_a->get_subscription_count() > 0U &&
             publisher_b->get_subscription_count() > 0U;
    },
    std::chrono::seconds(2)));
  wait_for_regions(executor);
  publisher_a->publish(make_image(1));
  spin_until(executor, [&received_a]() { return received_a > 0U; }, std::chrono::milliseconds(200));
  EXPECT_EQ(received_a, 0U);
  EXPECT_EQ(received_b, 0U);

  publisher_b->publish(make_image(1));
  ASSERT_TRUE(spin_until(
    executor, [&received_a, &received_b]() { return received_a >= 1U && received_b >= 1U; },
    std::chrono::seconds(10)));

  EXPECT_EQ(last_a.stream_id, "batch_a");
  EXPECT_EQ(last_a.inference_mode, "batch");
  EXPECT_EQ(last_a.batch_size, 2U);
  EXPECT_EQ(last_a.batch_freshness_policy, "wait_for_all_fresh");
  EXPECT_EQ(last_a.batch_fresh_slot_count, 2U);
  EXPECT_EQ(last_a.batch_stale_slot_count, 0U);
  EXPECT_EQ(last_a.stale_slot_inferences, 0U);
  EXPECT_EQ(last_a.inference_run_id, last_b.inference_run_id);

  executor.remove_node(test_node);
  executor.remove_node(infer_node);
}

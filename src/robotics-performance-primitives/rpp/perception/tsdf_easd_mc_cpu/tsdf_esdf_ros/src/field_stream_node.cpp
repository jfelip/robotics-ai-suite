// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <robot_geometry_mask_msgs/msg/dense_robot_mask.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <tsdf_esdf/esdf/esdf_calculator_euclidean.hpp>
#include <tsdf_esdf/esdf/esdf_calculator_wavefront.hpp>
#include <tsdf_esdf/field/configuration_fingerprint.hpp>
#include <tsdf_esdf/field/esdf_volume.hpp>
#include <tsdf_esdf/field/tsdf_volume.hpp>
#include <tsdf_esdf/snapshot/field_snapshot.hpp>
#include <tsdf_esdf/surface/surface.hpp>
#include <tsdf_esdf/tsdf/packed_robot_mask.hpp>
#include <tsdf_esdf/tsdf/tsdf_integrator_cached.hpp>
#include <tsdf_esdf/tsdf/tsdf_multiview_fusion.hpp>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_msgs/msg/snapshot_manifest.hpp>
#include <tsdf_esdf_msgs/msg/tsdf_product.hpp>
#include <tsdf_esdf_ros/field_instance_id.hpp>
#include <tsdf_esdf_ros/field_stream_runtime.hpp>
#include <tsdf_esdf_ros/input_mapping.hpp>
#include <tsdf_esdf_ros/robot_mask_history.hpp>
#include <tsdf_esdf_ros/snapshot_manifest_contract.hpp>
#include <tsdf_esdf_ros/tf2_validation.hpp>
#include <variant>
#include <vector>

namespace
{

constexpr double kMillisecondsToNanoseconds = 1e6;
constexpr double kSecondsToNanoseconds = 1e9;
constexpr float kMaskGridTolerance = 1e-6f;

double durationMilliseconds(
  const std::chrono::steady_clock::time_point & begin,
  const std::chrono::steady_clock::time_point & end)
{
  return std::chrono::duration<double, std::milli>(end - begin).count();
}

std::uint64_t computeMaskTargetStampNs(
  const tsdf_esdf_msgs::msg::CaptureProvenance & provenance, std::uint64_t fallback_stamp_ns)
{
  const std::uint64_t first_source_ns =
    tsdf_esdf_ros::timeToNanoseconds(provenance.first_source_stamp);
  const std::uint64_t last_source_ns =
    tsdf_esdf_ros::timeToNanoseconds(provenance.last_source_stamp);
  if (first_source_ns != 0u && last_source_ns >= first_source_ns) {
    return first_source_ns + (last_source_ns - first_source_ns) / 2u;
  }
  return fallback_stamp_ns;
}

class FieldStreamNode final : public rclcpp::Node
{
public:
  FieldStreamNode()
  : Node("tsdf_esdf_field_stream"),
    grid_(
      declare_parameter<int64_t>("grid_nx", 40), declare_parameter<int64_t>("grid_ny", 60),
      declare_parameter<int64_t>("grid_nz", 30),
      static_cast<float>(declare_parameter<double>("voxel_size_m", 0.02)),
      Eigen::Vector3f(
        static_cast<float>(declare_parameter<double>("origin_x_m", 0.0)),
        static_cast<float>(declare_parameter<double>("origin_y_m", -0.6)),
        static_cast<float>(declare_parameter<double>("origin_z_m", -0.01))),
      declare_parameter<std::string>("grid_frame_id", "base_link")),
    truncation_distance_m_(
      static_cast<float>(declare_parameter<double>("tsdf_truncation_distance_m", 0.2))),
    fusion_(truncation_distance_m_),
    esdf_calculator_(tsdf_esdf::EsdfCalculatorWavefront(0.0f)),
    raw_volume_(grid_),
    confirmed_volume_(grid_),
    esdf_volume_(grid_),
    cache_generation_(declare_parameter<int64_t>("cache_generation", 1)),
    calibration_generation_(declare_parameter<int64_t>("calibration_generation", 1)),
    field_instance_label_(declare_parameter<std::string>("field_instance_id", "field")),
    field_instance_id_(tsdf_esdf_ros::make_field_instance_id(field_instance_label_)),
    depth_scale_m_(static_cast<float>(declare_parameter<double>("depth_scale_m", 0.001))),
    max_tf_age_ns_(static_cast<std::uint64_t>(
      declare_parameter<double>("max_tf_age_ms", 500.0) * kMillisecondsToNanoseconds)),
    confirmed_multiview_(declare_parameter<bool>("confirmed_multiview", true)),
    require_robot_mask_(declare_parameter<bool>("require_robot_mask", true)),
    max_robot_mask_age_ns_(static_cast<std::uint64_t>(
      declare_parameter<double>("max_robot_mask_age_ms", 500.0) * kMillisecondsToNanoseconds)),
    max_robot_mask_capture_skew_ns_(static_cast<std::uint64_t>(
      declare_parameter<double>("max_robot_mask_capture_skew_ms", 50.0) *
      kMillisecondsToNanoseconds)),
    robot_model_version_(
      static_cast<std::uint64_t>(declare_parameter<int64_t>("robot_model_version", 1))),
    robot_mask_configuration_version_(static_cast<std::uint64_t>(
      declare_parameter<int64_t>("robot_mask_configuration_version", 1))),
    robot_mask_history_(static_cast<std::uint64_t>(
      std::max(declare_parameter<double>("robot_mask_history_sec", 2.0), 0.001) *
      kSecondsToNanoseconds)),
    tsdf_publisher_(create_publisher<tsdf_esdf_msgs::msg::TsdfProduct>(
      declare_parameter<std::string>("tsdf_topic", "field/tsdf"),
      rclcpp::QoS(1).reliable().durability_volatile())),
    esdf_publisher_(create_publisher<tsdf_esdf_msgs::msg::EsdfProduct>(
      declare_parameter<std::string>("esdf_topic", "field/esdf"),
      rclcpp::QoS(1).reliable().durability_volatile()))
  {
    configureCalculatorAndRates();
    createSubscriptions();
    processing_thread_ = std::thread([this]() { processPendingManifest(); });
    RCLCPP_INFO(
      get_logger(),
      "field stream ready: grid=%ux%ux%u frame=%s esdf_calculator=%s "
      "label=%s field_instance_id=%s",
      static_cast<unsigned>(grid_.nx()), static_cast<unsigned>(grid_.ny()),
      static_cast<unsigned>(grid_.nz()), grid_.frameId().c_str(), esdf_calculator_mode_.c_str(),
      field_instance_label_.c_str(), field_instance_id_.c_str());
  }

  ~FieldStreamNode() override
  {
    {
      std::lock_guard<std::mutex> lock(pending_mutex_);
      stop_processing_ = true;
    }
    pending_condition_.notify_one();
    if (processing_thread_.joinable()) {
      processing_thread_.join();
    }
  }

private:
  void configureCalculatorAndRates()
  {
    esdf_calculator_mode_ = declare_parameter<std::string>("esdf_calculator", "wavefront");
    if (esdf_calculator_mode_ != "wavefront" && esdf_calculator_mode_ != "euclidean") {
      throw std::invalid_argument("esdf_calculator must be 'wavefront' or 'euclidean'");
    }
    if (esdf_calculator_mode_ == "euclidean") {
      esdf_calculator_.emplace<tsdf_esdf::EsdfCalculatorEuclidean>(0.0f);
    }
    const double max_update_rate_hz = declare_parameter<double>("max_update_rate_hz", 15.0);
    telemetry_period_ms_ = declare_parameter<std::int64_t>("telemetry_period_ms", 1000);
    if (
      cache_generation_ == 0u || calibration_generation_ == 0u || depth_scale_m_ <= 0.0f ||
      max_tf_age_ns_ == 0u || max_robot_mask_age_ns_ == 0u ||
      max_robot_mask_capture_skew_ns_ == 0u || robot_model_version_ == 0u ||
      robot_mask_configuration_version_ == 0u || !std::isfinite(max_update_rate_hz) ||
      max_update_rate_hz < 0.0 || telemetry_period_ms_ <= 0) {
      throw std::invalid_argument("field stream configuration is invalid");
    }
    minimum_update_period_ns_ =
      max_update_rate_hz == 0.0
        ? 0u
        : static_cast<std::uint64_t>(kSecondsToNanoseconds / max_update_rate_hz);
    minimum_update_period_ = std::chrono::nanoseconds(minimum_update_period_ns_);
  }

  void createSubscriptions()
  {
    robot_mask_subscription_ = create_subscription<robot_geometry_mask_msgs::msg::DenseRobotMask>(
      declare_parameter<std::string>("robot_mask_topic", "/robot_geometry/mask"),
      rclcpp::QoS(64).best_effort().durability_volatile(),
      [this](robot_geometry_mask_msgs::msg::DenseRobotMask::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        robot_mask_history_.insert(std::move(message));
      });
    snapshot_subscription_ = create_subscription<tsdf_esdf_msgs::msg::SnapshotManifest>(
      declare_parameter<std::string>("manifest_topic", "snapshot/manifest"),
      rclcpp::QoS(1).reliable().durability_volatile(),
      [this](tsdf_esdf_msgs::msg::SnapshotManifest::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        if (pending_manifest_) {
          ++coalesced_manifests_;
        }
        pending_manifest_ = std::move(message);
        received_manifests_.fetch_add(1u, std::memory_order_relaxed);
        pending_condition_.notify_one();
      });
  }

  void processPendingManifest()
  {
    std::unique_lock<std::mutex> lock(pending_mutex_);
    while (!stop_processing_) {
      pending_condition_.wait(
        lock, [this]() { return stop_processing_ || pending_manifest_ != nullptr; });
      if (stop_processing_) {
        break;
      }
      const auto next_allowed = last_processed_steady_ == std::chrono::steady_clock::time_point{}
                                  ? std::chrono::steady_clock::now()
                                  : last_processed_steady_ + minimum_update_period_;
      if (std::chrono::steady_clock::now() < next_allowed) {
        pending_condition_.wait_until(lock, next_allowed, [this]() { return stop_processing_; });
        if (stop_processing_) {
          break;
        }
      }
      auto manifest = std::move(pending_manifest_);
      last_processed_steady_ = std::chrono::steady_clock::now();
      processed_manifests_.fetch_add(1u, std::memory_order_relaxed);
      lock.unlock();
      processManifest(*manifest);
      lock.lock();
    }
  }

  void resetOnProviderEpochChange(std::uint64_t capture_sequence_epoch)
  {
    if (active_provider_epoch_ != 0u && capture_sequence_epoch != active_provider_epoch_) {
      raw_volume_.reset();
      confirmed_volume_.reset();
      esdf_volume_.reset();
      camera_caches_.clear();
      stream_runtime_.resetForReconnect();
      runtime_configured_ = false;
    }
    active_provider_epoch_ = capture_sequence_epoch;
  }

  tsdf_esdf::FieldProductMetadata buildBaseMetadata(
    const tsdf_esdf_msgs::msg::SnapshotManifest & manifest) const
  {
    tsdf_esdf::FieldProductMetadata metadata;
    metadata.sequence = manifest.provenance.capture_sequence;
    metadata.provider_instance_id = manifest.provenance.provider_instance_id;
    metadata.capture_sequence_epoch = manifest.provenance.capture_sequence_epoch;
    metadata.tf_snapshot_sequence = manifest.provenance.tf_snapshot_sequence;
    metadata.timestamp_nanoseconds =
      tsdf_esdf_ros::timeToNanoseconds(manifest.provenance.capture_stamp);
    metadata.source_frame_id = grid_.frameId();
    metadata.grid_frame_id = grid_.frameId();
    metadata.nx = grid_.nx();
    metadata.ny = grid_.ny();
    metadata.nz = grid_.nz();
    metadata.voxel_size_m = grid_.voxelSize();
    metadata.origin_m = {{grid_.origin().x(), grid_.origin().y(), grid_.origin().z()}};
    metadata.configuration_version = tsdf_esdf::gridConfigurationFingerprint(grid_);
    if (metadata.configuration_version == 0u) {
      throw std::invalid_argument("field grid configuration fingerprint is invalid");
    }
    metadata.camera_calibration_version = calibration_generation_;
    return metadata;
  }

  void mapManifestInputs(
    const tsdf_esdf_msgs::msg::SnapshotManifest & manifest,
    std::vector<tsdf_esdf::ConstDepthImageView> * depths,
    std::vector<tsdf_esdf::CameraModel> * cameras, tsdf_esdf::FieldProductMetadata * metadata) const
  {
    depths->reserve(manifest.observations.size());
    cameras->reserve(manifest.observations.size());
    for (std::size_t index = 0u; index < manifest.observations.size(); ++index) {
      const auto & observation = manifest.observations[index];
      const auto & calibration = manifest.calibrations[index];
      if (
        observation.camera_id != calibration.camera_id ||
        observation.depth_to_reference_transform.header.frame_id != grid_.frameId() ||
        observation.depth_to_reference_transform.child_frame_id != calibration.depth_frame_id) {
        throw std::invalid_argument("manifest camera, calibration, or transform mismatch");
      }
      depths->push_back(tsdf_esdf_ros::mapDepthImageView(observation.depth, depth_scale_m_));
      const auto transform = tsdf_esdf_ros::mapTf2Transform(
        observation.depth_to_reference_transform, grid_.frameId(), calibration.depth_frame_id,
        observation.depth.source_stamp, max_tf_age_ns_, manifest.provenance.tf_snapshot_sequence);
      auto grid_calibration = calibration;
      grid_calibration.color_frame_id = grid_.frameId();
      cameras->push_back(
        tsdf_esdf_ros::mapCameraCalibration(grid_calibration, transform.transform));
      metadata->camera_frame_ids.push_back(observation.depth.source_frame_id);
      metadata->camera_timestamps_nanoseconds.push_back(
        tsdf_esdf_ros::timeToNanoseconds(observation.depth.source_stamp));
      metadata->camera_sequences.push_back(observation.depth.source_sequence);
    }
    if (cameras->size() != depths->size()) {
      throw std::invalid_argument("manifest mapping is incomplete");
    }
  }

  void refreshCameraCaches(
    const std::vector<tsdf_esdf::CameraModel> & cameras,
    const std::vector<tsdf_esdf::ConstDepthImageView> & depths)
  {
    if (camera_caches_.size() != cameras.size()) {
      camera_caches_.clear();
      camera_caches_.reserve(cameras.size());
      for (std::size_t index = 0u; index < cameras.size(); ++index) {
        camera_caches_.emplace_back(grid_, cameras[index], depths[index]);
      }
      return;
    }
    for (std::size_t index = 0u; index < cameras.size(); ++index) {
      if (!camera_caches_[index].matches(grid_, cameras[index], depths[index])) {
        camera_caches_[index] = tsdf_esdf::TsdfCameraCache(grid_, cameras[index], depths[index]);
      }
    }
  }

  tsdf_esdf::TsdfMultiViewStats integrateSnapshot(
    const std::vector<tsdf_esdf::ConstDepthImageView> & depths,
    const std::vector<tsdf_esdf::CameraModel> & cameras)
  {
    if (confirmed_multiview_) {
      return fusion_.integrateSnapshotCached(
        depths, cameras, camera_caches_, &raw_volume_, &confirmed_volume_);
    }
    tsdf_esdf::TsdfMultiViewStats fusion_stats;
    raw_volume_.reset();
    confirmed_volume_.reset();
    const tsdf_esdf::TsdfIntegratorCached integrator(truncation_distance_m_);
    for (std::size_t index = 0u; index < depths.size(); ++index) {
      const tsdf_esdf::TsdfIntegrationStats stats =
        integrator.integrate(depths[index], camera_caches_[index], &raw_volume_);
      fusion_stats.integration.projected_voxels += stats.projected_voxels;
      fusion_stats.integration.valid_depth_samples += stats.valid_depth_samples;
      fusion_stats.integration.updated_voxels += stats.updated_voxels;
    }
    std::copy(
      raw_volume_.tsdfData(), raw_volume_.tsdfData() + raw_volume_.size(),
      confirmed_volume_.tsdfData());
    std::copy(
      raw_volume_.weightData(), raw_volume_.weightData() + raw_volume_.size(),
      confirmed_volume_.weightData());
    std::copy(
      raw_volume_.flagsData(), raw_volume_.flagsData() + raw_volume_.size(),
      confirmed_volume_.flagsData());
    fusion_stats.confirmed_voxels = raw_volume_.size();
    return fusion_stats;
  }

  std::array<std::size_t, 5> countCameraSupport() const
  {
    std::array<std::size_t, 5> support_counts{{0u, 0u, 0u, 0u, 0u}};
    if (!confirmed_multiview_) {
      return support_counts;
    }
    for (std::size_t index = 0u; index < grid_.voxelCount(); ++index) {
      const std::uint8_t support_mask = fusion_.cameraSupport(index);
      std::size_t support = 0u;
      for (std::uint8_t bit = 0x01u; bit != 0u; bit <<= 1u) {
        if ((support_mask & bit) != 0u) {
          ++support;
        }
      }
      ++support_counts[support <= 4u ? support : 4u];
    }
    return support_counts;
  }

  void ensureRuntimeConfigured()
  {
    if (runtime_configured_) {
      return;
    }
    stream_runtime_.configure(
      grid_, cache_generation_, truncation_distance_m_,
      [this](
        const tsdf_esdf_msgs::msg::TsdfProduct & tsdf,
        const tsdf_esdf_msgs::msg::EsdfProduct & esdf) {
        tsdf_publisher_->publish(tsdf);
        esdf_publisher_->publish(esdf);
      });
    stream_runtime_.activate();
    runtime_configured_ = true;
  }

  void processManifest(const tsdf_esdf_msgs::msg::SnapshotManifest & manifest)
  {
    const auto timing_start = std::chrono::steady_clock::now();
    const std::int64_t callback_start_ros_ns = get_clock()->now().nanoseconds();
    try {
      tsdf_esdf_ros::validateSnapshotManifestContract(manifest, grid_.frameId());
      if (
        manifest.schema_version != 1u || manifest.provenance.capture_sequence == 0u ||
        manifest.observations.empty() ||
        manifest.observations.size() != manifest.calibrations.size()) {
        throw std::invalid_argument("manifest schema or observation set is invalid");
      }
      const auto validation_end = std::chrono::steady_clock::now();
      if (manifest.provenance.capture_sequence_epoch == 0u || manifest.pool_uuid.empty()) {
        throw std::invalid_argument("manifest epoch or pool identity is missing");
      }
      resetOnProviderEpochChange(manifest.provenance.capture_sequence_epoch);

      std::vector<tsdf_esdf::ConstDepthImageView> depths;
      std::vector<tsdf_esdf::CameraModel> cameras;
      tsdf_esdf::FieldProductMetadata metadata = buildBaseMetadata(manifest);
      mapManifestInputs(manifest, &depths, &cameras, &metadata);
      const auto mapping_end = std::chrono::steady_clock::now();

      refreshCameraCaches(cameras, depths);
      const auto cache_end = std::chrono::steady_clock::now();
      if (camera_caches_.size() != depths.size() || camera_caches_.size() != cameras.size()) {
        throw std::logic_error("cached TSDF camera state is incomplete");
      }

      const tsdf_esdf::TsdfMultiViewStats fusion_stats = integrateSnapshot(depths, cameras);
      const auto fusion_end = std::chrono::steady_clock::now();

      const std::uint64_t mask_target_stamp_ns =
        computeMaskTargetStampNs(manifest.provenance, metadata.timestamp_nanoseconds);
      double mask_skew_ms = 0.0;
      std::size_t mask_history_size = 0u;
      applyRobotMask(mask_target_stamp_ns, &metadata, &mask_skew_ms, &mask_history_size);
      const auto support_counts = countCameraSupport();

      std::visit(
        [this](auto & calculator) { calculator.calculate(confirmed_volume_, &esdf_volume_); },
        esdf_calculator_);
      const auto esdf_end = std::chrono::steady_clock::now();

      tsdf_esdf::Surface surface;
      metadata.tsdf_count = grid_.voxelCount();
      metadata.weight_count = grid_.voxelCount();
      metadata.tsdf_flags_count = grid_.voxelCount();
      metadata.esdf_count = grid_.voxelCount();
      metadata.esdf_flags_count = grid_.voxelCount();
      tsdf_esdf::FieldSnapshot snapshot(confirmed_volume_, esdf_volume_, surface, metadata);
      ensureRuntimeConfigured();
      if (!stream_runtime_.process(
            snapshot, field_instance_id_, manifest.provenance.capture_stamp)) {
        RCLCPP_WARN(
          get_logger(), "dropped manifest sequence=%lu: %s",
          static_cast<unsigned long>(manifest.provenance.capture_sequence),
          stream_runtime_.lastError().c_str());
      } else {
        last_processed_capture_stamp_ns_ = metadata.timestamp_nanoseconds;
      }

      const auto timing_end = std::chrono::steady_clock::now();
      logTelemetry(
        manifest, depths.size(), callback_start_ros_ns, timing_start, validation_end, mapping_end,
        cache_end, fusion_end, esdf_end, timing_end, mask_skew_ms, mask_history_size, fusion_stats,
        support_counts);
    } catch (const std::exception & error) {
      RCLCPP_WARN(get_logger(), "rejected SnapshotManifest: %s", error.what());
    }
  }

  void logTelemetry(
    const tsdf_esdf_msgs::msg::SnapshotManifest & manifest, std::size_t camera_count,
    std::int64_t callback_start_ros_ns, const std::chrono::steady_clock::time_point & timing_start,
    const std::chrono::steady_clock::time_point & validation_end,
    const std::chrono::steady_clock::time_point & mapping_end,
    const std::chrono::steady_clock::time_point & cache_end,
    const std::chrono::steady_clock::time_point & fusion_end,
    const std::chrono::steady_clock::time_point & esdf_end,
    const std::chrono::steady_clock::time_point & timing_end, double mask_skew_ms,
    std::size_t mask_history_size, const tsdf_esdf::TsdfMultiViewStats & fusion_stats,
    const std::array<std::size_t, 5> & support_counts)
  {
    const std::int64_t capture_stamp_ns =
      tsdf_esdf_ros::timeToNanoseconds(manifest.provenance.capture_stamp);
    const std::int64_t manifest_publish_stamp_ns =
      tsdf_esdf_ros::timeToNanoseconds(manifest.provenance.manifest_publish_stamp);
    const double transport_ms =
      static_cast<double>(callback_start_ros_ns - manifest_publish_stamp_ns) /
      kMillisecondsToNanoseconds;
    const double output_age_ms =
      static_cast<double>(get_clock()->now().nanoseconds() - capture_stamp_ns) /
      kMillisecondsToNanoseconds;
    const double validation_ms = durationMilliseconds(timing_start, validation_end);
    const double mapping_ms = durationMilliseconds(validation_end, mapping_end);
    const double cache_ms = durationMilliseconds(mapping_end, cache_end);
    const double fusion_ms = durationMilliseconds(cache_end, fusion_end);
    const double esdf_ms = durationMilliseconds(fusion_end, esdf_end);
    const double stream_ms = durationMilliseconds(esdf_end, timing_end);
    const double total_ms = durationMilliseconds(timing_start, timing_end);
    const auto seq = static_cast<unsigned long>(manifest.provenance.capture_sequence);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), telemetry_period_ms_,
      "P1 telemetry sequence=%lu cameras=%zu callback_ms=%.3f "
      "validation_ms=%.3f mapping_ms=%.3f cache_ms=%.3f fusion_ms=%.3f "
      "esdf_ms=%.3f stream_ms=%.3f transport_ms=%.3f output_age_ms=%.1f "
      "mask_skew_ms=%.1f mask_history=%zu received=%lu processed=%lu "
      "coalesced=%lu",
      seq, camera_count, total_ms, validation_ms, mapping_ms, cache_ms, fusion_ms, esdf_ms,
      stream_ms, transport_ms, output_age_ms, mask_skew_ms, mask_history_size,
      static_cast<unsigned long>(received_manifests_),
      static_cast<unsigned long>(processed_manifests_),
      static_cast<unsigned long>(coalesced_manifests_));
    RCLCPP_DEBUG(
      get_logger(),
      "P1 fusion sequence=%lu cameras=%lu projected_voxels=%lu "
      "valid_depth_samples=%lu updated_voxels=%lu confirmed_voxels=%lu "
      "rejected_voxels=%lu sign_conflict_voxels=%lu mode=%s",
      seq, static_cast<unsigned long>(camera_count),
      static_cast<unsigned long>(fusion_stats.integration.projected_voxels),
      static_cast<unsigned long>(fusion_stats.integration.valid_depth_samples),
      static_cast<unsigned long>(fusion_stats.integration.updated_voxels),
      static_cast<unsigned long>(fusion_stats.confirmed_voxels),
      static_cast<unsigned long>(fusion_stats.rejected_voxels),
      static_cast<unsigned long>(fusion_stats.sign_conflict_voxels),
      confirmed_multiview_ ? "cached_confirmed_multiview" : "cached_single_volume");
    RCLCPP_DEBUG(
      get_logger(),
      "P1 support sequence=%lu support0=%lu support1=%lu "
      "support2=%lu support3=%lu support4=%lu",
      seq, static_cast<unsigned long>(support_counts[0]),
      static_cast<unsigned long>(support_counts[1]), static_cast<unsigned long>(support_counts[2]),
      static_cast<unsigned long>(support_counts[3]), static_cast<unsigned long>(support_counts[4]));
  }

  void validateRobotMaskGeometry(
    const robot_geometry_mask_msgs::msg::DenseRobotMask & message) const
  {
    const auto & origin = grid_.origin();
    const std::size_t expected_bytes = (grid_.voxelCount() + 7u) / 8u;
    if (
      message.encoding != message.ENCODING_BITPACKED_LSB0 ||
      message.header.frame_id != grid_.frameId() ||
      message.size_x != static_cast<std::uint32_t>(grid_.nx()) ||
      message.size_y != static_cast<std::uint32_t>(grid_.ny()) ||
      message.size_z != static_cast<std::uint32_t>(grid_.nz()) ||
      std::abs(message.voxel_size - grid_.voxelSize()) > kMaskGridTolerance ||
      std::abs(static_cast<float>(message.origin.x) - origin.x()) > kMaskGridTolerance ||
      std::abs(static_cast<float>(message.origin.y) - origin.y()) > kMaskGridTolerance ||
      std::abs(static_cast<float>(message.origin.z) - origin.z()) > kMaskGridTolerance ||
      message.data.size() != expected_bytes) {
      throw std::invalid_argument("robot mask does not match the TSDF grid");
    }
    if (
      grid_.voxelCount() % 8u != 0u && !message.data.empty() &&
      (message.data.back() & static_cast<std::uint8_t>(0xffu << (grid_.voxelCount() % 8u))) != 0u) {
      throw std::invalid_argument("robot mask has non-zero padding bits");
    }
  }

  void applyRobotMask(
    std::uint64_t capture_stamp_nanoseconds, tsdf_esdf::FieldProductMetadata * metadata,
    double * mask_skew_ms, std::size_t * mask_history_size)
  {
    tsdf_esdf_ros::RobotMaskLookupResult lookup;
    bool found = false;
    {
      std::lock_guard<std::mutex> lock(pending_mutex_);
      *mask_history_size = robot_mask_history_.size();
      found = robot_mask_history_.findNearest(capture_stamp_nanoseconds, &lookup);
    }
    if (!found || !lookup.mask) {
      if (require_robot_mask_) {
        throw std::runtime_error("robot mask has not been received");
      }
      return;
    }
    const auto & message = *lookup.mask;
    const std::uint64_t mask_stamp_ns = lookup.mask_stamp_nanoseconds;
    const std::uint64_t generated_stamp_ns =
      tsdf_esdf_ros::timeToNanoseconds(message.generated_stamp);
    const std::uint64_t now_ns = static_cast<std::uint64_t>(get_clock()->now().nanoseconds());
    *mask_skew_ms =
      static_cast<double>(lookup.signed_skew_nanoseconds) / kMillisecondsToNanoseconds;

    validateRobotMaskGeometry(message);
    if (message.sequence == 0u || mask_stamp_ns == 0u || generated_stamp_ns == 0u) {
      throw std::invalid_argument("robot mask provenance is incomplete");
    }
    if (
      now_ns > lookup.latest_stamp_nanoseconds &&
      now_ns - lookup.latest_stamp_nanoseconds > max_robot_mask_age_ns_) {
      throw std::invalid_argument("robot mask stream is stale");
    }
    if (lookup.abs_skew_nanoseconds > max_robot_mask_capture_skew_ns_) {
      throw std::invalid_argument("robot mask is capture-misaligned");
    }

    const std::vector<std::uint8_t> packed(message.data.begin(), message.data.end());
    tsdf_esdf::decodePackedRobotMask(grid_, packed).apply(&confirmed_volume_);
    metadata->robot_mask_applied = true;
    metadata->robot_model_version = robot_model_version_;
    metadata->mask_configuration_version = robot_mask_configuration_version_;
    metadata->mask_joint_state_timestamp_nanoseconds = mask_stamp_ns;
    metadata->mask_joint_state_sequence = message.sequence;
    metadata->mask_generated_timestamp_nanoseconds = generated_stamp_ns;
    metadata->mask_sequence = message.sequence;
  }

  tsdf_esdf::Grid grid_;
  float truncation_distance_m_;
  tsdf_esdf::TsdfMultiViewFusion fusion_;
  std::variant<tsdf_esdf::EsdfCalculatorWavefront, tsdf_esdf::EsdfCalculatorEuclidean>
    esdf_calculator_;
  std::string esdf_calculator_mode_;
  tsdf_esdf::TsdfVolume raw_volume_;
  tsdf_esdf::TsdfVolume confirmed_volume_;
  tsdf_esdf::EsdfVolume esdf_volume_;
  std::vector<tsdf_esdf::TsdfCameraCache, Eigen::aligned_allocator<tsdf_esdf::TsdfCameraCache>>
    camera_caches_;
  tsdf_esdf_ros::OwnedFieldStreamRuntime stream_runtime_;
  bool runtime_configured_{false};
  std::uint64_t cache_generation_;
  std::uint64_t calibration_generation_;
  const std::string field_instance_label_;
  const std::string field_instance_id_;
  float depth_scale_m_;
  std::uint64_t max_tf_age_ns_;
  bool confirmed_multiview_;
  bool require_robot_mask_;
  std::uint64_t max_robot_mask_age_ns_;
  std::uint64_t max_robot_mask_capture_skew_ns_;
  std::uint64_t robot_model_version_;
  std::uint64_t robot_mask_configuration_version_;
  tsdf_esdf_ros::RobotMaskHistory robot_mask_history_;
  std::uint64_t minimum_update_period_ns_{0u};
  std::chrono::nanoseconds minimum_update_period_{0};
  std::chrono::steady_clock::time_point last_processed_steady_{};
  std::int64_t telemetry_period_ms_{1000};
  std::uint64_t last_processed_capture_stamp_ns_{0u};
  std::uint64_t active_provider_epoch_{0u};
  rclcpp::Subscription<robot_geometry_mask_msgs::msg::DenseRobotMask>::SharedPtr
    robot_mask_subscription_;
  rclcpp::Subscription<tsdf_esdf_msgs::msg::SnapshotManifest>::SharedPtr snapshot_subscription_;
  std::mutex pending_mutex_;
  std::condition_variable pending_condition_;
  std::thread processing_thread_;
  bool stop_processing_{false};
  tsdf_esdf_msgs::msg::SnapshotManifest::ConstSharedPtr pending_manifest_;
  std::atomic<std::uint64_t> received_manifests_{0u};
  std::atomic<std::uint64_t> processed_manifests_{0u};
  std::atomic<std::uint64_t> coalesced_manifests_{0u};
  rclcpp::Publisher<tsdf_esdf_msgs::msg::TsdfProduct>::SharedPtr tsdf_publisher_;
  rclcpp::Publisher<tsdf_esdf_msgs::msg::EsdfProduct>::SharedPtr esdf_publisher_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FieldStreamNode>());
  rclcpp::shutdown();
  return 0;
}

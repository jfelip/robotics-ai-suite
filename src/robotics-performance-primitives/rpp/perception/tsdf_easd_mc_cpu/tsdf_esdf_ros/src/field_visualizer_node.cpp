// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <stdexcept>
#include <string>
#include <tsdf_esdf_msgs/msg/esdf_product.hpp>
#include <tsdf_esdf_msgs/msg/tsdf_product.hpp>
#include <tsdf_esdf_ros/field_visualizer.hpp>
#include <tsdf_esdf_ros/visual_style_manifest.hpp>
#include <utility>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

namespace
{

constexpr std::size_t kMaxPendingProducts = 16u;
constexpr int kWarningThrottleMs = 5000;
constexpr float kColorChannelScale = 255.0f;

constexpr std::array<std::pair<int, int>, 12> kCubeEdges = {{
  {0, 1},
  {1, 2},
  {2, 3},
  {3, 0},
  {4, 5},
  {5, 6},
  {6, 7},
  {7, 4},
  {0, 4},
  {1, 5},
  {2, 6},
  {3, 7},
}};

geometry_msgs::msg::Point makePoint(double x, double y, double z)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  point.z = z;
  return point;
}

struct GridLayoutCache
{
  bool valid{false};
  std::uint32_t nx{0u};
  std::uint32_t ny{0u};
  std::uint32_t nz{0u};
  float voxel_size_m{0.0f};
  double origin_x{0.0};
  double origin_y{0.0};
  double origin_z{0.0};
  std::string frame_id;
  std::uint32_t decimation{0u};
  std::vector<double> center_x;
  std::vector<double> center_y;
  std::vector<double> center_z;
};

class FieldVisualizerNode final : public rclcpp::Node
{
public:
  FieldVisualizerNode() : Node("tsdf_esdf_field_visualizer")
  {
    const auto tsdf_topic = declare_parameter<std::string>("tsdf_topic", "field/tsdf");
    const auto esdf_topic = declare_parameter<std::string>("esdf_topic", "field/esdf");
    marker_topic_ = declare_parameter<std::string>("marker_topic", "field/markers");
    const auto max_samples = declare_parameter<int64_t>("max_samples", 0);
    const auto decimation = declare_parameter<int64_t>("decimation", 1);
    const auto show_unseen = declare_parameter<bool>("show_unseen", false);
    visualization_time_budget_ms_ = declare_parameter<double>("visualization_time_budget_ms", 50.0);
    show_voxels_ = declare_parameter<bool>("show_voxels", false);
    show_observed_points_ = declare_parameter<bool>("show_observed_points", false);
    const auto style_manifest_path = declare_parameter<std::string>("style_manifest", "");
    try {
      styles_ = tsdf_esdf_ros::VisualStyleManifest::fromFile(style_manifest_path);
    } catch (const std::exception & error) {
      throw std::invalid_argument("failed to load style_manifest: " + std::string(error.what()));
    }
    if (
      max_samples < 0 || decimation <= 0 || !std::isfinite(visualization_time_budget_ms_) ||
      visualization_time_budget_ms_ < 0.0) {
      throw std::invalid_argument(
        "max_samples must be non-negative, decimation must be positive, "
        "and visualization_time_budget_ms must be finite and non-negative");
    }
    render_config_.max_samples = static_cast<std::size_t>(max_samples);
    render_config_.decimation = static_cast<std::uint32_t>(decimation);
    render_config_.show_unseen = show_unseen;

    createLayerPublishers();
    tsdf_subscription_ = create_subscription<tsdf_esdf_msgs::msg::TsdfProduct>(
      tsdf_topic, rclcpp::QoS(1).reliable(),
      [this](tsdf_esdf_msgs::msg::TsdfProduct::ConstSharedPtr message) {
        if (!hasVisualizationSubscribers()) {
          pending_tsdf_.clear();
          pending_esdf_.clear();
          return;
        }
        pending_tsdf_[message->product_sequence] = message;
        tryPublishPairs();
      });
    esdf_subscription_ = create_subscription<tsdf_esdf_msgs::msg::EsdfProduct>(
      esdf_topic, rclcpp::QoS(1).reliable(),
      [this](tsdf_esdf_msgs::msg::EsdfProduct::ConstSharedPtr message) {
        if (!hasVisualizationSubscribers()) {
          pending_tsdf_.clear();
          pending_esdf_.clear();
          return;
        }
        pending_esdf_[message->product_sequence] = message;
        tryPublishPairs();
      });
  }

private:
  void createLayerPublishers()
  {
    const auto marker_qos = rclcpp::QoS(1).reliable().durability_volatile();
    const std::array<std::pair<const char *, const char *>, 9> layers = {{
      {"esdf_near_surface", "/near_surface"},
      {"esdf_occupied", "/occupied"},
      {"esdf_free", "/free"},
      {"non_empty", "/non_empty"},
      {"robot_mask", "/robot_mask"},
      {"esdf_flags", "/esdf_flags"},
      {"grid_bounds", "/grid_bounds"},
      {"observed_points", "/observed_points"},
      {"grid_origin", "/origin"},
    }};
    for (const auto & entry : layers) {
      layer_publishers_[entry.first] =
        create_publisher<visualization_msgs::msg::Marker>(marker_topic_ + entry.second, marker_qos);
    }
  }

  bool hasVisualizationSubscribers() const
  {
    for (const auto & entry : layer_publishers_) {
      if (entry.second->get_subscription_count() > 0u) {
        return true;
      }
    }
    return false;
  }

  bool hasLayerSubscribers(const std::string & name) const
  {
    const auto it = layer_publishers_.find(name);
    return it != layer_publishers_.end() && it->second->get_subscription_count() > 0u;
  }

  void publishLayer(const std::string & name, visualization_msgs::msg::Marker marker)
  {
    const auto it = layer_publishers_.find(name);
    if (it != layer_publishers_.end()) {
      it->second->publish(std::move(marker));
    }
  }

  void deleteLayer(const std::string & name, int id, const std_msgs::msg::Header & header)
  {
    if (!hasLayerSubscribers(name)) {
      return;
    }
    visualization_msgs::msg::Marker marker;
    marker.header = header;
    marker.ns = name;
    marker.id = id;
    marker.action = visualization_msgs::msg::Marker::DELETE;
    publishLayer(name, std::move(marker));
  }

  void ensureGridLayoutCache(const tsdf_esdf_msgs::msg::GridMetadata & grid)
  {
    if (
      grid_layout_cache_.valid && grid_layout_cache_.nx == grid.nx &&
      grid_layout_cache_.ny == grid.ny && grid_layout_cache_.nz == grid.nz &&
      grid_layout_cache_.voxel_size_m == grid.voxel_size_m &&
      grid_layout_cache_.origin_x == grid.origin_m.x &&
      grid_layout_cache_.origin_y == grid.origin_m.y &&
      grid_layout_cache_.origin_z == grid.origin_m.z &&
      grid_layout_cache_.frame_id == grid.frame_id &&
      grid_layout_cache_.decimation == render_config_.decimation) {
      return;
    }
    grid_layout_cache_.valid = true;
    grid_layout_cache_.nx = grid.nx;
    grid_layout_cache_.ny = grid.ny;
    grid_layout_cache_.nz = grid.nz;
    grid_layout_cache_.voxel_size_m = grid.voxel_size_m;
    grid_layout_cache_.origin_x = grid.origin_m.x;
    grid_layout_cache_.origin_y = grid.origin_m.y;
    grid_layout_cache_.origin_z = grid.origin_m.z;
    grid_layout_cache_.frame_id = grid.frame_id;
    grid_layout_cache_.decimation = render_config_.decimation;
    grid_layout_cache_.center_x.resize(grid.nx);
    grid_layout_cache_.center_y.resize(grid.ny);
    grid_layout_cache_.center_z.resize(grid.nz);
    for (std::uint32_t x = 0u; x < grid.nx; ++x) {
      grid_layout_cache_.center_x[x] =
        grid.origin_m.x + (static_cast<double>(x) + 0.5) * grid.voxel_size_m;
    }
    for (std::uint32_t y = 0u; y < grid.ny; ++y) {
      grid_layout_cache_.center_y[y] =
        grid.origin_m.y + (static_cast<double>(y) + 0.5) * grid.voxel_size_m;
    }
    for (std::uint32_t z = 0u; z < grid.nz; ++z) {
      grid_layout_cache_.center_z[z] =
        grid.origin_m.z + (static_cast<double>(z) + 0.5) * grid.voxel_size_m;
    }
  }

  bool extractLatestProductPair(
    tsdf_esdf_msgs::msg::TsdfProduct::ConstSharedPtr * tsdf_out,
    tsdf_esdf_msgs::msg::EsdfProduct::ConstSharedPtr * esdf_out)
  {
    while (pending_tsdf_.size() > kMaxPendingProducts) {
      pending_tsdf_.erase(pending_tsdf_.begin());
    }
    while (pending_esdf_.size() > kMaxPendingProducts) {
      pending_esdf_.erase(pending_esdf_.begin());
    }
    if (pending_tsdf_.empty() || pending_esdf_.empty()) {
      return false;
    }

    std::uint64_t latest_common_sequence = 0u;
    bool found = false;
    for (auto it = pending_tsdf_.rbegin(); it != pending_tsdf_.rend(); ++it) {
      if (pending_esdf_.find(it->first) != pending_esdf_.end()) {
        latest_common_sequence = it->first;
        found = true;
        break;
      }
    }
    if (!found) {
      if (pending_tsdf_.rbegin()->first < pending_esdf_.begin()->first) {
        pending_tsdf_.clear();
      } else if (pending_esdf_.rbegin()->first < pending_tsdf_.begin()->first) {
        pending_esdf_.clear();
      }
      return false;
    }

    *tsdf_out = pending_tsdf_.at(latest_common_sequence);
    *esdf_out = pending_esdf_.at(latest_common_sequence);
    pending_tsdf_.erase(pending_tsdf_.begin(), pending_tsdf_.upper_bound(latest_common_sequence));
    pending_esdf_.erase(pending_esdf_.begin(), pending_esdf_.upper_bound(latest_common_sequence));
    return true;
  }

  void publishSemanticVoxelLayers(
    const tsdf_esdf_msgs::msg::TsdfProduct & tsdf, const tsdf_esdf_msgs::msg::EsdfProduct & esdf,
    std::size_t voxel_count, const std_msgs::msg::Header & header)
  {
    const auto occupied_flag = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Occupied);
    const auto near_surface_flag = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::NearSurface);
    const auto invalid_flag = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Invalid);
    const auto robot_mask_flag = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::RobotMask);
    const std::size_t unlimited = std::numeric_limits<std::size_t>::max();
    const std::size_t capped_limit =
      render_config_.max_samples == 0u ? unlimited : render_config_.max_samples;

    struct SemanticLayer
    {
      SemanticLayer(
        const char * layer_name, int layer_id, const tsdf_esdf_ros::VisualStyle * layer_style,
        std::size_t limit)
      : name(layer_name), id(layer_id), style(layer_style), sample_limit(limit)
      {
      }

      const char * name;
      int id;
      const tsdf_esdf_ros::VisualStyle * style;
      std::size_t sample_limit;
      std::size_t sampled_voxels{0u};
      visualization_msgs::msg::Marker marker;
      bool active{false};
    };

    std::array<SemanticLayer, 4> layers{{
      SemanticLayer("esdf_near_surface", 10, &styles_.near_surface, unlimited),
      SemanticLayer("esdf_occupied", 11, &styles_.occupied, capped_limit),
      SemanticLayer("non_empty", 13, &styles_.non_empty, unlimited),
      SemanticLayer("robot_mask", 15, &styles_.robot_mask, capped_limit),
    }};

    bool any_active = false;
    for (auto & layer : layers) {
      if (!hasLayerSubscribers(layer.name)) {
        continue;
      }
      layer.active = layer.style->enabled;
      any_active = any_active || layer.active;
      layer.marker.header = header;
      layer.marker.ns = layer.name;
      layer.marker.id = layer.id;
      layer.marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
      layer.marker.action = layer.active ? visualization_msgs::msg::Marker::ADD
                                         : visualization_msgs::msg::Marker::DELETE;
      layer.marker.scale.x = tsdf.grid.voxel_size_m * layer.style->scale;
      layer.marker.scale.y = layer.marker.scale.x;
      layer.marker.scale.z = layer.marker.scale.x;
      layer.marker.color.r = layer.style->r / kColorChannelScale;
      layer.marker.color.g = layer.style->g / kColorChannelScale;
      layer.marker.color.b = layer.style->b / kColorChannelScale;
      layer.marker.color.a = layer.style->a / kColorChannelScale;
      layer.marker.points.reserve(voxel_count);
    }

    if (any_active) {
      const std::size_t row_stride = tsdf.grid.nx;
      const std::size_t plane_stride = row_stride * static_cast<std::size_t>(tsdf.grid.ny);
      for (std::uint32_t z = 0u; z < tsdf.grid.nz; ++z) {
        const std::size_t plane_base = plane_stride * z;
        for (std::uint32_t y = 0u; y < tsdf.grid.ny; ++y) {
          const std::size_t row_base = plane_base + row_stride * y;
          for (std::uint32_t x = 0u; x < tsdf.grid.nx; ++x) {
            const std::size_t index = row_base + x;
            const std::uint8_t esdf_flags = esdf.flags[index];
            const bool valid_observed =
              tsdf.weights[index] != 0u && (esdf_flags & invalid_flag) == 0u;
            const auto point = makePoint(
              grid_layout_cache_.center_x[x], grid_layout_cache_.center_y[y],
              grid_layout_cache_.center_z[z]);
            if (
              layers[0].active && layers[0].sampled_voxels < layers[0].sample_limit &&
              valid_observed && (esdf_flags & near_surface_flag) != 0u) {
              layers[0].marker.points.push_back(point);
              ++layers[0].sampled_voxels;
            }
            if (
              layers[1].active && layers[1].sampled_voxels < layers[1].sample_limit &&
              valid_observed && (esdf_flags & occupied_flag) != 0u) {
              layers[1].marker.points.push_back(point);
              ++layers[1].sampled_voxels;
            }
            if (
              layers[2].active && layers[2].sampled_voxels < layers[2].sample_limit &&
              tsdf.tsdf_values[index] <= 0.0f) {
              layers[2].marker.points.push_back(point);
              ++layers[2].sampled_voxels;
            }
            if (
              layers[3].active && layers[3].sampled_voxels < layers[3].sample_limit &&
              (esdf_flags & robot_mask_flag) != 0u) {
              layers[3].marker.points.push_back(point);
              ++layers[3].sampled_voxels;
            }
          }
        }
      }
    }

    for (auto & layer : layers) {
      if (!hasLayerSubscribers(layer.name)) {
        continue;
      }
      if (!layer.active || layer.marker.points.empty()) {
        layer.marker.action = visualization_msgs::msg::Marker::DELETE;
        layer.marker.points.clear();
      }
      publishLayer(layer.name, std::move(layer.marker));
    }
  }

  void publishFreeCorridorLayer(
    const tsdf_esdf_msgs::msg::TsdfProduct & tsdf, const tsdf_esdf_msgs::msg::EsdfProduct & esdf,
    std::size_t voxel_count, const std_msgs::msg::Header & header)
  {
    const std::string name = "esdf_free";
    if (!hasLayerSubscribers(name)) {
      return;
    }
    const auto & style = styles_.free_corridor;
    if (!style.enabled) {
      deleteLayer(name, 12, header);
      return;
    }

    const auto free_flag = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Free);
    const auto invalid_flag = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Invalid);

    visualization_msgs::msg::Marker layer;
    layer.header = header;
    layer.ns = name;
    layer.id = 12;
    layer.type = style.marker_style == tsdf_esdf_ros::MarkerStyle::Wireframe
                   ? visualization_msgs::msg::Marker::LINE_LIST
                   : visualization_msgs::msg::Marker::CUBE_LIST;
    layer.action = visualization_msgs::msg::Marker::ADD;
    layer.scale.x = style.marker_style == tsdf_esdf_ros::MarkerStyle::Wireframe
                      ? style.line_width_m
                      : tsdf.grid.voxel_size_m * style.scale;
    layer.scale.y = tsdf.grid.voxel_size_m * style.scale;
    layer.scale.z = tsdf.grid.voxel_size_m * style.scale;
    layer.color.r = style.r / kColorChannelScale;
    layer.color.g = style.g / kColorChannelScale;
    layer.color.b = style.b / kColorChannelScale;
    layer.color.a = style.a / kColorChannelScale;

    const std::size_t nx = tsdf.grid.nx;
    const std::size_t ny = tsdf.grid.ny;
    const std::size_t nz = tsdf.grid.nz;
    const std::size_t x_edge_count = nx * (ny + 1u) * (nz + 1u);
    const std::size_t y_edge_count = (nx + 1u) * ny * (nz + 1u);
    const std::size_t z_edge_count = (nx + 1u) * (ny + 1u) * nz;
    std::vector<bool> emitted_edges(x_edge_count + y_edge_count + z_edge_count, false);
    const auto edge_index =
      [&](const std::array<std::uint32_t, 3> & first, const std::array<std::uint32_t, 3> & second) {
        if (first[0] != second[0]) {
          return static_cast<std::size_t>(first[0]) +
                 nx * (static_cast<std::size_t>(first[1]) +
                       (ny + 1u) * static_cast<std::size_t>(first[2]));
        }
        if (first[1] != second[1]) {
          return x_edge_count + static_cast<std::size_t>(first[0]) +
                 (nx + 1u) *
                   (static_cast<std::size_t>(first[1]) + ny * static_cast<std::size_t>(first[2]));
        }
        return x_edge_count + y_edge_count + static_cast<std::size_t>(first[0]) +
               (nx + 1u) * (static_cast<std::size_t>(first[1]) +
                            (ny + 1u) * static_cast<std::size_t>(first[2]));
      };

    const std::size_t point_reserve =
      voxel_count <= std::numeric_limits<std::size_t>::max() / 2u ? voxel_count * 2u : voxel_count;
    layer.points.reserve(point_reserve);
    const std::size_t plane_stride = nx * ny;
    const double half = tsdf.grid.voxel_size_m * 0.5;
    for (std::uint32_t z = 0u; z < tsdf.grid.nz; ++z) {
      const std::size_t plane_base = plane_stride * z;
      for (std::uint32_t y = 0u; y < tsdf.grid.ny; ++y) {
        const std::size_t row_base = plane_base + nx * y;
        for (std::uint32_t x = 0u; x < tsdf.grid.nx; ++x) {
          const std::size_t index = row_base + x;
          const std::uint8_t flags = esdf.flags[index];
          if (
            tsdf.weights[index] == 0u || (flags & invalid_flag) != 0u ||
            (flags & free_flag) == 0u) {
            continue;
          }
          const double cx = grid_layout_cache_.center_x[x];
          const double cy = grid_layout_cache_.center_y[y];
          const double cz = grid_layout_cache_.center_z[z];
          const std::array<geometry_msgs::msg::Point, 8> corners = {{
            makePoint(cx - half, cy - half, cz - half),
            makePoint(cx + half, cy - half, cz - half),
            makePoint(cx + half, cy + half, cz - half),
            makePoint(cx - half, cy + half, cz - half),
            makePoint(cx - half, cy - half, cz + half),
            makePoint(cx + half, cy - half, cz + half),
            makePoint(cx + half, cy + half, cz + half),
            makePoint(cx - half, cy + half, cz + half),
          }};
          const std::array<std::array<std::uint32_t, 3>, 8> lattice = {{
            {x, y, z},
            {x + 1u, y, z},
            {x + 1u, y + 1u, z},
            {x, y + 1u, z},
            {x, y, z + 1u},
            {x + 1u, y, z + 1u},
            {x + 1u, y + 1u, z + 1u},
            {x, y + 1u, z + 1u},
          }};
          for (const auto & edge : kCubeEdges) {
            auto first = lattice[edge.first];
            auto second = lattice[edge.second];
            if (second < first) {
              std::swap(first, second);
            }
            const std::size_t edge_id = edge_index(first, second);
            if (emitted_edges[edge_id]) {
              continue;
            }
            emitted_edges[edge_id] = true;
            layer.points.push_back(corners[edge.first]);
            layer.points.push_back(corners[edge.second]);
          }
        }
      }
    }
    if (layer.points.empty()) {
      layer.action = visualization_msgs::msg::Marker::DELETE;
    }
    publishLayer(name, std::move(layer));
  }

  void publishGridBoundsLayer(
    const tsdf_esdf_msgs::msg::GridMetadata & grid, const std_msgs::msg::Header & header)
  {
    if (!hasLayerSubscribers("grid_bounds")) {
      return;
    }
    visualization_msgs::msg::Marker grid_bounds;
    grid_bounds.header = header;
    grid_bounds.ns = "grid_bounds";
    grid_bounds.id = 2;
    grid_bounds.type = visualization_msgs::msg::Marker::LINE_LIST;
    grid_bounds.action = styles_.grid_bounds.enabled ? visualization_msgs::msg::Marker::ADD
                                                     : visualization_msgs::msg::Marker::DELETE;
    grid_bounds.scale.x = styles_.grid_bounds.line_width_m;
    grid_bounds.color.r = styles_.grid_bounds.r / kColorChannelScale;
    grid_bounds.color.g = styles_.grid_bounds.g / kColorChannelScale;
    grid_bounds.color.b = styles_.grid_bounds.b / kColorChannelScale;
    grid_bounds.color.a = styles_.grid_bounds.a / kColorChannelScale;
    if (styles_.grid_bounds.enabled) {
      const double min_x = grid.origin_m.x;
      const double min_y = grid.origin_m.y;
      const double min_z = grid.origin_m.z;
      const double max_x = min_x + grid.nx * grid.voxel_size_m;
      const double max_y = min_y + grid.ny * grid.voxel_size_m;
      const double max_z = min_z + grid.nz * grid.voxel_size_m;
      const std::array<geometry_msgs::msg::Point, 8> corners = {{
        makePoint(min_x, min_y, min_z),
        makePoint(max_x, min_y, min_z),
        makePoint(max_x, max_y, min_z),
        makePoint(min_x, max_y, min_z),
        makePoint(min_x, min_y, max_z),
        makePoint(max_x, min_y, max_z),
        makePoint(max_x, max_y, max_z),
        makePoint(min_x, max_y, max_z),
      }};
      for (const auto & edge : kCubeEdges) {
        grid_bounds.points.push_back(corners[edge.first]);
        grid_bounds.points.push_back(corners[edge.second]);
      }
    }
    publishLayer("grid_bounds", std::move(grid_bounds));
  }

  void publishEsdfFlagsLayer(
    const tsdf_esdf_msgs::msg::GridMetadata & grid, const tsdf_esdf_msgs::msg::EsdfProduct & esdf,
    std::size_t voxel_count, const std_msgs::msg::Header & header)
  {
    if (!hasLayerSubscribers("esdf_flags")) {
      return;
    }
    visualization_msgs::msg::Marker esdf_flags;
    esdf_flags.header = header;
    esdf_flags.ns = "esdf_flags";
    esdf_flags.id = 14;
    esdf_flags.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    esdf_flags.action = visualization_msgs::msg::Marker::ADD;
    esdf_flags.scale.x = grid.voxel_size_m * 0.25;
    esdf_flags.scale.y = esdf_flags.scale.x;
    esdf_flags.scale.z = esdf_flags.scale.x;
    esdf_flags.points.reserve(voxel_count);
    esdf_flags.colors.reserve(voxel_count);

    const std::size_t row_stride = grid.nx;
    const std::size_t plane_stride = row_stride * static_cast<std::size_t>(grid.ny);
    for (std::uint32_t z = 0u; z < grid.nz; ++z) {
      const std::size_t plane_base = plane_stride * z;
      for (std::uint32_t y = 0u; y < grid.ny; ++y) {
        const std::size_t row_base = plane_base + row_stride * y;
        for (std::uint32_t x = 0u; x < grid.nx; ++x) {
          const std::size_t index = row_base + x;
          esdf_flags.points.push_back(makePoint(
            grid_layout_cache_.center_x[x], grid_layout_cache_.center_y[y],
            grid_layout_cache_.center_z[z]));
          const auto color = tsdf_esdf_ros::statusColor(esdf.flags[index]);
          std_msgs::msg::ColorRGBA point_color;
          point_color.r = color.r;
          point_color.g = color.g;
          point_color.b = color.b;
          point_color.a = 0.35f;
          esdf_flags.colors.push_back(point_color);
        }
      }
    }
    publishLayer("esdf_flags", std::move(esdf_flags));
  }

  void publishObservedPointsLayer(
    const tsdf_esdf_msgs::msg::TsdfProduct & tsdf, const std_msgs::msg::Header & header)
  {
    if (!show_observed_points_) {
      deleteLayer("observed_points", 3, header);
      return;
    }
    if (!hasLayerSubscribers("observed_points")) {
      return;
    }
    visualization_msgs::msg::Marker observed_points;
    observed_points.header = header;
    observed_points.ns = "observed_points";
    observed_points.id = 3;
    observed_points.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    observed_points.action = visualization_msgs::msg::Marker::ADD;
    observed_points.scale.x = tsdf.grid.voxel_size_m * 0.125;
    observed_points.scale.y = observed_points.scale.x;
    observed_points.scale.z = observed_points.scale.x;
    observed_points.color.r = 1.0f;
    observed_points.color.g = 0.55f;
    observed_points.color.b = 0.0f;
    observed_points.color.a = 0.95f;
    const auto observed = static_cast<std::uint8_t>(tsdf_esdf::VoxelFlags::Observed);
    const std::size_t row_stride = tsdf.grid.nx;
    const std::size_t plane_stride = row_stride * static_cast<std::size_t>(tsdf.grid.ny);
    for (std::uint32_t z = 0u; z < tsdf.grid.nz; ++z) {
      const std::size_t plane_base = plane_stride * z;
      for (std::uint32_t y = 0u; y < tsdf.grid.ny; ++y) {
        const std::size_t row_base = plane_base + row_stride * y;
        for (std::uint32_t x = 0u; x < tsdf.grid.nx; ++x) {
          const std::size_t index = row_base + x;
          if (tsdf.weights[index] == 0u || (tsdf.flags[index] & observed) == 0u) {
            continue;
          }
          observed_points.points.push_back(makePoint(
            grid_layout_cache_.center_x[x], grid_layout_cache_.center_y[y],
            grid_layout_cache_.center_z[z]));
        }
      }
    }
    if (observed_points.points.empty()) {
      observed_points.action = visualization_msgs::msg::Marker::DELETE;
    }
    publishLayer("observed_points", std::move(observed_points));
  }

  void publishGridOriginLayer(
    const tsdf_esdf_msgs::msg::GridMetadata & grid, const std_msgs::msg::Header & header)
  {
    if (!hasLayerSubscribers("grid_origin")) {
      return;
    }
    visualization_msgs::msg::Marker origin;
    origin.header = header;
    origin.ns = "grid_origin";
    origin.id = 1;
    origin.type = visualization_msgs::msg::Marker::SPHERE;
    origin.action = visualization_msgs::msg::Marker::ADD;
    origin.pose.position.x = grid.origin_m.x;
    origin.pose.position.y = grid.origin_m.y;
    origin.pose.position.z = grid.origin_m.z;
    origin.scale.x = grid.voxel_size_m * 0.5;
    origin.scale.y = origin.scale.x;
    origin.scale.z = origin.scale.x;
    origin.color.r = 1.0f;
    origin.color.g = 1.0f;
    origin.color.b = 1.0f;
    origin.color.a = 1.0f;
    publishLayer("grid_origin", std::move(origin));
  }

  void tryPublishPairs()
  {
    tsdf_esdf_msgs::msg::TsdfProduct::ConstSharedPtr pending_tsdf;
    tsdf_esdf_msgs::msg::EsdfProduct::ConstSharedPtr pending_esdf;
    if (!extractLatestProductPair(&pending_tsdf, &pending_esdf)) {
      return;
    }
    if (pending_tsdf->field_instance_id != pending_esdf->field_instance_id) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), kWarningThrottleMs,
        "visualizer rejected TSDF/ESDF field identity mismatch");
      return;
    }
    if (!hasVisualizationSubscribers()) {
      return;
    }
    ensureGridLayoutCache(pending_tsdf->grid);
    std::size_t voxel_count = 0u;
    if (
      !tsdf_esdf_ros::checkedVoxelCount(pending_tsdf->grid, &voxel_count) ||
      !tsdf_esdf_ros::validProductPair(*pending_tsdf, *pending_esdf, voxel_count)) {
      RCLCPP_WARN(
        get_logger(), "visualizer rejected sequence=%lu: invalid product pair",
        static_cast<unsigned long>(pending_tsdf->product_sequence));
      return;
    }

    std_msgs::msg::Header render_header;
    render_header.frame_id = pending_tsdf->grid.frame_id;
    render_header.stamp = pending_tsdf->product_stamp;

    if (show_voxels_) {
      publishSemanticVoxelLayers(*pending_tsdf, *pending_esdf, voxel_count, render_header);
      publishFreeCorridorLayer(*pending_tsdf, *pending_esdf, voxel_count, render_header);
    } else {
      deleteLayer("esdf_near_surface", 10, render_header);
      deleteLayer("esdf_occupied", 11, render_header);
      deleteLayer("esdf_free", 12, render_header);
      deleteLayer("non_empty", 13, render_header);
      deleteLayer("robot_mask", 15, render_header);
    }
    publishGridBoundsLayer(pending_tsdf->grid, render_header);
    publishEsdfFlagsLayer(pending_tsdf->grid, *pending_esdf, voxel_count, render_header);
    publishObservedPointsLayer(*pending_tsdf, render_header);
    publishGridOriginLayer(pending_tsdf->grid, render_header);
    ++rendered_product_count_;
  }

  std::string marker_topic_;
  bool show_voxels_;
  bool show_observed_points_;
  double visualization_time_budget_ms_{50.0};
  tsdf_esdf_ros::VisualStyleManifest styles_ = tsdf_esdf_ros::VisualStyleManifest::defaults();
  tsdf_esdf_ros::RenderConfig render_config_;
  std::map<std::uint64_t, tsdf_esdf_msgs::msg::TsdfProduct::ConstSharedPtr> pending_tsdf_;
  std::map<std::uint64_t, tsdf_esdf_msgs::msg::EsdfProduct::ConstSharedPtr> pending_esdf_;
  GridLayoutCache grid_layout_cache_;
  rclcpp::Subscription<tsdf_esdf_msgs::msg::TsdfProduct>::SharedPtr tsdf_subscription_;
  rclcpp::Subscription<tsdf_esdf_msgs::msg::EsdfProduct>::SharedPtr esdf_subscription_;
  std::map<std::string, rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr>
    layer_publishers_;
  std::uint64_t rendered_product_count_{0u};
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FieldVisualizerNode>());
  rclcpp::shutdown();
  return 0;
}

// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "debug_image_overlay.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>

namespace online_camera_calibration
{
namespace
{

constexpr double kFontScale = 0.45;
constexpr int kTextThickness = 1;
constexpr int kLineWidth = 2;
constexpr int kRowStep = 18;
constexpr int kPanelMargin = 12;
constexpr int kPanelPadding = 6;
constexpr double kPanelBrightness = 0.35;
constexpr double kAxisLengthM = 0.05;
constexpr double kRadToDeg = 180.0 / M_PI;

const cv::Scalar kText{230, 230, 230};
const cv::Scalar kHeader{170, 190, 205};
const cv::Scalar kMuted{140, 140, 140};
const cv::Scalar kGood{100, 220, 100};
const cv::Scalar kBad{80, 100, 255};
const cv::Scalar kOutline{0, 255, 255};
const cv::Scalar kCorner{0, 165, 255};

struct Column
{
  const char * title;
  /// Left edge for left-aligned columns, right edge otherwise, relative to the panel.
  int anchor;
  bool left_aligned;
};

constexpr std::array<Column, 10> kDetectionColumns{{
  {"ID", 0, true},
  {"State", 110, false},
  {"X mm", 190, false},
  {"Y mm", 270, false},
  {"Z mm", 350, false},
  {"R deg", 430, false},
  {"P deg", 510, false},
  {"Y deg", 590, false},
  {"Margin", 670, false},
  {"RMS px", 750, false},
}};

constexpr std::array<Column, 8> kFusionColumns{{
  {"ID", 0, true},
  {"Samples", 110, false},
  {"Inliers", 190, false},
  {"T mean mm", 290, false},
  {"T P99 mm", 390, false},
  {"R mean mdeg", 510, false},
  {"R P99 mdeg", 630, false},
  {"Gate", 750, false},
}};

std::string fixed(double value, int precision)
{
  std::ostringstream text;
  text << std::fixed << std::setprecision(precision) << value;
  return text.str();
}

cv::Point to_point(const Eigen::Vector2d & point)
{
  return {static_cast<int>(std::lround(point.x())), static_cast<int>(std::lround(point.y()))};
}

cv::Point project(const Eigen::Vector3d & point, const CameraIntrinsics & intrinsics)
{
  return to_point(
    {intrinsics.fx * point.x() / point.z() + intrinsics.cx,
     intrinsics.fy * point.y() / point.z() + intrinsics.cy});
}

/// Text drawn on a darkened rectangle so it stays readable on any image.
class TextPanel
{
public:
  TextPanel(cv::Mat & canvas, cv::Point origin) : canvas_(canvas), origin_(origin), y_(origin.y) {}

  void line(const std::string & text, const cv::Scalar & color)
  {
    y_ += kRowStep;
    add(text, {origin_.x, y_}, color);
  }

  template <std::size_t N>
  void row(
    const std::array<Column, N> & columns, const std::vector<std::string> & cells,
    const cv::Scalar & color)
  {
    y_ += kRowStep;
    for (std::size_t index = 0; index < N && index < cells.size(); ++index) {
      const auto & column = columns[index];
      int x = origin_.x + column.anchor;
      if (!column.left_aligned) {
        x -= text_width(cells[index]);
      }
      add(cells[index], {x, y_}, color);
    }
  }

  template <std::size_t N>
  void header(const std::array<Column, N> & columns)
  {
    std::vector<std::string> titles;
    for (const auto & column : columns) {
      titles.emplace_back(column.title);
    }
    row(columns, titles, kHeader);
  }

  void gap() { y_ += kRowStep / 2; }

  /// Darkens the area behind the text, then draws the text.
  void draw()
  {
    if (items_.empty()) {
      return;
    }
    cv::Rect area = bounds_;
    area.x -= kPanelPadding;
    area.y -= kPanelPadding;
    area.width += 2 * kPanelPadding;
    area.height += 2 * kPanelPadding;
    area &= cv::Rect(0, 0, canvas_.cols, canvas_.rows);
    if (area.area() > 0) {
      cv::Mat background = canvas_(area);
      background *= kPanelBrightness;
    }
    for (const auto & item : items_) {
      cv::putText(
        canvas_, item.text, item.origin, cv::FONT_HERSHEY_SIMPLEX, kFontScale, item.color,
        kTextThickness, cv::LINE_AA);
    }
  }

private:
  struct Item
  {
    std::string text;
    cv::Point origin;
    cv::Scalar color;
  };

  static int text_width(const std::string & text)
  {
    int baseline = 0;
    return cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, kFontScale, kTextThickness, &baseline)
      .width;
  }

  void add(const std::string & text, cv::Point origin, const cv::Scalar & color)
  {
    int baseline = 0;
    const auto size =
      cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, kFontScale, kTextThickness, &baseline);
    const cv::Rect box(origin.x, origin.y - size.height, size.width, size.height + baseline);
    bounds_ = items_.empty() ? box : (bounds_ | box);
    items_.push_back({text, origin, color});
  }

  cv::Mat & canvas_;
  cv::Point origin_;
  int y_;
  cv::Rect bounds_;
  std::vector<Item> items_;
};

void draw_axes(
  cv::Mat & canvas, const TagDetection & detection, const CameraIntrinsics & intrinsics)
{
  const auto & pose = detection.T_camera_tag;
  if (!detection.pose_valid || pose.translation().z() <= 0.01) {
    return;
  }
  const auto origin = project(pose.translation(), intrinsics);
  const std::array<cv::Scalar, 3> colors{{{0, 0, 255}, {0, 255, 0}, {255, 0, 0}}};
  for (int axis = 0; axis < 3; ++axis) {
    const Eigen::Vector3d tip = pose * (Eigen::Vector3d::Unit(axis) * kAxisLengthM);
    if (tip.z() > 0.01) {
      cv::arrowedLine(
        canvas, origin, project(tip, intrinsics), colors[axis], kLineWidth, cv::LINE_AA, 0, 0.15);
    }
  }
}

void draw_detection(
  cv::Mat & canvas, const TagDetection & detection, const CameraIntrinsics & intrinsics)
{
  Eigen::Vector2d center = Eigen::Vector2d::Zero();
  for (int index = 0; index < 4; ++index) {
    const auto & corner = detection.corners_px[index];
    center += corner / 4.0;
    cv::line(
      canvas, to_point(corner), to_point(detection.corners_px[(index + 1) % 4]), kOutline,
      kLineWidth, cv::LINE_AA);
    cv::drawMarker(canvas, to_point(corner), kCorner, cv::MARKER_CROSS, 9, 1, cv::LINE_AA);
    cv::putText(
      canvas, std::to_string(index), to_point(corner) + cv::Point{6, -6}, cv::FONT_HERSHEY_SIMPLEX,
      kFontScale, kCorner, kTextThickness, cv::LINE_AA);
  }
  draw_axes(canvas, detection, intrinsics);
  cv::putText(
    canvas, "id=" + std::to_string(detection.id), to_point(center) + cv::Point{-17, 5},
    cv::FONT_HERSHEY_SIMPLEX, kFontScale, kText, kTextThickness + 1, cv::LINE_AA);
}

std::vector<std::string> detection_cells(const TagDetection & detection)
{
  const auto & t = detection.T_camera_tag.translation();
  const Eigen::Vector3d rpy = detection.T_camera_tag.rotation().eulerAngles(0, 1, 2) * kRadToDeg;
  return {
    std::to_string(detection.id),
    detection.pose_valid ? "Valid" : "Reject",
    fixed(t.x() * 1e3, 1),
    fixed(t.y() * 1e3, 1),
    fixed(t.z() * 1e3, 1),
    fixed(rpy.x(), 2),
    fixed(rpy.y(), 2),
    fixed(rpy.z(), 2),
    fixed(detection.decision_margin, 1),
    fixed(detection.reprojection_rms_px, 3)};
}

std::vector<std::string> fusion_cells(const OverlayFusionRow & row, std::size_t target_samples)
{
  std::vector<std::string> cells{
    std::to_string(row.tag_id),
    std::to_string(row.sample_count) + "/" + std::to_string(target_samples)};
  if (!row.fused) {
    cells.insert(cells.end(), {"--", "--", "--", "--", "--", "--"});
    return cells;
  }
  const auto & fused = *row.fused;
  cells.insert(
    cells.end(),
    {std::to_string(fused.inlier_count), fixed(fused.translation_mean_deviation_m * 1e3, 3),
     fixed(fused.translation_p99_deviation_m * 1e3, 3),
     fixed(fused.rotation_mean_deviation_rad * kRadToDeg * 1e3, 1),
     fixed(fused.rotation_p99_deviation_rad * kRadToDeg * 1e3, 1), row.stable ? "PASS" : "--"});
  return cells;
}

cv::Scalar state_color(const std::string & state)
{
  if (state == "ACCEPTED") {
    return kGood;
  }
  return (state == "INPUT_REJECTED" || state == "PROCESSING_ERROR") ? kBad : kText;
}

void draw_status_lines(TextPanel & panel, const OverlayStatus & status, std::size_t detected)
{
  const auto accepted =
    status.accepted_tag_id ? std::to_string(*status.accepted_tag_id) : std::string("none");
  panel.line(
    status.camera_name + "  |  " + status.state + "  |  " + status.mode + "  |  accepted tag " +
      accepted,
    state_color(status.state));
  std::ostringstream info;
  info << "stamp " << status.stamp_sec << "." << std::setfill('0') << std::setw(9)
       << status.stamp_nanosec << "  |  " << detected << " tags  |  input "
       << fixed(status.input_fps, 1) << " FPS  |  display " << fixed(status.display_fps, 1)
       << " FPS";
  panel.line(info.str(), kText);
}

void draw_detection_table(
  TextPanel & panel, const OverlayStatus & status, const std::vector<TagDetection> & detections)
{
  panel.gap();
  panel.header(kDetectionColumns);
  for (const auto tag_id : status.configured_tag_ids) {
    const auto detection = std::find_if(
      detections.begin(), detections.end(), [tag_id](const auto & d) { return d.id == tag_id; });
    if (detection == detections.end()) {
      panel.row(
        kDetectionColumns,
        {std::to_string(tag_id), "Missing", "--", "--", "--", "--", "--", "--", "--", "--"},
        kMuted);
      continue;
    }
    panel.row(kDetectionColumns, detection_cells(*detection), detection->pose_valid ? kText : kBad);
  }
}

void draw_fusion_table(TextPanel & panel, const OverlayStatus & status)
{
  panel.gap();
  panel.header(kFusionColumns);
  for (const auto & row : status.fusion_rows) {
    const auto color = row.stable ? kGood : (row.fused ? kText : kMuted);
    panel.row(kFusionColumns, fusion_cells(row, status.target_samples), color);
  }
}

cv::Mat scaled_canvas(const cv::Mat & image, double scale_factor)
{
  cv::Mat canvas;
  if (image.channels() == 1) {
    cv::cvtColor(image, canvas, cv::COLOR_GRAY2BGR);
  } else {
    canvas = image.clone();
  }
  if (scale_factor != 1.0) {
    cv::resize(canvas, canvas, cv::Size(), scale_factor, scale_factor, cv::INTER_CUBIC);
  }
  return canvas;
}

}  // namespace

cv::Mat render_debug_overlay(
  const cv::Mat & image, const std::vector<TagDetection> & detections,
  const CameraIntrinsics & intrinsics, const OverlayStatus & status, double scale_factor)
{
  if (!std::isfinite(scale_factor) || scale_factor < 1.0) {
    throw std::invalid_argument("overlay scale factor must be finite and at least 1.0");
  }
  auto canvas = scaled_canvas(image, scale_factor);
  auto scaled = intrinsics;
  scaled.fx *= scale_factor;
  scaled.fy *= scale_factor;
  scaled.cx *= scale_factor;
  scaled.cy *= scale_factor;
  for (auto detection : detections) {
    for (auto & corner : detection.corners_px) {
      corner *= scale_factor;
    }
    draw_detection(canvas, detection, scaled);
  }
  TextPanel panel(canvas, {kPanelMargin, kPanelMargin});
  draw_status_lines(panel, status, detections.size());
  draw_detection_table(panel, status, detections);
  draw_fusion_table(panel, status);
  panel.draw();
  return canvas;
}

}  // namespace online_camera_calibration

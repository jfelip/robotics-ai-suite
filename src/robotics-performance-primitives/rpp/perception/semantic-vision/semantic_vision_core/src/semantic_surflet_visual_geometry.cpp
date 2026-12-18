// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/semantic_surflet_visual_geometry.h"

#include <algorithm>
#include <cstdint>

namespace semantic_vision
{

std::vector<PixelTriangle> SemanticSurfletVisualGeometry::surface_triangles(
  const cv::Mat & depth, const DepthContinuityPolicy & continuity, int grid_stride)
{
  const std::vector<PixelTriangle> source = semantic_vision::surface_triangles(depth, continuity);
  if (grid_stride <= 1) {
    return source;
  }
  cv::Mat cell_triangle_counts(depth.rows - 1, depth.cols - 1, CV_8UC1, cv::Scalar(0));
  for (const PixelTriangle & triangle : source) {
    int cell_column = triangle.vertices[0].column;
    int cell_row = triangle.vertices[0].row;
    for (const PixelCoordinate & vertex : triangle.vertices) {
      cell_column = std::min(cell_column, vertex.column);
      cell_row = std::min(cell_row, vertex.row);
    }
    ++cell_triangle_counts.at<std::uint8_t>(cell_row, cell_column);
  }

  std::vector<PixelTriangle> decimated;
  decimated.reserve(source.size() / static_cast<std::size_t>(grid_stride * grid_stride));
  for (int row = 0; row + 1 < depth.rows; row += grid_stride) {
    const int bottom_row = std::min(row + grid_stride, depth.rows - 1);
    for (int column = 0; column + 1 < depth.cols; column += grid_stride) {
      const int right_column = std::min(column + grid_stride, depth.cols - 1);
      bool complete_block = true;
      for (int cell_row = row; cell_row < bottom_row && complete_block; ++cell_row) {
        for (int cell_column = column; cell_column < right_column; ++cell_column) {
          if (cell_triangle_counts.at<std::uint8_t>(cell_row, cell_column) != 2U) {
            complete_block = false;
            break;
          }
        }
      }
      if (!complete_block) {
        continue;
      }
      decimated.push_back(PixelTriangle{{
        PixelCoordinate{column, row},
        PixelCoordinate{right_column, row},
        PixelCoordinate{column, bottom_row},
      }});
      decimated.push_back(PixelTriangle{{
        PixelCoordinate{right_column, row},
        PixelCoordinate{right_column, bottom_row},
        PixelCoordinate{column, bottom_row},
      }});
    }
  }
  return decimated;
}

}  // namespace semantic_vision

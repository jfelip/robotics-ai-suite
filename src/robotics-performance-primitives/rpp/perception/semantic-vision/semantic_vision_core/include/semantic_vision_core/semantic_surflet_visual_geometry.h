// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <opencv2/core.hpp>
#include <vector>

#include "semantic_vision_core/semantic_surflet_geometry.h"

namespace semantic_vision
{

class SemanticSurfletVisualGeometry
{
public:
  static std::vector<PixelTriangle> surface_triangles(
    const cv::Mat & depth, const DepthContinuityPolicy & continuity, int grid_stride = 1);
};

}  // namespace semantic_vision

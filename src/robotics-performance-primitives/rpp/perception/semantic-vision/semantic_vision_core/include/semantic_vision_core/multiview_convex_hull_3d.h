// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_CONVEX_HULL_3D_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_CONVEX_HULL_3D_H_

#include <array>
#include <opencv2/core.hpp>
#include <vector>

#include "semantic_vision_core/multiview_base_geometry.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

using ConvexHullTriangle3d = std::array<cv::Vec3d, 3>;

Status build_convex_hull_3d(
  const BaseFrameSemanticSurflet & surflet, std::vector<ConvexHullTriangle3d> & triangles);

bool convex_hulls_intersect(
  const std::vector<ConvexHullTriangle3d> & first, const std::vector<ConvexHullTriangle3d> & second,
  double tolerance_m = 1.0e-6);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_CONVEX_HULL_3D_H_

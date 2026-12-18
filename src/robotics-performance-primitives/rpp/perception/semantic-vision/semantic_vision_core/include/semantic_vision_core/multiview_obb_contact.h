// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MULTIVIEW_OBB_CONTACT_H_
#define SEMANTIC_VISION_CORE__MULTIVIEW_OBB_CONTACT_H_

#include "semantic_vision_core/multiview_base_geometry.h"

namespace semantic_vision
{

bool oriented_boxes_intersect_sat(const OrientedBox3d & first, const OrientedBox3d & second);

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MULTIVIEW_OBB_CONTACT_H_

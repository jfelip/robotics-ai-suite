// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__STABLE_PALETTE_H_
#define SEMANTIC_VISION_CORE__STABLE_PALETTE_H_

#include <opencv2/core/types.hpp>

namespace semantic_vision
{

class StablePalette final
{
public:
  cv::Vec3b class_rgb(int class_id) const;
  cv::Vec3b instance_rgb(int class_id, int instance_index) const;
  cv::Vec3b track_rgb(int track_id) const;

private:
  cv::Vec3b hsv_to_rgb(int hue, int saturation, int value) const;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__STABLE_PALETTE_H_

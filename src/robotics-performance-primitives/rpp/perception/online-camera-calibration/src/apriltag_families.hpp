// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <memory>
#include <string>
#include <vector>

extern "C" {
#include "apriltag.h"
}

namespace online_camera_calibration::detail
{

/// Owns an apriltag family and releases it with the family's destroy function.
using FamilyPtr = std::unique_ptr<apriltag_family_t, void (*)(apriltag_family_t *)>;

/// Creates the named family; returns an empty pointer for an unknown name.
FamilyPtr create_tag_family(const std::string & name);

const std::vector<std::string> & tag_family_names();

}  // namespace online_camera_calibration::detail

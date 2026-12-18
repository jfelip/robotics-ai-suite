// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "apriltag_families.hpp"

#include <algorithm>
#include <array>

extern "C" {
#include "tag16h5.h"
#include "tag25h9.h"
#include "tag36h11.h"
#include "tagCircle21h7.h"
#include "tagCircle49h12.h"
#include "tagCustom48h12.h"
#include "tagStandard41h12.h"
#include "tagStandard52h13.h"
}

namespace online_camera_calibration::detail
{
namespace
{

struct FamilyFunctions
{
  const char * name;
  apriltag_family_t * (*create)();
  void (*destroy)(apriltag_family_t *);
};

constexpr std::array<FamilyFunctions, 8> kFamilies{{
  {"tag36h11", tag36h11_create, tag36h11_destroy},
  {"tag25h9", tag25h9_create, tag25h9_destroy},
  {"tag16h5", tag16h5_create, tag16h5_destroy},
  {"tagCircle21h7", tagCircle21h7_create, tagCircle21h7_destroy},
  {"tagCircle49h12", tagCircle49h12_create, tagCircle49h12_destroy},
  {"tagCustom48h12", tagCustom48h12_create, tagCustom48h12_destroy},
  {"tagStandard41h12", tagStandard41h12_create, tagStandard41h12_destroy},
  {"tagStandard52h13", tagStandard52h13_create, tagStandard52h13_destroy},
}};

void destroy_nothing(apriltag_family_t *) {}

}  // namespace

FamilyPtr create_tag_family(const std::string & name)
{
  const auto entry = std::find_if(kFamilies.begin(), kFamilies.end(), [&name](const auto & family) {
    return name == family.name;
  });
  if (entry == kFamilies.end()) {
    return FamilyPtr(nullptr, destroy_nothing);
  }
  return FamilyPtr(entry->create(), entry->destroy);
}

const std::vector<std::string> & tag_family_names()
{
  static const std::vector<std::string> names = [] {
    std::vector<std::string> result;
    for (const auto & family : kFamilies) {
      result.emplace_back(family.name);
    }
    return result;
  }();
  return names;
}

}  // namespace online_camera_calibration::detail

// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__CLASS_MANIFEST_H_
#define SEMANTIC_VISION_CORE__CLASS_MANIFEST_H_

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "semantic_vision_core/status.h"

namespace semantic_vision
{

struct ClassDefinition
{
  int id = -1;
  std::string name;
  bool enabled = false;
  std::string environment;
  std::string risk;
  std::string description;
  std::vector<std::string> aliases;
  bool has_mask_rgb = false;
  std::array<std::uint8_t, 3U> mask_rgb = {0U, 0U, 0U};
};

class ClassManifest final
{
public:
  static Status load(const std::string & path, ClassManifest & output);

  int schema_version() const;
  const std::string & manifest_id() const;
  const std::string & fingerprint() const;
  int class_count() const;
  const std::vector<ClassDefinition> & classes() const;
  const ClassDefinition * find(int id) const;
  const ClassDefinition * find(const std::string & name_or_alias) const;
  bool enabled(int id) const;
  std::vector<bool> enabled_mask() const;
  std::vector<int> enabled_ids() const;
  std::vector<std::string> enabled_names() const;
  std::string enabled_names_text() const;

private:
  int schema_version_ = 0;
  std::string manifest_id_;
  std::string fingerprint_;
  int class_count_ = 0;
  std::vector<ClassDefinition> classes_;
  std::vector<int> index_by_id_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__CLASS_MANIFEST_H_

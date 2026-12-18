// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "semantic_vision_core/class_manifest.h"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <opencv2/core.hpp>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "semantic_vision_core/sha256_calculator.h"

namespace semantic_vision
{
namespace
{

std::string normalized_name(const std::string & value)
{
  std::size_t first = 0U;
  while (first < value.size() && std::isspace(static_cast<unsigned char>(value[first])) != 0) {
    ++first;
  }
  std::size_t last = value.size();
  while (last > first && std::isspace(static_cast<unsigned char>(value[last - 1U])) != 0) {
    --last;
  }
  std::string output = value.substr(first, last - first);
  std::transform(output.begin(), output.end(), output.begin(), [](unsigned char character) {
    return static_cast<char>(std::tolower(character));
  });
  return output;
}

Status read_required_string(const cv::FileNode & object, const char * key, std::string & output)
{
  const cv::FileNode node = object[key];
  if (node.empty() || !node.isString()) {
    return Status::error(
      StatusCode::kInvalidArgument, "class manifest string field is missing: " + std::string(key));
  }
  node >> output;
  if (normalized_name(output).empty()) {
    return Status::error(
      StatusCode::kInvalidArgument, "class manifest string field is empty: " + std::string(key));
  }
  return Status::ok();
}

Status read_enabled(const cv::FileNode & object, bool & output)
{
  const cv::FileNode node = object["enabled"];
  if (node.empty()) {
    return Status::error(StatusCode::kInvalidArgument, "class manifest enabled field is missing");
  }
  if (node.isInt()) {
    const int value = static_cast<int>(node);
    if (value != 0 && value != 1) {
      return Status::error(
        StatusCode::kInvalidArgument, "class manifest enabled integer must be zero or one");
    }
    output = value == 1;
    return Status::ok();
  }
  if (node.isString()) {
    std::string value;
    node >> value;
    value = normalized_name(value);
    if (value == "true") {
      output = true;
      return Status::ok();
    }
    if (value == "false") {
      output = false;
      return Status::ok();
    }
  }
  return Status::error(
    StatusCode::kInvalidArgument, "class manifest enabled field must be true or false");
}

Status read_aliases(const cv::FileNode & object, std::vector<std::string> & output)
{
  output.clear();
  const cv::FileNode aliases = object["aliases"];
  if (aliases.empty()) {
    return Status::ok();
  }
  if (!aliases.isSeq()) {
    return Status::error(StatusCode::kInvalidArgument, "class manifest aliases must be a sequence");
  }
  for (const cv::FileNode & alias_node : aliases) {
    if (!alias_node.isString()) {
      return Status::error(StatusCode::kInvalidArgument, "class manifest alias must be a string");
    }
    std::string alias;
    alias_node >> alias;
    alias = normalized_name(alias);
    if (alias.empty()) {
      return Status::error(StatusCode::kInvalidArgument, "class manifest alias must not be empty");
    }
    output.push_back(alias);
  }
  return Status::ok();
}

Status read_mask_rgb(const cv::FileNode & object, ClassDefinition & output)
{
  output.has_mask_rgb = false;
  const cv::FileNode mask_rgb = object["mask_rgb"];
  if (mask_rgb.empty()) {
    return Status::ok();
  }
  if (!mask_rgb.isSeq() || mask_rgb.size() != 3U) {
    return Status::error(
      StatusCode::kInvalidArgument, "class manifest mask_rgb must contain exactly three integers");
  }
  for (std::size_t index = 0U; index < output.mask_rgb.size(); ++index) {
    const cv::FileNode channel = mask_rgb[static_cast<int>(index)];
    if (!channel.isInt()) {
      return Status::error(
        StatusCode::kInvalidArgument, "class manifest mask_rgb channels must be integers");
    }
    const int value = static_cast<int>(channel);
    if (value < 0 || value > 255) {
      return Status::error(
        StatusCode::kInvalidArgument,
        "class manifest mask_rgb channels must be within 0 through 255");
    }
    output.mask_rgb[index] = static_cast<std::uint8_t>(value);
  }
  output.has_mask_rgb = true;
  return Status::ok();
}

Status read_definition(const cv::FileNode & node, ClassDefinition & output)
{
  if (!node.isMap() || node["id"].empty() || !node["id"].isInt()) {
    return Status::error(
      StatusCode::kInvalidArgument, "class manifest entry or class ID is invalid");
  }
  ClassDefinition definition;
  definition.id = static_cast<int>(node["id"]);
  Status status = read_required_string(node, "name", definition.name);
  if (!status.is_ok()) {
    return status;
  }
  definition.name = normalized_name(definition.name);
  status = read_enabled(node, definition.enabled);
  if (!status.is_ok()) {
    return status;
  }
  status = read_required_string(node, "environment", definition.environment);
  if (!status.is_ok()) {
    return status;
  }
  status = read_required_string(node, "risk", definition.risk);
  if (!status.is_ok()) {
    return status;
  }
  status = read_required_string(node, "description", definition.description);
  if (!status.is_ok()) {
    return status;
  }
  status = read_aliases(node, definition.aliases);
  if (!status.is_ok()) {
    return status;
  }
  status = read_mask_rgb(node, definition);
  if (!status.is_ok()) {
    return status;
  }
  definition.environment = normalized_name(definition.environment);
  definition.risk = normalized_name(definition.risk);
  const std::set<std::string> environments = {"general", "kitchen", "office", "outdoor"};
  const std::set<std::string> risks = {"caution",        "electrical", "fragile", "heavy",
                                       "not_applicable", "sharp",      "standard"};
  if (environments.count(definition.environment) == 0U || risks.count(definition.risk) == 0U) {
    return Status::error(
      StatusCode::kInvalidArgument, "class manifest environment or risk value is unsupported");
  }
  output = definition;
  return Status::ok();
}

}  // namespace

Status ClassManifest::load(const std::string & path, ClassManifest & output)
{
  if (path.empty()) {
    return Status::error(StatusCode::kInvalidArgument, "class manifest path is empty");
  }
  cv::FileStorage storage(path, cv::FileStorage::READ);
  if (!storage.isOpened()) {
    return Status::error(StatusCode::kNotFound, "cannot open class manifest: " + path);
  }
  if (
    storage["schema_version"].empty() || !storage["schema_version"].isInt() ||
    storage["manifest_id"].empty() || !storage["manifest_id"].isString() ||
    storage["model_class_count"].empty() || !storage["model_class_count"].isInt()) {
    return Status::error(StatusCode::kInvalidArgument, "class manifest header is invalid");
  }

  ClassManifest manifest;
  manifest.schema_version_ = static_cast<int>(storage["schema_version"]);
  storage["manifest_id"] >> manifest.manifest_id_;
  manifest.manifest_id_ = normalized_name(manifest.manifest_id_);
  manifest.class_count_ = static_cast<int>(storage["model_class_count"]);
  const cv::FileNode classes = storage["classes"];
  if (
    manifest.schema_version_ != 1 || manifest.manifest_id_.empty() || manifest.class_count_ <= 0 ||
    !classes.isSeq() || classes.size() != static_cast<std::size_t>(manifest.class_count_)) {
    return Status::error(
      StatusCode::kInvalidArgument, "class manifest header values or class count are invalid");
  }

  manifest.classes_.reserve(classes.size());
  manifest.index_by_id_.assign(static_cast<std::size_t>(manifest.class_count_), -1);
  std::set<std::string> names;
  bool disabled_seen = false;
  std::size_t enabled_count = 0U;
  for (const cv::FileNode & class_node : classes) {
    ClassDefinition definition;
    Status status = read_definition(class_node, definition);
    if (!status.is_ok()) {
      return status;
    }
    if (
      definition.id < 0 || definition.id >= manifest.class_count_ ||
      manifest.index_by_id_[static_cast<std::size_t>(definition.id)] >= 0) {
      return Status::error(
        StatusCode::kInvalidArgument, "class manifest IDs must be unique and within range");
    }
    if (disabled_seen && definition.enabled) {
      return Status::error(
        StatusCode::kInvalidArgument, "enabled classes must appear before disabled classes");
    }
    disabled_seen = disabled_seen || !definition.enabled;
    if (definition.enabled) {
      ++enabled_count;
    }
    if (!names.insert(definition.name).second) {
      return Status::error(
        StatusCode::kInvalidArgument, "class manifest names and aliases must be unique");
    }
    for (const std::string & alias : definition.aliases) {
      if (!names.insert(alias).second) {
        return Status::error(
          StatusCode::kInvalidArgument, "class manifest names and aliases must be unique");
      }
    }
    manifest.index_by_id_[static_cast<std::size_t>(definition.id)] =
      static_cast<int>(manifest.classes_.size());
    manifest.classes_.push_back(definition);
  }
  if (enabled_count == 0U) {
    return Status::error(
      StatusCode::kInvalidArgument, "class manifest must enable at least one class");
  }
  for (const int index : manifest.index_by_id_) {
    if (index < 0) {
      return Status::error(
        StatusCode::kInvalidArgument, "class manifest must define every model class ID");
    }
  }

  const Sha256Calculator calculator;
  Status status = calculator.file(path, manifest.fingerprint_);
  if (!status.is_ok()) {
    return status;
  }
  output = manifest;
  return Status::ok();
}

int ClassManifest::schema_version() const { return schema_version_; }

const std::string & ClassManifest::manifest_id() const { return manifest_id_; }

const std::string & ClassManifest::fingerprint() const { return fingerprint_; }

int ClassManifest::class_count() const { return class_count_; }

const std::vector<ClassDefinition> & ClassManifest::classes() const { return classes_; }

const ClassDefinition * ClassManifest::find(int id) const
{
  if (id < 0 || id >= class_count_) {
    return nullptr;
  }
  const int index = index_by_id_[static_cast<std::size_t>(id)];
  if (index < 0) {
    return nullptr;
  }
  return &classes_[static_cast<std::size_t>(index)];
}

const ClassDefinition * ClassManifest::find(const std::string & name_or_alias) const
{
  const std::string wanted = normalized_name(name_or_alias);
  for (const ClassDefinition & definition : classes_) {
    if (definition.name == wanted) {
      return &definition;
    }
    for (const std::string & alias : definition.aliases) {
      if (alias == wanted) {
        return &definition;
      }
    }
  }
  return nullptr;
}

bool ClassManifest::enabled(int id) const
{
  const ClassDefinition * definition = find(id);
  return definition != nullptr && definition->enabled;
}

std::vector<bool> ClassManifest::enabled_mask() const
{
  std::vector<bool> output(static_cast<std::size_t>(class_count_), false);
  for (const ClassDefinition & definition : classes_) {
    output[static_cast<std::size_t>(definition.id)] = definition.enabled;
  }
  return output;
}

std::vector<int> ClassManifest::enabled_ids() const
{
  std::vector<int> output;
  for (const ClassDefinition & definition : classes_) {
    if (definition.enabled) {
      output.push_back(definition.id);
    }
  }
  return output;
}

std::vector<std::string> ClassManifest::enabled_names() const
{
  std::vector<std::string> output;
  for (const ClassDefinition & definition : classes_) {
    if (definition.enabled) {
      output.push_back(definition.name);
    }
  }
  return output;
}

std::string ClassManifest::enabled_names_text() const
{
  std::ostringstream stream;
  const std::vector<std::string> names = enabled_names();
  for (std::size_t index = 0U; index < names.size(); ++index) {
    if (index > 0U) {
      stream << ", ";
    }
    stream << names[index];
  }
  return stream.str();
}

}  // namespace semantic_vision

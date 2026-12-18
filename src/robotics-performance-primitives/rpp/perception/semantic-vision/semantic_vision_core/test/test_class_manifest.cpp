// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <array>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "semantic_vision_core/class_manifest.h"

namespace
{

std::filesystem::path write_manifest(const std::string & name, const std::string & classes)
{
  const std::filesystem::path path = std::filesystem::temp_directory_path() / name;
  std::ofstream stream(path, std::ios::trunc);
  stream << "%YAML:1.0\n---\n"
         << "schema_version: 1\n"
         << "manifest_id: test\n"
         << "model_class_count: 2\n"
         << "classes:\n"
         << classes;
  stream.close();
  return path;
}

}  // namespace

TEST(ClassManifestTest, LoadsCompleteCocoManifest)
{
  semantic_vision::ClassManifest manifest;

  const semantic_vision::Status status =
    semantic_vision::ClassManifest::load(SEMANTIC_VISION_TEST_CLASS_MANIFEST, manifest);

  ASSERT_TRUE(status.is_ok()) << status.message();
  EXPECT_EQ(manifest.schema_version(), 1);
  EXPECT_EQ(manifest.manifest_id(), "coco80_robot_grasp_v1");
  EXPECT_EQ(manifest.class_count(), 80);
  EXPECT_EQ(manifest.classes().size(), 80U);
  EXPECT_EQ(manifest.fingerprint().size(), 64U);
  const std::vector<int> expected = {39, 41, 42, 44, 45, 46, 47, 64, 66, 76};
  EXPECT_EQ(manifest.enabled_ids(), expected);
  ASSERT_EQ(manifest.enabled_names().size(), expected.size());
  EXPECT_EQ(manifest.enabled_names()[0], "bottle");
  EXPECT_EQ(manifest.enabled_names().back(), "scissors");
  ASSERT_NE(manifest.find("mug"), nullptr);
  EXPECT_EQ(manifest.find("mug")->id, 41);
  ASSERT_NE(manifest.find(42), nullptr);
  EXPECT_TRUE(manifest.find(42)->has_mask_rgb);
  EXPECT_EQ(manifest.find(42)->mask_rgb, (std::array<std::uint8_t, 3U>{37U, 99U, 235U}));
  EXPECT_FALSE(manifest.enabled(0));
  EXPECT_TRUE(manifest.enabled(41));
  EXPECT_FALSE(manifest.enabled(73));
  const std::array<const char *, 80> coco_names = {
    "person",        "bicycle",      "car",
    "motorcycle",    "airplane",     "bus",
    "train",         "truck",        "boat",
    "traffic light", "fire hydrant", "stop sign",
    "parking meter", "bench",        "bird",
    "cat",           "dog",          "horse",
    "sheep",         "cow",          "elephant",
    "bear",          "zebra",        "giraffe",
    "backpack",      "umbrella",     "handbag",
    "tie",           "suitcase",     "frisbee",
    "skis",          "snowboard",    "sports ball",
    "kite",          "baseball bat", "baseball glove",
    "skateboard",    "surfboard",    "tennis racket",
    "bottle",        "wine glass",   "cup",
    "fork",          "knife",        "spoon",
    "bowl",          "banana",       "apple",
    "sandwich",      "orange",       "broccoli",
    "carrot",        "hot dog",      "pizza",
    "donut",         "cake",         "chair",
    "couch",         "potted plant", "bed",
    "dining table",  "toilet",       "tv",
    "laptop",        "mouse",        "remote",
    "keyboard",      "cell phone",   "microwave",
    "oven",          "toaster",      "sink",
    "refrigerator",  "book",         "clock",
    "vase",          "scissors",     "teddy bear",
    "hair drier",    "toothbrush"};
  for (std::size_t id = 0U; id < coco_names.size(); ++id) {
    ASSERT_NE(manifest.find(static_cast<int>(id)), nullptr);
    EXPECT_EQ(manifest.find(static_cast<int>(id))->name, coco_names[id]);
  }
  for (std::size_t index = 0U; index < manifest.classes().size(); ++index) {
    EXPECT_EQ(manifest.classes()[index].enabled, index < expected.size());
  }
}

TEST(ClassManifestTest, RejectsDuplicateIdsAtomically)
{
  semantic_vision::ClassManifest manifest;
  ASSERT_TRUE(
    semantic_vision::ClassManifest::load(SEMANTIC_VISION_TEST_CLASS_MANIFEST, manifest).is_ok());
  const std::string original_id = manifest.manifest_id();
  const std::filesystem::path path = write_manifest(
    "semantic_vision_duplicate_class_manifest.yaml",
    "  - {id: 0, name: first, enabled: true, environment: office, "
    "risk: standard, description: \"first\"}\n"
    "  - {id: 0, name: second, enabled: false, environment: office, "
    "risk: standard, description: \"second\"}\n");

  const semantic_vision::Status status =
    semantic_vision::ClassManifest::load(path.string(), manifest);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  EXPECT_EQ(manifest.manifest_id(), original_id);
  std::filesystem::remove(path);
}

TEST(ClassManifestTest, RejectsEnabledClassAfterDisabledClass)
{
  semantic_vision::ClassManifest manifest;
  const std::filesystem::path path = write_manifest(
    "semantic_vision_misordered_class_manifest.yaml",
    "  - {id: 0, name: first, enabled: false, environment: office, "
    "risk: standard, description: \"first\"}\n"
    "  - {id: 1, name: second, enabled: true, environment: office, "
    "risk: standard, description: \"second\"}\n");

  const semantic_vision::Status status =
    semantic_vision::ClassManifest::load(path.string(), manifest);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  std::filesystem::remove(path);
}

TEST(ClassManifestTest, RejectsInvalidMaskRgb)
{
  semantic_vision::ClassManifest manifest;
  const std::filesystem::path path = write_manifest(
    "semantic_vision_invalid_mask_rgb_class_manifest.yaml",
    "  - {id: 0, name: first, enabled: true, environment: office, "
    "risk: standard, mask_rgb: [0, 256, 1], description: \"first\"}\n"
    "  - {id: 1, name: second, enabled: false, environment: office, "
    "risk: standard, description: \"second\"}\n");

  const semantic_vision::Status status =
    semantic_vision::ClassManifest::load(path.string(), manifest);

  EXPECT_FALSE(status.is_ok());
  EXPECT_EQ(status.code(), semantic_vision::StatusCode::kInvalidArgument);
  std::filesystem::remove(path);
}

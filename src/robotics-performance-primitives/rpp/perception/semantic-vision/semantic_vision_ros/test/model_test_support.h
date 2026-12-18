// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_ROS_TEST_MODEL_TEST_SUPPORT_H_
#define SEMANTIC_VISION_ROS_TEST_MODEL_TEST_SUPPORT_H_

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <string>
#include <system_error>

namespace semantic_vision_test
{

inline std::string resolve_models_dir(const std::string & fallback_dir)
{
  const char * env_dir = std::getenv("SEMANTIC_VISION_MODELS_DIR");
  if (env_dir != nullptr && env_dir[0] != '\0') {
    return std::string(env_dir);
  }
  return fallback_dir;
}

inline bool has_model_artifacts(const std::string & models_dir)
{
  std::error_code error;
  if (models_dir.empty() || !std::filesystem::is_directory(models_dir, error)) {
    return false;
  }
  for (std::filesystem::recursive_directory_iterator
         it(models_dir, std::filesystem::directory_options::follow_directory_symlink, error),
       end;
       !error && it != end; it.increment(error)) {
    if (it->path().extension() == ".xml") {
      return true;
    }
  }
  return false;
}

}  // namespace semantic_vision_test

#define SKIP_WITHOUT_MODELS(models_dir)                                  \
  if (!semantic_vision_test::has_model_artifacts(                        \
        semantic_vision_test::resolve_models_dir(models_dir))) {         \
    GTEST_SKIP() << "YOLO26 models not provisioned at "                  \
                 << semantic_vision_test::resolve_models_dir(models_dir) \
                 << "; set SEMANTIC_VISION_MODELS_DIR or run "           \
                    "deployment/scripts/generate_semantic_models.sh";    \
  }

#endif  // SEMANTIC_VISION_ROS_TEST_MODEL_TEST_SUPPORT_H_

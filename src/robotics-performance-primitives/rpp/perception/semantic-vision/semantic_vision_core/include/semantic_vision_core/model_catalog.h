// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef SEMANTIC_VISION_CORE__MODEL_CATALOG_H_
#define SEMANTIC_VISION_CORE__MODEL_CATALOG_H_

#include <string>
#include <vector>

#include "semantic_vision_core/model_identity.h"
#include "semantic_vision_core/pipeline_config.h"
#include "semantic_vision_core/status.h"

namespace semantic_vision
{

class ModelCatalog final
{
public:
  explicit ModelCatalog(const std::string & models_dir);

  Status identify(
    const std::string & size, const std::string & precision, ModelIdentity & output) const;

  Status identify(
    const std::string & size, const std::string & precision, int batch, int input_width,
    int input_height, ModelIdentity & output) const;

  std::vector<ModelIdentity> expected_models() const;

  std::vector<ModelIdentity> planned_models() const;

  Status resolve(const ModelIdentity & identity, ModelArtifact & output) const;

  Status make_pipeline_config(
    const ModelIdentity & identity, const std::string & device, OutputMode output_mode,
    PipelineConfig & output) const;

private:
  std::string models_dir_;
};

}  // namespace semantic_vision

#endif  // SEMANTIC_VISION_CORE__MODEL_CATALOG_H_

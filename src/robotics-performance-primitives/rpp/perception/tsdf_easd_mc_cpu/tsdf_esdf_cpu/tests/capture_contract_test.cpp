// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Geometry>
#include <cassert>
#include <cstdint>
#include <string>
#include <tsdf_esdf/geometry/stamped_transform.hpp>
#include <tsdf_esdf/input/capture_contract.hpp>
#include <tsdf_esdf/tsdf/robot_mask_provider.hpp>
#include <vector>

namespace
{

tsdf_esdf::CaptureFrame makeFrame(int index, std::uint64_t timestamp, std::uint64_t sequence)
{
  using namespace tsdf_esdf;
  CameraModel camera(8, 6, 5.0f, 5.0f, 3.5f, 2.5f, Transform(Eigen::Isometry3f::Identity()));
  camera.setOpticalFrameId("camera_" + std::to_string(index) + "_optical");
  camera.setBaseFrameId("base_link");
  DepthImage depth(8, 6, 0.001f, 10u);
  depth.setFrameId(camera.opticalFrameId());
  depth.setTimestampNanoseconds(timestamp);
  depth.setSequence(sequence);
  CaptureFrame frame = {camera, depth};
  return frame;
}

class EmptyMaskProvider : public tsdf_esdf::RobotMaskProvider
{
public:
  std::uint64_t modelVersion() const override { return 17u; }

  tsdf_esdf::RobotMaskResult makeMask(
    const tsdf_esdf::Grid & grid, const tsdf_esdf::JointStateContract & state) const override
  {
    assert(state.names.size() == state.positions.size());
    return tsdf_esdf::RobotMaskResult(tsdf_esdf::TsdfRobotMask(grid));
  }
};

}  // namespace

int main()
{
  using namespace tsdf_esdf;
  const Grid grid(4, 4, 4, 0.1f, Eigen::Vector3f::Zero(), "base_link");
  std::vector<CaptureFrame> frames;
  for (int index = 0; index < 4; ++index) {
    frames.push_back(makeFrame(
      index,
      1000000000ULL + static_cast<std::uint64_t>(index) * static_cast<std::uint64_t>(10000000u),
      7u));
  }

  CaptureContract capture(grid, frames);
  CaptureValidationResult result = capture.validate();
  assert(result.valid);

  CaptureValidationPolicy strict_policy;
  strict_policy.max_timestamp_skew_nanoseconds = 5000000ULL;
  result = capture.validate(strict_policy);
  assert(!result.valid);

  frames[2].depth.setFrameId("wrong_frame");
  result = CaptureContract(grid, frames).validate();
  assert(!result.valid);

  frames[2] = makeFrame(2, 1000000000ULL, 8u);
  result = CaptureContract(grid, frames).validate();
  assert(!result.valid);

  frames[2] = makeFrame(2, 1000000000ULL, 0u);
  result = CaptureContract(grid, frames).validate();
  assert(!result.valid);

  frames.pop_back();
  result = CaptureContract(grid, frames).validate();
  assert(!result.valid);

  EmptyMaskProvider provider;
  JointStateContract state;
  state.names.push_back("joint_a");
  state.positions.push_back(0.0);
  const RobotMaskResult mask_result = provider.makeMask(grid, state);
  assert(mask_result.mask.size() == grid.voxelCount());
  assert(provider.modelVersion() == 17u);
  assert(capture.captureTimestampNanoseconds() == 1030000000ULL);

  const StampedTransform stamped(
    Transform::identity(), "camera_0_optical", "base_link", 1000000000ULL);
  assert(stamped.sourceFrame() == "camera_0_optical");
  assert(stamped.targetFrame() == "base_link");
  assert(stamped.timestampNanoseconds() == 1000000000ULL);
  return 0;
}

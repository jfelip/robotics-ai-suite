// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_FIELD_TSDF_VOLUME_HPP
#define TSDF_ESDF_FIELD_TSDF_VOLUME_HPP

#include <cstddef>
#include <cstdint>
#include <tsdf_esdf/geometry/grid.hpp>
#include <vector>

namespace tsdf_esdf
{

class TsdfVolume
{
public:
  explicit TsdfVolume(const Grid & grid);
  TsdfVolume(
    const Grid & grid, float * tsdf, std::uint16_t * weight, std::uint8_t * flags,
    std::size_t element_count);
  TsdfVolume(const TsdfVolume &) = delete;
  TsdfVolume & operator=(const TsdfVolume &) = delete;
  TsdfVolume(TsdfVolume &&) = delete;
  TsdfVolume & operator=(TsdfVolume &&) = delete;

  const Grid & grid() const { return grid_; }
  std::size_t size() const { return grid_.voxelCount(); }
  float tsdf(std::size_t index) const { return tsdf_data_[index]; }
  std::uint16_t weight(std::size_t index) const { return weight_data_[index]; }
  std::uint8_t flags(std::size_t index) const { return flags_data_[index]; }
  float * tsdfData() { return tsdf_data_; }
  std::uint16_t * weightData() { return weight_data_; }
  std::uint8_t * flagsData() { return flags_data_; }
  const float * tsdfData() const { return tsdf_data_; }
  const std::uint16_t * weightData() const { return weight_data_; }
  const std::uint8_t * flagsData() const { return flags_data_; }
  bool ownsStorage() const { return !tsdf_owned_.empty(); }
  void reset();

private:
  Grid grid_;
  std::vector<float> tsdf_owned_;
  std::vector<std::uint16_t> weight_owned_;
  std::vector<std::uint8_t> flags_owned_;
  float * tsdf_data_;
  std::uint16_t * weight_data_;
  std::uint8_t * flags_data_;
};

}  // namespace tsdf_esdf

#endif

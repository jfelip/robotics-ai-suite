// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_FIELD_ESDF_VOLUME_HPP
#define TSDF_ESDF_FIELD_ESDF_VOLUME_HPP

#include <cstddef>
#include <cstdint>
#include <tsdf_esdf/geometry/grid.hpp>
#include <vector>

namespace tsdf_esdf
{

class EsdfVolume
{
public:
  explicit EsdfVolume(const Grid & grid);
  EsdfVolume(const Grid & grid, float * esdf, std::uint8_t * flags, std::size_t element_count);
  EsdfVolume(const EsdfVolume &) = delete;
  EsdfVolume & operator=(const EsdfVolume &) = delete;
  EsdfVolume(EsdfVolume &&) = delete;
  EsdfVolume & operator=(EsdfVolume &&) = delete;

  const Grid & grid() const { return grid_; }
  std::size_t size() const { return grid_.voxelCount(); }
  float esdf(std::size_t index) const { return esdf_data_[index]; }
  std::uint8_t flags(std::size_t index) const { return flags_data_[index]; }
  float * esdfData() { return esdf_data_; }
  std::uint8_t * flagsData() { return flags_data_; }
  const float * esdfData() const { return esdf_data_; }
  const std::uint8_t * flagsData() const { return flags_data_; }
  bool ownsStorage() const { return !esdf_owned_.empty(); }
  void reset();

private:
  Grid grid_;
  std::vector<float> esdf_owned_;
  std::vector<std::uint8_t> flags_owned_;
  float * esdf_data_;
  std::uint8_t * flags_data_;
};

}  // namespace tsdf_esdf

#endif

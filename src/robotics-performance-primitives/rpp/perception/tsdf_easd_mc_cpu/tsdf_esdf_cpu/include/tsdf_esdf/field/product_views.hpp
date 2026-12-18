// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#ifndef TSDF_ESDF_FIELD_PRODUCT_VIEWS_HPP
#define TSDF_ESDF_FIELD_PRODUCT_VIEWS_HPP

#include <cstddef>
#include <cstdint>

namespace tsdf_esdf
{

// Non-owning storage descriptor. The pointed-to memory is valid only while
// the storage owner remains alive and no operation invalidates its pointers.
template <typename T>
struct MutableArrayView
{
  T * data;
  std::size_t size;
  std::size_t capacity;

  bool valid() const
  {
    if (size > capacity || (size != 0u && data == 0)) {
      return false;
    }
    if (size == 0u || data == 0) {
      return true;
    }
    return (reinterpret_cast<std::uintptr_t>(data) % alignof(T)) == 0u;
  }
};

template <typename T>
struct ConstArrayView
{
  const T * data;
  std::size_t size;

  bool valid() const { return size == 0u || data != 0; }
};

struct MutableTsdfProductView
{
  MutableArrayView<float> values;
  MutableArrayView<std::uint16_t> weights;
  MutableArrayView<std::uint8_t> flags;

  bool validFor(std::size_t voxel_count) const
  {
    return values.valid() && weights.valid() && flags.valid() && values.size == voxel_count &&
           weights.size == voxel_count && flags.size == voxel_count;
  }
};

struct MutableEsdfProductView
{
  MutableArrayView<float> distances;
  MutableArrayView<std::uint8_t> flags;

  bool validFor(std::size_t voxel_count) const
  {
    return distances.valid() && flags.valid() && distances.size == voxel_count &&
           flags.size == voxel_count;
  }
};

}  // namespace tsdf_esdf

#endif
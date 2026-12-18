// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <stdexcept>
#include <tsdf_esdf/field/voxel_flags.hpp>
#include <tsdf_esdf/surface/marching_cubes_reference.hpp>

namespace tsdf_esdf
{
namespace
{

struct Corner
{
  Eigen::Vector3f point;
  float value;
};

const int kCoordinates[8][3] = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
                                {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
const int kEdges[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
                           {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};

// Paul Bourke/Lorensen's canonical table. Each string contains the edge
// indices for one case, followed by x sentinels. Keeping the table in this
// compact form avoids relying on a non-project header for the lookup data.
const char * const kTriangleTable[256] = {
  "xxxxxxxxxxxxxxxx", "083xxxxxxxxxxxxx", "019xxxxxxxxxxxxx", "183981xxxxxxxxxx",
  "12axxxxxxxxxxxxx", "08312axxxxxxxxxx", "92a029xxxxxxxxxx", "2832a8a98xxxxxxx",
  "3b2xxxxxxxxxxxxx", "0b28b0xxxxxxxxxx", "19023bxxxxxxxxxx", "1b219b98bxxxxxxx",
  "3a1ba3xxxxxxxxxx", "0a108a8baxxxxxxx", "3903b9ba9xxxxxxx", "98aa8bxxxxxxxxxx",
  "478xxxxxxxxxxxxx", "430734xxxxxxxxxx", "019847xxxxxxxxxx", "419471731xxxxxxx",
  "12a847xxxxxxxxxx", "34730412axxxxxxx", "92a902847xxxxxxx", "2a9297273794xxxx",
  "8473b2xxxxxxxxxx", "b47b24204xxxxxxx", "90184723bxxxxxxx", "47b94b9b2921xxxx",
  "3a13ba784xxxxxxx", "1ba14b1047b4xxxx", "47890b9bab03xxxx", "47b4b99baxxxxxxx",
  "954xxxxxxxxxxxxx", "954083xxxxxxxxxx", "054150xxxxxxxxxx", "854835315xxxxxxx",
  "12a954xxxxxxxxxx", "30812a495xxxxxxx", "52a542402xxxxxxx", "2a5325354348xxxx",
  "95423bxxxxxxxxxx", "0b208b495xxxxxxx", "05401523bxxxxxxx", "21525828b485xxxx",
  "a3ba13954xxxxxxx", "4950818a18baxxxx", "54050b5bab03xxxx", "54858aa8bxxxxxxx",
  "978579xxxxxxxxxx", "930953573xxxxxxx", "078017157xxxxxxx", "153357xxxxxxxxxx",
  "978957a12xxxxxxx", "a12950530573xxxx", "802825857a52xxxx", "2a5253357xxxxxxx",
  "7957893b2xxxxxxx", "95797292027bxxxx", "23b018178157xxxx", "b21b17715xxxxxxx",
  "958857a13a3bxxxx", "5705097b010aba0x", "ba0b03a50807570x", "ba57b5xxxxxxxxxx",
  "a65xxxxxxxxxxxxx", "0835a6xxxxxxxxxx", "9015a6xxxxxxxxxx", "1831985a6xxxxxxx",
  "165261xxxxxxxxxx", "165126308xxxxxxx", "965906026xxxxxxx", "598582526328xxxx",
  "23ba65xxxxxxxxxx", "b08b20a65xxxxxxx", "01923b5a6xxxxxxx", "5a61929b298bxxxx",
  "63b653513xxxxxxx", "08b0b50515b6xxxx", "3b6036065059xxxx", "65969bb98xxxxxxx",
  "5a6478xxxxxxxxxx", "43047365axxxxxxx", "1905a6847xxxxxxx", "a65197173794xxxx",
  "612651478xxxxxxx", "125526304347xxxx", "847905065026xxxx", "739794329596269x",
  "3b2784a65xxxxxxx", "5a647242027bxxxx", "01947823b5a6xxxx", "9219b294b7b45a6x",
  "8473b53515b6xxxx", "51b5b610b7b404bx", "059065036b63847x", "65969b4797b9xxxx",
  "a4964axxxxxxxxxx", "4a649a083xxxxxxx", "a01a60640xxxxxxx", "83181686461axxxx",
  "149124264xxxxxxx", "308129249264xxxx", "024426xxxxxxxxxx", "832824426xxxxxxx",
  "a49a64b23xxxxxxx", "08228b49a4a6xxxx", "3b201606461axxxx", "64161a48121b8b1x",
  "964936913b63xxxx", "8b1810b61914641x", "3b6360064xxxxxxx", "648b68xxxxxxxxxx",
  "7a678a89axxxxxxx", "0730a709a67axxxx", "a671a7178180xxxx", "a67a71173xxxxxxx",
  "126168189867xxxx", "269291679093739x", "780706602xxxxxxx", "732672xxxxxxxxxx",
  "23ba68a89867xxxx", "20727b09767a9a7x", "1801781a767a23bx", "b21b17a61671xxxx",
  "896867916b63136x", "091b67xxxxxxxxxx", "7807063b0b60xxxx", "7b6xxxxxxxxxxxxx",
  "76bxxxxxxxxxxxxx", "308b76xxxxxxxxxx", "019b76xxxxxxxxxx", "819831b76xxxxxxx",
  "a126b7xxxxxxxxxx", "12a3086b7xxxxxxx", "2902a96b7xxxxxxx", "6b72a3a83a98xxxx",
  "723627xxxxxxxxxx", "708760620xxxxxxx", "276237019xxxxxxx", "162186198876xxxx",
  "a76a17137xxxxxxx", "a7617a187108xxxx", "03707a0a96a7xxxx", "76a7a88a9xxxxxxx",
  "684b86xxxxxxxxxx", "36b306046xxxxxxx", "86b846901xxxxxxx", "946963931b36xxxx",
  "6846b82a1xxxxxxx", "12a30b06b046xxxx", "4b846b0292a9xxxx", "a93a32943b36463x",
  "823842462xxxxxxx", "042462xxxxxxxxxx", "190234246438xxxx", "194142246xxxxxxx",
  "8138618466a1xxxx", "a10a06604xxxxxxx", "4634386a3039a93x", "a946a4xxxxxxxxxx",
  "49576bxxxxxxxxxx", "083495b76xxxxxxx", "50154076bxxxxxxx", "b76834354315xxxx",
  "954a1276bxxxxxxx", "6b712a083495xxxx", "76b54a42a402xxxx", "348354325a52b76x",
  "723762549xxxxxxx", "954086062687xxxx", "362376150540xxxx", "628687218485158x",
  "954a16176137xxxx", "16a176107870954x", "40a4a503a6a737ax", "76a7a854a48axxxx",
  "6956b9b89xxxxxxx", "36b063056095xxxx", "0b805b01556bxxxx", "6b3635531xxxxxxx",
  "12a95b9b8b56xxxx", "0b306b09656912ax", "b85b56805a52025x", "6b36352a3a53xxxx",
  "589528562382xxxx", "956960062xxxxxxx", "158180568382628x", "156216xxxxxxxxxx",
  "13616a386569896x", "a10a06950560xxxx", "03856axxxxxxxxxx", "a56xxxxxxxxxxxxx",
  "b5a75bxxxxxxxxxx", "b5ab75830xxxxxxx", "5b75ab190xxxxxxx", "a75ab7981831xxxx",
  "b12b71751xxxxxxx", "08312717572bxxxx", "9759279022b7xxxx", "75272b592328982x",
  "25a235375xxxxxxx", "820852875a25xxxx", "9015a35373a2xxxx", "982921872a25752x",
  "135375xxxxxxxxxx", "087071175xxxxxxx", "903935537xxxxxxx", "987597xxxxxxxxxx",
  "5845a8ab8xxxxxxx", "5045b05abb30xxxx", "01984a8aba45xxxx", "ab4a45b34941314x",
  "2512852b8458xxxx", "04b0b345b2b151bx", "0250592b5458b85x", "9452b3xxxxxxxxxx",
  "25a352345384xxxx", "5a2524420xxxxxxx", "3a235a385458019x", "5a2524192942xxxx",
  "845853351xxxxxxx", "045105xxxxxxxxxx", "845853905035xxxx", "945xxxxxxxxxxxxx",
  "4b749b9abxxxxxxx", "0834979b79abxxxx", "1ab1b414074bxxxx", "3143481a474bab4x",
  "4b79b492b912xxxx", "9749b791b2b1083x", "b74b42240xxxxxxx", "b74b42834324xxxx",
  "29a279237749xxxx", "9a7974a27870207x", "37a3a274a1a040ax", "1a2874xxxxxxxxxx",
  "491417713xxxxxxx", "491417081871xxxx", "403743xxxxxxxxxx", "487xxxxxxxxxxxxx",
  "9a8ab8xxxxxxxxxx", "30939bb9axxxxxxx", "01a0a88abxxxxxxx", "31ab3axxxxxxxxxx",
  "12b1b99b8xxxxxxx", "30939b1292b9xxxx", "02b80bxxxxxxxxxx", "32bxxxxxxxxxxxxx",
  "23828aa89xxxxxxx", "9a2092xxxxxxxxxx", "23828a0181a8xxxx", "1a2xxxxxxxxxxxxx",
  "138918xxxxxxxxxx", "091xxxxxxxxxxxxx", "038xxxxxxxxxxxxx", "xxxxxxxxxxxxxxxx"};

Eigen::Vector3f intersection(const Corner & first, const Corner & second)
{
  const float denominator = first.value - second.value;
  if (
    !std::isfinite(denominator) || std::fabs(denominator) <= 1e-6f || !std::isfinite(first.value) ||
    !std::isfinite(second.value)) {
    return 0.5f * (first.point + second.point);
  }
  const float fraction = first.value / denominator;
  return first.point + fraction * (second.point - first.point);
}

bool validSample(const TsdfVolume & tsdf, int x, int y, int z)
{
  const Grid & grid = tsdf.grid();
  if (!grid.contains(x, y, z)) {
    return false;
  }
  const std::size_t index = grid.index(x, y, z);
  return tsdf.weight(index) != 0u && VoxelFlags::has(tsdf.flags(index), VoxelFlags::Observed) &&
         std::isfinite(tsdf.tsdf(index));
}

float directionalDerivative(const TsdfVolume & tsdf, int x, int y, int z, int axis, bool * valid)
{
  int minus_x = x;
  int minus_y = y;
  int minus_z = z;
  int plus_x = x;
  int plus_y = y;
  int plus_z = z;
  if (axis == 0) {
    --minus_x;
    ++plus_x;
  } else if (axis == 1) {
    --minus_y;
    ++plus_y;
  } else {
    --minus_z;
    ++plus_z;
  }
  if (validSample(tsdf, minus_x, minus_y, minus_z) && validSample(tsdf, plus_x, plus_y, plus_z)) {
    *valid = true;
    return 0.5f * (tsdf.tsdf(tsdf.grid().index(plus_x, plus_y, plus_z)) -
                   tsdf.tsdf(tsdf.grid().index(minus_x, minus_y, minus_z)));
  }
  const int base_x = axis == 0 ? x : (axis == 1 ? y : z);
  const int dimension =
    axis == 0 ? tsdf.grid().nx() : (axis == 1 ? tsdf.grid().ny() : tsdf.grid().nz());
  if (base_x + 1 < dimension) {
    int next_x = x;
    int next_y = y;
    int next_z = z;
    if (axis == 0) {
      ++next_x;
    } else if (axis == 1) {
      ++next_y;
    } else {
      ++next_z;
    }
    if (validSample(tsdf, x, y, z) && validSample(tsdf, next_x, next_y, next_z)) {
      *valid = true;
      return tsdf.tsdf(tsdf.grid().index(next_x, next_y, next_z)) -
             tsdf.tsdf(tsdf.grid().index(x, y, z));
    }
  }
  if (base_x > 0) {
    int previous_x = x;
    int previous_y = y;
    int previous_z = z;
    if (axis == 0) {
      --previous_x;
    } else if (axis == 1) {
      --previous_y;
    } else {
      --previous_z;
    }
    if (validSample(tsdf, x, y, z) && validSample(tsdf, previous_x, previous_y, previous_z)) {
      *valid = true;
      return tsdf.tsdf(tsdf.grid().index(x, y, z)) -
             tsdf.tsdf(tsdf.grid().index(previous_x, previous_y, previous_z));
    }
  }
  *valid = false;
  return 0.0f;
}

float hermiteValue(
  float t, float first_value, float second_value, float first_derivative, float second_derivative)
{
  const float t2 = t * t;
  const float t3 = t2 * t;
  return (2.0f * t3 - 3.0f * t2 + 1.0f) * first_value + (t3 - 2.0f * t2 + t) * first_derivative +
         (-2.0f * t3 + 3.0f * t2) * second_value + (t3 - t2) * second_derivative;
}

Eigen::Vector3f edgeIntersection(
  const TsdfVolume & tsdf, int x, int y, int z, int edge, const std::array<Corner, 8> & corners,
  ZeroCrossingInterpolation interpolation)
{
  const Corner & first = corners[static_cast<std::size_t>(kEdges[edge][0])];
  const Corner & second = corners[static_cast<std::size_t>(kEdges[edge][1])];
  if (interpolation == ZeroCrossingInterpolation::LinearEdge) {
    return intersection(first, second);
  }
  const int first_corner = kEdges[edge][0];
  const int second_corner = kEdges[edge][1];
  const int axis = kCoordinates[first_corner][0] != kCoordinates[second_corner][0]
                     ? 0
                     : (kCoordinates[first_corner][1] != kCoordinates[second_corner][1] ? 1 : 2);
  const int first_x = x + kCoordinates[first_corner][0];
  const int first_y = y + kCoordinates[first_corner][1];
  const int first_z = z + kCoordinates[first_corner][2];
  const int second_x = x + kCoordinates[second_corner][0];
  const int second_y = y + kCoordinates[second_corner][1];
  const int second_z = z + kCoordinates[second_corner][2];
  bool first_derivative_valid = false;
  bool second_derivative_valid = false;
  const float first_derivative =
    directionalDerivative(tsdf, first_x, first_y, first_z, axis, &first_derivative_valid);
  const float second_derivative =
    directionalDerivative(tsdf, second_x, second_y, second_z, axis, &second_derivative_valid);
  if (!first_derivative_valid || !second_derivative_valid) {
    return intersection(first, second);
  }
  float t = first.value / (first.value - second.value);
  for (int iteration = 0; iteration < 8; ++iteration) {
    const float t2 = t * t;
    const float derivative =
      (6.0f * t2 - 6.0f * t) * first.value + (3.0f * t2 - 4.0f * t + 1.0f) * first_derivative +
      (-6.0f * t2 + 6.0f * t) * second.value + (3.0f * t2 - 2.0f * t) * second_derivative;
    if (std::fabs(derivative) <= 1e-7f) {
      break;
    }
    const float candidate =
      t -
      hermiteValue(t, first.value, second.value, first_derivative, second_derivative) / derivative;
    if (candidate < 0.0f || candidate > 1.0f || !std::isfinite(candidate)) {
      break;
    }
    t = candidate;
  }
  if (t < 0.0f || t > 1.0f || !std::isfinite(t)) {
    return intersection(first, second);
  }
  return first.point + t * (second.point - first.point);
}

int edgeIndex(const char encoded_edge)
{
  return encoded_edge <= '9' ? encoded_edge - '0' : encoded_edge - 'a' + 10;
}

Eigen::Vector3f cellGradient(const std::array<Corner, 8> & corners, float voxel_size)
{
  const float x = corners[1].value + corners[2].value + corners[5].value + corners[6].value -
                  corners[0].value - corners[3].value - corners[4].value - corners[7].value;
  const float y = corners[2].value + corners[3].value + corners[6].value + corners[7].value -
                  corners[0].value - corners[1].value - corners[4].value - corners[5].value;
  const float z = corners[4].value + corners[5].value + corners[6].value + corners[7].value -
                  corners[0].value - corners[1].value - corners[2].value - corners[3].value;
  return Eigen::Vector3f(x, y, z) / (4.0f * voxel_size);
}

Eigen::Vector3f interpolatedGradient(
  const std::array<Corner, 8> & corners, const Eigen::Vector3f & point, float voxel_size)
{
  const Eigen::Vector3f local = (point - corners[0].point) / voxel_size;
  const float x = std::max(0.0f, std::min(1.0f, local.x()));
  const float y = std::max(0.0f, std::min(1.0f, local.y()));
  const float z = std::max(0.0f, std::min(1.0f, local.z()));
  const float x0 = 1.0f - x;
  const float y0 = 1.0f - y;
  const float z0 = 1.0f - z;
  const float dx = y0 * z0 * (corners[1].value - corners[0].value) +
                   y * z0 * (corners[2].value - corners[3].value) +
                   y0 * z * (corners[5].value - corners[4].value) +
                   y * z * (corners[6].value - corners[7].value);
  const float dy = x0 * z0 * (corners[3].value - corners[0].value) +
                   x * z0 * (corners[2].value - corners[1].value) +
                   x0 * z * (corners[7].value - corners[4].value) +
                   x * z * (corners[6].value - corners[5].value);
  const float dz = x0 * y0 * (corners[4].value - corners[0].value) +
                   x * y0 * (corners[5].value - corners[1].value) +
                   x0 * y * (corners[7].value - corners[3].value) +
                   x * y * (corners[6].value - corners[2].value);
  return Eigen::Vector3f(dx, dy, dz) / voxel_size;
}

}  // namespace

Surface MarchingCubesReference::extract(const TsdfVolume & tsdf) const
{
  Surface surface;
  extractInto(tsdf, &surface);
  return surface;
}

void MarchingCubesReference::extractInto(const TsdfVolume & tsdf, Surface * surface) const
{
  extractInto(tsdf, surface, NULL);
}

void MarchingCubesReference::extractInto(
  const TsdfVolume & tsdf, Surface * surface, MarchingCubesStats * stats) const
{
  if (surface == NULL) {
    throw std::invalid_argument("Marching Cubes output surface must not be null");
  }
  if (stats != NULL) {
    *stats = MarchingCubesStats();
  }
  surface->clear();
  const Grid & grid = tsdf.grid();
  const float voxel_size = grid.voxelSize();
  for (int z = 0; z < grid.nz() - 1; ++z) {
    for (int y = 0; y < grid.ny() - 1; ++y) {
      for (int x = 0; x < grid.nx() - 1; ++x) {
        if (stats != NULL) {
          ++stats->cells_visited;
        }
        std::array<Corner, 8> corners;
        bool complete = true;
        for (int corner_index = 0; corner_index < 8; ++corner_index) {
          const int corner_x = x + kCoordinates[corner_index][0];
          const int corner_y = y + kCoordinates[corner_index][1];
          const int corner_z = z + kCoordinates[corner_index][2];
          const std::size_t index = grid.index(corner_x, corner_y, corner_z);
          if (
            tsdf.weight(index) == 0u || !VoxelFlags::has(tsdf.flags(index), VoxelFlags::Observed) ||
            !std::isfinite(tsdf.tsdf(index))) {
            complete = false;
            break;
          }
          corners[static_cast<std::size_t>(corner_index)] =
            Corner{grid.voxelCenter(corner_x, corner_y, corner_z), tsdf.tsdf(index)};
        }
        if (!complete) {
          if (stats != NULL) {
            ++stats->cells_incomplete;
          }
          continue;
        }
        if (stats != NULL) {
          ++stats->cells_complete;
        }

        int cube_index = 0;
        for (int corner_index = 0; corner_index < 8; ++corner_index) {
          if (corners[static_cast<std::size_t>(corner_index)].value < 0.0f) {
            cube_index |= 1 << corner_index;
          }
        }
        const char * const row = kTriangleTable[cube_index];
        if (row[0] != 'x' && stats != NULL) {
          ++stats->cells_with_surface;
        }
        const Eigen::Vector3f gradient = cellGradient(corners, voxel_size);
        for (int index = 0; index < 16 && row[index] != 'x'; index += 3) {
          const int first_edge = edgeIndex(row[index]);
          const int second_edge = edgeIndex(row[index + 2]);
          const int third_edge = edgeIndex(row[index + 1]);
          Eigen::Vector3f first =
            edgeIntersection(tsdf, x, y, z, first_edge, corners, interpolation_);
          Eigen::Vector3f second =
            edgeIntersection(tsdf, x, y, z, second_edge, corners, interpolation_);
          Eigen::Vector3f third =
            edgeIntersection(tsdf, x, y, z, third_edge, corners, interpolation_);
          if (
            gradient.squaredNorm() > 1e-12f &&
            (second - first).cross(third - first).dot(gradient) < 0.0f) {
            std::swap(second, third);
          }
          if (!compute_vertex_normals_) {
            surface->addTriangle(first, second, third);
          } else {
            Eigen::Vector3f first_normal = interpolatedGradient(corners, first, voxel_size);
            Eigen::Vector3f second_normal = interpolatedGradient(corners, second, voxel_size);
            Eigen::Vector3f third_normal = interpolatedGradient(corners, third, voxel_size);
            if (
              first_normal.squaredNorm() <= 1e-12f || second_normal.squaredNorm() <= 1e-12f ||
              third_normal.squaredNorm() <= 1e-12f) {
              surface->addTriangle(first, second, third);
            } else {
              surface->addTriangle(first, second, third, first_normal, second_normal, third_normal);
            }
          }
          if (stats != NULL) {
            ++stats->triangles_emitted;
          }
        }
      }
    }
  }
}

}  // namespace tsdf_esdf

// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <Eigen/Core>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <tsdf_esdf/field/capture_processing_scope.hpp>
#include <tsdf_esdf/geometry/grid.hpp>
#include <vector>

class MockLoan
{
public:
  explicit MockLoan(bool available, std::size_t count)
  : available_(available),
    acquired_(false),
    published_(false),
    released_(false),
    acquire_count_(0),
    publish_count_(0),
    release_count_(0),
    tsdf_(count, 0.0f),
    weights_(count, 0u),
    tsdf_flags_(count, 0u),
    esdf_(count, 0.0f),
    esdf_flags_(count, 0u),
    events_()
  {
  }

  bool tryAcquire(std::size_t count)
  {
    events_.push_back("acquire");
    ++acquire_count_;
    if (!available_ || acquired_ || count != tsdf_.size()) {
      return false;
    }
    acquired_ = true;
    return true;
  }

  float * tsdfData()
  {
    assert(acquired_ && !released_);
    return tsdf_.data();
  }
  std::uint16_t * weightData()
  {
    assert(acquired_ && !released_);
    return weights_.data();
  }
  std::uint8_t * tsdfFlagsData()
  {
    assert(acquired_ && !released_);
    return tsdf_flags_.data();
  }
  float * esdfData()
  {
    assert(acquired_ && !released_);
    return esdf_.data();
  }
  std::uint8_t * esdfFlagsData()
  {
    assert(acquired_ && !released_);
    return esdf_flags_.data();
  }

  void publish()
  {
    assert(acquired_ && !released_ && !published_);
    events_.push_back("publish");
    published_ = true;
    ++publish_count_;
  }

  void release()
  {
    assert(acquired_ && !released_);
    events_.push_back("release");
    released_ = true;
    ++release_count_;
  }

  const std::vector<std::string> & events() const { return events_; }
  int acquireCount() const { return acquire_count_; }
  int publishCount() const { return publish_count_; }
  int releaseCount() const { return release_count_; }
  bool published() const { return published_; }
  bool released() const { return released_; }
  float tsdfValue() const { return tsdf_[0]; }
  float esdfValue() const { return esdf_[0]; }

private:
  bool available_;
  bool acquired_;
  bool published_;
  bool released_;
  int acquire_count_;
  int publish_count_;
  int release_count_;
  std::vector<float> tsdf_;
  std::vector<std::uint16_t> weights_;
  std::vector<std::uint8_t> tsdf_flags_;
  std::vector<float> esdf_;
  std::vector<std::uint8_t> esdf_flags_;
  std::vector<std::string> events_;
};

int main()
{
  using namespace tsdf_esdf;
  const Grid grid(2, 2, 1, 0.1f, Eigen::Vector3f::Zero());
  MockLoan loan(true, grid.voxelCount());
  bool borrowed = false;
  const bool used_loan = processCaptureWithLoanOrOwned(
    grid, &loan, [&](TsdfVolume & tsdf, EsdfVolume & esdf, bool is_borrowed) {
      borrowed = is_borrowed;
      assert(is_borrowed);
      tsdf.reset();
      esdf.reset();
      tsdf.tsdfData()[0] = -0.5f;
      esdf.esdfData()[0] = 0.25f;
    });
  assert(used_loan && borrowed);
  assert(loan.acquireCount() == 1 && loan.publishCount() == 1);
  assert(loan.releaseCount() == 1 && loan.published() && loan.released());
  assert(std::fabs(loan.tsdfValue() + 0.5f) < 1e-6f);
  assert(std::fabs(loan.esdfValue() - 0.25f) < 1e-6f);
  assert(loan.events().size() == 3u);
  assert(loan.events()[0] == "acquire");
  assert(loan.events()[1] == "publish");
  assert(loan.events()[2] == "release");

  MockLoan fallback(false, grid.voxelCount());
  bool owned = false;
  const bool used_fallback = processCaptureWithLoanOrOwned(
    grid, &fallback, [&](TsdfVolume & tsdf, EsdfVolume & esdf, bool is_borrowed) {
      owned = !is_borrowed && tsdf.ownsStorage() && esdf.ownsStorage();
      tsdf.reset();
      esdf.reset();
    });
  assert(!used_fallback && owned);
  assert(fallback.acquireCount() == 1 && fallback.publishCount() == 0);
  assert(fallback.releaseCount() == 0 && fallback.events().size() == 1u);

  MockLoan failing(true, grid.voxelCount());
  bool threw = false;
  try {
    processCaptureWithLoanOrOwned(grid, &failing, [&](TsdfVolume &, EsdfVolume &, bool) {
      throw std::runtime_error("processing failure");
    });
  } catch (const std::runtime_error &) {
    threw = true;
  }
  assert(threw);
  assert(failing.publishCount() == 0 && failing.releaseCount() == 1);
  assert(failing.events().size() == 2u);
  assert(failing.events()[0] == "acquire");
  assert(failing.events()[1] == "release");
  return 0;
}

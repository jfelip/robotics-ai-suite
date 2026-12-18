// SPDX-FileCopyrightText: (C) 2026 Intel Corporation
//
// SPDX-License-Identifier: Apache-2.0

#pragma once

// ---------------------------------------------------------------------------
// SharedMemoryRegion — one persistent shared-memory ring, addressable
// cross-process via an anonymous memfd handed to subscribers over an
// AF_UNIX SCM_RIGHTS rendezvous socket.
//
// Design contract:
//   * Allocated once per stream by the producer.
//   * N fixed-size slots in contiguous memory:
//         slot_ptr(k) = base_ptr_ + k * slot_size_
//   * The producer creates one anonymous memfd, mmaps it for writes, and
//     listens on `socket_path` (AF_UNIX, SOCK_STREAM).  On every accept
//     the memfd is sent to the peer via SCM_RIGHTS together with a small
//     handshake (magic, version, n_slots, slot_size, total_bytes).  The
//     peer mmaps the fd and addresses slots by offset.
//   * Lock-free slot recycling:
//       - publisher owns advance() (returns current slot, then ++write_seq_)
//       - consumers only read slot = frame_seq % n_slots
//   * Single allocation — no Level Zero, no /dev/shm name, no mirror copy.
//     CPU consumers, OpenVINO GPU plugin, and OpenVINO NPU plugin all
//     consume the memfd as host-mapped pages.
// ---------------------------------------------------------------------------

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <thread>
#include <vector>

namespace rpp_camera_shm
{

// Wire-protocol constants for the AF_UNIX SCM_RIGHTS handshake.  The
// 24-byte payload is sent in a single sendmsg() alongside the memfd; if
// either side disagrees on magic/version it must close the connection.
inline constexpr uint32_t kRegionHandshakeMagic = 0x554D4653;  // 'USMF' LE
inline constexpr uint32_t kRegionHandshakeVersion = 1;

#pragma pack(push, 1)
struct RegionHandshake
{
  uint32_t magic;
  uint32_t version;
  uint64_t total_bytes;
  uint32_t n_slots;
  uint32_t slot_size;
};
#pragma pack(pop)
static_assert(sizeof(RegionHandshake) == 24, "RegionHandshake must be 24 bytes wire-stable");

// Leases prevent in-process slot reuse but do not extend the region lifetime.
class RegionSlotLease
{
public:
  virtual ~RegionSlotLease() = default;
};

class SharedMemoryRegion
{
public:
  struct Config
  {
    std::string region_id;  // "/ipu7/camera0/color"
    uint32_t n_slots = 8;
    uint32_t slot_size = 0;  // bytes per frame; caller computes
    // Directory under which the AF_UNIX rendezvous socket is created.
    // Defaults to ${XDG_RUNTIME_DIR}/camera_shm or /tmp/camera_shm.
    std::string socket_dir = "";
  };

  // Logger is borrowed; must outlive this object.
  SharedMemoryRegion(const Config & cfg, rclcpp::Logger logger);

  ~SharedMemoryRegion();

  SharedMemoryRegion(const SharedMemoryRegion &) = delete;
  SharedMemoryRegion & operator=(const SharedMemoryRegion &) = delete;

  // Must be called exactly once before the first frame. Returns false on
  // unrecoverable failure (memfd_create, mmap, or socket bind failed).
  bool allocate();

  // Tears down the rendezvous socket, joins the accept thread, unmaps,
  // and closes the memfd.  Idempotent.
  void release();

  // Pointer to slot k (0 ≤ k < n_slots).  Valid until release().
  void * slot_ptr(uint32_t k) const;

  // Advance the write cursor; returns the slot index the caller should
  // fill.  Thread-safe wrt readers via release-store on write_seq_.
  uint32_t next_write_slot();

  // Commit the slot that was returned by next_write_slot(): bumps
  // the generation counter and publishes write_seq_.
  void commit_write();

  // Hand the caller a shared_ptr whose destructor decrements the reader
  // count for slot `k`.  While at least one lease for slot k is alive
  // next_write_slot() will skip that slot.  The lease is cheap: one
  // atomic decrement at destruction time.
  std::shared_ptr<RegionSlotLease> acquire_lease(uint32_t k);

  // Accessors for populating SharedMemoryRegion.msg.
  const std::string & region_id() const { return cfg_.region_id; }
  uint32_t n_slots() const { return cfg_.n_slots; }
  uint32_t slot_size() const { return cfg_.slot_size; }
  const std::string & socket_path() const { return socket_path_; }

private:
  Config cfg_;
  rclcpp::Logger logger_;

  // memfd-backed mapping (the only allocation).
  int mem_fd_ = -1;
  void * base_ptr_ = nullptr;
  size_t total_bytes_ = 0;

  // AF_UNIX rendezvous: a listening socket that hands the memfd to
  // every subscriber that connects.
  std::string socket_path_;
  int listen_fd_ = -1;
  std::thread accept_thr_;
  std::atomic<bool> stop_{false};

  // Write cursor — only the publisher thread advances.  Readers snapshot.
  std::atomic<uint32_t> write_seq_{0};
  uint32_t pending_slot_ = 0;

  // Per-slot in-process reader counts.  Incremented by acquire_lease(),
  // decremented by the lease destructor.  next_write_slot() skips any
  // slot whose count is > 0 (at most n_slots-1 consecutive misses).
  std::vector<std::atomic<uint32_t>> slot_readers_;

  bool allocateMemfd();
  bool startFdServer();
  void acceptLoop();
  bool sendFd(int peer_fd);
};

}  // namespace rpp_camera_shm

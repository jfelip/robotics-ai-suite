// SPDX-FileCopyrightText: (C) 2026 Intel Corporation
//
// SPDX-License-Identifier: Apache-2.0

#include "rpp_camera_shm/shared_memory_region.hpp"

#include <fcntl.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <utility>

namespace rpp_camera_shm
{

// Inline definition — RegionSlotLease needs to be a complete type with a
// virtual destructor so shared_ptr can delete it via the base class.
// It carries a back-pointer so the deleter can decrement the slot count.
class SlotLeaseImpl final : public RegionSlotLease
{
public:
  SlotLeaseImpl(std::atomic<uint32_t> * counter) : counter_(counter) {}
  ~SlotLeaseImpl() override
  {
    if (counter_) counter_->fetch_sub(1, std::memory_order_release);
  }

private:
  std::atomic<uint32_t> * counter_;
};

namespace
{

// Sanitise region_id ("/ipu7/camera0/color") into a leaf filename safe for
// AF_UNIX paths.  Replaces '/' with '_' and strips the leading underscore.
std::string regionIdToLeaf(const std::string & region_id)
{
  std::string s = region_id;
  for (auto & c : s) {
    if (c == '/') c = '_';
  }
  while (!s.empty() && s.front() == '_') s.erase(s.begin());
  if (s.empty()) s = "region";
  return s;
}

// Resolve the directory the rendezvous socket lives in.  Honour an
// explicit override, then $XDG_RUNTIME_DIR, then /tmp.  Creates it if
// missing.  Returns empty string on failure.
std::string resolveSocketDir(const std::string & override_dir, rclcpp::Logger logger)
{
  auto try_dir = [&](const std::string & dir) -> std::string {
    if (dir.empty()) return "";
    // mkdir is idempotent: EEXIST is fine.
    if (::mkdir(dir.c_str(), 0700) != 0 && errno != EEXIST) {
      RCLCPP_DEBUG(logger, "mkdir(%s) failed: %s", dir.c_str(), std::strerror(errno));
      return "";
    }
    struct stat st{};
    if (::stat(dir.c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) return "";
    if (::access(dir.c_str(), W_OK) != 0) return "";
    return dir;
  };

  if (auto p = try_dir(override_dir); !p.empty()) return p;
  if (const char * xdg = std::getenv("XDG_RUNTIME_DIR"); xdg && *xdg) {
    if (auto p = try_dir(std::string(xdg) + "/camera_shm"); !p.empty()) return p;
  }
  if (auto p = try_dir("/tmp/camera_shm"); !p.empty()) return p;
  return "";
}

}  // namespace

SharedMemoryRegion::SharedMemoryRegion(const Config & cfg, rclcpp::Logger logger)
: cfg_(cfg), logger_(logger)
{
}

SharedMemoryRegion::~SharedMemoryRegion() { release(); }

bool SharedMemoryRegion::allocate()
{
  if (cfg_.slot_size == 0 || cfg_.n_slots == 0) {
    RCLCPP_ERROR(
      logger_, "SharedMemoryRegion[%s]: invalid geometry (n_slots=%u slot_size=%u)",
      cfg_.region_id.c_str(), cfg_.n_slots, cfg_.slot_size);
    return false;
  }
  total_bytes_ = static_cast<size_t>(cfg_.n_slots) * cfg_.slot_size;
  slot_readers_ = std::vector<std::atomic<uint32_t>>(cfg_.n_slots);
  for (auto & c : slot_readers_) c.store(0, std::memory_order_relaxed);

  if (!allocateMemfd()) return false;
  if (!startFdServer()) {
    release();
    return false;
  }

  RCLCPP_INFO(
    logger_,
    "SharedMemoryRegion[%s] ready: %u slots × %u B = %zu B, "
    "memfd=%d socket=%s",
    cfg_.region_id.c_str(), cfg_.n_slots, cfg_.slot_size, total_bytes_, mem_fd_,
    socket_path_.c_str());
  return true;
}

bool SharedMemoryRegion::allocateMemfd()
{
  // Anonymous, CLOEXEC, sealable.  Sealing keeps the geometry stable
  // for every subscriber that receives the fd: nobody can ftruncate
  // the region out from under a reader.
  mem_fd_ = ::memfd_create(
    ("rpp_camera_shm_" + regionIdToLeaf(cfg_.region_id)).c_str(), MFD_CLOEXEC | MFD_ALLOW_SEALING);
  if (mem_fd_ < 0) {
    RCLCPP_ERROR(
      logger_, "memfd_create failed for %s: %s", cfg_.region_id.c_str(), std::strerror(errno));
    return false;
  }
  if (::ftruncate(mem_fd_, static_cast<off_t>(total_bytes_)) != 0) {
    RCLCPP_ERROR(logger_, "ftruncate(memfd, %zu) failed: %s", total_bytes_, std::strerror(errno));
    ::close(mem_fd_);
    mem_fd_ = -1;
    return false;
  }
  // Lock the size; subscribers can still PROT_READ-mmap.
  if (::fcntl(mem_fd_, F_ADD_SEALS, F_SEAL_SHRINK | F_SEAL_GROW) != 0) {
    // Non-fatal: sealing failure means subscribers theoretically could
    // resize the fd, but they are read-only consumers in practice.
    RCLCPP_DEBUG(logger_, "fcntl(F_ADD_SEALS) failed: %s", std::strerror(errno));
  }
  base_ptr_ = ::mmap(nullptr, total_bytes_, PROT_READ | PROT_WRITE, MAP_SHARED, mem_fd_, 0);
  if (base_ptr_ == MAP_FAILED) {
    RCLCPP_ERROR(logger_, "mmap(memfd) failed: %s", std::strerror(errno));
    base_ptr_ = nullptr;
    ::close(mem_fd_);
    mem_fd_ = -1;
    return false;
  }
  return true;
}

bool SharedMemoryRegion::startFdServer()
{
  const std::string dir = resolveSocketDir(cfg_.socket_dir, logger_);
  if (dir.empty()) {
    RCLCPP_ERROR(
      logger_,
      "Cannot find a writable directory for the rendezvous socket "
      "(tried socket_dir, $XDG_RUNTIME_DIR/camera_shm, /tmp/camera_shm)");
    return false;
  }
  socket_path_ = dir + "/" + regionIdToLeaf(cfg_.region_id) + ".sock";

  // Stale socket from a prior crashed run.  AF_UNIX sockets are not
  // reclaimed on process exit (in contrast to flock-protected files);
  // unlink unconditionally before bind.  If a peer process is still
  // listening, bind() will succeed against the new inode anyway.
  ::unlink(socket_path_.c_str());

  listen_fd_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (listen_fd_ < 0) {
    RCLCPP_ERROR(logger_, "socket(AF_UNIX) failed: %s", std::strerror(errno));
    return false;
  }
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  if (socket_path_.size() >= sizeof(addr.sun_path)) {
    RCLCPP_ERROR(logger_, "socket path too long: %s", socket_path_.c_str());
    ::close(listen_fd_);
    listen_fd_ = -1;
    return false;
  }
  std::strncpy(addr.sun_path, socket_path_.c_str(), sizeof(addr.sun_path) - 1);
  if (::bind(listen_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
    RCLCPP_ERROR(logger_, "bind(%s) failed: %s", socket_path_.c_str(), std::strerror(errno));
    ::close(listen_fd_);
    listen_fd_ = -1;
    return false;
  }
  ::chmod(socket_path_.c_str(), 0600);
  if (::listen(listen_fd_, 16) < 0) {
    RCLCPP_ERROR(logger_, "listen(%s) failed: %s", socket_path_.c_str(), std::strerror(errno));
    ::close(listen_fd_);
    listen_fd_ = -1;
    ::unlink(socket_path_.c_str());
    return false;
  }
  accept_thr_ = std::thread([this] { acceptLoop(); });
  return true;
}

void SharedMemoryRegion::acceptLoop()
{
  while (!stop_.load(std::memory_order_acquire)) {
    // Use poll() with a timeout so the loop can check stop_ periodically.
    // A plain blocking accept4() cannot be interrupted by close() in
    // another thread (POSIX UB on Linux), causing join() to hang forever.
    struct pollfd pfd{listen_fd_, POLLIN, 0};
    const int r = ::poll(&pfd, 1, 200);  // 200 ms timeout
    if (r < 0) {
      if (errno == EINTR) continue;
      break;  // EBADF / EINVAL — socket was closed
    }
    if (r == 0) continue;  // timeout — re-check stop_

    int peer = ::accept4(listen_fd_, nullptr, nullptr, SOCK_CLOEXEC);
    if (peer < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) continue;
      if (stop_.load(std::memory_order_acquire)) break;
      if (errno == EBADF || errno == EINVAL) break;  // socket closed
      RCLCPP_WARN(
        logger_, "SharedMemoryRegion[%s]: accept failed: %s", cfg_.region_id.c_str(),
        std::strerror(errno));
      continue;
    }
    if (!sendFd(peer)) {
      RCLCPP_WARN(
        logger_, "SharedMemoryRegion[%s]: failed to send fd to peer", cfg_.region_id.c_str());
    }
    ::close(peer);
  }
}

bool SharedMemoryRegion::sendFd(int peer_fd)
{
  RegionHandshake hs{};
  hs.magic = kRegionHandshakeMagic;
  hs.version = kRegionHandshakeVersion;
  hs.total_bytes = total_bytes_;
  hs.n_slots = cfg_.n_slots;
  hs.slot_size = cfg_.slot_size;

  iovec iov{&hs, sizeof(hs)};
  char ctrl[CMSG_SPACE(sizeof(int))];
  std::memset(ctrl, 0, sizeof(ctrl));

  msghdr msg{};
  msg.msg_iov = &iov;
  msg.msg_iovlen = 1;
  msg.msg_control = ctrl;
  msg.msg_controllen = sizeof(ctrl);

  cmsghdr * c = CMSG_FIRSTHDR(&msg);
  c->cmsg_level = SOL_SOCKET;
  c->cmsg_type = SCM_RIGHTS;
  c->cmsg_len = CMSG_LEN(sizeof(int));
  std::memcpy(CMSG_DATA(c), &mem_fd_, sizeof(int));

  ssize_t n = ::sendmsg(peer_fd, &msg, MSG_NOSIGNAL);
  return n == static_cast<ssize_t>(sizeof(hs));
}

void SharedMemoryRegion::release()
{
  stop_.store(true, std::memory_order_release);
  if (listen_fd_ >= 0) {
    ::shutdown(listen_fd_, SHUT_RDWR);
    ::close(listen_fd_);
    listen_fd_ = -1;
  }
  if (accept_thr_.joinable()) accept_thr_.join();
  if (!socket_path_.empty()) {
    ::unlink(socket_path_.c_str());
    socket_path_.clear();
  }
  if (base_ptr_) {
    ::munmap(base_ptr_, total_bytes_);
    base_ptr_ = nullptr;
  }
  if (mem_fd_ >= 0) {
    ::close(mem_fd_);
    mem_fd_ = -1;
  }
  total_bytes_ = 0;
  stop_.store(false, std::memory_order_release);
}

void * SharedMemoryRegion::slot_ptr(uint32_t k) const
{
  if (!base_ptr_ || k >= cfg_.n_slots) return nullptr;
  return static_cast<uint8_t *>(base_ptr_) + static_cast<size_t>(k) * cfg_.slot_size;
}

uint32_t SharedMemoryRegion::next_write_slot()
{
  // Skip any slot currently leased by in-process subscribers, bounded to
  // n_slots probes.  If every slot is busy we overwrite the nominal one
  // anyway — torn frame for the straggler is preferable to stalling the
  // camera thread.
  const uint32_t n = cfg_.n_slots;
  for (uint32_t i = 0; i < n; ++i) {
    uint32_t cand = (write_seq_.load(std::memory_order_relaxed) + i) % n;
    if (slot_readers_.empty() || slot_readers_[cand].load(std::memory_order_acquire) == 0) {
      pending_slot_ = cand;
      return cand;
    }
  }
  pending_slot_ = write_seq_.load(std::memory_order_relaxed) % n;
  return pending_slot_;
}

void SharedMemoryRegion::commit_write() { write_seq_.fetch_add(1, std::memory_order_release); }

std::shared_ptr<RegionSlotLease> SharedMemoryRegion::acquire_lease(uint32_t k)
{
  if (slot_readers_.empty() || k >= cfg_.n_slots) return nullptr;
  slot_readers_[k].fetch_add(1, std::memory_order_acquire);
  return std::make_shared<SlotLeaseImpl>(&slot_readers_[k]);
}

}  // namespace rpp_camera_shm

// SPDX-FileCopyrightText: (C) 2026 Intel Corporation
//
// SPDX-License-Identifier: Apache-2.0

#pragma once

// ---------------------------------------------------------------------------
// ShmFrameSubscriber — header-only C++ consumer for the rpp_camera_msgs
// SharedMemoryRegion + SharedMemoryFrame topic pair.
//
// C++ counterpart of rpp_camera_shm.shm_subscriber. Header-only so downstream packages
// compile it with their own toolchain (it needs only POSIX + rclcpp + the
// generated rpp_camera_msgs messages — no SYCL/VPL/Intel toolchain).
//
// Wire protocol (mirror of the producer; see SharedMemoryRegion.msg):
//   1. Producer latches SharedMemoryRegion carrying `socket_path`.
//   2. Consumer connects to the AF_UNIX SOCK_STREAM socket; the producer
//      sends exactly one message with one memfd in SCM_RIGHTS and a 24-byte
//      payload: uint32 magic 'USMF', uint32 version, uint64 total_bytes,
//      uint32 n_slots, uint32 slot_size — then closes the connection.
//   3. Consumer mmap()s the memfd (MAP_SHARED) and reads slot
//      `frame_seq % n_slots` on every SharedMemoryFrame.
//
// Ring slots are recycled by the producer, so a consumer MUST copy the
// pixel bytes out of the view before returning from the callback.
// ---------------------------------------------------------------------------

#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "rpp_camera_msgs/msg/shared_memory_frame.hpp"
#include "rpp_camera_msgs/msg/shared_memory_region.hpp"

namespace rpp_camera_shm
{

/// Zero-copy view of one ring slot, valid only for the duration of the callback.
struct ShmFrameView
{
  const uint8_t * data{nullptr};  ///< pointer to slot pixel data (do NOT retain)
  std::size_t size{0};            ///< slot_size bytes
  std::uint32_t width{0};
  std::uint32_t height{0};
  std::uint32_t stride{0};        ///< bytes per row (plane 0); 0 => natural
  std::string pixel_format;       ///< DRM fourcc / ROS encoding, e.g. "NV12", "Z16"
  std::uint8_t stream_type{0};    ///< 0 color, 1 depth, 2 ir_l, 3 ir_r, 4 conf
};

/// Subscribes to a (region, frame) topic pair and delivers per-frame slot views.
class ShmFrameSubscriber
{
public:
  using Callback = std::function<void(
      const rpp_camera_msgs::msg::SharedMemoryFrame &, const ShmFrameView &)>;

  ShmFrameSubscriber(
      rclcpp::Node * node, const std::string & region_topic,
      const std::string & frame_topic, Callback callback,
      std::size_t frame_qos_depth = 10,
      const rclcpp::SubscriptionOptions & options = rclcpp::SubscriptionOptions())
  : node_(node),
    callback_(std::move(callback)),
    logger_(node->get_logger().get_child("shm_frame_subscriber"))
  {
    const rclcpp::QoS region_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    rclcpp::QoS frame_qos =
        rclcpp::QoS(rclcpp::KeepLast(frame_qos_depth)).best_effort().durability_volatile();

    sub_region_ = node_->create_subscription<rpp_camera_msgs::msg::SharedMemoryRegion>(
        region_topic, region_qos,
        [this](rpp_camera_msgs::msg::SharedMemoryRegion::ConstSharedPtr msg) {
          on_region(*msg);
        },
        options);
    sub_frame_ = node_->create_subscription<rpp_camera_msgs::msg::SharedMemoryFrame>(
        frame_topic, frame_qos,
        [this](rpp_camera_msgs::msg::SharedMemoryFrame::ConstSharedPtr msg) {
          on_frame(*msg);
        },
        options);
  }

  ~ShmFrameSubscriber()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (region_) {
      release(*region_);
      region_.reset();
    }
  }

  ShmFrameSubscriber(const ShmFrameSubscriber &) = delete;
  ShmFrameSubscriber & operator=(const ShmFrameSubscriber &) = delete;

private:
  static constexpr std::uint32_t kMagic = 0x554D4653u;  // 'USMF'
  static constexpr std::uint32_t kVersion = 1u;

  struct Region
  {
    std::string region_id;
    std::uint32_t n_slots{0};
    std::uint32_t slot_size{0};
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t stride{0};
    std::string pixel_format;
    std::uint8_t stream_type{0};
    std::size_t nbytes{0};
    void * base{MAP_FAILED};
  };

  void on_region(const rpp_camera_msgs::msg::SharedMemoryRegion & msg)
  {
    std::unique_ptr<Region> imported;
    try {
      imported = import_region(msg);
    } catch (const std::exception & exc) {
      RCLCPP_ERROR(
          logger_, "shm region import failed for %s: %s", msg.region_id.c_str(),
          exc.what());
      return;
    }

    std::unique_ptr<Region> old;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      old = std::move(region_);
      region_ = std::move(imported);
    }
    if (old) {
      release(*old);
    }
    RCLCPP_INFO(
        logger_, "shm region ready: %s %ux%u %s slots=%u socket=%s",
        msg.region_id.c_str(), msg.width, msg.height, msg.pixel_format.c_str(),
        msg.n_slots, msg.socket_path.c_str());
  }

  void on_frame(const rpp_camera_msgs::msg::SharedMemoryFrame & msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!region_ || region_->base == MAP_FAILED) {
      return;
    }
    if (msg.region_id != region_->region_id) {
      return;  // stale frame against a recreated region
    }
    if (msg.slot_index >= region_->n_slots) {
      RCLCPP_WARN(
          logger_, "slot_index %u out of range (n_slots=%u)", msg.slot_index,
          region_->n_slots);
      return;
    }

    ShmFrameView view;
    view.data = static_cast<const uint8_t *>(region_->base) +
        static_cast<std::size_t>(msg.slot_index) * region_->slot_size;
    view.size = region_->slot_size;
    view.width = region_->width;
    view.height = region_->height;
    view.stride = region_->stride;
    view.pixel_format = region_->pixel_format;
    view.stream_type = region_->stream_type;

    if (callback_) {
      callback_(msg, view);
    }
  }

  std::unique_ptr<Region> import_region(const rpp_camera_msgs::msg::SharedMemoryRegion & msg)
  {
    if (msg.socket_path.empty()) {
      throw std::runtime_error("region has no socket_path");
    }
    const std::size_t nbytes =
        static_cast<std::size_t>(msg.n_slots) * static_cast<std::size_t>(msg.slot_size);
    if (nbytes == 0) {
      throw std::runtime_error("region has zero size");
    }

    const int fd = recv_memfd(msg.socket_path, nbytes, msg.n_slots, msg.slot_size);
    void * base = MAP_FAILED;
    // MAP_SHARED so we alias the producer's physical pages. PROT_READ only:
    // consumers must never write into a slot (the producer owns the bytes).
    base = ::mmap(nullptr, nbytes, PROT_READ, MAP_SHARED, fd, 0);
    const int map_errno = errno;
    ::close(fd);
    if (base == MAP_FAILED) {
      throw std::runtime_error(std::string("mmap failed: ") + std::strerror(map_errno));
    }

    auto region = std::make_unique<Region>();
    region->region_id = msg.region_id;
    region->n_slots = msg.n_slots;
    region->slot_size = msg.slot_size;
    region->width = msg.width;
    region->height = msg.height;
    region->stride = msg.stride;
    region->pixel_format = msg.pixel_format;
    region->stream_type = msg.stream_type;
    region->nbytes = nbytes;
    region->base = base;
    return region;
  }

  int recv_memfd(
      const std::string & socket_path, std::uint64_t expected_total,
      std::uint32_t expected_n_slots, std::uint32_t expected_slot_size)
  {
    const int sock = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (sock < 0) {
      throw std::runtime_error(std::string("socket() failed: ") + std::strerror(errno));
    }

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    if (socket_path.size() >= sizeof(addr.sun_path)) {
      ::close(sock);
      throw std::runtime_error("socket_path too long for sockaddr_un");
    }
    std::memcpy(addr.sun_path, socket_path.c_str(), socket_path.size());

    if (::connect(sock, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
      const int e = errno;
      ::close(sock);
      throw std::runtime_error(std::string("connect(") + socket_path + ") failed: " + std::strerror(e));
    }

#pragma pack(push, 1)
    struct Handshake
    {
      std::uint32_t magic;
      std::uint32_t version;
      std::uint64_t total_bytes;
      std::uint32_t n_slots;
      std::uint32_t slot_size;
    };
#pragma pack(pop)
    static_assert(sizeof(Handshake) == 24, "handshake must be 24 bytes");

    Handshake header{};
    iovec iov{};
    iov.iov_base = &header;
    iov.iov_len = sizeof(header);

    alignas(struct cmsghdr) char control[CMSG_SPACE(sizeof(int))];
    std::memset(control, 0, sizeof(control));

    msghdr message{};
    message.msg_iov = &iov;
    message.msg_iovlen = 1;
    message.msg_control = control;
    message.msg_controllen = sizeof(control);

    const ssize_t received = ::recvmsg(sock, &message, 0);
    if (received < 0) {
      const int e = errno;
      ::close(sock);
      throw std::runtime_error(std::string("recvmsg failed: ") + std::strerror(e));
    }
    if (received != static_cast<ssize_t>(sizeof(header))) {
      ::close(sock);
      throw std::runtime_error("short handshake header from producer");
    }
    if (header.magic != kMagic) {
      ::close(sock);
      throw std::runtime_error("bad handshake magic");
    }
    if (header.version != kVersion) {
      ::close(sock);
      throw std::runtime_error("unsupported handshake version");
    }
    if (header.total_bytes != expected_total || header.n_slots != expected_n_slots ||
        header.slot_size != expected_slot_size) {
      ::close(sock);
      throw std::runtime_error("handshake descriptor mismatch");
    }

    int fd = -1;
    for (cmsghdr * cmsg = CMSG_FIRSTHDR(&message); cmsg != nullptr;
         cmsg = CMSG_NXTHDR(&message, cmsg)) {
      if (cmsg->cmsg_level == SOL_SOCKET && cmsg->cmsg_type == SCM_RIGHTS) {
        std::memcpy(&fd, CMSG_DATA(cmsg), sizeof(fd));
        break;
      }
    }
    ::close(sock);
    if (fd < 0) {
      throw std::runtime_error("producer did not send a memfd via SCM_RIGHTS");
    }
    return fd;
  }

  void release(Region & region)
  {
    if (region.base != MAP_FAILED && region.base != nullptr) {
      ::munmap(region.base, region.nbytes);
      region.base = MAP_FAILED;
    }
  }

  rclcpp::Node * node_;
  Callback callback_;
  rclcpp::Logger logger_;
  std::mutex mutex_;
  std::unique_ptr<Region> region_;
  rclcpp::Subscription<rpp_camera_msgs::msg::SharedMemoryRegion>::SharedPtr sub_region_;
  rclcpp::Subscription<rpp_camera_msgs::msg::SharedMemoryFrame>::SharedPtr sub_frame_;
};

}  // namespace rpp_camera_shm

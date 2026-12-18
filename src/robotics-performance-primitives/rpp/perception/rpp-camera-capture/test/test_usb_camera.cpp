// Copyright (c) 2026 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <array>
#include <filesystem>
#include <limits>

#include "rpp_camera_capture/usb_camera_helpers.hpp"
#include "rpp_camera_shm/shared_memory_region.hpp"

using namespace rpp_camera_capture;
using namespace rpp_camera_shm;

TEST(UsbCamera, ProfilesAreStrict) {
  const auto profile = parse_usb_profile("424x240x30");
  EXPECT_EQ(profile.width, 424);
  EXPECT_EQ(profile.height, 240);
  EXPECT_EQ(profile.fps, 30);
  for (const auto * bad : {"0x480x30", "640x480", "640x480x30garbage",
                           "-1x480x30", "99999x1x30"}) {
    EXPECT_THROW(parse_usb_profile(bad), std::exception);
  }
}

TEST(UsbCamera, PaddedRowsArePackedWithoutPadding) {
  const std::array<uint8_t, 12> source{1, 2, 3, 4, 99, 99, 5, 6, 7, 8, 99, 99};
  std::array<uint8_t, 8> destination{};
  copy_usb_rows(destination.data(), source.data(), 4, 2, 6, source.size());
  EXPECT_EQ(destination, (std::array<uint8_t, 8>{1, 2, 3, 4, 5, 6, 7, 8}));
  EXPECT_THROW(copy_usb_rows(destination.data(), source.data(), 4, 2, 3, 12),
               std::invalid_argument);
  EXPECT_THROW(copy_usb_rows(destination.data(), source.data(), 4, 2, 6, 11),
               std::invalid_argument);
}

TEST(UsbCamera, DepthUnitsMatchExistingMillimetreConsumers) {
  std::array<uint16_t, 5> values{0, 1, 10, 1000, 65535};
  depth_to_millimetres(values.data(), values.size(), 0.0001);
  EXPECT_EQ(values, (std::array<uint16_t, 5>{0, 0, 1, 100, 6554}));
  values = {0, 1, 10, 1000, 65535};
  depth_to_millimetres(values.data(), values.size(), 0.002);
  EXPECT_EQ(values, (std::array<uint16_t, 5>{0, 2, 20, 2000, 0}));
  EXPECT_THROW(depth_to_millimetres(values.data(), values.size(), 0),
               std::invalid_argument);
  EXPECT_THROW(depth_to_millimetres(values.data(), values.size(),
                                    std::numeric_limits<double>::quiet_NaN()),
               std::invalid_argument);
}

TEST(UsbCamera, RingUsesExistingFdHandshakeAndSharedPages) {
  char directory[] = "/tmp/usb-ring-test-XXXXXX";
  ASSERT_NE(::mkdtemp(directory), nullptr);
  std::string socket_path;
  {
    SharedMemoryRegion ring({"/wrist/color/test", 4, 32, directory},
                            rclcpp::get_logger("test"));
    ASSERT_TRUE(ring.allocate());
    socket_path = ring.socket_path();
    const int peer = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
    ASSERT_GE(peer, 0);
    timeval timeout{2, 0};
    ASSERT_EQ(
        ::setsockopt(peer, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)),
        0);
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, socket_path.c_str(),
                 sizeof(address.sun_path) - 1);
    ASSERT_EQ(::connect(peer, reinterpret_cast<sockaddr *>(&address),
                        sizeof(address)),
              0);
    RegionHandshake handshake{};
    iovec data{&handshake, sizeof(handshake)};
    alignas(cmsghdr) char control[CMSG_SPACE(sizeof(int))]{};
    msghdr message{};
    message.msg_iov = &data;
    message.msg_iovlen = 1;
    message.msg_control = control;
    message.msg_controllen = sizeof(control);
    ASSERT_EQ(::recvmsg(peer, &message, MSG_WAITALL), sizeof(handshake));
    ::close(peer);
    EXPECT_EQ(handshake.magic, kRegionHandshakeMagic);
    EXPECT_EQ(handshake.version, 1U);
    EXPECT_EQ(handshake.total_bytes, 128U);
    EXPECT_EQ(handshake.n_slots, 4U);
    EXPECT_EQ(handshake.slot_size, 32U);
    const auto * ancillary = CMSG_FIRSTHDR(&message);
    ASSERT_NE(ancillary, nullptr);
    ASSERT_EQ(ancillary->cmsg_type, SCM_RIGHTS);
    int fd = -1;
    std::memcpy(&fd, CMSG_DATA(ancillary), sizeof(fd));
    ASSERT_GE(fd, 0);
    void * mapped = ::mmap(nullptr, 128, PROT_READ, MAP_SHARED, fd, 0);
    ASSERT_NE(mapped, MAP_FAILED);
    for (uint32_t sequence = 0; sequence < 10; ++sequence) {
      const auto slot = ring.next_write_slot();
      EXPECT_EQ(slot, sequence % 4);
      std::memset(ring.slot_ptr(slot), sequence + 1, 32);
      ring.commit_write();
      EXPECT_EQ(static_cast<uint8_t *>(mapped)[slot * 32], sequence + 1);
    }
    ::munmap(mapped, 128);
    ::close(fd);
  }
  EXPECT_FALSE(std::filesystem::exists(socket_path));
  EXPECT_TRUE(std::filesystem::remove(directory));
}

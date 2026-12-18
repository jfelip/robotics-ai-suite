# SPDX-FileCopyrightText: (C) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

"""No-hardware checks for padded shared-memory pixel views."""

import unittest

import numpy as np


from rpp_camera_shm import shm_subscriber as subscriber
from rpp_camera_msgs.msg import SharedMemoryFrame, SharedMemoryRegion


class PaddedSharedMemoryTests(unittest.TestCase):
    def test_message_fields_are_unchanged(self):
        self.assertEqual(SharedMemoryFrame.get_fields_and_field_types(), {
            "header": "std_msgs/Header", "region_id": "string",
            "slot_index": "uint32", "frame_seq": "uint32",
            "hw_stamp": "builtin_interfaces/Time", "exposure_us": "uint32",
            "gain": "float", "convert_ms": "float",
        })
        self.assertEqual(SharedMemoryRegion.get_fields_and_field_types(), {
            "header": "std_msgs/Header", "region_id": "string",
            "n_slots": "uint32", "slot_size": "uint32", "width": "uint32",
            "height": "uint32", "stride": "uint32", "pixel_format": "string",
            "stream_type": "uint8", "socket_path": "string",
        })

    def test_four_channel_encodings_respect_row_padding(self):
        for encoding in ("bgra", "rgba", "bgra8", "rgba8"):
            with self.subTest(encoding=encoding):
                width, height, stride = 5, 3, 28
                pixels = np.arange(height * width * 4, dtype=np.uint8).reshape(height, width, 4)
                memory = np.full((height, stride), 0xE7, dtype=np.uint8)
                memory[:, :width * 4] = pixels.reshape(height, width * 4)
                strides = subscriber.SharedMemoryFrameSubscriber._compute_strides(
                    encoding, pixels.shape, stride, width, height, "uint8",
                )
                self.assertEqual(strides, (stride, 4, 1))
                view = subscriber._slot_view(memory.ctypes.data, 0, pixels.shape, "uint8", strides)
                np.testing.assert_array_equal(view, pixels)
                memory[1, 0] = 99
                self.assertEqual(view[1, 0, 0], 99)

    def test_tightly_packed_four_channel_images_keep_default_strides(self):
        for encoding in ("bgra", "rgba", "bgra8", "rgba8"):
            self.assertIsNone(subscriber.SharedMemoryFrameSubscriber._compute_strides(
                encoding, (3, 5, 4), 20, 5, 3, "uint8",
            ))

    def test_existing_depth_and_rgb_padding(self):
        self.assertEqual(subscriber.SharedMemoryFrameSubscriber._compute_strides(
            "mono16", (3, 5), 16, 5, 3, "uint16",
        ), (16, 2))
        self.assertEqual(subscriber.SharedMemoryFrameSubscriber._compute_strides(
            "rgb8", (3, 5, 3), 20, 5, 3, "uint8",
        ), (20, 3, 1))


if __name__ == "__main__":
    unittest.main()

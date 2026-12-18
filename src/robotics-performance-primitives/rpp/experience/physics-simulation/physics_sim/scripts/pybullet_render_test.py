# Copyright (c) 2026 Intel Corporation
# SPDX-License-Identifier: Apache-2.0

import numpy as np
import pybullet as p
import time
import pybullet_data
from collections import deque
import cv2

# Connect to PyBullet GUI
p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.loadURDF('plane.urdf')
p.loadURDF("r2d2.urdf", [0, 0, 1])
p.loadURDF('cube_small.urdf', basePosition=[0.0, 0.0, 0.025])
cube_trans = p.loadURDF('cube_small.urdf', basePosition=[0.0, 0.1, 0.025])
p.changeVisualShape(cube_trans, -1, rgbaColor=[1, 1, 1, 0.1])

width = 640
height = 480
fov = 60
aspect = width / height
near = 0.02
far = 1

view_matrix = p.computeViewMatrix([0, 0, 0.5], [0, 0, 0], [1, 0, 0])
projection_matrix = p.computeProjectionMatrixFOV(fov, aspect, near, far)

ROLLING_WINDOW = 30
render_times = deque(maxlen=ROLLING_WINDOW)
transfer_times = deque(maxlen=ROLLING_WINDOW)

p.configureDebugVisualizer(p.COV_ENABLE_SEGMENTATION_MARK_PREVIEW, 0)
p.configureDebugVisualizer(p.COV_ENABLE_DEPTH_BUFFER_PREVIEW, 0)
p.configureDebugVisualizer(p.COV_ENABLE_RGB_BUFFER_PREVIEW, 0)

print("Press 'q' in the OpenCV window or Ctrl+C in the terminal to exit the loop and close the window.")
try:
    while p.isConnected():
        t_render_start = time.time()
        images = p.getCameraImage(width,
                                  height,
                                  view_matrix,
                                  projection_matrix,
                                  shadow=True,
                                  renderer=p.ER_BULLET_HARDWARE_OPENGL)
        t_render_end = time.time()
        # Image transfer (simulate transfer to numpy/CPU)
        t_transfer_start = time.time()
        rgb_opengl = np.reshape(images[2], (height, width, 4))[:, :, :3]  # Drop alpha
        # rgb_opengl = (rgb_opengl * (1. / 255.)).astype(np.float32)
        rgb_bgr = rgb_opengl[..., ::-1]  # Convert to BGR for OpenCV
        rgb_bgr = np.ascontiguousarray(rgb_bgr, dtype=np.uint8)
        t_transfer_end = time.time()

        render_time = (t_render_end - t_render_start) * 1000  # ms
        transfer_time = (t_transfer_end - t_transfer_start) * 1000  # ms
        render_times.append(render_time)
        transfer_times.append(transfer_time)

        # Overlay metrics on the image
        metrics = f"Avg Render: {np.mean(render_times):.2f} ms | Avg Transfer: {np.mean(transfer_times):.2f} ms"
        cv2.putText(rgb_bgr, metrics, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        cv2.imshow('PyBullet Camera (OpenGL)', rgb_bgr)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            print("\nExiting rendering loop (OpenCV window closed).")
            break

        p.stepSimulation()
        time.sleep(0.01)
except KeyboardInterrupt:
    print("\nExiting rendering loop (KeyboardInterrupt).")
finally:
    p.disconnect()
    cv2.destroyAllWindows()

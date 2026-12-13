#!/usr/bin/env python3
"""Raw-depth tape-measure probe.

Run in the user's normal terminal while the ZED chain is up.  Aim the camera
centre at a cone placed at a known tape distance (e.g. 2/3/4 m) and read the
printed median depth.  If the raw depth is already ~1.19x the tape value, the
inflation comes from the depth image itself (SDK/calibration side); if the raw
depth is accurate, the detector's sampling coordinates are at fault.

No YOLO / no detection node involved - pure depth topic.
"""

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

DEPTH_TOPIC = "/zed2i/zed_node/depth/depth_registered"
INFO_TOPIC = "/zed2i/zed_node/rgb/color/rect/image/camera_info"
WIN = 15  # centre window half-size -> 31x31 patch


class DepthProbe(Node):
    def __init__(self) -> None:
        super().__init__("depth_probe")
        self.info = None
        self.last_print = 0.0
        self.create_subscription(CameraInfo, INFO_TOPIC, self._on_info, 10)
        self.create_subscription(Image, DEPTH_TOPIC, self._on_depth,
                                 qos_profile_sensor_data)

    def _on_info(self, msg: CameraInfo) -> None:
        self.info = msg

    def _on_depth(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self.last_print < 0.5:
            return
        self.last_print = now
        # 32FC1 single-channel float32 (metres); decode without cv_bridge.
        depth = np.frombuffer(msg.data, dtype=np.float32).reshape(
            msg.height, msg.width)
        h, w = depth.shape[:2]
        cy, cx = h // 2, w // 2
        patch = depth[max(0, cy - WIN):cy + WIN + 1,
                      max(0, cx - WIN):cx + WIN + 1]
        valid = patch[np.isfinite(patch) & (patch > 0.0)]
        info_txt = ""
        if self.info is not None:
            k = self.info.k
            info_txt = (f" | info {self.info.width}x{self.info.height} "
                        f"fx={k[0]:.1f} fy={k[4]:.1f} cx={k[2]:.1f} cy={k[5]:.1f}")
        if valid.size == 0:
            print(f"depth {w}x{h} centre: NO VALID VALUES{info_txt}", flush=True)
            return
        print(
            f"depth {w}x{h} centre 31x31: median={float(np.median(valid)):.3f} m "
            f"mean={float(valid.mean()):.3f} min={float(valid.min()):.3f} "
            f"max={float(valid.max()):.3f} n={valid.size}{info_txt}",
            flush=True)


def main() -> None:
    rclpy.init(args=None)
    node = DepthProbe()
    print("depth_probe: aiming camera centre at the cone; Ctrl+C to quit.",
          flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

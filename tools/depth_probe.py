#!/usr/bin/env python3
"""Click-to-measure raw depth probe.

Opens a window showing the ZED RGB feed.  Click on a cone (or any surface)
whose tape-measured distance you know; the console prints the raw depth
statistics of a small patch around the clicked pixel every 0.5 s.

Keys: r = clear selection, q / Esc = quit.

Run in the user's normal terminal while the ZED chain is up:
    /usr/bin/python3 ~/lmr/bench_viz_ws/tools/depth_probe.py
"""

import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

RGB_TOPIC = "/zed2i/zed_node/rgb/color/rect/image"
DEPTH_TOPIC = "/zed2i/zed_node/depth/depth_registered"
INFO_TOPIC = "/zed2i/zed_node/rgb/color/rect/image/camera_info"
WIN = 10  # +/- pixels around the clicked point (21x21 patch)


def decode_rgb(msg: Image) -> np.ndarray:
    """Decode common 8-bit encodings without cv_bridge."""
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ("bgr8", "rgb8"):
        img = data.reshape(msg.height, msg.width, 3)
    elif msg.encoding in ("bgra8", "rgba8"):
        img = data.reshape(msg.height, msg.width, 4)[:, :, :3]
    elif msg.encoding == "mono8":
        img = np.stack([data.reshape(msg.height, msg.width)] * 3, axis=-1)
    else:
        raise ValueError(f"unsupported encoding {msg.encoding}")
    # OpenCV wants BGR; if the feed is RGB, swap channels.
    return img[:, :, ::-1] if msg.encoding == "rgb8" else img


class DepthProbe(Node):
    def __init__(self) -> None:
        super().__init__("depth_probe")
        self.info = None
        self.rgb = None
        self.depth = None
        self.point = None          # (u, v) in RGB pixel coords
        self.last_print = 0.0
        self.create_subscription(CameraInfo, INFO_TOPIC, self._on_info, 10)
        self.create_subscription(Image, RGB_TOPIC, self._on_rgb,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, DEPTH_TOPIC, self._on_depth,
                                 qos_profile_sensor_data)
        cv2.namedWindow("depth_probe (click a cone; q=quit r=clear)")
        cv2.setMouseCallback("depth_probe (click a cone; q=quit r=clear)",
                             self._on_mouse)

    def _on_info(self, msg: CameraInfo) -> None:
        self.info = msg

    def _on_rgb(self, msg: Image) -> None:
        self.rgb = decode_rgb(msg)

    def _on_depth(self, msg: Image) -> None:
        self.depth = np.frombuffer(msg.data, dtype=np.float32).reshape(
            msg.height, msg.width)

    def _on_mouse(self, event, u, v, flags, param) -> None:
        if event == cv2.EVENT_LBUTTONDOWN:
            self.point = (u, v)
            print(f"selected pixel u={u} v={v}", flush=True)

    def _stats(self, depth: np.ndarray, u: int, v: int) -> None:
        h, w = depth.shape[:2]
        patch = depth[max(0, v - WIN):min(h, v + WIN + 1),
                      max(0, u - WIN):min(w, u + WIN + 1)]
        valid = patch[np.isfinite(patch) & (patch > 0.0)]
        info_txt = ""
        if self.info is not None:
            k = self.info.k
            info_txt = (f" | fx={k[0]:.1f} cx={k[2]:.1f} "
                        f"info {self.info.width}x{self.info.height}")
        if valid.size == 0:
            print(f"patch @({u},{v}): NO VALID DEPTH{info_txt}", flush=True)
            return
        print(
            f"patch @({u},{v}) {patch.shape[1]}x{patch.shape[0]}: "
            f"median={float(np.median(valid)):.3f} m "
            f"mean={float(valid.mean()):.3f} min={float(valid.min()):.3f} "
            f"max={float(valid.max()):.3f} n={valid.size}{info_txt}",
            flush=True)

    def render(self) -> bool:
        if self.rgb is None:
            return True
        frame = self.rgb.copy()
        if self.point is None:
            h, w = frame.shape[:2]
            cv2.drawMarker(frame, (w // 2, h // 2), (0, 255, 255),
                           cv2.MARKER_CROSS, 40, 2)
            cv2.putText(frame, "click on the cone", (20, 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 255), 2)
        else:
            u, v = self.point
            cv2.circle(frame, (u, v), 6, (0, 0, 255), -1)
            cv2.rectangle(frame, (u - WIN, v - WIN), (u + WIN, v + WIN),
                          (0, 255, 0), 2)
        cv2.imshow("depth_probe (click a cone; q=quit r=clear)", frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            return False
        if key == ord("r"):
            self.point = None
            print("selection cleared", flush=True)
        return True


def main() -> None:
    rclpy.init(args=None)
    node = DepthProbe()
    print("depth_probe: click a cone in the window; read the console.",
          flush=True)
    try:
        while node.render():
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.point is not None and node.depth is not None:
                now = time.monotonic()
                if now - node.last_print > 0.5:
                    node.last_print = now
                    node._stats(node.depth, node.point[0], node.point[1])
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

"""Offscreen runtime smoke test with synthetic ROS messages.

Run after sourcing ROS 2 and this workspace's install/setup.bash:

  QT_QPA_PLATFORM=offscreen python3 tests/smoke_runtime.py
"""

import sys
import threading
import time

import rclpy
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from std_srvs.srv import Trigger

from driverless_msgs.msg import Cone, ConeDetectionStamped, PathLimits
from geometry_msgs.msg import Point
from sensor_msgs.msg import Image
from bench_viz.core import TruthCone
from bench_viz.main_window import MainWindow
from bench_viz.ros_bridge import RosBridge

QOS = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                 history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                 durability=QoSDurabilityPolicy.VOLATILE)


class FakeChain(Node):
    def __init__(self):
        super().__init__("bench_viz_smoke_fake_chain")
        self.det_pub = self.create_publisher(ConeDetectionStamped, "/slam/cone_detection", QOS)
        self.map_pub = self.create_publisher(ConeDetectionStamped, "/mapping/cone_map", QOS)
        self.path_pub = self.create_publisher(PathLimits, "/AS/P/pathlimits/partial", QOS)
        self.annotated_pub = self.create_publisher(Image, "/yolo/annotated_image", QOS)
        self.raw_pub = self.create_publisher(
            Image, "/zed2i/zed_node/rgb/color/rect/image", QOS)
        self.srv = self.create_service(Trigger, "/cone_mapper/clear_map",
                                       lambda req, resp: self._clear(req, resp))
        self.timer = self.create_timer(0.1, self._publish)

    def _clear(self, request, response):
        response.success = True
        response.message = "smoke cleared 0 entries"
        return response

    @staticmethod
    def _cones():
        msg = ConeDetectionStamped()
        msg.header.frame_id = "track"
        for x, y, color in ((1.0, -1.0, 0), (2.0, 1.0, 4), (4.0, -1.5, 2),
                            (5.0, 1.5, 4), (7.0, -1.0, 0)):
            cone = Cone()
            cone.location.x = float(x)
            cone.location.y = float(y)
            cone.color = color
            msg.cones.append(cone)
        return msg

    @staticmethod
    def _image(b: int, g: int, r: int) -> Image:
        msg = Image()
        msg.header.frame_id = "zed_left_camera_frame"
        msg.width = 320
        msg.height = 240
        msg.encoding = "bgr8"
        msg.step = 320 * 3
        msg.data = bytes([b, g, r]) * (320 * 240)
        return msg

    def _publish(self):
        now = self.get_clock().now().to_msg()
        det = self._cones()
        det.header.stamp = now
        self.det_pub.publish(det)
        mapped = self._cones()
        mapped.header.stamp = now
        self.map_pub.publish(mapped)
        path = PathLimits()
        path.header.stamp = now
        path.header.frame_id = "track"
        path.new_path = True
        for x in range(0, 9):
            point = Point()
            point.x = float(x)
            point.y = 0.0
            path.path.append(point)
        self.path_pub.publish(path)
        annotated = self._image(60, 120, 200)
        annotated.header.stamp = now
        self.annotated_pub.publish(annotated)
        raw = self._image(40, 160, 90)
        raw.header.stamp = now
        self.raw_pub.publish(raw)


def main():
    if not rclpy.ok():
        rclpy.init(args=None)
    app = QApplication(sys.argv)
    bridge = RosBridge("/slam/cone_detection", "/mapping/cone_map",
                       "/AS/P/pathlimits/partial", "/cone_mapper/clear_map")
    window = MainWindow(bridge, {"fov_deg": 110.0, "cam_z": 0.85,
                                 "cam_pitch": -0.174533})
    window.show()
    bridge.start()

    fake = FakeChain()
    executor = SingleThreadedExecutor()
    executor.add_node(fake)
    stop = threading.Event()

    def spin_fake():
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.05)

    thread = threading.Thread(target=spin_fake, daemon=True)
    thread.start()

    clear_sent = {"done": False}

    def request_clear():
        window._clear_pending = True
        ok = bridge.request_clear()
        print("SMOKE clear request:", ok)
        clear_sent["done"] = ok

    def start_capture():
        window.truth = [TruthCone(f"T{i+1}", x, y, color)
                        for i, (x, y, color) in enumerate(
                            ((1.0, -1.0, 0), (2.0, 1.0, 4), (4.0, -1.5, 2),
                             (5.0, 1.5, 4), (7.0, -1.0, 0)))]
        window.truth_name_edit.setText("smoke_truth")
        window._start_capture()
        print("SMOKE capture started")

    def finish():
        print("SMOKE stats:", {k: (s.total, round(s.fps, 1))
                               for k, s in window.stats.items()})
        print("SMOKE mapped:", len(window.mapped), "raw:", len(window.raw_cones),
              "path points:", len(window.path["points"]) if window.path else 0)
        print("SMOKE clear state:", window.clear_btn.isEnabled(), "service ready:",
              bridge.service_ready)
        print("SMOKE images:", {
            k: None if v is None else (v["width"], v["height"], v["encoding"])
            for k, v in window.image_frames.items()})
        if window.report:
            report = window.report
            print("SMOKE report pairs:", len(report["pairs"]),
                  "false neg:", len(report["false_negatives"]),
                  "false pos:", len(report["false_positives"]),
                  "groups:", [g["count"] for g in report["groups"]],
                  "max err:", round(max([p["position_error"] for p in report["pairs"]]
                                        or [0.0]), 6))
            print("SMOKE colour errors:", report.get("color_error_count", 0),
                  "raw pairs:", report.get("raw_pair_count", 0),
                  "surface correction:", report.get("surface_correction_m"))
            print("SMOKE summary:", {k: round(v, 6)
                                     for k, v in report.get("summary", {}).items()})
            print("SMOKE path:", {k: report.get("path", {}).get(k)
                                  for k in ("frames", "valid_frames", "existence_rate",
                                            "point_count_mean")})
        else:
            print("SMOKE report missing")
        stop.set()
        app.quit()

    QTimer.singleShot(1200, request_clear)
    QTimer.singleShot(2200, start_capture)
    QTimer.singleShot(13000, finish)
    app.exec()
    bridge.stop()
    executor.shutdown(timeout_sec=1.0)
    fake.destroy_node()
    rclpy.shutdown()
    if rclpy.ok():
        sys.exit(1)


if __name__ == "__main__":
    main()

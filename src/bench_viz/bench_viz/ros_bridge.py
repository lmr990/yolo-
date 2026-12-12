"""rclpy side of bench_viz.

Only message conversion + queueing happens in subscription callbacks.  All
statistics, drawing and report work happens on the Qt timer thread.
"""

from __future__ import annotations

import queue
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from driverless_msgs.msg import ConeDetectionStamped, PathLimits

QOS_LATEST = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.VOLATILE,
)


def _cones(msg: ConeDetectionStamped) -> List[dict]:
    result = []
    for cone in msg.cones:
        result.append({
            "x": float(cone.location.x),
            "y": float(cone.location.y),
            "z": float(cone.location.z),
            "color": int(cone.color),
            "sim_index": int(cone.sim_cone_index),
        })
    return result


class RosBridge:
    """Owns the rclpy node and runs its executor in a dedicated thread."""

    def __init__(self, detection_topic: str, map_topic: str, path_topic: str,
                 clear_service: str, queue_size: int = 4000,
                 annotated_topic: str = "/yolo/annotated_image",
                 raw_image_topic: str = "/zed2i/zed_node/rgb/color/rect/image",
                 image_queue_size: int = 2) -> None:
        self.node = Node("bench_viz_gui")
        self.queue: "queue.Queue[Dict[str, Any]]" = queue.Queue(maxsize=queue_size)
        # Images are large; keep only the newest frame of each kind.
        self.image_queues = {
            "image_annotated": queue.Queue(maxsize=image_queue_size),
            "image_raw": queue.Queue(maxsize=image_queue_size),
        }
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._lock = threading.Lock()
        self._clear_future = None
        self._clear_result: Optional[Tuple[bool, str]] = None
        self._clear_request_time = 0.0
        self._service_ready = False
        self._last_graph_check = 0.0
        self.clear_timeout_sec = 4.0

        self.node.declare_parameter("detection_topic", detection_topic)
        self.node.declare_parameter("map_topic", map_topic)
        self.node.declare_parameter("path_topic", path_topic)
        self.node.declare_parameter("clear_service", clear_service)
        self.node.declare_parameter("annotated_topic", annotated_topic)
        self.node.declare_parameter("raw_image_topic", raw_image_topic)
        # Display-only parameters: the GUI never writes these back to the main chain.
        self.node.declare_parameter("fov_deg", 110.0)
        self.node.declare_parameter("cam_z", 0.85)
        self.node.declare_parameter("cam_pitch", -0.174533)
        self.node.declare_parameter("surface_correction_m", 0.10)

        detection_topic = self.node.get_parameter("detection_topic").value
        map_topic = self.node.get_parameter("map_topic").value
        path_topic = self.node.get_parameter("path_topic").value
        clear_service = self.node.get_parameter("clear_service").value
        annotated_topic = self.node.get_parameter("annotated_topic").value
        raw_image_topic = self.node.get_parameter("raw_image_topic").value

        self.topics = {
            "detection": str(detection_topic),
            "map": str(map_topic),
            "path": str(path_topic),
            "image_annotated": str(annotated_topic),
            "image_raw": str(raw_image_topic),
        }
        self.service_name = str(clear_service)

        self.node.create_subscription(
            ConeDetectionStamped, self.topics["detection"],
            lambda msg: self._on_cones("detection", msg), QOS_LATEST)
        self.node.create_subscription(
            ConeDetectionStamped, self.topics["map"],
            lambda msg: self._on_cones("map", msg), QOS_LATEST)
        self.node.create_subscription(
            PathLimits, self.topics["path"], self._on_path, QOS_LATEST)
        self.node.create_subscription(
            Image, self.topics["image_annotated"],
            lambda msg: self._on_image("image_annotated", msg), QOS_LATEST)
        self.node.create_subscription(
            Image, self.topics["image_raw"],
            lambda msg: self._on_image("image_raw", msg), QOS_LATEST)
        self.clear_client = self.node.create_client(Trigger, self.service_name)

        self.node.get_logger().info(
            "bench_viz_gui ready: detection=%s map=%s path=%s annotated=%s raw=%s clear=%s" %
            (self.topics["detection"], self.topics["map"], self.topics["path"],
             self.topics["image_annotated"], self.topics["image_raw"],
             self.service_name))

    def _push(self, sample: Dict[str, Any]) -> None:
        try:
            self.queue.put_nowait(sample)
        except queue.Full:
            try:
                self.queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self.queue.put_nowait(sample)
            except queue.Full:
                pass

    def _push_image(self, kind: str, sample: Dict[str, Any]) -> None:
        target = self.image_queues[kind]
        try:
            target.put_nowait(sample)
        except queue.Full:
            try:
                target.get_nowait()
            except queue.Empty:
                pass
            try:
                target.put_nowait(sample)
            except queue.Full:
                pass

    def _on_image(self, kind: str, msg: Image) -> None:
        # Copy here: the ROS message buffer is reused by rclpy.  Conversion to
        # QImage and all drawing still happen on the Qt timer thread.
        self._push_image(kind, {
            "topic": kind,
            "t": time.time(),
            "mono": time.monotonic(),
            "frame": msg.header.frame_id,
            "width": int(msg.width),
            "height": int(msg.height),
            "encoding": str(msg.encoding),
            "step": int(msg.step),
            "data": bytes(msg.data),
        })

    def _on_cones(self, kind: str, msg: ConeDetectionStamped) -> None:
        self._push({
            "topic": kind,
            "t": time.time(),
            "mono": time.monotonic(),
            "frame": msg.header.frame_id,
            "cones": _cones(msg),
        })

    def _on_path(self, msg: PathLimits) -> None:
        points = [(float(p.x), float(p.y)) for p in msg.path]
        length = 0.0
        for (x0, y0), (x1, y1) in zip(points, points[1:]):
            length += ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** 0.5
        self._push({
            "topic": "path",
            "t": time.time(),
            "mono": time.monotonic(),
            "frame": msg.header.frame_id,
            "new_path": bool(msg.new_path),
            "new_close_midpoints": bool(msg.new_close_midpoints),
            "points": points,
            "length": length,
            # PathLimits has no explicit validity flag.  new_path only says the
            # Way changed, and urinay_path_bridge republishes at 10 Hz even when
            # it is False; using it as a validity gate hides a perfectly good
            # steady-state centreline.  Treat any non-empty fresh path as valid
            # and expose new_path separately in the GUI/report.
            "valid": bool(points),
        })

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._spin, name="bench-viz-rclpy", daemon=True)
        self._thread.start()

    def _spin(self) -> None:
        while not self._stop.is_set():
            try:
                self._executor.spin_once(timeout_sec=0.05)
            except Exception as exc:  # keep the GUI alive on ROS errors
                self.node.get_logger().error(f"rclpy spin error: {exc}")
            now = time.monotonic()
            if now - self._last_graph_check > 0.25:
                self._last_graph_check = now
                with self._lock:
                    self._service_ready = bool(self.clear_client.service_is_ready())
            self._poll_clear(now)

    def _poll_clear(self, now: float) -> None:
        with self._lock:
            if self._clear_future is None:
                return
            if self._clear_future.done():
                try:
                    response = self._clear_future.result()
                    self._clear_result = (bool(response.success), str(response.message))
                except Exception as exc:
                    self._clear_result = (False, f"服务调用异常: {exc}")
                self._clear_future = None
            elif now - self._clear_request_time > self.clear_timeout_sec:
                self._clear_future = None
                self._clear_result = (False, "调用 cone_mapper/clear_map 超时")

    @property
    def service_ready(self) -> bool:
        with self._lock:
            return self._service_ready

    def request_clear(self) -> bool:
        with self._lock:
            if not self._service_ready or self._clear_future is not None:
                return False
            self._clear_result = None
            self._clear_request_time = time.monotonic()
            self._clear_future = self.clear_client.call_async(Trigger.Request())
            return True

    def take_clear_result(self) -> Optional[Tuple[bool, str]]:
        with self._lock:
            result = self._clear_result
            self._clear_result = None
            return result

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        try:
            self._executor.shutdown(timeout_sec=1.0)
        except Exception:
            pass
        self.node.destroy_node()

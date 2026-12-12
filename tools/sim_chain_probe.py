#!/usr/bin/env python3
"""Measure every stage of the EUFS -> bench_viz chain with real ROS traffic.

Usage (after sourcing ROS + qutms_ws + bench_viz_ws):

  python3 tools/sim_chain_probe.py 120 output.json

The probe only subscribes.  It never publishes or calls services.
"""

from __future__ import annotations

import json
import statistics
import sys
import time
from collections import Counter, deque
from pathlib import Path

import rclpy
from driverless_msgs.msg import ConeDetectionStamped, ConeWithIdArray, PathLimits
from nav_msgs.msg import Path as NavPath
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
                       QoSReliabilityPolicy)

QOS = QoSProfile(
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    history=QoSHistoryPolicy.KEEP_LAST,
    depth=1,
    durability=QoSDurabilityPolicy.VOLATILE,
)

TOPICS = {
    "detection": ("/slam/cone_detection", "cone"),
    "map": ("/mapping/cone_map", "cone"),
    "bridge": ("/urinay/cone_map", "id_cone"),
    "path": ("/AS/P/pathlimits/partial", "path_limits"),
    "midline": ("/planning/midline_path", "nav_path"),
    "ground_truth": ("/ground_truth/global_map", "cone"),
}


class Stage:
    def __init__(self, name: str, topic: str) -> None:
        self.name = name
        self.topic = topic
        self.times: deque = deque(maxlen=10000)
        self.total = 0
        self.last_sizes: deque = deque(maxlen=10000)
        self.last_colors: Counter = Counter()
        self.new_path_true = 0
        self.last_valid = False
        self.first_wall: float | None = None
        self.last_wall: float | None = None

    def push(self, size: int, colors=None, new_path=None, valid=None) -> None:
        now = time.monotonic()
        self.total += 1
        self.times.append(now)
        self.last_sizes.append(int(size))
        if colors is not None:
            self.last_colors = Counter(int(c) for c in colors)
        if new_path is not None and bool(new_path):
            self.new_path_true += 1
        if valid is not None:
            self.last_valid = bool(valid)
        wall = time.time()
        if self.first_wall is None:
            self.first_wall = wall
        self.last_wall = wall

    def as_dict(self) -> dict:
        intervals = [b - a for a, b in zip(self.times, list(self.times)[1:])]
        hz = (1.0 / statistics.fmean(intervals)) if intervals else 0.0
        if len(self.times) >= 2:
            hz_window = (len(self.times) - 1) / (self.times[-1] - self.times[0])
        else:
            hz_window = 0.0
        return {
            "topic": self.topic,
            "messages": self.total,
            "hz_mean_interval": round(hz, 4),
            "hz_window": round(hz_window, 4),
            "mean_interval_s": round(statistics.fmean(intervals), 4) if intervals else None,
            "max_interval_s": round(max(intervals), 4) if intervals else None,
            "last_size": self.last_sizes[-1] if self.last_sizes else 0,
            "mean_size": round(statistics.fmean(self.last_sizes), 3) if self.last_sizes else 0.0,
            "max_size": max(self.last_sizes) if self.last_sizes else 0,
            "last_colors": dict(self.last_colors),
            "new_path_true_messages": self.new_path_true,
            "last_valid": self.last_valid,
            "first_wall": self.first_wall,
            "last_wall": self.last_wall,
        }


class Probe(Node):
    def __init__(self, duration_s: float) -> None:
        super().__init__("bench_viz_sim_chain_probe")
        self.duration_s = duration_s
        self.start = time.monotonic()
        self.stages = {
            name: Stage(name, topic) for name, (topic, _) in TOPICS.items()
        }
        for name, (topic, kind) in TOPICS.items():
            if kind == "cone":
                cb = lambda msg, n=name: self._on_cones(n, msg)
                msg_type = ConeDetectionStamped
            elif kind == "id_cone":
                cb = lambda msg, n=name: self._on_id_cones(n, msg)
                msg_type = ConeWithIdArray
            elif kind == "path_limits":
                cb = lambda msg, n=name: self._on_path_limits(n, msg)
                msg_type = PathLimits
            else:
                cb = lambda msg, n=name: self._on_nav_path(n, msg)
                msg_type = NavPath
            self.create_subscription(msg_type, topic, cb, QOS)
        self.done = False
        self.timer = self.create_timer(1.0, self._tick)

    def _on_cones(self, name: str, msg: ConeDetectionStamped) -> None:
        self.stages[name].push(
            len(msg.cones), colors=[c.color for c in msg.cones])

    def _on_id_cones(self, name: str, msg: ConeWithIdArray) -> None:
        self.stages[name].push(len(msg.cones))

    def _on_path_limits(self, name: str, msg: PathLimits) -> None:
        self.stages[name].push(
            len(msg.path), new_path=msg.new_path, valid=bool(msg.path))

    def _on_nav_path(self, name: str, msg: NavPath) -> None:
        self.stages[name].push(len(msg.poses), valid=bool(msg.poses))

    def _tick(self) -> None:
        elapsed = time.monotonic() - self.start
        summary = {n: s.total for n, s in self.stages.items()}
        self.get_logger().info(f"probe {elapsed:.0f}/{self.duration_s:.0f}s {summary}")
        if elapsed >= self.duration_s:
            self.done = True


def main() -> int:
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    output = Path(sys.argv[2]) if len(sys.argv) > 2 else Path("sim_chain_probe.json")
    if not rclpy.ok():
        rclpy.init(args=None)
    node = Probe(duration)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not node.done:
            executor.spin_once(timeout_sec=0.2)
    finally:
        result = {
            "duration_s": duration,
            "actual_s": round(time.monotonic() - node.start, 3),
            "stages": {n: s.as_dict() for n, s in node.stages.items()},
        }
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, ensure_ascii=False, indent=2),
                          encoding="utf-8")
        print(json.dumps(result, ensure_ascii=False, indent=2))
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if rclpy.ok() is False else 1


if __name__ == "__main__":
    raise SystemExit(main())

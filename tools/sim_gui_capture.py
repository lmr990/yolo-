#!/usr/bin/env python3
"""Capture the bench_viz GUI while it is subscribed to the live simulation.

Run with QT_QPA_PLATFORM=offscreen so no X server is required:

  QT_QPA_PLATFORM=offscreen python3 tools/sim_gui_capture.py out.png 20
"""

from __future__ import annotations

import sys

import rclpy
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication

from bench_viz.main_window import MainWindow
from bench_viz.ros_bridge import RosBridge


def main() -> int:
    output = sys.argv[1] if len(sys.argv) > 1 else "sim_gui.png"
    wait_ms = int(float(sys.argv[2]) * 1000) if len(sys.argv) > 2 else 20000
    if not rclpy.ok():
        rclpy.init(args=None)
    app = QApplication(sys.argv)
    bridge = RosBridge(
        "/slam/cone_detection", "/mapping/cone_map",
        "/AS/P/pathlimits/partial", "/cone_mapper/clear_map")
    params = {
        "fov_deg": 110.0,
        "cam_z": 0.85,
        "cam_pitch": -0.174533,
        "surface_correction_m": 0.10,
    }
    window = MainWindow(bridge, params)
    window.show()
    bridge.start()

    def finish() -> None:
        window.grab().save(output)
        print("GUI_CAPTURE:", output)
        print("GUI_STATUS:")
        print("  detection:", window.detection_label.text())
        print("  map:", window.map_label.text())
        print("  path:", window.path_label.text())
        print("  midline:", window.path_status_label.text())
        print("  mapped cones:", len(window.mapped))
        print("  raw cones:", len(window.raw_cones))
        print("  path points:", len(window.path["points"]) if window.path else 0)
        bridge.stop()
        app.quit()

    QTimer.singleShot(wait_ms, finish)
    app.exec()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

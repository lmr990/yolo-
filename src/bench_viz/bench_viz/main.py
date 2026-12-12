"""Entry point for the local bench_viz GUI process."""

from __future__ import annotations

import sys

import rclpy
from PySide6.QtCore import Qt
from PySide6.QtGui import QColor, QPalette
from PySide6.QtWidgets import QApplication, QMessageBox

from .main_window import MainWindow
from .ros_bridge import RosBridge


def _dark_palette() -> QPalette:
    palette = QPalette()
    palette.setColor(QPalette.Window, QColor("#1b2230"))
    palette.setColor(QPalette.WindowText, QColor("#e6edf6"))
    palette.setColor(QPalette.Base, QColor("#111823"))
    palette.setColor(QPalette.AlternateBase, QColor("#1b2230"))
    palette.setColor(QPalette.Text, QColor("#e6edf6"))
    palette.setColor(QPalette.Button, QColor("#263244"))
    palette.setColor(QPalette.ButtonText, QColor("#e6edf6"))
    palette.setColor(QPalette.Highlight, QColor("#3d6fb4"))
    palette.setColor(QPalette.HighlightedText, QColor("#ffffff"))
    return palette


def main() -> None:
    if not rclpy.ok():
        rclpy.init(args=None)

    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setPalette(_dark_palette())

    bridge = RosBridge(
        detection_topic="/slam/cone_detection",
        map_topic="/mapping/cone_map",
        path_topic="/AS/P/pathlimits/partial",
        clear_service="/cone_mapper/clear_map",
    )

    def param(name: str, default: float) -> float:
        try:
            return float(bridge.node.get_parameter(name).value)
        except Exception:
            return default

    params = {
        "fov_deg": param("fov_deg", 110.0),
        "cam_z": param("cam_z", 0.85),
        "cam_pitch": param("cam_pitch", -0.174533),
        "surface_correction_m": param("surface_correction_m", 0.10),
    }

    window = MainWindow(bridge, params)
    window.show()
    bridge.start()
    try:
        app.exec()
    finally:
        try:
            bridge.stop()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

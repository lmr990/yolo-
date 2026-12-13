#!/usr/bin/env python3
"""SDK-direct depth probe - bypasses the ROS wrapper entirely.

Reads depth straight from the ZED SDK (same params as the wrapper: ZED-M,
HD1080, NEURAL_LIGHT) and lets you click a cone in an OpenCV window to see
its raw depth.  Purpose: decide whether the measured depth inflation comes
from the SDK/device layer or from the ROS wrapper configuration.

IMPORTANT: stop the ROS chain first (start_bench.sh Ctrl+C) - the camera can
only be opened by one process at a time.

Usage (normal terminal):
    /usr/bin/python3 ~/lmr/bench_viz_ws/tools/sdk_direct_probe.py
Keys: click = measure, r = clear, q = quit.
"""

import time

import cv2
import numpy as np
import pyzed.sl as sl

WIN = 10  # +/- pixels around the clicked point
WIN_NAME = "SDK direct probe (click a cone; r=clear q=quit)"


class SdkProbe:
    def __init__(self) -> None:
        init = sl.InitParameters()
        init.camera_resolution = sl.RESOLUTION.HD1080
        init.camera_fps = 30
        init.depth_mode = sl.DEPTH_MODE.NEURAL_LIGHT
        init.coordinate_units = sl.UNIT.METER
        self.zed = sl.Camera()
        err = self.zed.open(init)
        if err != sl.ERROR_CODE.SUCCESS:
            raise SystemExit(
                f"Camera open failed: {err}. Stop the ROS chain first "
                "(the ZED can only be opened by one process).")
        info = self.zed.get_camera_information()
        model = info.camera_model
        sn = info.serial_number
        res = info.camera_configuration.resolution
        print(f"opened: model={model} sn={sn} "
              f"{res.width}x{res.height} mode=NEURAL_LIGHT", flush=True)
        self.runtime = sl.RuntimeParameters()
        self.depth = sl.Mat()
        self.rgb = sl.Mat()
        self.point = None
        self.last_print = 0.0
        self.frame_bgra = None
        self.depth_np = None
        cv2.namedWindow(WIN_NAME)
        cv2.setMouseCallback(WIN_NAME, self._on_mouse)

    def _on_mouse(self, event, u, v, flags, param) -> None:
        if event == cv2.EVENT_LBUTTONDOWN:
            self.point = (u, v)
            print(f"selected pixel u={u} v={v}", flush=True)

    def grab(self) -> None:
        if self.zed.grab(self.runtime) != sl.ERROR_CODE.SUCCESS:
            return
        self.zed.retrieve_image(self.rgb, sl.VIEW.LEFT)
        self.zed.retrieve_measure(self.depth, sl.MEASURE.DEPTH)
        self.frame_bgra = self.rgb.get_data()
        self.depth_np = self.depth.get_data()

    def render(self) -> bool:
        if self.frame_bgra is not None:
            frame = self.frame_bgra[:, :, :3].copy()  # BGRA -> BGR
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
            cv2.imshow(WIN_NAME, frame)
        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            return False
        if key == ord("r"):
            self.point = None
            print("selection cleared", flush=True)
        return True

    def report(self) -> None:
        now = time.monotonic()
        if self.point is None or self.depth_np is None:
            return
        if now - self.last_print < 0.5:
            return
        self.last_print = now
        u, v = self.point
        h, w = self.depth_np.shape[:2]
        patch = self.depth_np[max(0, v - WIN):min(h, v + WIN + 1),
                              max(0, u - WIN):min(w, u + WIN + 1)]
        valid = patch[np.isfinite(patch) & (patch > 0.0)]
        if valid.size == 0:
            print(f"patch @({u},{v}): NO VALID DEPTH", flush=True)
            return
        print(
            f"SDK-direct patch @({u},{v}) {patch.shape[1]}x{patch.shape[0]}: "
            f"median={float(np.median(valid)):.3f} m "
            f"mean={float(valid.mean()):.3f} min={float(valid.min()):.3f} "
            f"max={float(valid.max()):.3f} n={valid.size}",
            flush=True)

    def close(self) -> None:
        self.zed.close()


def main() -> None:
    probe = SdkProbe()
    print("click a cone; compare against tape. r=clear q=quit.", flush=True)
    try:
        while probe.render():
            probe.grab()
            probe.report()
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        probe.close()


if __name__ == "__main__":
    main()

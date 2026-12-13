"""Pure-Python state helpers for bench_viz.

No ROS / Qt imports here so the matching and statistics logic can be unit
tested with the system Python alone.
"""

from __future__ import annotations

import math
import statistics
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, Iterable, List, Optional, Sequence, Tuple

# Keep in sync with driverless_msgs/msg/Cone.msg
BLUE = 0
UNKNOWN = 1
ORANGE_BIG = 2
ORANGE_SMALL = 3
YELLOW = 4

COLOR_NAMES = {
    BLUE: "蓝(左界)",
    UNKNOWN: "未知",
    ORANGE_BIG: "橙(大)",
    ORANGE_SMALL: "橙(小)",
    YELLOW: "黄(右界)",
}

# Display colours are close to cone_mapping/node_cone_mapper.py's conventions.
COLOR_HEX = {
    BLUE: "#4b9cff",
    UNKNOWN: "#b0b0b0",
    ORANGE_BIG: "#ff8a2b",
    ORANGE_SMALL: "#ff8a2b",
    YELLOW: "#ffd429",
}

DISTANCE_GROUPS = ((0.0, 2.0, "0-2 m"), (2.0, 4.0, "2-4 m"),
                   (4.0, 6.0, "4-6 m"), (6.0, float("inf"), "6 m+"))

# Default surface-to-centre correction.  The ZED depth lands on the front
# surface of a cone; the tape-measure truth is the cone centre.  A small cone
# is roughly 0.2 m wide, so half of that is ~0.10 m.  This MUST be re-measured
# on site for the cones actually used.
DEFAULT_SURFACE_CORRECTION_M = 0.10
ID_RADIUS_GROWTH_FACTOR = 0.08

# Number of recent arrivals used to estimate TopicStats.fps.  A fixed event
# count (instead of a fixed time window) keeps low-rate topics measurable and
# avoids the old "1 event / 0.2 s floor = 5 Hz" false reading.
FPS_SAMPLE_EVENTS = 8


def color_name(color: int) -> str:
    return COLOR_NAMES.get(int(color), f"未知({color})")


def color_family(color: int) -> int:
    """Colour family used for truth/measurement compatibility.

    ORANGE_BIG and ORANGE_SMALL are treated as the same family so that a
    size-label difference does not masquerade as a blue/yellow mismatch.
    """
    value = int(color)
    if value == ORANGE_BIG or value == ORANGE_SMALL:
        return ORANGE_SMALL
    return value


def colors_compatible(truth_color: int, measured_color: int) -> bool:
    """UNKNOWN is compatible with anything; known colours must match family."""
    tc, mc = int(truth_color), int(measured_color)
    if tc == UNKNOWN or mc == UNKNOWN:
        return True
    return color_family(tc) == color_family(mc)


def distance(x: float, y: float) -> float:
    return math.hypot(float(x), float(y))


def radial_correct(x: float, y: float, correction_m: float) -> Tuple[float, float]:
    """Move a measured point outward along its range vector by correction_m."""
    r = distance(x, y)
    if r <= 1e-9 or correction_m <= 0.0:
        return float(x), float(y)
    scale = (r + float(correction_m)) / r
    return float(x) * scale, float(y) * scale


# Bench-measured ZED Mini depth bias (2026-12-13, both NEURAL_LIGHT and
# NEURAL modes): raw depth reads high with dz ~ k*z^2 (k ~ 0.055 from the
# 2/3/4 m tape probes).  The inverse model z_true = (sqrt(1+4k*z)-1)/(2k)
# reproduced the probe points to <7 cm.
DEFAULT_DEPTH_COMP_K = 0.055


def depth_compensate(x: float, y: float, k: float) -> Tuple[float, float]:
    """Scale a measured (x, y) point back by the inverse dz=k*z^2 model.

    k <= 0 leaves the point unchanged, so the feature is off by default and
    the raw behaviour is always available for comparison.
    """
    r = distance(x, y)
    if r <= 1e-9 or k <= 0.0:
        return float(x), float(y)
    r_true = (math.sqrt(1.0 + 4.0 * float(k) * r) - 1.0) / (2.0 * float(k))
    scale = r_true / r
    return float(x) * scale, float(y) * scale


def _average(values: Sequence[float]) -> float:
    return sum(values) / len(values) if values else 0.0


@dataclass
class TopicStats:
    """Frame rate / age statistics updated on the Qt timer, not in callbacks.

    FPS is measured as (events-1) / (last-first) over the most recent
    ``max_events`` arrivals.  A single event yields 0.0 (no measurable rate),
    and a long gap since the last event decays the value instead of reporting
    the historical rate as if the topic were still healthy.
    """

    name: str
    window_sec: float = 3.0
    max_events: int = FPS_SAMPLE_EVENTS
    events: Deque[float] = field(default_factory=deque)
    last_receive: Optional[float] = None
    last_frame: Optional[float] = None
    frame: str = "-"
    total: int = 0

    def __post_init__(self) -> None:
        # Rebuild with a hard cap so the window holds at most max_events.
        if self.max_events > 0:
            self.events = deque(self.events, maxlen=self.max_events)

    def push(self, now: float, frame: Optional[str] = None) -> None:
        self.events.append(now)
        self.last_receive = now
        self.total += 1
        if frame is not None:
            self.frame = frame
        self.prune(now)

    def prune(self, now: float) -> None:
        cutoff = now - self.window_sec
        # Keep at least two events: at 0.2 Hz a 3 s window holds only one,
        # which would make a real low-rate topic look like zero or false-high.
        while len(self.events) > 2 and self.events[0] < cutoff:
            self.events.popleft()

    def fps_at(self, now: float) -> float:
        """Rate over the sampled events, decaying once arrivals go stale."""
        n = len(self.events)
        if n < 2:
            return 0.0
        span = float(self.events[-1] - self.events[0])
        if span <= 1e-9:
            return 0.0
        rate = (n - 1) / span
        # If nothing arrived for a while, count the idle gap as part of the
        # span so a stalled topic reads low rather than its last healthy rate.
        age = max(0.0, now - self.events[-1])
        if age > 1e-9:
            rate = min(rate, n / (span + age))
        return rate

    @property
    def fps(self) -> float:
        return self.fps_at(time.monotonic())

    def age(self, now: Optional[float] = None) -> Optional[float]:
        if self.last_receive is None:
            return None
        return max(0.0, (time.monotonic() if now is None else now) - self.last_receive)

    def reset(self) -> None:
        self.events.clear()
        self.last_receive = None
        self.frame = "-"


class MapTracker:
    """Assign local IDs to anonymous map cones and maintain 10 s jitter windows."""

    def __init__(self, window_sec: float = 10.0, match_radius: float = 0.35,
                 stale_sec: float = 2.0,
                 distance_growth: float = ID_RADIUS_GROWTH_FACTOR) -> None:
        self.window_sec = window_sec
        self.match_radius = match_radius
        self.stale_sec = stale_sec
        self.distance_growth = float(distance_growth)
        self._next_id = 1
        self._tracks: Dict[int, dict] = {}
        self.current: List[dict] = []

    def _radius_for(self, cone: dict, track: Optional[dict] = None) -> float:
        """Match radius grows with range so far cones are not split in two.

        radius = max(base_radius, max(cone_range, track_range) * growth)
        The default growth is 0.08 (8% of range), as validated below.
        """
        cone_range = distance(cone["x"], cone["y"])
        track_range = distance(track["x"], track["y"]) if track else 0.0
        return max(self.match_radius, max(cone_range, track_range) * self.distance_growth)

    def reset(self) -> None:
        self._next_id = 1
        self._tracks.clear()
        self.current.clear()

    def _sigma(self, history: Deque[Tuple[float, float, float]]) -> float:
        pts = [(x, y) for _, x, y in history]
        if len(pts) < 2:
            return 0.0
        sx = statistics.stdev([p[0] for p in pts])
        sy = statistics.stdev([p[1] for p in pts])
        return math.hypot(sx, sy)

    def update(self, cones: Iterable[dict], now: Optional[float] = None) -> List[dict]:
        now = time.monotonic() if now is None else now
        observed = [dict(c) for c in cones]

        candidates = []
        for cone in observed:
            for cid, track in self._tracks.items():
                if now - track["last_seen"] > self.stale_sec:
                    continue
                if not colors_compatible(track.get("color", UNKNOWN),
                                         cone.get("color", UNKNOWN)):
                    continue
                d = math.hypot(cone["x"] - track["x"], cone["y"] - track["y"])
                if d <= self._radius_for(cone, track):
                    candidates.append((d, id(cone), cone, cid, track))
        candidates.sort(key=lambda item: (item[0], item[3]))

        used_obs = set()
        used_tracks = set()
        assigned: Dict[int, dict] = {}
        for d, oid, cone, cid, track in candidates:
            if oid in used_obs or cid in used_tracks:
                continue
            track["x"] = cone["x"]
            track["y"] = cone["y"]
            track["color"] = cone.get("color", track["color"])
            track["last_seen"] = now
            track["history"].append((now, cone["x"], cone["y"]))
            while track["history"] and now - track["history"][0][0] > self.window_sec:
                track["history"].popleft()
            used_obs.add(oid)
            used_tracks.add(cid)
            assigned.setdefault(cid, cone)

        for cone in observed:
            if id(cone) in used_obs:
                continue
            cid = self._next_id
            self._next_id += 1
            self._tracks[cid] = {
                "x": cone["x"], "y": cone["y"],
                "color": cone.get("color", UNKNOWN),
                "last_seen": now,
                "history": deque([(now, cone["x"], cone["y"])]),
                "created": now,
            }
            assigned[cid] = cone

        self.current = [
            {
                "id": cid,
                "name": f"M{cid}",
                "x": self._tracks[cid]["x"], "y": self._tracks[cid]["y"],
                "color": self._tracks[cid]["color"],
                "sigma": self._sigma(self._tracks[cid]["history"]),
                "observations": len(self._tracks[cid]["history"]),
                "distance": distance(self._tracks[cid]["x"], self._tracks[cid]["y"]),
                "created": self._tracks[cid]["created"],
            }
            for cid in sorted(assigned)
            if now - self._tracks[cid]["last_seen"] <= self.stale_sec
        ]
        self.current.sort(key=lambda c: c["id"])
        return self.current


@dataclass
class TruthCone:
    tid: str
    x: float
    y: float
    color: int = UNKNOWN
    note: str = ""

    def as_dict(self) -> dict:
        return {"id": self.tid, "x": self.x, "y": self.y,
                "color": self.color, "note": self.note}


def load_truth_set(path: str) -> Tuple[str, List[TruthCone]]:
    import json

    with open(path, "r", encoding="utf-8") as fh:
        data = json.load(fh)
    cones = [TruthCone(str(item.get("id", f"T{i+1}")), float(item["x"]),
                       float(item["y"]), int(item.get("color", UNKNOWN)),
                       str(item.get("note", "")))
             for i, item in enumerate(data.get("cones", []))]
    return str(data.get("name", "")), cones


def save_truth_set(path: str, name: str, cones: Sequence[TruthCone]) -> None:
    import json

    with open(path, "w", encoding="utf-8") as fh:
        json.dump({"name": name, "cones": [c.as_dict() for c in cones]},
                  fh, ensure_ascii=False, indent=2)


def match_cones_with_diagnostics(
    truth: Sequence[TruthCone], measured: Sequence[dict],
    threshold: float = 0.5, enforce_color: bool = True
) -> Tuple[List[dict], List[dict], List[dict], List[dict]]:
    """Nearest-neighbour matching, greedy by distance, with colour gating.

    Returns (pairs, unmatched_truth, unmatched_measured, color_mismatches).
    A blue measurement can never be paired with a yellow truth; UNKNOWN is
    allowed to pair with any known colour.  A spatially close but wrong-colour
    candidate is reported in ``color_mismatches`` and left as both a missed
    truth and a false measurement.
    """
    compatible, rejected = [], []
    for ti, t in enumerate(truth):
        for mi, m in enumerate(measured):
            d = math.hypot(float(m["x"]) - t.x, float(m["y"]) - t.y)
            if d > threshold:
                continue
            ok = (not enforce_color) or colors_compatible(t.color, m.get("color", UNKNOWN))
            row = (d, ti, mi)
            (compatible if ok else rejected).append(row)
    compatible.sort(key=lambda item: (item[0], item[1], item[2]))

    used_t, used_m = set(), set()
    pairs = []
    for d, ti, mi in compatible:
        if ti in used_t or mi in used_m:
            continue
        t, m = truth[ti], measured[mi]
        dx = float(m["x"]) - t.x
        dy = float(m["y"]) - t.y
        rt = distance(t.x, t.y)
        rm = distance(m["x"], m["y"])
        pairs.append({
            "truth": t.as_dict(),
            "measured": dict(m),
            "dx": dx, "dy": dy,
            "position_error": math.hypot(dx, dy),
            "range_truth": rt,
            "range_measured": rm,
            "range_error": rm - rt,
            "distance": d,
            "color_ok": colors_compatible(t.color, m.get("color", UNKNOWN)),
        })
        used_t.add(ti)
        used_m.add(mi)

    unmatched_truth_indices = {i for i in range(len(truth)) if i not in used_t}
    unmatched_measured_indices = {i for i in range(len(measured)) if i not in used_m}
    unmatched_truth = [t.as_dict() for i, t in enumerate(truth)
                       if i in unmatched_truth_indices]
    unmatched_measured = [dict(m) for i, m in enumerate(measured)
                          if i in unmatched_measured_indices]

    color_mismatches = []
    seen = set()
    for d, ti, mi in sorted(rejected, key=lambda item: (item[0], item[1], item[2])):
        if ti not in unmatched_truth_indices and mi not in unmatched_measured_indices:
            continue
        key = (ti, mi)
        if key in seen:
            continue
        seen.add(key)
        t, m = truth[ti], measured[mi]
        color_mismatches.append({
            "truth_id": t.tid,
            "truth_color": int(t.color),
            "measured_id": m.get("id"),
            "measured_color": int(m.get("color", UNKNOWN)),
            "distance": d,
            "x": float(m["x"]), "y": float(m["y"]),
        })
    return pairs, unmatched_truth, unmatched_measured, color_mismatches


def match_cones(truth: Sequence[TruthCone], measured: Sequence[dict],
                threshold: float = 0.5,
                enforce_color: bool = True) -> Tuple[List[dict], List[dict], List[dict]]:
    """Backward-compatible three-way matcher.

    The fourth colour-diagnostics return value is available from
    :func:`match_cones_with_diagnostics` for report generation.
    """
    pairs, unmatched_truth, unmatched_measured, _ = match_cones_with_diagnostics(
        truth, measured, threshold=threshold, enforce_color=enforce_color)
    return pairs, unmatched_truth, unmatched_measured


def group_statistics(pairs: Sequence[dict]) -> List[dict]:
    groups = []
    for low, high, label in DISTANCE_GROUPS:
        rows = [p for p in pairs if low <= p["range_truth"] < high]
        pe = [p["position_error"] for p in rows]
        re = [abs(p["range_error"]) for p in rows]
        pec = [p["position_error_corrected"] for p in rows
               if "position_error_corrected" in p]
        rec = [abs(p["range_error_corrected"]) for p in rows
               if "range_error_corrected" in p]
        groups.append({
            "label": label, "count": len(rows),
            "mean_position_error": _average(pe),
            "max_position_error": max(pe) if pe else 0.0,
            "mean_abs_range_error": _average(re),
            "max_abs_range_error": max(re) if re else 0.0,
            "mean_position_error_corrected": _average(pec),
            "max_position_error_corrected": max(pec) if pec else 0.0,
            "mean_abs_range_error_corrected": _average(rec),
            "max_abs_range_error_corrected": max(rec) if rec else 0.0,
        })
    return groups


def lateral_at_forward(points: Sequence[Sequence[float]], forward_m: float) -> Optional[float]:
    """Interpolate the centreline lateral y at vehicle-forward x=forward_m.

    The path order is preserved; when a looping path crosses the same x more
    than once, the first crossing in path order is used.  If no segment
    brackets the requested x, a small +-0.25 m x-window is averaged; otherwise
    the frame is counted as unavailable at that probe distance.
    """
    pts = [(float(p[0]), float(p[1])) for p in points]
    if not pts:
        return None
    crossings: List[float] = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        if abs(x1 - x0) <= 1e-9:
            if abs(x0 - forward_m) <= 1e-6:
                crossings.append(y0)
            continue
        t = (forward_m - x0) / (x1 - x0)
        if -1e-6 <= t <= 1.0 + 1e-6:
            crossings.append(y0 + t * (y1 - y0))
    if crossings:
        return crossings[0]
    near = [y for x, y in pts if abs(x - forward_m) <= 0.25]
    return _average(near) if near else None


def path_metrics(samples: Sequence[dict],
                 forward_distances: Sequence[float] = (3.0, 5.0)) -> dict:
    """Summarise centreline existence, point counts and lateral jitter."""
    samples = list(samples)
    valid = [s for s in samples if s.get("valid") and s.get("points")]
    point_counts = [len(s.get("points", [])) for s in valid]
    laterals: Dict[str, List[float]] = {}
    for d in forward_distances:
        key = f"{d:g}m"
        values = []
        for s in valid:
            y = lateral_at_forward(s["points"], float(d))
            if y is not None:
                values.append(float(y))
        laterals[key] = values
    all_values = [v for values in laterals.values() for v in values]
    return {
        "frames": len(samples),
        "valid_frames": len(valid),
        "existence_rate": (len(valid) / len(samples)) if samples else 0.0,
        "point_count_mean": _average(point_counts),
        "point_count_min": min(point_counts) if point_counts else 0,
        "point_count_max": max(point_counts) if point_counts else 0,
        "lateral": {
            key: {
                "count": len(values),
                "mean": _average(values),
                "std": statistics.stdev(values) if len(values) >= 2 else 0.0,
            }
            for key, values in laterals.items()
        },
        "mean_lateral": _average(all_values),
    }


def _axis_ratio(measured: float, truth: float) -> Optional[float]:
    """Measured/truth ratio for one axis; None when truth is ~0 or invalid."""
    t = float(truth)
    if abs(t) < 1e-9:
        return None
    return float(measured) / t


NOT_RECORDED = "未记录"


def build_report(name: str, pairs: Sequence[dict], unmatched_truth: Sequence[dict],
                 unmatched_measured: Sequence[dict], sigma: Dict[int, float],
                 sample_seconds: float = 10.0, *,
                 surface_correction_m: float = DEFAULT_SURFACE_CORRECTION_M,
                 path_samples: Sequence[dict] = (),
                 raw_pairs: Sequence[dict] = (),
                 color_mismatches: Sequence[dict] = (),
                 settings: Optional[dict] = None,
                 depth_comp_k: float = 0.0) -> dict:
    """Build the JSON-serialisable report consumed by the GUI and exports.

    ``settings`` carries the capture-time configuration (depth mode, sampling
    method, imgsz, cam_z, cam_pitch, surface correction).  Missing keys are
    written as ``未记录`` rather than guessed, so a report never claims a
    configuration it did not actually observe.
    """
    rows = []
    raw_by_tid = {p["truth"]["id"]: p for p in raw_pairs}
    correction = float(surface_correction_m)
    for p in pairs:
        row = dict(p)
        mid = p["measured"].get("id")
        row["sigma"] = sigma.get(mid, 0.0) if mid is not None else 0.0
        t, m = row["truth"], row["measured"]
        cx, cy = radial_correct(m["x"], m["y"], correction)
        row["corrected_x"] = cx
        row["corrected_y"] = cy
        row["position_error_corrected"] = math.hypot(cx - t["x"], cy - t["y"])
        row["range_error_corrected"] = distance(cx, cy) - distance(t["x"], t["y"])
        # Forward x and lateral y scale differently; keep their ratios apart.
        row["x_ratio"] = _axis_ratio(m["x"], t["x"])
        row["y_ratio"] = _axis_ratio(m["y"], t["y"])
        row["corrected_x_ratio"] = _axis_ratio(cx, t["x"])
        row["corrected_y_ratio"] = _axis_ratio(cy, t["y"])
        # Depth z^2 compensation (bench-measured device bias); k=0 -> off.
        if depth_comp_k > 0.0:
            dx, dy = depth_compensate(m["x"], m["y"], depth_comp_k)
            row["compk_x"] = dx
            row["compk_y"] = dy
            row["position_error_depth_comp"] = math.hypot(dx - t["x"], dy - t["y"])
            row["compk_x_ratio"] = _axis_ratio(dx, t["x"])
            row["compk_y_ratio"] = _axis_ratio(dy, t["y"])
        else:
            row["compk_x"] = None
            row["compk_y"] = None
            row["position_error_depth_comp"] = None
            row["compk_x_ratio"] = None
            row["compk_y_ratio"] = None

        rp = raw_by_tid.get(t.get("id"))
        if rp is None:
            row["raw_position_error"] = None
            row["raw_range_error"] = None
            row["raw_position_error_corrected"] = None
            row["raw_range_error_corrected"] = None
        else:
            row["raw_position_error"] = rp["position_error"]
            row["raw_range_error"] = rp["range_error"]
            rm = rp["measured"]
            row["raw_x_ratio"] = _axis_ratio(rm["x"], t["x"])
            row["raw_y_ratio"] = _axis_ratio(rm["y"], t["y"])
            rx, ry = radial_correct(rm["x"], rm["y"], correction)
            row["raw_position_error_corrected"] = math.hypot(
                rx - t["x"], ry - t["y"])
            row["raw_range_error_corrected"] = distance(rx, ry) - distance(t["x"], t["y"])
            row["raw_corrected_x_ratio"] = _axis_ratio(rx, t["x"])
            row["raw_corrected_y_ratio"] = _axis_ratio(ry, t["y"])
        rows.append(row)

    def _axis_ratio_mean(key: str) -> Optional[float]:
        values = [p[key] for p in rows if p.get(key) is not None]
        return _average(values) if values else None

    default_settings = {
        "depth_mode": NOT_RECORDED,
        "sampling_method": NOT_RECORDED,
        "imgsz": NOT_RECORDED,
        "cam_z": NOT_RECORDED,
        "cam_pitch": NOT_RECORDED,
        "surface_correction_m": correction,
        "cone_real_height": NOT_RECORDED,
        "depth_size_fallback": NOT_RECORDED,
    }
    if settings:
        for key, value in settings.items():
            default_settings[key] = value if value is not None else NOT_RECORDED

    def _mean(key: str) -> float:
        values = [p[key] for p in rows if p.get(key) is not None]
        return _average(values)

    summary = {
        "mean_raw_position_error": _mean("raw_position_error"),
        "mean_map_position_error": _mean("position_error"),
        "mean_corrected_position_error": _mean("position_error_corrected"),
        "mean_map_range_error": _average([p["range_error"] for p in rows]),
        "mean_corrected_range_error": _average([p["range_error_corrected"] for p in rows]),
        "mean_x_ratio": _axis_ratio_mean("x_ratio"),
        "mean_y_ratio": _axis_ratio_mean("y_ratio"),
        "mean_raw_x_ratio": _axis_ratio_mean("raw_x_ratio"),
        "mean_raw_y_ratio": _axis_ratio_mean("raw_y_ratio"),
        "mean_corrected_x_ratio": _axis_ratio_mean("corrected_x_ratio"),
        "mean_corrected_y_ratio": _axis_ratio_mean("corrected_y_ratio"),
        "mean_depth_comp_position_error": _mean("position_error_depth_comp"),
        "mean_depth_comp_x_ratio": _axis_ratio_mean("compk_x_ratio"),
        "mean_depth_comp_y_ratio": _axis_ratio_mean("compk_y_ratio"),
    }
    return {
        "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "truth_set": name,
        "sample_seconds": sample_seconds,
        "threshold_m": 0.5,
        "surface_correction_m": correction,
        "depth_comp_k": float(depth_comp_k),
        "settings": default_settings,
        "pairs": rows,
        "false_negatives": list(unmatched_truth),
        "false_positives": list(unmatched_measured),
        "color_mismatches": list(color_mismatches),
        "color_error_count": len(color_mismatches),
        "path": path_metrics(path_samples),
        "raw_pair_count": len(raw_pairs),
        "summary": summary,
        "groups": group_statistics(rows),
    }


def _fmt(value, sign: bool = False) -> str:
    if value is None:
        return "-"
    return f"{float(value):+.3f}" if sign else f"{float(value):.3f}"


def report_to_markdown(report: dict) -> str:
    path = report.get("path") or {}
    laterals = path.get("lateral") or {}
    m3 = laterals.get("3m") or {}
    m5 = laterals.get("5m") or {}
    summary = report.get("summary") or {}
    settings = report.get("settings") or {}
    setting_labels = [
        ("depth_mode", "深度档位"),
        ("sampling_method", "取数方法"),
        ("imgsz", "YOLO imgsz"),
        ("cam_z", "相机高度 cam_z"),
        ("cam_pitch", "相机俯角 cam_pitch"),
        ("surface_correction_m", "表面—中心修正"),
        ("cone_real_height", "锥高参数"),
        ("depth_size_fallback", "框高反推兜底"),
    ]
    lines = [
        f"# 支架台架锥桶坐标真值报告：{report.get('truth_set') or '未命名'}",
        "",
        f"- 生成时间：{report['created_at']}",
        f"- 采集时长：{report['sample_seconds']:.1f} s",
        f"- 匹配门限：{report['threshold_m']:.2f} m",
        f"- 漏检：{len(report['false_negatives'])}；误检：{len(report['false_positives'])}",
        f"- 表面—中心修正：{report.get('surface_correction_m', DEFAULT_SURFACE_CORRECTION_M):.3f} m"
        "（默认 0.10 m，需按现场锥桶实测；判读用修正后误差）",
        f"- 颜色错误候选关联：{report.get('color_error_count', 0)}",
        f"- 平均误差：原始检测 {_fmt(summary.get('mean_raw_position_error'))} m / "
        f"建图 {_fmt(summary.get('mean_map_position_error'))} m / "
        f"修正后 {_fmt(summary.get('mean_corrected_position_error'))} m",
        "",
        "## 采集设置打标",
        "",
        "（仅记录启动时实传或手填的值，未提供的写「未记录」，不推测）",
        "",
        "| 项目 | 值 |",
        "|---|---|",
        *[f"| {label} | {settings.get(key, NOT_RECORDED)} |"
          for key, label in setting_labels],
        "",
        "## 分轴测/真比（诊断比例放大）",
        "",
        f"- 前向 x 平均比：原始 {_fmt(summary.get('mean_raw_x_ratio'))} / "
        f"建图 {_fmt(summary.get('mean_x_ratio'))} / "
        f"修正后 {_fmt(summary.get('mean_corrected_x_ratio'))}",
        f"- 横向 y 平均比：原始 {_fmt(summary.get('mean_raw_y_ratio'))} / "
        f"建图 {_fmt(summary.get('mean_y_ratio'))} / "
        f"修正后 {_fmt(summary.get('mean_corrected_y_ratio'))}",
        "（前向由深度决定、横向由 fx 决定；两者放大倍数不同则病因不同）",
        f"- 深度 z² 补偿（k={report.get('depth_comp_k', 0.0):.3f}）："
        + ("关闭" if not report.get("depth_comp_k") else
           f"补偿后平均误差 {_fmt(summary.get('mean_depth_comp_position_error'))} m，"
           f"x 比 {_fmt(summary.get('mean_depth_comp_x_ratio'))} / "
           f"y 比 {_fmt(summary.get('mean_depth_comp_y_ratio'))}"),
        "",
        "## 中线轨迹量化",
        "",
        f"- 中线存在率：{path.get('valid_frames', 0)}/{path.get('frames', 0)} = "
        f"{100.0 * path.get('existence_rate', 0.0):.1f}%"
        f"（有效帧平均 {_fmt(path.get('point_count_mean'))} 点）",
        f"- 3 m / 5 m 横向抖动 σ：{_fmt(m3.get('std'))} m (n={m3.get('count', 0)}) / "
        f"{_fmt(m5.get('std'))} m (n={m5.get('count', 0)})",
        f"- 中线平均横向位置：3 m {_fmt(m3.get('mean'), True)} m / "
        f"5 m {_fmt(m5.get('mean'), True)} m（合并均值 "
        f"{_fmt(path.get('mean_lateral'), True)} m）",
        "",
        "## 逐点误差 (m)",
        "",
        "| 真值ID | 建图ID | 颜色 | x真 | y真 | x测 | y测 | x测/真 | y测/真 | 原始检测误差 | "
        "建图位置误差 | 修正后位置误差 | 距离误差(原始) | 距离误差(修正) | σ |",
        "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for p in report["pairs"]:
        t, m = p["truth"], p["measured"]
        lines.append(
            "| {tid} | {mid} | {color} | {tx:.3f} | {ty:.3f} | {mx:.3f} | {my:.3f} | "
            "{xr} | {yr} | {raw} | {pe:.3f} | {pec:.3f} | {re:+.3f} | {rec:+.3f} | {sg:.3f} |".format(
                tid=t.get("id", ""), mid=m.get("id", ""),
                color=color_name(t.get("color", UNKNOWN)),
                tx=t["x"], ty=t["y"], mx=m["x"], my=m["y"],
                xr=_fmt(p.get("x_ratio")), yr=_fmt(p.get("y_ratio")),
                raw=_fmt(p.get("raw_position_error")),
                pe=p["position_error"], pec=p.get("position_error_corrected", p["position_error"]),
                re=p["range_error"], rec=p.get("range_error_corrected", p["range_error"]),
                sg=p.get("sigma", 0.0)))
    lines += ["", "## 按距离分组统计 (m)", "",
              "| 距离组 | 点数 | 平均位置误差 | 修正后平均位置误差 | 平均绝对距离误差 | "
              "修正后平均绝对距离误差 |",
              "|---|---:|---:|---:|---:|---:|"]
    for g in report["groups"]:
        lines.append(
            f"| {g['label']} | {g['count']} | {g['mean_position_error']:.3f} | "
            f"{g.get('mean_position_error_corrected', g['mean_position_error']):.3f} | "
            f"{g['mean_abs_range_error']:.3f} | "
            f"{g.get('mean_abs_range_error_corrected', g['mean_abs_range_error']):.3f} |")
    if report.get("color_mismatches"):
        lines += ["", "## 颜色错误候选关联", ""]
        for item in report["color_mismatches"]:
            lines.append(
                f"- {item.get('truth_id')}({color_name(item.get('truth_color', UNKNOWN))}) "
                f"↔ 测量 {item.get('measured_id')}({color_name(item.get('measured_color', UNKNOWN))}) "
                f"@ ({item.get('x', 0.0):.3f}, {item.get('y', 0.0):.3f}) m, "
                f"距离 {item.get('distance', 0.0):.3f} m")
    if report["false_negatives"]:
        lines += ["", "## 漏检真值点",
                  *[f"- {t.get('id')}: ({t['x']:.3f}, {t['y']:.3f})" for t in report["false_negatives"]]]
    if report["false_positives"]:
        lines.append("")
        lines.append("## 误检建图点")
        for m in report["false_positives"]:
            lines.append(f"- {m.get('id', '?')}: ({m['x']:.3f}, {m['y']:.3f})")
    return "\n".join(lines) + "\n"


def report_to_text(report: dict) -> str:
    path = report.get("path") or {}
    laterals = path.get("lateral") or {}
    m3 = laterals.get("3m") or {}
    m5 = laterals.get("5m") or {}
    summary = report.get("summary") or {}
    settings = report.get("settings") or {}
    lines = [
        f"真值集：{report.get('truth_set') or '未命名'}    采集 {report['sample_seconds']:.1f} s",
        f"漏检 {len(report['false_negatives'])} / 误检 {len(report['false_positives'])} "
        f"/ 颜色错误 {report.get('color_error_count', 0)}",
        f"表面—中心修正：{report.get('surface_correction_m', DEFAULT_SURFACE_CORRECTION_M):.3f} m",
        f"采集设置：深度档位={settings.get('depth_mode', NOT_RECORDED)}；"
        f"取数={settings.get('sampling_method', NOT_RECORDED)}；"
        f"imgsz={settings.get('imgsz', NOT_RECORDED)}；"
        f"cam_z={settings.get('cam_z', NOT_RECORDED)}；"
        f"cam_pitch={settings.get('cam_pitch', NOT_RECORDED)}",
        f"分轴比：前向 x 建图 {_fmt(summary.get('mean_x_ratio'))} / "
        f"横向 y 建图 {_fmt(summary.get('mean_y_ratio'))}",
        f"中线存在率：{path.get('valid_frames', 0)}/{path.get('frames', 0)} "
        f"({100.0 * path.get('existence_rate', 0.0):.1f}%)",
        f"3m/5m 横向 σ：{_fmt(m3.get('std'))} / {_fmt(m5.get('std'))} m；"
        f"平均横向位置：{_fmt(path.get('mean_lateral'), True)} m",
        "",
        "逐点误差 (m)：ID | 原始误差 | 建图误差 | 修正后误差 | 距离误差(原始/修正) | x比 | y比 | σ",
    ]
    for p in report["pairs"]:
        lines.append(
            f"  {p['truth'].get('id', '?')} -> {p['measured'].get('id', '?')}: "
            f"{_fmt(p.get('raw_position_error'))} / {p['position_error']:.3f} / "
            f"{p.get('position_error_corrected', p['position_error']):.3f} / "
            f"{p['range_error']:+.3f}/{p.get('range_error_corrected', p['range_error']):+.3f} / "
            f"x{_fmt(p.get('x_ratio'))} y{_fmt(p.get('y_ratio'))} / "
            f"{p.get('sigma', 0.0):.3f}")
    lines.append("")
    lines.append("距离分组：")
    for g in report["groups"]:
        lines.append(
            f"  {g['label']}: n={g['count']} 平均位置误差={g['mean_position_error']:.3f} m "
            f"修正后={g.get('mean_position_error_corrected', g['mean_position_error']):.3f} m "
            f"平均|距离误差|={g['mean_abs_range_error']:.3f} m")
    return "\n".join(lines)

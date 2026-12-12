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


def color_name(color: int) -> str:
    return COLOR_NAMES.get(int(color), f"未知({color})")


def distance(x: float, y: float) -> float:
    return math.hypot(float(x), float(y))


def _average(values: Sequence[float]) -> float:
    return sum(values) / len(values) if values else 0.0


@dataclass
class TopicStats:
    """Frame rate / age statistics updated on the Qt timer, not in callbacks."""

    name: str
    window_sec: float = 3.0
    events: Deque[float] = field(default_factory=deque)
    last_receive: Optional[float] = None
    last_frame: Optional[float] = None
    frame: str = "-"
    total: int = 0

    def push(self, now: float, frame: Optional[str] = None) -> None:
        self.events.append(now)
        self.last_receive = now
        self.total += 1
        if frame is not None:
            self.frame = frame
        self.prune(now)

    def prune(self, now: float) -> None:
        cutoff = now - self.window_sec
        while self.events and self.events[0] < cutoff:
            self.events.popleft()

    @property
    def fps(self) -> float:
        if not self.events:
            return 0.0
        span = min(self.window_sec, max(0.2, self.events[-1] - self.events[0]))
        return len(self.events) / span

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
                 stale_sec: float = 2.0) -> None:
        self.window_sec = window_sec
        self.match_radius = match_radius
        self.stale_sec = stale_sec
        self._next_id = 1
        self._tracks: Dict[int, dict] = {}
        self.current: List[dict] = []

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
                d = math.hypot(cone["x"] - track["x"], cone["y"] - track["y"])
                if d <= self.match_radius:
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


def match_cones(truth: Sequence[TruthCone], measured: Sequence[dict],
                threshold: float = 0.5) -> Tuple[List[dict], List[dict], List[dict]]:
    """Nearest-neighbour matching, greedy by distance.

    Returns (pairs, unmatched_truth, unmatched_measured).  Threshold is 0.5 m
    per the bench_viz specification.
    """
    candidates = []
    for ti, t in enumerate(truth):
        for mi, m in enumerate(measured):
            d = math.hypot(float(m["x"]) - t.x, float(m["y"]) - t.y)
            if d <= threshold:
                candidates.append((d, ti, mi))
    candidates.sort(key=lambda item: (item[0], item[1], item[2]))

    used_t, used_m = set(), set()
    pairs = []
    for d, ti, mi in candidates:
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
        })
        used_t.add(ti)
        used_m.add(mi)

    unmatched_truth = [t.as_dict() for i, t in enumerate(truth) if i not in used_t]
    unmatched_measured = [dict(m) for i, m in enumerate(measured) if i not in used_m]
    return pairs, unmatched_truth, unmatched_measured


def group_statistics(pairs: Sequence[dict]) -> List[dict]:
    groups = []
    for low, high, label in DISTANCE_GROUPS:
        rows = [p for p in pairs if low <= p["range_truth"] < high]
        pe = [p["position_error"] for p in rows]
        re = [abs(p["range_error"]) for p in rows]
        groups.append({
            "label": label, "count": len(rows),
            "mean_position_error": _average(pe),
            "max_position_error": max(pe) if pe else 0.0,
            "mean_abs_range_error": _average(re),
            "max_abs_range_error": max(re) if re else 0.0,
        })
    return groups


def build_report(name: str, pairs: Sequence[dict], unmatched_truth: Sequence[dict],
                 unmatched_measured: Sequence[dict], sigma: Dict[int, float],
                 sample_seconds: float = 10.0) -> dict:
    rows = []
    for p in pairs:
        row = dict(p)
        mid = p["measured"].get("id")
        row["sigma"] = sigma.get(mid, 0.0) if mid is not None else 0.0
        rows.append(row)
    return {
        "created_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "truth_set": name,
        "sample_seconds": sample_seconds,
        "threshold_m": 0.5,
        "pairs": rows,
        "false_negatives": list(unmatched_truth),
        "false_positives": list(unmatched_measured),
        "groups": group_statistics(rows),
    }


def report_to_markdown(report: dict) -> str:
    lines = [
        f"# 支架台架锥桶坐标真值报告：{report.get('truth_set') or '未命名'}",
        "",
        f"- 生成时间：{report['created_at']}",
        f"- 采集时长：{report['sample_seconds']:.1f} s",
        f"- 匹配门限：{report['threshold_m']:.2f} m",
        f"- 漏检：{len(report['false_negatives'])}；误检：{len(report['false_positives'])}",
        "",
        "## 逐点误差 (m)",
        "",
        "| 真值ID | 建图ID | x真 | y真 | x测 | y测 | Δx | Δy | 位置误差 | 距离误差(测-真) | σ |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for p in report["pairs"]:
        t, m = p["truth"], p["measured"]
        lines.append(
            "| {tid} | {mid} | {tx:.3f} | {ty:.3f} | {mx:.3f} | {my:.3f} | "
            "{dx:+.3f} | {dy:+.3f} | {pe:.3f} | {re:+.3f} | {sg:.3f} |".format(
                tid=t.get("id", ""), mid=m.get("id", ""),
                tx=t["x"], ty=t["y"], mx=m["x"], my=m["y"],
                dx=p["dx"], dy=p["dy"], pe=p["position_error"],
                re=p["range_error"], sg=p.get("sigma", 0.0)))
    lines += ["", "## 按距离分组统计 (m)", "",
              "| 距离组 | 点数 | 平均位置误差 | 最大位置误差 | 平均绝对距离误差 | 最大绝对距离误差 |",
              "|---|---:|---:|---:|---:|---:|"]
    for g in report["groups"]:
        lines.append(
            f"| {g['label']} | {g['count']} | {g['mean_position_error']:.3f} | "
            f"{g['max_position_error']:.3f} | {g['mean_abs_range_error']:.3f} | "
            f"{g['max_abs_range_error']:.3f} |")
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
    lines = [
        f"真值集：{report.get('truth_set') or '未命名'}    采集 {report['sample_seconds']:.1f} s",
        f"漏检 {len(report['false_negatives'])} / 误检 {len(report['false_positives'])}",
        "",
        "逐点误差 (m)：ID | Δx | Δy | 位置误差 | 距离误差 | σ",
    ]
    for p in report["pairs"]:
        lines.append(
            f"  {p['truth'].get('id', '?')} -> {p['measured'].get('id', '?')}: "
            f"{p['dx']:+.3f} / {p['dy']:+.3f} / {p['position_error']:.3f} / "
            f"{p['range_error']:+.3f} / {p.get('sigma', 0.0):.3f}")
    lines.append("")
    lines.append("距离分组：")
    for g in report["groups"]:
        lines.append(
            f"  {g['label']}: n={g['count']} 平均位置误差={g['mean_position_error']:.3f} m "
            f"最大={g['max_position_error']:.3f} m 平均|距离误差|={g['mean_abs_range_error']:.3f} m")
    return "\n".join(lines)

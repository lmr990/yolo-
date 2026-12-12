import math
import os
import tempfile
import unittest

from bench_viz.core import (
    MapTracker, TruthCone, build_report, group_statistics, load_truth_set,
    match_cones, report_to_markdown, save_truth_set,
)


class CoreTests(unittest.TestCase):
    def test_match_errors_and_groups(self):
        truth = [TruthCone("T1", 1.0, 0.3, 0),
                 TruthCone("T2", 3.0, -1.0, 4),
                 TruthCone("T3", 7.0, 0.5, 2)]
        measured = [
            {"id": 1, "name": "M1", "x": 1.01, "y": 0.31, "color": 0, "sigma": 0.01},
            {"id": 2, "name": "M2", "x": 3.02, "y": -0.98, "color": 4, "sigma": 0.02},
            {"id": 3, "name": "M3", "x": 7.00, "y": 0.50, "color": 2, "sigma": 0.0},
        ]
        pairs, fn, fp = match_cones(truth, measured)
        self.assertEqual((len(pairs), len(fn), len(fp)), (3, 0, 0))
        by_id = {p["truth"]["id"]: p for p in pairs}
        self.assertAlmostEqual(by_id["T1"]["dx"], 0.01, places=9)
        self.assertAlmostEqual(by_id["T1"]["dy"], 0.01, places=9)
        self.assertAlmostEqual(by_id["T2"]["position_error"],
                               math.hypot(0.02, 0.02), places=9)

        groups = group_statistics(pairs)
        self.assertEqual([g["count"] for g in groups], [1, 1, 0, 1])

    def test_unmatched_are_counted(self):
        truth = [TruthCone("T1", 1.0, 0.0)]
        measured = [{"id": 9, "name": "M9", "x": 4.0, "y": 0.0, "color": 0}]
        pairs, fn, fp = match_cones(truth, measured)
        self.assertEqual(len(pairs), 0)
        self.assertEqual(len(fn), 1)
        self.assertEqual(len(fp), 1)

    def test_tracker_keeps_id_and_reports_jitter(self):
        tracker = MapTracker(match_radius=0.35)
        cone = {"x": 2.0, "y": 0.5, "color": 0}
        for k in range(8):
            result = tracker.update([cone], now=float(k))
        self.assertEqual([c["id"] for c in result], [1])
        self.assertAlmostEqual(result[0]["sigma"], 0.0, places=9)

        for k in range(8, 16):
            result = tracker.update([{"x": 2.0 + 0.1 * ((k % 2) * 2 - 1),
                                      "y": 0.5, "color": 0}], now=float(k))
        self.assertEqual([c["id"] for c in result], [1])
        self.assertGreater(result[0]["sigma"], 0.05)

    def test_truth_json_roundtrip(self):
        cones = [TruthCone("T1", 1.25, -0.5, 4, "右界"),
                 TruthCone("T2", 3.0, 0.0, 0, "左界")]
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "truth.json")
            save_truth_set(path, "trial_a", cones)
            name, restored = load_truth_set(path)
            self.assertEqual(name, "trial_a")
            self.assertEqual([c.as_dict() for c in restored],
                             [c.as_dict() for c in cones])

    def test_report_markdown(self):
        report = build_report("s1", [], [{"id": "T1", "x": 1.0, "y": 0.0}], [], {}, 10.0)
        text = report_to_markdown(report)
        self.assertIn("漏检：1", text)
        self.assertIn("0-2 m", text)


if __name__ == "__main__":
    unittest.main()

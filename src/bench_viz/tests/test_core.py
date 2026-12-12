import math
import os
import tempfile
import unittest

from bench_viz.core import (
    MapTracker, TruthCone, build_report, group_statistics, lateral_at_forward,
    load_truth_set, match_cones, match_cones_with_diagnostics, path_metrics,
    report_to_markdown, save_truth_set,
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

    def test_colour_mismatch_is_rejected_and_counted(self):
        truth = [TruthCone("T1", 1.0, 0.0, 0)]
        measured = [{"id": 1, "name": "M1", "x": 1.01, "y": 0.0, "color": 4}]
        pairs, fn, fp, errs = match_cones_with_diagnostics(truth, measured)
        self.assertEqual((len(pairs), len(fn), len(fp), len(errs)), (0, 1, 1, 1))
        self.assertEqual(errs[0]["truth_color"], 0)
        self.assertEqual(errs[0]["measured_color"], 4)

    def test_unknown_colour_is_compatible(self):
        truth = [TruthCone("T1", 1.0, 0.0, 0)]
        measured = [{"id": 1, "name": "M1", "x": 1.01, "y": 0.0, "color": 1}]
        pairs, fn, fp, errs = match_cones_with_diagnostics(truth, measured)
        self.assertEqual((len(pairs), len(fn), len(fp), len(errs)), (1, 0, 0, 0))

    def test_raw_error_and_surface_correction(self):
        truth = [TruthCone("T1", 2.1, 0.0, 1)]
        measured = [{"id": 1, "name": "M1", "x": 2.0, "y": 0.0, "color": 1}]
        raw = [{"id": 1, "name": "R1", "x": 1.8, "y": 0.0, "color": 1}]
        pairs, fn, fp = match_cones(truth, measured)
        raw_pairs, _, _, _ = match_cones_with_diagnostics(truth, raw)
        report = build_report(
            "surface", pairs, fn, fp, {}, 10.0,
            surface_correction_m=0.10, raw_pairs=raw_pairs,
            path_samples=[{"valid": True, "points": [(0.0, 0.0), (3.0, 0.2), (5.0, 0.3)]}],
        )
        row = report["pairs"][0]
        self.assertAlmostEqual(row["raw_position_error"], 0.3, places=9)
        self.assertAlmostEqual(row["position_error"], 0.1, places=9)
        self.assertAlmostEqual(row["position_error_corrected"], 0.0, places=9)
        self.assertAlmostEqual(row["raw_range_error_corrected"], -0.2, places=9)
        self.assertAlmostEqual(report["surface_correction_m"], 0.10, places=9)
        text = report_to_markdown(report)
        self.assertIn("中线存在率", text)
        self.assertIn("原始检测误差", text)
        self.assertIn("修正后位置误差", text)

    def test_lateral_interpolation_and_path_metrics(self):
        self.assertAlmostEqual(
            lateral_at_forward([(0.0, 0.0), (4.0, 0.4), (6.0, 0.8)], 3.0), 0.3)
        samples = [
            {"valid": True, "points": [(0.0, 0.0), (3.0, 0.1), (6.0, 0.2)]},
            {"valid": False, "points": []},
            {"valid": True, "points": [(0.0, 0.0), (3.0, 0.3), (6.0, 0.4)]},
            {"valid": True, "points": [(0.0, 0.0), (2.0, 0.05),
                                       (4.0, 0.25), (6.0, 0.5)]},
        ]
        metrics = path_metrics(samples)
        self.assertEqual(metrics["frames"], 4)
        self.assertEqual(metrics["valid_frames"], 3)
        self.assertAlmostEqual(metrics["existence_rate"], 0.75, places=9)
        self.assertEqual(metrics["lateral"]["3m"]["count"], 3)
        self.assertEqual(metrics["lateral"]["5m"]["count"], 3)
        self.assertGreater(metrics["lateral"]["3m"]["std"], 0.0)
        self.assertGreater(metrics["lateral"]["5m"]["std"], 0.0)

    def test_far_cone_id_is_not_split_by_jitter(self):
        tracker = MapTracker(match_radius=0.35)
        result = []
        for k in range(10):
            x = 8.0 + (0.3 if k % 2 else -0.3)
            result = tracker.update([{"x": x, "y": 0.0, "color": 0}], now=k * 0.2)
        self.assertEqual([c["id"] for c in result], [1])
        self.assertGreater(result[0]["sigma"], 0.1)


if __name__ == "__main__":
    unittest.main()

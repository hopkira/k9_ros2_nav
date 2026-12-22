"""Offline tests for UWB/LD06 target fusion helpers."""
import importlib.util
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]


def _load(name):
    spec = importlib.util.spec_from_file_location(
        name, ROOT / 'scripts' / (name + '.py')
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


fusion = _load('follow_target_fusion')


class TargetFusionTest(unittest.TestCase):
    def test_tag_to_person_offset_tracks_relative_heading(self):
        x, y = fusion.tag_to_person_base(0.0, -0.20)
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.0)
        x, y = fusion.tag_to_person_base(0.0, -0.20, heading_delta_rad=0.0,
                                         right_offset_m=0.20)
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.0)
        # Person facing 90 deg left of K9: right pocket offset is +x.
        x, y = fusion.tag_to_person_base(0.20, 0.0,
                                         heading_delta_rad=math.pi / 2.0)
        self.assertAlmostEqual(x, 0.0)
        self.assertAlmostEqual(y, 0.0)

    def test_base_odom_round_trip(self):
        bx, by = 0.7, -0.3
        wx, wy = fusion.base_to_odom(bx, by, 1.2, -0.4, 0.8)
        rx, ry = fusion.odom_to_base(wx, wy, 1.2, -0.4, 0.8)
        self.assertAlmostEqual(rx, bx)
        self.assertAlmostEqual(ry, by)

    def _scan_for_person(self, person_x, person_y, points=20):
        # Synthetic torso circle in base_laser frame.
        lx = person_x - (-0.112)
        ly = person_y
        center_angle = math.atan2(ly, lx)
        center_dist = math.hypot(lx, ly)
        ranges = [math.nan] * 360
        angle_min = -math.pi
        inc = 2.0 * math.pi / 360.0
        for i in range(360):
            ang = angle_min + i * inc
            da = math.atan2(
                math.sin(ang - center_angle),
                math.cos(ang - center_angle),
            )
            # Just generate a cylindrical surface patch.
            if abs(da) <= 0.12:
                ux = math.cos(ang)
                uy = math.sin(ang)
                # Ray-circle intersection near side.
                b = lx * ux + ly * uy
                c = lx * lx + ly * ly - 0.25 * 0.25
                disc = b * b - c
                if disc >= 0:
                    t = b - math.sqrt(disc)
                    if 0.1 < t < 8.0:
                        ranges[i] = t
        return ranges, angle_min, inc

    def test_ld06_detector_tracks_expected_person(self):
        true_xy = (0.0, 1.0)
        ranges, amin, inc = self._scan_for_person(*true_xy)
        obs = fusion.detect_ld06_target(
            ranges, amin, inc, (0.05, 0.98)
        )
        self.assertIsNotNone(obs)
        self.assertEqual(obs.point_count >= 3, True)
        self.assertAlmostEqual(obs.x_m, true_xy[0], delta=0.06)
        self.assertAlmostEqual(obs.y_m, true_xy[1], delta=0.06)
        self.assertLess(obs.prediction_error_m, 0.10)

    def test_ld06_detector_fits_partial_far_arc(self):
        # Simulate the 0.35 m self-return cutoff hiding the near torso arc.
        true_xy = (0.0, 1.0)
        ranges, amin, inc = self._scan_for_person(*true_xy)
        cutoff = 0.35
        ranges = [
            r if math.isfinite(r) and r >= cutoff else math.nan
            for r in ranges
        ]
        obs = fusion.detect_ld06_target(ranges, amin, inc, (0.0, 0.95))
        self.assertIsNotNone(obs)
        self.assertAlmostEqual(obs.x_m, true_xy[0], delta=0.04)
        self.assertAlmostEqual(obs.y_m, true_xy[1], delta=0.04)

    def test_ld06_detector_returns_none_in_forward_occlusion(self):
        ranges = [math.nan] * 360
        obs = fusion.detect_ld06_target(
            ranges, -math.pi, 2.0 * math.pi / 360.0, (1.0, 0.0)
        )
        self.assertIsNone(obs)

    def test_ld06_detector_rejects_far_wrong_cluster(self):
        true_xy = (0.0, 1.0)
        ranges, amin, inc = self._scan_for_person(*true_xy)
        obs = fusion.detect_ld06_target(
            ranges, amin, inc, (-1.0, 0.0), gate_m=0.35
        )
        self.assertIsNone(obs)

    def test_tracker_gates_outliers_and_estimates_motion_heading(self):
        tracker = fusion.TargetFusionTracker()
        self.assertTrue(tracker.update(
            1.0, 0.0, 0.0, kind="uwb", fallback_yaw_rad=0.4
        ))
        self.assertTrue(tracker.update(
            1.2, 0.2, 0.0, kind="uwb", fallback_yaw_rad=0.5
        ))
        # Reject a wildly inconsistent UWB fix; heading is held, not copied
        # from the robot's changing fallback yaw.
        self.assertFalse(tracker.update(
            1.4, 2.5, 2.0, kind="uwb", fallback_yaw_rad=0.1
        ))
        state = tracker.state(1.4, timeout_s=0.6)
        self.assertIsNotNone(state)
        self.assertLess(state.x_m, 0.5)
        self.assertLess(abs(state.y_m), 0.2)
        self.assertAlmostEqual(state.yaw_rad, 0.4)
        # A gated LD06 observation is accepted; walking +x turns the heading
        # toward 0 without following the robot fallback yaw.
        self.assertTrue(tracker.update(
            1.6, 0.4, 0.0, kind="ld06", fallback_yaw_rad=0.6
        ))
        for i in range(20):
            t = 1.8 + i * 0.1
            tracker.update(
                t, 0.4 + 0.12 * (i + 1), 0.0,
                kind="ld06", fallback_yaw_rad=0.6,
            )
        state = tracker.state(4.0, timeout_s=0.6)
        self.assertIsNotNone(state)
        self.assertGreater(state.x_m, 1.0)
        self.assertLess(abs(state.yaw_rad), 0.2)
        self.assertEqual(state.source, "uwb+ld06")
        # Stale state is withheld rather than carrying a target forward.
        self.assertIsNone(tracker.state(10.0, timeout_s=0.6))

    def test_tracker_reacquires_after_gate_lockout(self):
        tracker = fusion.TargetFusionTracker()
        self.assertTrue(tracker.update(
            1.0, 0.0, 0.0, kind="uwb", fallback_yaw_rad=0.0
        ))
        # The target has moved 1.0 m while two fixes were lost.
        self.assertTrue(tracker.update(
            1.8, 1.0, 0.0, kind="uwb", fallback_yaw_rad=0.0
        ))
        state = tracker.state(1.8, timeout_s=0.6)
        self.assertIsNotNone(state)
        self.assertGreater(state.x_m, 0.05)

    def test_fusion_accepts_consistent_ld06_and_rejects_outlier(self):
        obs = fusion.Ld06TargetObservation(
            x_m=0.1, y_m=1.0,
            point_count=10, nearest_range_m=0.8, prediction_error_m=0.1,
        )
        x, y, source = fusion.fuse_uwb_ld06(
            (0.0, 1.0), obs, ld06_weight=0.65,
            max_disagreement_m=0.45,
        )
        self.assertEqual(source, 'uwb+ld06')
        self.assertAlmostEqual(x, 0.065)
        self.assertAlmostEqual(y, 1.0)
        bad = fusion.Ld06TargetObservation(
            x_m=2.0, y_m=-1.0,
            point_count=10, nearest_range_m=0.8, prediction_error_m=2.0,
        )
        x, y, source = fusion.fuse_uwb_ld06((0.0, 1.0), bad)
        self.assertEqual((x, y, source), (0.0, 1.0, 'uwb_only'))


if __name__ == '__main__':
    unittest.main()

"""Offline tests for the follow-me risk governor and motion controller."""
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
    # Register before execution so dataclasses can resolve the module on
    # Python 3.14+.
    sys.modules[name] = module
    try:
        spec.loader.exec_module(module)
    except Exception:
        sys.modules.pop(name, None)
        raise
    return module


control = _load('follow_control')
RiskConfig = control.RiskConfig
RiskMode = control.RiskMode
RiskSpeedGovernor = control.RiskSpeedGovernor
FollowMotionConfig = control.FollowMotionConfig
FollowVelocityController = control.FollowVelocityController


class RiskSpeedGovernorTest(unittest.TestCase):
    def test_starts_restricted_and_opens_after_clear_confirmation(self):
        gov = RiskSpeedGovernor(RiskConfig(open_confirm_s=0.5))
        scan = [3.0] * 20
        s = gov.update(scan, -1.0, 0.1, 1.0, 1.0)
        self.assertEqual(s.mode, RiskMode.RESTRICTED)
        self.assertEqual(s.speed_limit_mps, 0.20)
        s = gov.update(scan, -1.0, 0.1, 1.4, 1.4)
        self.assertEqual(s.mode, RiskMode.RESTRICTED)
        s = gov.update(scan, -1.0, 0.1, 1.5, 1.5)
        self.assertEqual(s.mode, RiskMode.OPEN)
        self.assertEqual(s.speed_limit_mps, 1.30)
        self.assertEqual(s.angular_limit_radps, 1.25)

    def test_near_obstacle_forces_restricted_and_stays_hysteretic(self):
        gov = RiskSpeedGovernor(RiskConfig(
            open_confirm_s=0.0,
            open_clearance_m=2.2,
            restricted_clearance_m=1.6,
        ))
        gov.update([3.0] * 10, -0.5, 0.1, 1.0, 1.0)
        self.assertEqual(gov.mode, RiskMode.OPEN)
        # Between thresholds retains OPEN.
        s = gov.update([1.9] * 10, -0.5, 0.1, 1.1, 1.1)
        self.assertEqual(s.mode, RiskMode.OPEN)
        # Tight corridor/doorway triggers restricted immediately.
        s = gov.update([0.9] * 10, -0.5, 0.1, 1.2, 1.2)
        self.assertEqual(s.mode, RiskMode.RESTRICTED)
        self.assertEqual(s.speed_limit_mps, 0.20)
        self.assertEqual(s.angular_limit_radps, 0.40)

    def test_stale_or_missing_scan_stops(self):
        gov = RiskSpeedGovernor(RiskConfig(scan_timeout_s=0.5))
        s = gov.update([3.0] * 5, -0.5, 0.1, 1.0, 2.0)
        self.assertFalse(s.scan_ok)
        self.assertEqual(s.speed_limit_mps, 0.0)
        s = gov.update(None, 0.0, 0.1, 1.0, 1.0)
        self.assertFalse(s.scan_ok)

    def test_known_target_returns_are_masked_from_risk_clearance(self):
        gov = RiskSpeedGovernor(RiskConfig(
            open_confirm_s=0.0,
            self_min_range_m=0.35,
            target_mask_radius_m=0.36,
        ))
        ranges = [0.55] + [3.0] * 12
        s = gov.update(
            ranges, 0.0, 0.1, 1.0, 1.0,
            ignore_center=(0.55, 0.0),
        )
        self.assertTrue(s.scan_ok)
        self.assertAlmostEqual(s.clearance_m, 3.0)
        self.assertEqual(s.mode, RiskMode.OPEN)
        gov2 = RiskSpeedGovernor(RiskConfig(open_confirm_s=0.0))
        s2 = gov2.update(ranges, 0.0, 0.1, 1.0, 1.0)
        self.assertAlmostEqual(s2.clearance_m, 0.55)
        self.assertEqual(s2.mode, RiskMode.RESTRICTED)

    def test_self_returns_are_ignored(self):
        gov = RiskSpeedGovernor(RiskConfig(
            self_min_range_m=0.35,
            open_confirm_s=0.0,
        ))
        s = gov.update([0.10, 0.20, 3.0, 3.0], -0.15, 0.1, 1.0, 1.0)
        self.assertTrue(s.scan_ok)
        self.assertEqual(s.mode, RiskMode.OPEN)


class FollowVelocityControllerTest(unittest.TestCase):
    def _risk(self, mode=RiskMode.OPEN):
        return control.RiskStatus(
            mode=mode,
            clearance_m=4.0,
            speed_limit_mps=1.30 if mode == RiskMode.OPEN else 0.20,
            angular_limit_radps=1.25 if mode == RiskMode.OPEN else 0.40,
            scan_ok=True,
        )

    def test_inactive_state_outputs_zero(self):
        c = FollowVelocityController()
        c.set_goal(1.0, 0.0, 0.0, 1.0)
        v, w, _ = c.step(1.1, 0.0, 0.0, 0.0, 'IDLE', self._risk())
        self.assertEqual(v, 0.0)
        self.assertEqual(w, 0.0)

    def test_stationary_heel_approaches_then_stops_and_aligns(self):
        c = FollowVelocityController(FollowMotionConfig(
            position_gain_s_inv=3.0, heading_gain_s_inv=3.0
        ))
        c.set_goal(1.0, 0.0, 0.0, 1.0)
        v, w, _ = c.step(1.1, 0.0, 0.0, 0.0, 'COME_TO_HEEL', self._risk())
        self.assertGreater(v, 0.0)
        self.assertLessEqual(v, 1.25)
        # Already at heel: align heading rather than translate.
        c.set_goal(1.0, 0.0, 0.0, 2.0)
        c2 = FollowVelocityController(FollowMotionConfig(
            heading_gain_s_inv=3.0, max_angular_accel_radps2=10.0
        ))
        c2.set_goal(1.0, 0.0, 0.0, 1.0)
        v, w, debug = c2.step(
            1.1, 1.0, 0.0, 0.5, 'HEEL_HOLD', self._risk()
        )
        self.assertEqual(v, 0.0)
        self.assertLess(w, 0.0)
        self.assertEqual(debug['mode'], 'stationary')
        # Once aligned within tolerance the robot holds still.
        v2, w2, debug2 = c2.step(
            1.2, 1.0, 0.0, 0.0, 'HEEL_HOLD', self._risk()
        )
        self.assertEqual((v2, w2), (0.0, 0.0))
        self.assertEqual(debug2['mode'], 'arrived')

    def test_overshot_heel_reverses_instead_of_spinning_near_person(self):
        motion = FollowMotionConfig(
            position_gain_s_inv=2.2,
            heading_gain_s_inv=3.2,
            max_accel_mps2=100.0,
            max_decel_mps2=4.0,
        )
        c = FollowVelocityController(motion)
        c.set_goal(0.0, 0.0, 0.0, 1.0)
        v, w, debug = c.step(
            1.1, 0.5, 0.0, 0.0, 'HEEL_HOLD', self._risk()
        )
        self.assertLess(v, 0.0)
        self.assertAlmostEqual(w, 0.0, places=6)
        self.assertEqual(debug['mode'], 'reverse_to_heel')

    def test_moving_heel_uses_feedforward_and_speed_limit(self):
        c = FollowVelocityController(FollowMotionConfig(
            position_gain_s_inv=0.0,
            heading_gain_s_inv=2.0,
            lookahead_s=0.0,
        ))
        c.set_goal(0.0, 0.0, 0.0, 1.0)
        c.set_goal(0.2, 0.0, 0.0, 1.2)
        for i in range(10):
            v, w, debug = c.step(
                1.3 + i * 0.05, 0.0, 0.0, 0.0, 'FOLLOW',
                self._risk(RiskMode.RESTRICTED),
            )
        self.assertGreater(v, 0.0)
        self.assertLessEqual(v, 0.20 + 1e-9)
        self.assertEqual(debug['mode'], 'moving')

    def test_person_footprint_clearance_and_avoidance(self):
        clearance = control.person_footprint_clearance(
            0.0, 0.0, 0.0, -0.056, 0.55, 0.25
        )
        self.assertAlmostEqual(clearance, 0.055, places=6)
        motion = FollowMotionConfig(
            position_gain_s_inv=2.2,
            heading_gain_s_inv=3.2,
            person_safety_margin_m=0.08,
            person_avoid_gain_s_inv=1.5,
        )
        goal = FollowVelocityController(motion)
        goal.set_goal(0.0, 0.0, 0.0, 1.0)
        goal.set_goal(0.2, 0.0, 0.0, 1.2)
        baseline = FollowVelocityController(motion)
        baseline.set_goal(0.0, 0.0, 0.0, 1.0)
        baseline.set_goal(0.2, 0.0, 0.0, 1.2)
        risk = self._risk()
        v0, w0, _ = baseline.step(
            1.3, 0.0, 0.0, 0.0, 'FOLLOW', risk
        )
        v1, w1, dbg = goal.step(
            1.3, 0.0, 0.0, 0.0, 'FOLLOW', risk,
            person_pose=(0.0, 0.2),
        )
        self.assertTrue(dbg['person_avoid_active'])
        self.assertLess(dbg['person_clearance_m'], 0.0)
        self.assertLess(w1, w0 - 0.02)

    def test_person_clearance_brake_reduces_forward_speed(self):
        motion = FollowMotionConfig(
            position_gain_s_inv=0.0,
            heading_gain_s_inv=2.0,
            person_safety_margin_m=0.0,
            person_brake_clearance_m=0.20,
            max_accel_mps2=100.0,
        )
        baseline = FollowVelocityController(motion)
        braked = FollowVelocityController(motion)
        for c in (baseline, braked):
            c.set_goal(0.0, 0.0, 0.0, 1.0)
            c.set_goal(0.2, 0.0, 0.0, 1.2)
        risk = self._risk()
        v_plain, _, _ = baseline.step(1.3, 0.0, 0.0, 0.0, 'FOLLOW', risk)
        v_near, _, debug = braked.step(
            1.3, 0.0, 0.0, 0.0, 'FOLLOW', risk,
            person_pose=(0.0, 0.65),
        )
        self.assertGreater(v_plain, 0.0)
        self.assertGreater(v_near, 0.0)
        self.assertLess(v_near, v_plain)
        self.assertLess(debug['person_clearance_m'], 0.20)

    def test_goal_timeout_and_stale_scan_brake_to_zero(self):
        c = FollowVelocityController(FollowMotionConfig(
            goal_timeout_s=0.5, max_decel_mps2=10.0
        ))
        c.set_goal(1.0, 0.0, 0.0, 1.0)
        c.step(1.1, 0.0, 0.0, 0.0, 'COME_TO_HEEL', self._risk())
        v, w, debug = c.step(
            2.0, 0.0, 0.0, 0.0, 'COME_TO_HEEL', self._risk()
        )
        self.assertEqual((v, w), (0.0, 0.0))
        self.assertEqual(debug['mode'], 'inactive')
        v, w, debug = c.step(
            2.05, 0.0, 0.0, 0.0, 'COME_TO_HEEL',
            control.RiskStatus(
                RiskMode.RESTRICTED, 0.0, 0.0, 0.0, False
            ),
        )
        self.assertEqual((v, w), (0.0, 0.0))

    def test_linear_limiter_accelerates_reverse_and_brakes_before_flip(self):
        c = FollowVelocityController(FollowMotionConfig(
            max_accel_mps2=0.30, max_decel_mps2=2.0
        ))
        dt = 0.05
        # From rest, reverse accelerates at max_accel, not max_decel.
        reverse = c._limit_linear(0.0, -0.5, dt)
        self.assertAlmostEqual(reverse, -0.30 * dt)
        # Forward to reverse brakes to zero before changing direction.
        self.assertEqual(c._limit_linear(0.10, -0.2, dt), 0.0)
        self.assertGreater(c._limit_linear(0.30, -0.2, dt), 0.0)
        # Reverse magnitude accelerates at max_accel and brakes at max_decel.
        self.assertAlmostEqual(
            c._limit_linear(-0.10, -0.5, dt), -0.10 - 0.30 * dt
        )
        self.assertAlmostEqual(
            c._limit_linear(-0.30, 0.0, dt), -0.30 + 2.0 * dt
        )

    def _simulate_arc(self, state, duration_s=15.0, risk=None):
        c = FollowVelocityController(FollowMotionConfig(
            position_gain_s_inv=2.2,
            heading_gain_s_inv=3.2,
            max_accel_mps2=0.28,
            max_decel_mps2=2.0,
            max_angular_accel_radps2=2.7,
        ))
        risk = risk or self._risk()
        dt = 0.05
        rx, ry, ryaw = 0.056, -0.55, 0.0
        x0, y0 = rx, ry
        clearances = []
        speeds = []
        yaw_rates = []
        status = 'RUNNING'
        for i in range(int(duration_s / dt)):
            now_s = 1.0 + i * dt
            v, w, debug = c.step(
                now_s, rx, ry, ryaw, state, risk,
                person_pose=(0.0, 0.0), person_yaw=0.0,
            )
            speeds.append(v)
            yaw_rates.append(w)
            clearances.append(control.person_footprint_clearance(
                rx, ry, ryaw, 0.0, 0.0, 0.25
            ))
            status = debug['turn_arc_status']
            if status == 'DONE':
                break
            # Simple unicycle integration.
            rx += v * math.cos(ryaw) * dt
            ry += v * math.sin(ryaw) * dt
            ryaw = control.normalise_angle(ryaw + w * dt)
        return {
            'pose': (rx, ry, ryaw),
            'start': (x0, y0),
            'status': status,
            'clearances': clearances,
            'speeds': speeds,
            'yaw_rates': yaw_rates,
            'steps': len(speeds),
        }

    def test_turn_left_arc_drives_forward_around_target_to_new_heel(self):
        result = self._simulate_arc('TURN_LEFT_ARC')
        self.assertEqual(result['status'], 'DONE')
        rx, ry, ryaw = result['pose']
        # New right-hand heel after a 90-degree left target turn.
        self.assertAlmostEqual(rx, 0.55, delta=0.05)
        self.assertAlmostEqual(ry, 0.056, delta=0.05)
        self.assertAlmostEqual(ryaw, math.pi / 2.0 + 0.10, delta=0.10)
        self.assertGreater(max(result['speeds']), 0.20)
        self.assertGreater(max(result['speeds']), 0.0)
        self.assertGreater(max(result['yaw_rates']), 0.30)
        self.assertGreater(min(result['clearances']), 0.02)

    def test_turn_right_arc_reverses_clockwise_to_new_heel(self):
        result = self._simulate_arc('TURN_RIGHT_ARC')
        self.assertEqual(result['status'], 'DONE')
        rx, ry, ryaw = result['pose']
        # New right-hand heel after a 90-degree right target turn.
        self.assertAlmostEqual(rx, -0.55, delta=0.05)
        self.assertAlmostEqual(ry, -0.056, delta=0.05)
        self.assertAlmostEqual(ryaw, -math.pi / 2.0 + 0.10, delta=0.10)
        self.assertLess(min(result['speeds']), -0.20)
        self.assertLess(min(result['yaw_rates']), -0.30)
        self.assertGreater(min(result['clearances']), 0.02)

    def test_turn_arc_respects_restricted_speed_and_waits_for_target(self):
        result = self._simulate_arc(
            'TURN_LEFT_ARC', risk=self._risk(RiskMode.RESTRICTED)
        )
        self.assertEqual(result['status'], 'DONE')
        self.assertLessEqual(max(abs(v) for v in result['speeds']), 0.20 + 1e-9)
        self.assertLessEqual(
            max(abs(w) for w in result['yaw_rates']), 0.40 + 1e-9
        )
        c = FollowVelocityController()
        v, w, debug = c.step(
            1.0, 0.056, -0.55, 0.0, 'TURN_LEFT_ARC', self._risk(),
            person_pose=None, person_yaw=None,
        )
        self.assertEqual((v, w), (0.0, 0.0))
        self.assertEqual(debug['mode'], 'turn_arc_wait_target')


if __name__ == '__main__':
    unittest.main()

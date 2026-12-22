"""Offline tests for the follow-target Collision Monitor scan mask."""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]


def _load(name):
    spec = importlib.util.spec_from_file_location(
        name, ROOT / 'scripts' / (name + '.py')
    )
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    try:
        spec.loader.exec_module(module)
    except Exception:
        sys.modules.pop(name, None)
        raise
    return module


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS 2')
class CollisionScanFilterTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = _load('collision_scan_filter')

    def test_masks_only_returns_near_target(self):
        scan = SimpleNamespace(
            ranges=[0.75, 0.75, 2.0, math.nan],
            angle_min=0.0,
            angle_increment=math.pi / 2.0,
            header={'stamp': 1},
            range_min=0.2,
            range_max=8.0,
        )
        out = self.module.mask_target_returns(scan, (0.75, 0.0), 0.40)
        # Beam at 0 deg is 0.75 m ahead -> inside target radius.
        self.assertTrue(math.isnan(out.ranges[0]))
        # Beam at +90 deg ends at (0, 0.75), distance 1.06 m -> kept.
        self.assertEqual(out.ranges[1], 0.75)
        self.assertEqual(out.ranges[2], 2.0)
        self.assertTrue(math.isnan(out.ranges[3]))
        self.assertEqual(scan.ranges[0], 0.75)

    def test_no_target_or_disabled_radius_preserves_scan(self):
        scan = SimpleNamespace(
            ranges=[0.75, 2.0],
            angle_min=0.0,
            angle_increment=0.5,
            header={'stamp': 1},
        )
        out = self.module.mask_target_returns(scan, None, 0.55)
        self.assertEqual(out.ranges, [0.75, 2.0])
        out = self.module.mask_target_returns(scan, (0.75, 0.0), 0.0)
        self.assertEqual(out.ranges, [0.75, 2.0])


if __name__ == '__main__':
    unittest.main()

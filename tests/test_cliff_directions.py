"""Verify permitted differential-drive directions for each physical sensor."""
import importlib.util
from pathlib import Path
import unittest


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS 2')
class CliffDirectionTest(unittest.TestCase):
    def test_direction_masks(self):
        from geometry_msgs.msg import Twist
        path = Path(__file__).resolve().parents[1] / 'scripts/drive_safety_gate.py'
        spec = importlib.util.spec_from_file_location('drive_safety_gate', path)
        gate = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(gate)
        for stop, allowed in zip(gate.BLOCKED_DIRECTIONS,
                                 ['BR', 'B', 'BL', 'FL', 'F', 'FR'], strict=True):
            for name, x, yaw in [('F', 1, 0), ('B', -1, 0), ('L', 0, 1), ('R', 0, -1),
                                 ('BR', -1, -1), ('FL', 1, 1), ('', 0, 0)]:
                msg = Twist()
                msg.linear.x = float(x)
                msg.angular.z = float(yaw)
                with self.subTest(stop=stop, motion=name):
                    self.assertEqual(gate.permitted(msg, stop), set(name) <= set(allowed))


if __name__ == '__main__':
    unittest.main()

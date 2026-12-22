#!/usr/bin/env python3
"""Mask the co-following person from the LD06 scan fed to Collision Monitor.

The follow controller already owns target-aware person avoidance and the
clearance brake.  Collision Monitor must keep treating walls and all other
obstacles as hard hazards without treating the person being followed as one.
While a follow state is active and a fresh target pose is available, returns
inside a cylinder around the target are replaced with NaN in the output scan.
All other returns, timestamps and frame metadata are preserved.  When not
following, or without a fresh target, the input scan is republished unchanged.
"""
from __future__ import annotations

import copy
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


ACTIVE_FOLLOW_STATES = frozenset((
    "COME_TO_HEEL",
    "HEEL_HOLD",
    "FOLLOW",
    "TURN_LEFT_ARC",
    "TURN_RIGHT_ARC",
))


def _stamp_seconds(header) -> float:
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


def _yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def mask_target_returns(scan: LaserScan, target_laser, radius_m: float):
    """Return a copy of scan with returns near target_laser set to NaN."""
    result = copy.deepcopy(scan)
    if target_laser is None or radius_m <= 0.0:
        return result
    tx, ty = target_laser
    angle_min = float(scan.angle_min)
    inc = float(scan.angle_increment)
    ranges = []
    for i, raw in enumerate(scan.ranges):
        try:
            r = float(raw)
        except (TypeError, ValueError):
            ranges.append(math.nan)
            continue
        if not math.isfinite(r):
            ranges.append(math.nan)
            continue
        angle = angle_min + i * inc
        x = r * math.cos(angle)
        y = r * math.sin(angle)
        if math.hypot(x - tx, y - ty) <= radius_m:
            ranges.append(math.nan)
        else:
            ranges.append(r)
    result.ranges = ranges
    return result


class CollisionScanFilter(Node):
    def __init__(self) -> None:
        super().__init__("collision_scan_filter")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.input_topic = str(param("input_scan_topic", "/scan"))
        self.output_topic = str(param("output_scan_topic", "/k9/safety_scan"))
        self.mask_radius_m = float(param("target_mask_radius_m", 0.55))
        self.laser_x_m = float(param("laser_x_m", -0.112))
        self.laser_y_m = float(param("laser_y_m", 0.0))
        self.target_timeout_s = float(param("target_timeout_s", 0.60))
        self.odom_timeout_s = float(param("odom_timeout_s", 0.50))
        if (
            not math.isfinite(self.mask_radius_m)
            or self.mask_radius_m < 0.0
            or not math.isfinite(self.target_timeout_s)
            or self.target_timeout_s <= 0.0
            or not math.isfinite(self.odom_timeout_s)
            or self.odom_timeout_s <= 0.0
            or not math.isfinite(self.laser_x_m)
            or not math.isfinite(self.laser_y_m)
        ):
            raise ValueError("invalid collision scan filter parameters")
        self.robot_pose = None
        self.robot_stamp_s = None
        self.target_pose = None
        self.target_stamp_s = None
        self.follow_state = ""
        self.publisher = self.create_publisher(
            LaserScan, self.output_topic, qos_profile_sensor_data
        )
        self.create_subscription(
            LaserScan, self.input_topic, self._on_scan,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry, "/odom", self._on_odom, qos_profile_sensor_data
        )
        self.create_subscription(
            PoseStamped, "/k9/follow/target_pose", self._on_target, 10
        )
        self.create_subscription(
            String, "/k9/follow/state", self._on_state, 10
        )
        self.get_logger().info(
            f"collision scan filter ready: {self.input_topic} -> "
            f"{self.output_topic} (follow-target mask "
            f"{self.mask_radius_m:.2f} m)"
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        stamp = _stamp_seconds(msg.header)
        if stamp <= 0.0:
            stamp = self._now_s()
        self.robot_pose = (
            float(p.x), float(p.y), _yaw_from_quaternion(q)
        )
        self.robot_stamp_s = stamp

    def _on_target(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        stamp = _stamp_seconds(msg.header)
        if stamp <= 0.0:
            stamp = self._now_s()
        self.target_pose = (
            float(p.x), float(p.y), _yaw_from_quaternion(q)
        )
        self.target_stamp_s = stamp

    def _on_state(self, msg: String) -> None:
        self.follow_state = msg.data.strip().upper()

    def _target_in_laser(self, now_s: float):
        if (
            self.follow_state not in ACTIVE_FOLLOW_STATES
            or self.target_pose is None
            or self.robot_pose is None
        ):
            return None
        if now_s - self.target_stamp_s > self.target_timeout_s:
            return None
        if now_s - self.robot_stamp_s > self.odom_timeout_s:
            return None
        tx, ty, _ = self.target_pose
        rx, ry, ryaw = self.robot_pose
        dx, dy = tx - rx, ty - ry
        c, s = math.cos(ryaw), math.sin(ryaw)
        base_x = c * dx + s * dy
        base_y = -s * dx + c * dy
        return base_x - self.laser_x_m, base_y - self.laser_y_m

    def _on_scan(self, msg: LaserScan) -> None:
        target_laser = self._target_in_laser(self._now_s())
        self.publisher.publish(
            mask_target_returns(msg, target_laser, self.mask_radius_m)
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = CollisionScanFilter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Production UWB + LD06 target provider for K9 follow-me.

UWB ``/k9/uwb/tag_position`` gives the right-pocket tag in ``base_link``.
The provider removes the 0.20 m right-pocket offset using the tracked person
heading (initialised aligned with K9 at the survey_006 posture, then
estimated from target motion), associates the person's LD06 cluster using the
tracked prediction, and feeds both observations into a gated alpha-beta
tracker before publishing the person target pose in ``odom``.
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from follow_target_fusion import (
    TargetFusionTracker,
    base_to_odom,
    detect_ld06_target,
    normalise_angle,
    odom_to_base,
    tag_to_person_base,
)


def _stamp_seconds(header) -> float:
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


def _yaw_from_quaternion(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class FollowTargetProvider(Node):
    def __init__(self) -> None:
        super().__init__("follow_target_provider")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.right_offset_m = float(param("right_offset_m", 0.20))
        self.person_radius_m = float(param("person_radius_m", 0.25))
        self.laser_x_m = float(param("laser_x_m", -0.112))
        self.laser_y_m = float(param("laser_y_m", 0.0))
        self.ld06_gate_m = float(param("ld06_gate_m", 0.55))
        self.ld06_max_gap_m = float(param("ld06_max_gap_m", 0.12))
        self.ld06_min_points = int(param("ld06_min_points", 3))
        self.use_ld06 = bool(param("use_ld06", True))
        self.target_timeout_s = float(param("target_timeout_s", 0.60))
        self.odom_timeout_s = float(param("odom_timeout_s", 0.50))
        publish_rate_hz = float(param("publish_rate_hz", 20.0))
        if (
            not math.isfinite(publish_rate_hz)
            or publish_rate_hz <= 0.0
            or not math.isfinite(self.target_timeout_s)
            or self.target_timeout_s <= 0.0
        ):
            raise ValueError("invalid target provider timing parameters")

        self.tracker = TargetFusionTracker(
            uwb_gate_m=float(param("uwb_gate_m", 0.45)),
            ld06_gate_m=float(param("ld06_update_gate_m", 0.60)),
            uwb_alpha=float(param("uwb_alpha", 0.30)),
            uwb_beta=float(param("uwb_beta", 0.08)),
            ld06_alpha=float(param("ld06_alpha", 0.85)),
            ld06_beta=float(param("ld06_beta", 0.35)),
            ld06_priority_s=float(param("ld06_priority_s", 0.25)),
            max_prediction_s=float(param("max_prediction_s", 0.25)),
            max_speed_mps=float(param("max_speed_mps", 3.0)),
            heading_min_speed_mps=float(
                param("heading_min_speed_mps", 0.35)
            ),
            heading_velocity_tau_s=float(
                param("heading_velocity_tau_s", 0.10)
            ),
            heading_warmup_s=float(param("heading_warmup_s", 0.80)),
        )
        self.robot_pose = None
        self.robot_stamp_s = None
        self._last_ld06_scan_s = None

        self.target_pub = self.create_publisher(
            PoseStamped, "/k9/follow/target_pose", 10
        )
        self.velocity_pub = self.create_publisher(
            TwistStamped, "/k9/follow/target_velocity", 10
        )
        self.source_pub = self.create_publisher(
            String, "/k9/follow/target_source", 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self._on_odom, qos_profile_sensor_data
        )
        self.tag_sub = self.create_subscription(
            PointStamped, "/k9/uwb/tag_position", self._on_tag, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self._on_scan, qos_profile_sensor_data
        )
        self.timer = self.create_timer(
            1.0 / publish_rate_hz, self._publish_target
        )
        self.get_logger().info(
            "follow_target_provider ready: /k9/uwb/tag_position + "
            "/scan + /odom -> /k9/follow/target_pose"
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _odom_ok(self, now_s: float) -> bool:
        return (
            self.robot_pose is not None
            and self.robot_stamp_s is not None
            and 0.0 <= now_s - self.robot_stamp_s <= self.odom_timeout_s
        )

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        x = float(p.x)
        y = float(p.y)
        yaw = _yaw_from_quaternion(q)
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return
        stamp = _stamp_seconds(msg.header)
        if stamp <= 0.0:
            stamp = self._now_s()
        self.robot_pose = (x, y, normalise_angle(yaw))
        self.robot_stamp_s = stamp

    def _on_tag(self, msg: PointStamped) -> None:
        frame = str(msg.header.frame_id).strip()
        if frame not in ("", "base_link"):
            self.get_logger().warning(
                f"ignoring UWB tag position in frame {frame!r}",
                throttle_duration_sec=5.0,
            )
            return
        x = float(msg.point.x)
        y = float(msg.point.y)
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        now_s = self._now_s()
        if not self._odom_ok(now_s):
            return
        rx, ry, ryaw = self.robot_pose
        heading_delta = (
            normalise_angle(self.tracker.yaw_rad - ryaw)
            if self.tracker.initialized else 0.0
        )
        px, py = tag_to_person_base(
            x, y,
            heading_delta_rad=heading_delta,
            right_offset_m=self.right_offset_m,
        )
        wx, wy = base_to_odom(px, py, rx, ry, ryaw)
        self.tracker.update(
            now_s, wx, wy,
            kind="uwb", fallback_yaw_rad=ryaw,
        )

    def _on_scan(self, msg: LaserScan) -> None:
        if not self.use_ld06:
            return
        now_s = self._now_s()
        scan_stamp = _stamp_seconds(msg.header)
        if scan_stamp <= 0.0:
            scan_stamp = now_s
        if self._last_ld06_scan_s is not None:
            if scan_stamp <= self._last_ld06_scan_s:
                return
        self._last_ld06_scan_s = scan_stamp
        if not self.tracker.initialized or not self._odom_ok(now_s):
            return
        rx, ry, ryaw = self.robot_pose
        predicted_w = self.tracker.predict(now_s)
        predicted_base = odom_to_base(
            predicted_w[0], predicted_w[1], rx, ry, ryaw
        )
        gate_m = self.ld06_gate_m
        last_ld06 = self.tracker.last_ld06_or_init_s
        if last_ld06 is not None:
            quiet_ld06 = max(0.0, now_s - last_ld06)
            if quiet_ld06 > 0.75:
                gate_m = min(
                    1.50,
                    self.ld06_gate_m + 0.80 * (quiet_ld06 - 0.75),
                )
        observation = detect_ld06_target(
            msg.ranges,
            float(msg.angle_min),
            float(msg.angle_increment),
            predicted_base,
            laser_x_m=self.laser_x_m,
            laser_y_m=self.laser_y_m,
            person_radius_m=self.person_radius_m,
            gate_m=gate_m,
            max_gap_m=self.ld06_max_gap_m,
            min_points=self.ld06_min_points,
            max_range_m=max(2.0, float(msg.range_max)),
        )
        if observation is None:
            return
        wx, wy = base_to_odom(
            observation.x_m, observation.y_m, rx, ry, ryaw
        )
        self.tracker.update(
            now_s, wx, wy,
            kind="ld06", fallback_yaw_rad=ryaw,
        )

    def _publish_target(self) -> None:
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        if not self._odom_ok(now_s):
            return
        state = self.tracker.state(now_s, timeout_s=self.target_timeout_s)
        if state is None:
            return
        msg = PoseStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = "odom"
        msg.pose.position.x = float(state.x_m)
        msg.pose.position.y = float(state.y_m)
        msg.pose.position.z = 0.0
        yaw = state.yaw_rad
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self.target_pub.publish(msg)
        vel = TwistStamped()
        vel.header = msg.header
        vx, vy = float(state.vx_mps), float(state.vy_mps)
        if math.hypot(vx, vy) < 0.10:
            vx = vy = 0.0
        vel.twist.linear.x = vx
        vel.twist.linear.y = vy
        self.velocity_pub.publish(vel)
        self.source_pub.publish(String(data=state.source))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = FollowTargetProvider()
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

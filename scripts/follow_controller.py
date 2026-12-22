#!/usr/bin/env python3
"""Ground-truth heel-follow controller for K9.

Consumes `/k9/follow/heel_goal` and the executive state, assesses nearby LD06
clearance into OPEN/RESTRICTED speed envelopes, and publishes a smooth
`TwistStamped` command on `/k9/follow/cmd_vel`.

The command enters the production twist_mux, then Collision Monitor and the
cliff/stop interlock in the Pi drive safety gate. This node never publishes
directly to the diff-drive controller.
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64, String

from follow_control import (
    FollowMotionConfig,
    FollowVelocityController,
    RiskConfig,
    RiskSpeedGovernor,
    quaternion_to_yaw,
    world_to_base,
)


def _stamp_seconds(header) -> float:
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


class FollowController(Node):
    def __init__(self) -> None:
        super().__init__("follow_controller")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.risk = RiskSpeedGovernor(RiskConfig(
            open_speed_mps=float(param("open_speed_mps", 1.30)),
            restricted_speed_mps=float(param("restricted_speed_mps", 0.20)),
            open_angular_speed_radps=float(
                param("open_angular_speed_radps", 1.25)
            ),
            restricted_angular_speed_radps=float(
                param("restricted_angular_speed_radps", 0.40)
            ),
            open_clearance_m=float(param("open_clearance_m", 2.20)),
            restricted_clearance_m=float(
                param("restricted_clearance_m", 1.60)
            ),
            open_confirm_s=float(param("open_confirm_s", 0.50)),
            scan_timeout_s=float(param("scan_timeout_s", 0.50)),
            self_min_range_m=float(param("self_min_range_m", 0.35)),
            max_angle_rad=float(param("max_angle_rad", 2.40)),
            target_mask_radius_m=float(param("target_mask_radius_m", 0.55)),
        ))
        self.motion = FollowVelocityController(FollowMotionConfig(
            max_accel_mps2=float(param("max_accel_mps2", 0.278912)),
            max_decel_mps2=float(param("max_decel_mps2", 2.00)),
            max_angular_accel_radps2=float(
                param("max_angular_accel_radps2", 2.7)
            ),
            goal_timeout_s=float(param("goal_timeout_s", 0.55)),
            lookahead_s=float(param("lookahead_s", 0.0)),
            position_gain_s_inv=float(param("position_gain_s_inv", 2.2)),
            heading_gain_s_inv=float(param("heading_gain_s_inv", 3.2)),
            stationary_speed_mps=float(
                param("stationary_speed_mps", 0.30)
            ),
            arrival_radius_m=float(param("arrival_radius_m", 0.07)),
            yaw_tolerance_rad=float(param("yaw_tolerance_rad", 0.12)),
            person_radius_m=float(param("person_radius_m", 0.25)),
            footprint_half_length_m=float(
                param("footprint_half_length_m", 0.525)
            ),
            footprint_half_width_m=float(
                param("footprint_half_width_m", 0.245)
            ),
            person_safety_margin_m=float(
                param("person_safety_margin_m", 0.12)
            ),
            turn_safety_margin_m=float(
                param("turn_safety_margin_m", 0.20)
            ),
            person_brake_clearance_m=float(
                param("person_brake_clearance_m", 0.25)
            ),
            moving_heading_limit_rad=float(
                param("moving_heading_limit_rad", 0.0)
            ),
            person_avoid_gain_s_inv=float(
                param("person_avoid_gain_s_inv", 1.5)
            ),
            person_avoid_max_speed_mps=float(
                param("person_avoid_max_speed_mps", 1.0)
            ),
            heel_right_offset_m=float(
                param("heel_right_offset_m", 0.55)
            ),
            heel_forward_offset_m=float(
                param("heel_forward_offset_m", 0.056)
            ),
            turn_arc_speed_mps=float(
                param("turn_arc_speed_mps", 0.45)
            ),
            turn_arc_progress_gain_s_inv=float(
                param("turn_arc_progress_gain_s_inv", 4.0)
            ),
            turn_arc_complete_angle_rad=float(
                param("turn_arc_complete_angle_rad", 0.03)
            ),
            turn_arc_radial_gain_s_inv=float(
                param("turn_arc_radial_gain_s_inv", 2.0)
            ),
            turn_arc_radial_max_error_m=float(
                param("turn_arc_radial_max_error_m", 0.25)
            ),
            goal_velocity_window_s=float(
                param("goal_velocity_window_s", 0.15)
            ),
            goal_velocity_tau_s=float(
                param("goal_velocity_tau_s", 0.10)
            ),
        ))

        self.state = ""
        self.robot_pose = None
        self.robot_pose_stamp_s = None
        self.scan = None
        self.scan_stamp_s = None
        self.target_pose = None
        self.target_stamp_s = None
        self.target_velocity = (0.0, 0.0)
        self.target_velocity_source = None
        self.target_velocity_stamp_s = None
        self._last_target_for_velocity = None
        self.target_timeout_s = float(param("target_timeout_s", 0.60))
        self.target_velocity_tau_s = float(
            param("target_velocity_tau_s", 0.20)
        )
        if (
            not math.isfinite(self.target_velocity_tau_s)
            or self.target_velocity_tau_s <= 0.0
        ):
            raise ValueError("target_velocity_tau_s must be positive")
        self.laser_x_m = float(param("laser_x_m", -0.112))
        self.laser_y_m = float(param("laser_y_m", 0.0))
        self.odom_timeout_s = float(param("odom_timeout_s", 0.50))
        self.last_cmd = (0.0, 0.0)
        self._last_logged_risk_mode = None
        # The follow topic outranks /cmd_vel_nav in twist_mux. Release it
        # once stationary before a Nav2 /spin takes over, otherwise holding
        # zero here at higher priority would mask the spin command.
        self._spin_states = frozenset((
            "TURN_ABOUT",
            "TURN_LEFT_PIVOT",
            "TURN_RIGHT_PIVOT",
        ))
        self._quiet_for_spin = False

        self.cmd_pub = self.create_publisher(
            TwistStamped, "/k9/follow/cmd_vel", 10
        )
        self.risk_pub = self.create_publisher(
            String, "/k9/follow/risk_mode", 10
        )
        self.speed_pub = self.create_publisher(
            Float64, "/k9/follow/speed_limit", 10
        )
        self.turn_status_pub = self.create_publisher(
            String, "/k9/follow/turn_status", 10
        )
        self.heel_sub = self.create_subscription(
            PoseStamped, "/k9/follow/heel_goal", self._on_heel, 10
        )
        self.state_sub = self.create_subscription(
            String, "/k9/follow/state", self._on_state, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, "/odom", self._on_odom, qos_profile_sensor_data
        )
        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self._on_scan, qos_profile_sensor_data
        )
        self.target_sub = self.create_subscription(
            PoseStamped, "/k9/follow/target_pose", self._on_target, 10
        )
        self.target_velocity_sub = self.create_subscription(
            TwistStamped, "/k9/follow/target_velocity",
            self._on_target_velocity, 10
        )
        self.timer = self.create_timer(0.05, self._tick)
        self.get_logger().info(
            "follow_controller ready: /k9/follow/heel_goal -> "
            "/k9/follow/cmd_vel (via twist_mux)"
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_heel(self, msg: PoseStamped) -> None:
        stamp = _stamp_seconds(msg.header)
        if stamp <= 0.0:
            stamp = self._now_s()
        q = msg.pose.orientation
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        self.motion.set_goal(
            float(msg.pose.position.x),
            float(msg.pose.position.y),
            yaw,
            stamp,
        )

    def _on_state(self, msg: String) -> None:
        self.state = msg.data.strip().upper()

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        x = float(p.x)
        y = float(p.y)
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        if all(math.isfinite(v) for v in (x, y, yaw)):
            self.robot_pose = (x, y, yaw)
            stamp = _stamp_seconds(msg.header)
            self.robot_pose_stamp_s = (
                stamp if stamp > 0.0 else self._now_s()
            )

    def _on_scan(self, msg: LaserScan) -> None:
        self.scan = msg
        stamp = _stamp_seconds(msg.header)
        self.scan_stamp_s = stamp if stamp > 0.0 else self._now_s()

    def _on_target_velocity(self, msg: TwistStamped) -> None:
        vx = float(msg.twist.linear.x)
        vy = float(msg.twist.linear.y)
        if not (math.isfinite(vx) and math.isfinite(vy)):
            return
        stamp = _stamp_seconds(msg.header)
        if stamp <= 0.0:
            stamp = self._now_s()
        self.target_velocity_source = (
            max(-2.0, min(2.0, vx)),
            max(-2.0, min(2.0, vy)),
        )
        self.target_velocity_stamp_s = stamp

    def _on_target(self, msg: PoseStamped) -> None:
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        q = msg.pose.orientation
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return
        stamp = _stamp_seconds(msg.header)
        if stamp <= 0.0:
            stamp = self._now_s()
        use_velocity_topic = (
            self.target_velocity_source is not None
            and self.target_velocity_stamp_s is not None
            and abs(stamp - self.target_velocity_stamp_s) <= 0.30
        )
        if use_velocity_topic:
            raw_vx, raw_vy = self.target_velocity_source
            alpha = 1.0 - math.exp(-0.05 / self.target_velocity_tau_s)
            old_vx, old_vy = self.target_velocity
            self.target_velocity = (
                old_vx + alpha * (raw_vx - old_vx),
                old_vy + alpha * (raw_vy - old_vy),
            )
        else:
            previous = self._last_target_for_velocity
            if previous is not None:
                prev_x, prev_y, prev_stamp = previous
                dt = stamp - prev_stamp
                if 0.005 <= dt <= 0.5:
                    raw_vx = (x - prev_x) / dt
                    raw_vy = (y - prev_y) / dt
                    raw_vx = max(-2.0, min(2.0, raw_vx))
                    raw_vy = max(-2.0, min(2.0, raw_vy))
                    alpha = 1.0 - math.exp(-dt / self.target_velocity_tau_s)
                    old_vx, old_vy = self.target_velocity
                    self.target_velocity = (
                        old_vx + alpha * (raw_vx - old_vx),
                        old_vy + alpha * (raw_vy - old_vy),
                    )
                elif dt > 0.5:
                    self.target_velocity = (0.0, 0.0)
        self._last_target_for_velocity = (x, y, stamp)
        self.target_pose = (x, y, yaw)
        self.target_stamp_s = stamp

    def _publish_command(self, now_s: float, v: float, w: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.cmd_pub.publish(msg)
        self.last_cmd = (float(v), float(w))

    def _tick(self) -> None:
        now_s = self._now_s()
        pose_ok = (
            self.robot_pose is not None
            and self.robot_pose_stamp_s is not None
            and 0.0 <= now_s - self.robot_pose_stamp_s <= self.odom_timeout_s
        )
        person_pose = None
        person_yaw = None
        ignore_center = None
        if (
            pose_ok
            and self.target_pose is not None
            and self.target_stamp_s is not None
            and 0.0 <= now_s - self.target_stamp_s <= self.target_timeout_s
        ):
            rx, ry, ryaw = self.robot_pose
            tx, ty, tyaw = self.target_pose
            bx, by = world_to_base(tx, ty, rx, ry, ryaw)
            ignore_center = (
                bx - self.laser_x_m,
                by - self.laser_y_m,
            )
            person_pose = (tx, ty)
            person_yaw = tyaw

        if self.scan is not None and self.scan_stamp_s is not None:
            risk = self.risk.update(
                self.scan.ranges,
                float(self.scan.angle_min),
                float(self.scan.angle_increment),
                self.scan_stamp_s,
                now_s,
                ignore_center=ignore_center,
            )
        else:
            risk = self.risk.status(0.0, False)

        if risk.mode != self._last_logged_risk_mode:
            self._last_logged_risk_mode = risk.mode
            self.get_logger().info(
                f"follow risk mode {risk.mode} t={now_s:.2f}: "
                f"clearance={risk.clearance_m:.3f}m "
                f"scan_ok={risk.scan_ok}"
            )
        self.risk_pub.publish(String(data=risk.mode))
        self.speed_pub.publish(Float64(data=float(risk.speed_limit_mps)))

        if self.state in self._spin_states:
            # Brake the heel controller to zero, publish one zero command,
            # then keep quiet so the Nav2 /spin action owns the wheel command.
            if not pose_ok:
                self.motion._v_cmd = 0.0
                self.motion._w_cmd = 0.0
                if not self._quiet_for_spin:
                    self._publish_command(now_s, 0.0, 0.0)
                    self._quiet_for_spin = True
            elif not self._quiet_for_spin:
                v, w, _debug = self.motion.step(
                    now_s, *self.robot_pose, "", risk,
                    person_pose=person_pose,
                    person_yaw=person_yaw,
                    target_velocity=self.target_velocity,
                )
                if abs(v) < 0.006 and abs(w) < 0.003:
                    v = 0.0
                    w = 0.0
                    self._quiet_for_spin = True
                self._publish_command(now_s, v, w)
            self.turn_status_pub.publish(
                String(data=f"{self.state}:{self.motion.arc_status}")
            )
            return
        self._quiet_for_spin = False

        if not pose_ok:
            self.motion._v_cmd = 0.0
            self.motion._w_cmd = 0.0
            self._publish_command(now_s, 0.0, 0.0)
            return

        rx, ry, ryaw = self.robot_pose
        target_velocity = (
            self.target_velocity if person_pose is not None else (0.0, 0.0)
        )
        v, w, _debug = self.motion.step(
            now_s, rx, ry, ryaw, self.state, risk,
            person_pose=person_pose,
            person_yaw=person_yaw,
            target_velocity=target_velocity,
        )
        self.turn_status_pub.publish(
            String(data=f"{self.state}:{self.motion.arc_status}")
        )
        self._publish_command(now_s, v, w)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = FollowController()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            try:
                node._publish_command(node._now_s(), 0.0, 0.0)
            except Exception:
                pass
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

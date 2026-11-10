#!/usr/bin/env python3
"""K9 ROS 2 Logo-style commissioning utility (Jazzy).

Examples (after installing as `logo`):
  ros2 run k9_ros2_nav logo lt 0.25
  ros2 run k9_ros2_nav logo --original-speed lt 1.5708
  ros2 run k9_ros2_nav logo --original-speed fd 1.0
  ros2 run k9_ros2_nav logo rt 1.5708
  ros2 run k9_ros2_nav logo fd 0.5
  ros2 run k9_ros2_nav logo bk 0.5
  ros2 run k9_ros2_nav logo arc 1.0 -1.5708
  ros2 run k9_ros2_nav logo stop

Distances/radii: metres; angles: radians. Requires diff_drive_controller
and a fresh /diff_drive_controller/odom. Does not clear any safety latches.
"""
from __future__ import annotations

import argparse
import math
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

CMD_TOPIC = '/diff_drive_controller/cmd_vel'
ODOM_TOPIC = '/diff_drive_controller/odom'


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrapped_angle(delta):
    return math.atan2(math.sin(delta), math.cos(delta))


class Logo(Node):
    def __init__(self, cmd_topic: str, odom_topic: str):
        super().__init__('k9_logo_test')
        self.publisher = self.create_publisher(TwistStamped, cmd_topic, 10)
        self.subscription = self.create_subscription(
            Odometry, odom_topic, self._odom_callback, qos_profile_sensor_data)
        self.pose = None
        self.linear_speed = 0.0
        self.angular_speed = 0.0
        self.last_received = None
        self.cumulative_yaw = 0.0
        self.last_yaw = None
        self.cmd_topic = cmd_topic

    def _odom_callback(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if self.last_yaw is not None:
            self.cumulative_yaw += wrapped_angle(yaw - self.last_yaw)
        self.last_yaw = yaw
        self.pose = (p.x, p.y, yaw)
        self.linear_speed = msg.twist.twist.linear.x
        self.angular_speed = msg.twist.twist.angular.z
        self.last_received = time.monotonic()

    def send(self, linear=0.0, angular=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.publisher.publish(msg)

    def spin_once(self, timeout=0.05):
        rclpy.spin_once(self, timeout_sec=timeout)

    def require_fresh_odom(self):
        if self.last_received is None or time.monotonic() - self.last_received > 0.5:
            raise RuntimeError('Odometry missing or stale; issuing zero velocity')

    def stop(self, duration=1.0):
        end = time.monotonic() + duration
        while time.monotonic() < end and rclpy.ok():
            self.send(0.0, 0.0)
            self.spin_once(0.05)


def run(node, command, values, linear_speed, angular_speed, linear_decel,
        angular_decel, timeout, tolerance):
    if command == 'stop':
        node.stop()
        print('Zero velocity requested; no emergency-brake latch was set.')
        return

    deadline = time.monotonic() + 5.0
    while rclpy.ok() and node.last_received is None and time.monotonic() < deadline:
        node.spin_once()
    node.require_fresh_odom()

    # Prevent concurrent publishers from silently fighting over cmd_vel.
    others = [p for p in node.get_publishers_info_by_topic(node.cmd_topic)
              if p.node_name != node.get_name()]
    if others:
        raise RuntimeError('Other publishers are using the command topic: ' +
                           ', '.join(sorted({p.node_name for p in others})))

    if command in ('fd', 'bk'):
        distance = float(values[0])
        if distance <= 0:
            raise ValueError('Distance must be greater than zero')
        target = distance
        sign = 1 if command == 'fd' else -1
        target_linear = sign * linear_speed
        target_angular = 0.0
        measure = 'distance'
    elif command in ('lt', 'rt'):
        angle = float(values[0])
        if angle <= 0:
            raise ValueError('Angle must be greater than zero')
        target = angle
        sign = 1 if command == 'lt' else -1
        target_linear = 0.0
        target_angular = sign * angular_speed
        measure = 'angle'
    else:  # arc <radius> <signed-angle>
        radius, angle = map(float, values)
        if radius <= 0 or angle == 0:
            raise ValueError('Arc requires positive radius and nonzero signed angle')
        target = abs(angle)
        sign = 1 if angle > 0 else -1
        target_angular = sign * min(angular_speed, linear_speed / radius)
        target_linear = radius * abs(target_angular)
        measure = 'angle'

    start_xy = node.pose[:2]
    initial_yaw = node.cumulative_yaw
    started = time.monotonic()
    next_report = started
    quiet_since = None
    commanding_zero = False
    print(f'{command}: target {target:.4f} {"m" if measure == "distance" else "rad"}; '
          f'command v={target_linear:.3f} m/s, w={target_angular:.3f} rad/s', flush=True)

    while rclpy.ok():
        node.spin_once(0.04)
        node.require_fresh_odom()
        now = time.monotonic()
        if now - started > timeout:
            raise RuntimeError(f'Test timeout ({timeout:.1f} s)')

        x, y, _ = node.pose
        travelled = math.hypot(x - start_xy[0], y - start_xy[1])
        turned = (node.cumulative_yaw - initial_yaw) * sign if measure == 'angle' else 0.0
        progressed = travelled if measure == 'distance' else turned
        speed = abs(node.linear_speed) if measure == 'distance' else abs(node.angular_speed)
        decel = linear_decel if measure == 'distance' else angular_decel
        braking_allowance = speed * speed / (2.0 * decel)

        if not commanding_zero and progressed + braking_allowance >= target - tolerance:
            commanding_zero = True
            print(f'Stopping request at {progressed:.3f} '
                  f'{"m" if measure == "distance" else "rad"} '
                  f'(braking allowance {braking_allowance:.3f})', flush=True)

        if commanding_zero:
            node.send()
            # Require observed low velocities for a continuous quiet window.
            if abs(node.linear_speed) < 0.025 and abs(node.angular_speed) < 0.04:
                if quiet_since is None:
                    quiet_since = now
                if now - quiet_since > 0.35:
                    print(f'Stopped: displacement={travelled:.3f} m, '
                          f'rotation={node.cumulative_yaw - initial_yaw:.3f} rad', flush=True)
                    node.stop(0.4)
                    return
            else:
                quiet_since = None
        else:
            node.send(target_linear, target_angular)

        if now >= next_report:
            print(f'Progress {progressed:.3f}/{target:.3f} '
                  f'{"m" if measure == "distance" else "rad"}, '
                  f'v={node.linear_speed:.3f} m/s, w={node.angular_speed:.3f} rad/s',
                  flush=True)
            next_report = now + 1.0


def main():
    parser = argparse.ArgumentParser(description='K9 ROS 2 Logo movement utility')
    parser.add_argument('--original-speed', action='store_true',
                        help='Use historical maximum requested speeds (not acceleration); wheels-up commissioning first')
    parser.add_argument('--linear-speed', type=float, default=None, help='m/s (default 0.20; original-speed 1.398918)')
    parser.add_argument('--angular-speed', type=float, default=None, help='rad/s (default 0.25; original-speed 1.383697)')
    parser.add_argument('--linear-decel', type=float, default=0.55, help='Estimated m/s² for early braking')
    parser.add_argument('--angular-decel', type=float, default=0.7, help='Estimated rad/s² for early braking')
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--tolerance', type=float, default=0.01)
    parser.add_argument('--cmd-topic', default=CMD_TOPIC)
    parser.add_argument('--odom-topic', default=ODOM_TOPIC)
    sub = parser.add_subparsers(dest='command', required=True)
    for name in ('fd', 'bk', 'lt', 'rt'):
        p = sub.add_parser(name)
        p.add_argument('amount', type=float)
    p = sub.add_parser('arc')
    p.add_argument('radius', type=float)
    p.add_argument('angle', type=float)
    sub.add_parser('stop')
    args = parser.parse_args()
    # The switch only changes commanded velocity. Acceleration is enforced by
    # diff_drive_controller and the RoboClaw; this program cannot override it.
    max_linear = 1.398918
    max_angular = 1.3836973294
    args.linear_speed = (max_linear if args.original_speed else 0.20) if args.linear_speed is None else args.linear_speed
    args.angular_speed = (max_angular if args.original_speed else 0.25) if args.angular_speed is None else args.angular_speed
    if not (0 < args.linear_speed <= (max_linear if args.original_speed else 0.6)):
        parser.error('linear speed outside allowable range')
    if not (0 < args.angular_speed <= (max_angular if args.original_speed else 0.6)):
        parser.error('angular speed outside allowable range')
    if args.original_speed:
        print('ORIGINAL SPEED: high target velocities selected; controller acceleration unchanged.', flush=True)
        print('WARNING: hardware turn-speed policy can still limit rotation; test wheels-up first.', flush=True)
    if min(args.linear_decel, args.angular_decel, args.timeout) <= 0:
        parser.error('Deceleration estimates and timeout must be positive')
    values = [args.amount] if args.command in ('fd', 'bk', 'lt', 'rt') else (
        [args.radius, args.angle] if args.command == 'arc' else [])
    rclpy.init()
    node = Logo(args.cmd_topic, args.odom_topic)
    try:
        run(node, args.command, values, args.linear_speed,
            args.angular_speed, args.linear_decel, args.angular_decel,
            args.timeout, args.tolerance)
    except (KeyboardInterrupt, RuntimeError, ValueError) as exc:
        print(f'Aborted: {exc}', file=sys.stderr, flush=True)
        sys.exit_code = 1
    finally:
        try:
            node.stop(1.0)
        finally:
            node.destroy_node()
            rclpy.shutdown()
    return getattr(sys, 'exit_code', 0)

if __name__ == '__main__':
    sys.exit(main())

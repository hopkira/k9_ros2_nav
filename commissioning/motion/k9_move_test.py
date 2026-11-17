#!/usr/bin/env python3
"""K9 Logo v4: closed-loop ROS 2 Jazzy odometry-based commissioning motion.

Installed as: ros2 run k9_ros2_nav logo [options] fd|bk|lt|rt|arc|stop ...
Examples:
  ros2 run k9_ros2_nav logo lt 6.283185
  ros2 run k9_ros2_nav logo --original-speed --angular-speed 0.8 lt 6.283185
  ros2 run k9_ros2_nav logo --linear-speed 0.3 fd 0.5
  ros2 run k9_ros2_nav logo arc 0.5 1.570796
  ros2 run k9_ros2_nav logo --sim lt 1.570796  # Gazebo without K9 drive safety topics

This is a non-realtime *commissioning* goal controller, NOT a safety controller.
Wheel odometry can be wrong if wheels slip; use an independent safety E-stop.
Acceleration, velocity and timeout limits remain enforced by diff_drive_controller
and the RoboClaw; this program also limits commands and verifies goal convergence.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool

CMD_TOPIC = '/diff_drive_controller/cmd_vel'
ODOM_TOPIC = '/diff_drive_controller/odom'
MAX_LINEAR = 1.398918
MAX_ANGULAR = 1.3836973294
DRIVE_TOPICS = {
    'enabled': '/k9/drive/enabled',
    'estop': '/k9/drive/estop',
    'estop_latched': '/k9/drive/estop_latched',
    'emergency_brake_latched': '/k9/drive/emergency_brake_latched',
}


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def profile_speed(error: float, measured_speed: float, max_speed: float,
                  brake_accel: float, gain: float, min_speed: float,
                  tolerance: float, reversal_threshold: float) -> float:
    """Continuously updated signed target velocity, with an overshoot brake phase.

    sqrt(2*a*d) bounds speed by remaining distance. Final verification uses
    measured speed as well as error; the controller is not declared done merely
    because a zero command was sent.
    """
    if abs(error) <= tolerance:
        return 0.0
    direction = math.copysign(1.0, error)
    if measured_speed * direction < -reversal_threshold:
        return 0.0  # Braking before changing direction, not immediate reversal.
    remaining = max(0.0, abs(error) - tolerance)
    desired = min(max_speed,
                  math.sqrt(2.0 * brake_accel * remaining),
                  gain * abs(error))
    return direction * max(min_speed, desired)


@dataclass
class Goal:
    command: str
    primary_target: float
    measure: str
    direction: int
    radius: float = 0.0
    signed_angle: float = 0.0


class Logo(Node):
    def __init__(self, args):
        super().__init__('k9_logo_test')
        self.args = args
        self.cmd_topic = args.cmd_topic
        self.publisher = self.create_publisher(TwistStamped, args.cmd_topic, 10)
        self.create_subscription(Odometry, args.odom_topic, self._on_odom,
                                 qos_profile_sensor_data)
        self.pose: Optional[tuple[float, float, float]] = None
        self.linear_speed = 0.0
        self.angular_speed = 0.0
        self.yaw_accum = 0.0
        self.prev_yaw: Optional[float] = None
        self.odom_received: Optional[float] = None
        self.odom_count = 0
        self.safety: dict[str, tuple[bool, float]] = {}
        if not args.sim:
            for key, topic in DRIVE_TOPICS.items():
                self.create_subscription(
                    Bool, topic, lambda msg, k=key: self._on_safety(k, msg), 10)

    def _on_safety(self, key, msg):
        self.safety[key] = (bool(msg.data), time.monotonic())

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        if not all(math.isfinite(z) for z in (
                p.x, p.y, yaw, msg.twist.twist.linear.x,
                msg.twist.twist.angular.z)):
            return
        if self.prev_yaw is not None:
            self.yaw_accum += wrap(yaw - self.prev_yaw)
        self.prev_yaw = yaw
        self.pose = (p.x, p.y, yaw)
        self.linear_speed = msg.twist.twist.linear.x
        self.angular_speed = msg.twist.twist.angular.z
        self.odom_received = time.monotonic()
        self.odom_count += 1

    def send(self, linear: float = 0.0, angular: float = 0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.publisher.publish(msg)

    def tick(self, seconds=0.04):
        rclpy.spin_once(self, timeout_sec=seconds)

    def check_odom(self):
        if (self.pose is None or self.odom_received is None or
                time.monotonic() - self.odom_received > self.args.odom_timeout):
            raise RuntimeError('Missing/stale odometry: commanding stop')

    def check_safety(self):
        if self.args.sim:
            return
        now = time.monotonic()
        for key in DRIVE_TOPICS:
            if key not in self.safety or now - self.safety[key][1] > self.args.safety_timeout:
                raise RuntimeError(f'Missing/stale K9 drive safety state: {key}')
        for key in ('estop', 'estop_latched', 'emergency_brake_latched'):
            if self.safety[key][0]:
                raise RuntimeError(f'Drive interlock active: {key}')
        if not self.safety['enabled'][0]:
            raise RuntimeError('Drive not enabled; clear inhibit and rearm with zero first')

    def stop(self, seconds=0.7):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            self.send()
            self.tick(0.04)


def build_goal(args) -> Goal:
    if args.command in ('fd', 'bk'):
        if not math.isfinite(args.amount) or args.amount <= 0:
            raise ValueError('Distance must be positive and finite')
        return Goal(args.command, args.amount, 'm', 1 if args.command == 'fd' else -1)
    if args.command in ('lt', 'rt'):
        if not math.isfinite(args.amount) or args.amount <= 0:
            raise ValueError('Rotation must be positive and finite')
        return Goal(args.command, args.amount, 'rad', 1 if args.command == 'lt' else -1)
    if args.command == 'arc':
        if not (math.isfinite(args.radius) and math.isfinite(args.angle)
                and args.radius > 0 and abs(args.angle) > 0):
            raise ValueError('Arc requires positive finite radius and nonzero finite angle')
        return Goal('arc', abs(args.angle), 'rad', 1 if args.angle > 0 else -1,
                    args.radius, args.angle)
    raise ValueError(f'Unsupported command: {args.command}')


def measured_progress(node: Logo, goal: Goal, start_pose, start_yaw_accum):
    x0, y0, heading0 = start_pose
    x, y, _ = node.pose
    dx, dy = x - x0, y - y0
    signed_forward = dx * math.cos(heading0) + dy * math.sin(heading0)
    lateral = -dx * math.sin(heading0) + dy * math.cos(heading0)
    signed_turn = node.yaw_accum - start_yaw_accum
    if goal.command in ('fd', 'bk'):
        return goal.direction * signed_forward, signed_turn, signed_forward, lateral
    return goal.direction * signed_turn, signed_turn, signed_forward, lateral


def run(node: Logo, args):
    if args.command == 'stop':
        node.stop(1.0)
        print('Zero velocity requested (does not clear/set safety latch).')
        return

    goal = build_goal(args)
    # Do not steal the command topic from another controller.
    publishers = [i for i in node.get_publishers_info_by_topic(node.cmd_topic)
                  if i.node_name != node.get_name()]
    if publishers:
        names = ', '.join(sorted({p.node_name for p in publishers}))
        raise RuntimeError(f'Other cmd_vel publishers active: {names}')

    # Publish zero during the startup handshake, allowing hardware zero-rearm.
    deadline = time.monotonic() + 6.0
    while rclpy.ok() and time.monotonic() < deadline:
        node.send()
        node.tick()
        if node.pose is not None:
            try:
                node.check_odom()
                node.check_safety()
                break
            except RuntimeError:
                pass
    else:
        node.check_odom()
        node.check_safety()
        raise RuntimeError('Startup timeout')

    start_pose = node.pose
    start_yaw_accum = node.yaw_accum
    started = time.monotonic()
    last_report = 0.0
    stable_since = None
    last_progress = 0.0
    last_progress_time = started
    max_measured = 0.0
    corrections = 0
    last_direction = 0

    if goal.command == 'arc':
        nominal_v = min(args.linear_speed, args.angular_speed * goal.radius)
        nominal_w = nominal_v / goal.radius
    else:
        nominal_v = args.linear_speed if goal.measure == 'm' else 0.0
        nominal_w = args.angular_speed if goal.measure == 'rad' else 0.0
    print(f'{goal.command}: target={goal.primary_target:.4f} {goal.measure}, '
          f'v_max={nominal_v:.3f} m/s, w_max={nominal_w:.3f} rad/s; '
          f'tolerance={args.tolerance:.3f} {goal.measure}; closed-loop active', flush=True)

    while rclpy.ok():
        node.tick(1.0 / args.rate)
        node.check_odom()
        node.check_safety()
        now = time.monotonic()
        if now - started > args.timeout:
            raise RuntimeError(f'Motion timed out after {args.timeout:.1f}s')
        # Detect new competing publishers throughout the manoeuvre.
        if now - last_report > 0.9:
            others = [i for i in node.get_publishers_info_by_topic(node.cmd_topic)
                      if i.node_name != node.get_name()]
            if others:
                raise RuntimeError('Another cmd_vel publisher became active')

        progress, turn, forward, lateral = measured_progress(
            node, goal, start_pose, start_yaw_accum)
        error = goal.primary_target - progress
        measured_speed = (node.linear_speed * goal.direction if goal.measure == 'm'
                          else node.angular_speed * goal.direction)
        max_measured = max(max_measured, abs(measured_speed))
        tolerance = args.tolerance if goal.measure == 'm' else args.angular_tolerance
        low_speed = (args.settle_linear_speed if goal.measure == 'm'
                     else args.settle_angular_speed)
        heading_error = (wrap(node.pose[2] - start_pose[2])
                         if goal.command in ('fd', 'bk') else 0.0)
        heading_ok = (goal.command not in ('fd', 'bk') or
                      (abs(heading_error) <= args.heading_tolerance and
                       abs(node.angular_speed) < args.settle_angular_speed))
        settled = (abs(error) <= tolerance and abs(measured_speed) < low_speed
                   and heading_ok)
        if abs(progress) > goal.primary_target + args.max_overshoot:
            raise RuntimeError(f'Motion exceeds requested goal by more than '
                               f'{args.max_overshoot:.3f} {goal.measure}')

        if settled:
            node.send()
            if stable_since is None:
                stable_since = now
            if now - stable_since >= args.settle_time:
                # For arcs also check endpoint pose (angle alone is insufficient).
                end_error = 0.0
                if goal.command == 'arc':
                    dtheta = goal.signed_angle
                    ex = goal.radius * math.sin(abs(dtheta))
                    ey = goal.radius * (1.0 - math.cos(dtheta)) * goal.direction
                    expected_x = start_pose[0] + math.cos(start_pose[2]) * ex - math.sin(start_pose[2]) * ey
                    expected_y = start_pose[1] + math.sin(start_pose[2]) * ex + math.cos(start_pose[2]) * ey
                    end_error = math.hypot(node.pose[0] - expected_x, node.pose[1] - expected_y)
                if goal.command in ('fd', 'bk') and abs(lateral) > args.lateral_tolerance:
                    raise RuntimeError(f'Distance reached but lateral error {lateral:+.3f} m '
                                       f'exceeds {args.lateral_tolerance:.3f} m; '
                                       'not declaring goal achieved')
                if goal.command == 'arc' and end_error > args.arc_position_tolerance:
                    raise RuntimeError(f'Arc angle reached but endpoint error {end_error:.3f} m '
                                       f'exceeds {args.arc_position_tolerance:.3f} m; '
                                       'not declaring goal achieved')
                print(f'GOAL REACHED: progress={progress:.4f}/{goal.primary_target:.4f} '
                      f'{goal.measure}, error={error:+.4f} {goal.measure}, '
                      f'rotation={turn:+.4f} rad, displacement={math.hypot(node.pose[0]-start_pose[0], node.pose[1]-start_pose[1]):.3f} m, '
                      f'peak_measured_speed={max_measured:.3f} '
                      f'{"m/s" if goal.measure == "m" else "rad/s"}, '
                      f'corrections={corrections}, lateral_error={lateral:+.3f} m, '
                      f'arc_endpoint_error={end_error:.3f} m', flush=True)
                return
        else:
            stable_since = None
            if abs(error) <= tolerance:
                if goal.command in ('fd', 'bk') and not heading_ok:
                    correction = profile_speed(-heading_error, node.angular_speed,
                                               args.max_heading_correction,
                                               args.angular_decel, args.angular_gain,
                                               args.min_angular,
                                               args.heading_tolerance,
                                               args.settle_angular_speed)
                    node.send(0.0, correction)
                else:
                    node.send()
            else:
                # Signed speed and error are both measured in the requested goal direction.
                if goal.command in ('fd', 'bk'):
                    demand = profile_speed(error, measured_speed,
                                           args.linear_speed, args.linear_decel,
                                           args.linear_gain, args.min_linear,
                                           tolerance, args.settle_linear_speed)
                    requested_direction = 1 if demand > 0 else -1 if demand < 0 else 0
                    if requested_direction and last_direction and requested_direction != last_direction:
                        corrections += 1
                    if requested_direction:
                        last_direction = requested_direction
                    yaw_error = heading_error
                    # Correct heading and lateral drift; direction-aware for reversing.
                    omega = -args.heading_gain * yaw_error - goal.direction * args.lateral_gain * lateral
                    omega = max(-args.max_heading_correction,
                                min(args.max_heading_correction, omega))
                    node.send(goal.direction * demand, omega)
                else:
                    cap = args.angular_speed
                    if goal.command == 'arc':
                        cap = min(cap, args.linear_speed / goal.radius)
                    demand = profile_speed(error, measured_speed,
                                           cap, args.angular_decel,
                                           args.angular_gain, args.min_angular,
                                           tolerance, args.settle_angular_speed)
                    requested_direction = 1 if demand > 0 else -1 if demand < 0 else 0
                    if requested_direction and last_direction and requested_direction != last_direction:
                        corrections += 1
                    if requested_direction:
                        last_direction = requested_direction
                    angular = goal.direction * demand
                    linear = 0.0 if goal.command != 'arc' else goal.radius * demand
                    if goal.command == 'arc' and abs(demand) > 0:
                        # Steer back towards the intended circular path in real time.
                        # These coordinates are in the starting body frame.
                        phase = max(0.0, progress)
                        signed_phase = goal.direction * phase
                        ideal_forward = goal.radius * math.sin(phase)
                        ideal_lateral = goal.direction * goal.radius * (1.0 - math.cos(phase))
                        path_lateral_error = (
                            -(forward - ideal_forward) * math.sin(signed_phase) +
                            (lateral - ideal_lateral) * math.cos(signed_phase))
                        steering = max(-args.max_arc_correction, min(args.max_arc_correction,
                                       -args.arc_lateral_gain * path_lateral_error))
                        angular = max(-args.angular_speed,
                                      min(args.angular_speed, angular + steering))
                    node.send(linear, angular)

        if corrections > args.max_corrections:
            raise RuntimeError(f'Exceeded {args.max_corrections} direction corrections')
        if abs(progress - last_progress) > 0.003:
            last_progress, last_progress_time = progress, now
        elif (now - last_progress_time > args.stall_timeout and
              abs(error) > tolerance and abs(measured_speed) < low_speed):
            raise RuntimeError(f'No motion progress for {args.stall_timeout:.1f}s')

        if now - last_report >= 1.0:
            print(f'Progress {progress:.3f}/{goal.primary_target:.3f} {goal.measure}, '
                  f'error={error:+.3f}, v={node.linear_speed:+.3f} m/s, '
                  f'w={node.angular_speed:+.3f} rad/s', flush=True)
            last_report = now

    raise RuntimeError('ROS 2 shutdown during manoeuvre')


def parse_args(argv=None):
    p = argparse.ArgumentParser(description='K9 closed-loop Logo motion commissioning utility')
    p.add_argument('--original-speed', action='store_true',
                   help='Lift CLI velocity guard to configured controller maxima; does not change acceleration')
    p.add_argument('--linear-speed', type=float, default=None, help='Maximum linear target m/s')
    p.add_argument('--angular-speed', type=float, default=None, help='Maximum angular target rad/s')
    p.add_argument('--linear-decel', type=float, default=0.8,
                   help='Conservative assumed linear braking deceleration m/s^2')
    p.add_argument('--angular-decel', type=float, default=1.2,
                   help='Conservative assumed angular braking deceleration rad/s^2')
    p.add_argument('--linear-gain', type=float, default=1.5)
    p.add_argument('--angular-gain', type=float, default=2.0)
    p.add_argument('--min-linear', type=float, default=0.04, help='Min correction m/s')
    p.add_argument('--min-angular', type=float, default=0.08, help='Min correction rad/s')
    p.add_argument('--heading-gain', type=float, default=1.5)
    p.add_argument('--lateral-gain', type=float, default=1.0)
    p.add_argument('--max-heading-correction', type=float, default=0.2)
    p.add_argument('--arc-lateral-gain', type=float, default=1.0)
    p.add_argument('--max-arc-correction', type=float, default=0.15)
    p.add_argument('--rate', type=float, default=25.0, help='Control-loop rate Hz')
    p.add_argument('--timeout', type=float, default=60.0)
    p.add_argument('--odom-timeout', type=float, default=0.5)
    p.add_argument('--safety-timeout', type=float, default=1.5)
    p.add_argument('--stall-timeout', type=float, default=4.0)
    p.add_argument('--tolerance', type=float, default=0.01, help='Linear tolerance metres')
    p.add_argument('--angular-tolerance', type=float, default=0.02, help='Angular tolerance radians')
    p.add_argument('--arc-position-tolerance', type=float, default=0.05, help='Arc final position tolerance metres')
    p.add_argument('--heading-tolerance', type=float, default=0.04, help='Straight move final heading tolerance radians')
    p.add_argument('--lateral-tolerance', type=float, default=0.05, help='Straight move final cross-track tolerance metres')
    p.add_argument('--max-overshoot', type=float, default=0.35, help='Software overshoot guard (m or rad)')
    p.add_argument('--max-corrections', type=int, default=4)
    p.add_argument('--settle-time', type=float, default=0.35)
    p.add_argument('--settle-linear-speed', type=float, default=0.025)
    p.add_argument('--settle-angular-speed', type=float, default=0.04)
    p.add_argument('--cmd-topic', default=CMD_TOPIC)
    p.add_argument('--odom-topic', default=ODOM_TOPIC)
    p.add_argument('--sim', action='store_true',
                   help='Simulation only: disable K9-specific drive safety topic validation')
    sub = p.add_subparsers(dest='command', required=True)
    for name in ('fd', 'bk', 'lt', 'rt'):
        sub.add_parser(name).add_argument('amount', type=float)
    arc = sub.add_parser('arc')
    arc.add_argument('radius', type=float)
    arc.add_argument('angle', type=float)
    sub.add_parser('stop')
    a = p.parse_args(argv)
    a.linear_speed = (MAX_LINEAR if a.original_speed else 0.20) if a.linear_speed is None else a.linear_speed
    a.angular_speed = (MAX_ANGULAR if a.original_speed else 0.25) if a.angular_speed is None else a.angular_speed
    linear_limit = MAX_LINEAR if a.original_speed else 0.6
    angular_limit = MAX_ANGULAR if a.original_speed else 0.6
    if not (math.isfinite(a.linear_speed) and 0 < a.linear_speed <= linear_limit):
        p.error(f'linear speed must be between 0 and {linear_limit:.4f} m/s')
    if not (math.isfinite(a.angular_speed) and 0 < a.angular_speed <= angular_limit):
        p.error(f'angular speed must be between 0 and {angular_limit:.4f} rad/s')
    for key in ('linear_decel', 'angular_decel', 'linear_gain', 'angular_gain',
                'min_linear', 'min_angular', 'heading_gain', 'lateral_gain',
                'max_heading_correction', 'arc_lateral_gain',
                'max_arc_correction', 'rate', 'timeout', 'odom_timeout',
                'safety_timeout', 'stall_timeout', 'tolerance', 'angular_tolerance',
                'arc_position_tolerance', 'heading_tolerance',
                'lateral_tolerance', 'max_overshoot',
                'settle_time', 'settle_linear_speed',
                'settle_angular_speed'):
        v = getattr(a, key)
        if not math.isfinite(v) or v <= 0:
            p.error(f'--{key.replace("_", "-")} must be positive and finite')
    if a.max_corrections < 0:
        p.error('--max-corrections cannot be negative')
    if a.min_linear > a.linear_speed or a.min_angular > a.angular_speed:
        p.error('Minimum correction velocity cannot exceed requested maximum')
    if a.command != 'stop':
        try:
            build_goal(a)
        except ValueError as exc:
            p.error(str(exc))
    return a


def main(argv=None):
    args = parse_args(argv)
    if args.original_speed:
        print('ORIGINAL SPEED: high velocity ceiling selected; controller acceleration unchanged.', flush=True)
    if args.sim:
        print('SIMULATION: K9 hardware safety topics bypassed. Do not use --sim on the real robot.', flush=True)
    rclpy.init()
    node = None
    try:
        node = Logo(args)
        run(node, args)
        return 0
    except (KeyboardInterrupt, RuntimeError, ValueError) as exc:
        print(f'ABORT: {exc}', file=sys.stderr, flush=True)
        return 1
    finally:
        if node is not None:
            try:
                if rclpy.ok():
                    node.stop(1.0)
            except Exception as exc:
                print(f'Warning: unable to publish final stop: {exc}', file=sys.stderr)
            finally:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())

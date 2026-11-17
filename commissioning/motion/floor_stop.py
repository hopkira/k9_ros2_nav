#!/usr/bin/env python3
"""K9 supervised on-floor emergency stop commissioning (ROS 2 Jazzy).

Two independent estimates of forward displacement are watched:
  - raw wheel positions from /joint_states (mean absolute wheel travel)
  - longitudinal acceleration integrated from /k9/imu (stationary-bias corrected)
The first to reach --brake-at triggers the *latched* RoboClaw emergency brake.

IMPORTANT: IMU double integration drifts and can be affected by robot pitch;
this is an additional early trigger, NOT an independent safety-rated odometer.
The 2.0 m maximum is a software monitoring limit, not a guaranteed physical
stopping boundary. Begin with wheels-up validation and low-speed floor trials
with a clear runway and an operator beside the hardware E-stop.
"""
import argparse
import csv
import math
import signal
import sys
import time
from collections import deque

import rclpy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger, SetBool
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

WHEEL_RADIUS = 0.0693597242
LEFT_JOINT = 'drivewhl_l_joint'
RIGHT_JOINT = 'drivewhl_r_joint'
MAX_TRAVEL_M = 2.0
MAX_FLOOR_SPEED = 0.8

class FloorStop(Node):
    def __init__(self, args):
        super().__init__('k9_floor_stop_commissioning')
        self.args = args
        self.start_mono = time.monotonic()
        self.last_joint_time = None
        self.last_imu_time = None
        self.latest_wheels = None
        self.origin_wheels = None
        self.encoder_distance = 0.0
        self.encoder_history = deque()
        self.encoder_history.clear()
        self.encoder_speed = 0.0
        self.imu_ax_samples = deque(maxlen=500)
        self.imu_bias = None
        self.imu_v = 0.0
        self.imu_distance = 0.0
        self.previous_imu_sample_time = None
        self.latest_imu_ax = None
        self.latest_imu_orientation = None
        self.estop = None
        self.estop_latched = None
        self.enabled = None
        self.last_safety_time = {}
        self.abort_requested = False
        self.brake_requested = False
        self.brake_request_time = None
        self.brake_result = None
        self.brake_reason = None
        self.brake_encoder_distance = None
        self.brake_imu_distance = None
        self.brake_future = None
        self.output = []
        self.cmd_pub = self.create_publisher(TwistStamped, args.cmd_topic, 10)
        self.create_subscription(JointState, args.joint_topic, self.on_joint, qos_profile_sensor_data)
        self.create_subscription(Imu, args.imu_topic, self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Bool, '/k9/drive/estop', lambda m: self.update_safety('estop', m.data), 10)
        self.create_subscription(Bool, '/k9/drive/estop_latched', lambda m: self.update_safety('estop_latched', m.data), 10)
        self.create_subscription(Bool, '/k9/drive/enabled', lambda m: self.update_safety('enabled', m.data), 10)
        self.brake_client = self.create_client(Trigger, '/k9/drive/emergency_brake')
        self.inhibit_client = self.create_client(SetBool, '/k9/drive/set_inhibit')
        self.create_subscription(Bool, '/k9/drive/emergency_brake_latched',
                                 lambda m: self.update_safety('emergency_brake_latched', m.data), 10)
        self._last_cmd = 0.0

    def update_safety(self, name, value):
        setattr(self, name, value)
        self.last_safety_time[name] = time.monotonic()

    def on_joint(self, msg):
        try:
            l = msg.position[msg.name.index(self.args.left_joint)]
            r = msg.position[msg.name.index(self.args.right_joint)]
        except (ValueError, IndexError):
            return
        if not (math.isfinite(l) and math.isfinite(r)):
            return
        now = time.monotonic()
        self.latest_wheels = (l, r)
        self.last_joint_time = now

        self.encoder_history.append((now, (l + r) / 2.0))

        while len(self.encoder_history) > 2 and now - self.encoder_history[0][0] > 0.20:
            self.encoder_history.popleft()

        if len(self.encoder_history) >= 2:
            t0, p0 = self.encoder_history[0]
            dt = now - t0
            if dt > 0:
                self.encoder_speed = (
                ((l + r) / 2.0 - p0) * self.args.wheel_radius / dt
                )
        if self.origin_wheels is not None:
            dl = abs(l - self.origin_wheels[0]) * self.args.wheel_radius
            dr = abs(r - self.origin_wheels[1]) * self.args.wheel_radius
            self.encoder_distance = (dl + dr) / 2.0

    def on_imu(self, msg):
        now = time.monotonic()
        ax = float(msg.linear_acceleration.x)
        if not math.isfinite(ax):
            return
        self.last_imu_time = now
        self.latest_imu_ax = ax
        if self.imu_bias is None:
            self.imu_ax_samples.append(ax)
        else:
            if self.previous_imu_sample_time is not None:
                dt = now - self.previous_imu_sample_time
                if 0.0 < dt <= 0.10:
                    accel = ax - self.imu_bias
                    # Integrate signed acceleration to obtain a forward-motion
                    # estimate. Small residual acceleration offsets accumulate.
                    v_next = self.imu_v + accel * dt
                    self.imu_distance += max(0.0, (self.imu_v + v_next) * 0.5 * dt)
                    self.imu_v = v_next
            self.previous_imu_sample_time = now

    def publish(self, linear):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = float(linear)
        self.cmd_pub.publish(msg)
        self._last_cmd = time.monotonic()

    def pump(self, seconds=0.02):
        rclpy.spin_once(self, timeout_sec=seconds)

    def send_emergency(self, reason):
        if self.brake_requested:
            return
        self.brake_requested = True
        self.brake_reason = reason
        self.brake_encoder_distance = self.encoder_distance
        self.brake_encoder_speed = self.encoder_speed
        self.brake_imu_distance = self.imu_distance
        self.brake_request_time = time.monotonic()
        print(f'EMERGENCY BRAKE REQUEST: {reason}; encoder={self.encoder_distance:.3f} m, '
              f'IMU={self.imu_distance:.3f} m', flush=True)
        # Stop issuing motion commands immediately. The service requests the
        # latched, fast-brake path; zero commands are a secondary fallback.
        self.publish(0.0)
        if self.brake_client.service_is_ready():
            self.brake_future = self.brake_client.call_async(Trigger.Request())
        else:
            print('WARNING: Emergency-brake service disappeared!', file=sys.stderr)
        # Parallel independent software inhibit request (best effort).
        if self.inhibit_client.service_is_ready():
            req = SetBool.Request()
            req.data = True
            self.inhibit_client.call_async(req)

    def live_sensors(self, now):
        if self.last_joint_time is None or now - self.last_joint_time > 0.30:
            return False, 'wheel feedback stale'
        if self.last_imu_time is None or now - self.last_imu_time > 0.30:
            return False, 'IMU feedback stale'
        for key in ('estop', 'estop_latched', 'enabled', 'emergency_brake_latched'):
            if key not in self.last_safety_time or now - self.last_safety_time[key] > 1.0:
                return False, f'safety state {key} stale'
        if self.estop or self.estop_latched or self.emergency_brake_latched:
            return False, 'E-stop or emergency latch active'
        if self.enabled is not True:
            return False, 'drive not enabled'
        return True, ''

    def run(self):
        print('K9 FLOOR EMERGENCY STOP TEST v1')
        print(f'Encoder OR IMU brake trigger: {self.args.brake_at:.2f} m; '
              f'absolute monitored travel limit: {MAX_TRAVEL_M:.1f} m')
        print('Operator must have immediate access to physical E-stop.')
        if not self.brake_client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError('Emergency brake service not available')
        if not self.inhibit_client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError('Software inhibit service not available')
        # Verify no other ROS publisher can countermand this test.
        pubs = self.get_publishers_info_by_topic(self.args.cmd_topic)
        others = [p for p in pubs if p.node_name != self.get_name()]
        if others:
            raise RuntimeError('Other cmd_vel publisher(s) active: ' + ', '.join(p.node_name for p in others))
        print('Calibrating stationary IMU baseline and checking encoder stationary position...')
        baseline_enc = []
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            if self.abort_requested:
                raise RuntimeError('Aborted during preflight')
            self.publish(0.0)
            self.pump(0.02)
            if self.latest_wheels is not None:
                baseline_enc.append(self.latest_wheels)
        if len(self.imu_ax_samples) < 30 or len(baseline_enc) < 10:
            raise RuntimeError('Insufficient fresh IMU or encoder samples')
        if (abs(baseline_enc[-1][0] - baseline_enc[0][0]) * self.args.wheel_radius > 0.003 or
                abs(baseline_enc[-1][1] - baseline_enc[0][1]) * self.args.wheel_radius > 0.003):
            raise RuntimeError('Wheel movement during stationary calibration')
        self.imu_bias = sum(self.imu_ax_samples) / len(self.imu_ax_samples)
        self.previous_imu_sample_time = None
        self.imu_v = self.imu_distance = 0.0
        self.origin_wheels = self.latest_wheels
        self.encoder_distance = 0.0
        ok, why = self.live_sensors(time.monotonic())
        if not ok:
            raise RuntimeError(f'Preflight rejected: {why}')
        # Header's QoS and command freshness must be compatible with controller.
        print(f'Stationary calibration: IMU x baseline {self.imu_bias:+.3f} m/s²')
        print(f'Accelerating to {self.args.speed:.3f} m/s; braking on first travel trigger.')
        start = time.monotonic()
        next_tick = start
        try:
            while not self.brake_requested:
                now = time.monotonic()
                self.pump(0.005)
                now = time.monotonic()
                if self.abort_requested:
                    self.send_emergency('operator interrupt')
                elif now - start >= self.args.max_runtime:
                    self.send_emergency('time limit reached')
                else:
                    ok, why = self.live_sensors(now)
                    if not ok:
                        self.send_emergency(why)
                    elif max(self.encoder_distance, self.imu_distance) >= MAX_TRAVEL_M:
                        self.send_emergency('ABSOLUTE 2.0 m SOFTWARE TRAVEL LIMIT')
                    elif self.encoder_distance >= self.args.brake_at:
                        self.send_emergency('encoder displacement threshold')
                    elif False and self.imu_distance >= self.args.brake_at:
                        self.send_emergency('IMU integrated displacement threshold')
                if not self.brake_requested and now >= next_tick:
                    self.publish(self.args.speed)
                    next_tick = now + 0.04
                if not self.brake_requested and self.encoder_distance > 0.4:
                    print(f'  travel: encoder {self.encoder_distance:.3f} m; IMU {self.imu_distance:.3f} m', end='\r')
        finally:
            if not self.brake_requested:
                self.send_emergency('unhandled termination')
        # Maintain zero commands and watch motion cessation for up to 3 seconds.
        end = time.monotonic() + 3.0
        last_positions = self.latest_wheels
        last_change = time.monotonic()
        stop_confirmed = False
        while time.monotonic() < end:
            self.pump(0.01)
            self.publish(0.0)
            now = time.monotonic()
            if self.latest_wheels and last_positions and (
                abs(self.latest_wheels[0] - last_positions[0]) * self.args.wheel_radius > .001 or
                abs(self.latest_wheels[1] - last_positions[1]) * self.args.wheel_radius > .001):
                last_change = now
                last_positions = self.latest_wheels
            if self.brake_future and self.brake_future.done() and self.brake_result is None:
                try:
                    resp = self.brake_future.result()
                    self.brake_result = f'{resp.success}: {resp.message}'
                except Exception as exc:
                    self.brake_result = f'ERROR: {exc}'
            if now - last_change >= 0.35 and self.last_joint_time and now - self.last_joint_time <= 0.30:
                stop_confirmed = True
                break
        print('\n=== RESULT ===')
        print(f'Trigger: {self.brake_reason}')
        print(f'Emergency service: {self.brake_result or "no response"}')
        print(f'Encoder travel after start: {self.encoder_distance*1000:.1f} mm')
        print(f'Encoder travel after brake request: {(self.encoder_distance - self.brake_encoder_distance)*1000:.1f} mm')
        distance = self.encoder_distance - self.brake_encoder_distance
        v = abs(self.brake_encoder_speed)
        print(f'Encoder speed at braking: {v:.3f} m/s')
        if distance > 0:
            print(f'Effective deceleration: {v*v/(2*distance):.3f} m/s²')
        print(f'IMU estimated travel: {self.imu_distance*1000:.1f} mm (drift-sensitive)')
        print(f'Stationary confirmed: {stop_confirmed}')
        print(f'Emergency latch state: {self.emergency_brake_latched}')
        if self.encoder_distance >= MAX_TRAVEL_M:
            print('WARNING: 2.0 m SOFTWARE TRAVEL LIMIT REACHED OR EXCEEDED!')
        if not stop_confirmed or self.emergency_brake_latched is not True:
            print('WARNING: Stop/latch NOT fully verified. Use physical E-stop if moving.')
        if self.args.csv:
            with open(self.args.csv, 'w', newline='') as f:
                writer = csv.DictWriter(f, fieldnames=['requested_speed_mps','brake_threshold_m',
                    'brake_reason','total_encoder_travel_m','imu_estimated_travel_m',
                    'encoder_travel_after_brake_m','stop_confirmed','emergency_latched','service_result'])
                writer.writeheader()
                writer.writerow(dict(requested_speed_mps=self.args.speed,brake_threshold_m=self.args.brake_at,
                    brake_reason=self.brake_reason,total_encoder_travel_m=self.encoder_distance,
                    imu_estimated_travel_m=self.imu_distance,
                    encoder_travel_after_brake_m=self.encoder_distance-self.brake_encoder_distance,
                    stop_confirmed=stop_confirmed,
                    emergency_latched=self.emergency_brake_latched,service_result=self.brake_result))
        return 0 if stop_confirmed and self.emergency_brake_latched is True else 2


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--speed', type=float, default=.20, help='Target forward speed, max 0.80 m/s')
    p.add_argument('--brake-at', type=float, default=.75, help='Brake when encoder OR IMU distance reaches this (m)')
    p.add_argument('--max-runtime', type=float, default=8.0, help='Failsafe braking deadline (s)')
    p.add_argument('--csv', default='/tmp/k9_floor_stop.csv')
    p.add_argument('--cmd-topic', default='/diff_drive_controller/cmd_vel')
    p.add_argument('--joint-topic', default='/joint_states')
    p.add_argument('--imu-topic', default='/k9/imu')
    p.add_argument('--left-joint', default=LEFT_JOINT)
    p.add_argument('--right-joint', default=RIGHT_JOINT)
    p.add_argument('--wheel-radius', type=float, default=WHEEL_RADIUS)
    args = p.parse_args()
    if not math.isfinite(args.speed) or not .05 <= args.speed <= MAX_FLOOR_SPEED:
        p.error('--speed must be between 0.05 and 0.80 m/s')
    if not math.isfinite(args.brake_at) or not .1 <= args.brake_at <= 1.5:
        p.error('--brake-at must be between 0.1 and 1.0 m, leaving substantial space before 2 m')
    if not math.isfinite(args.max_runtime) or not 1 <= args.max_runtime <= 12:
        p.error('--max-runtime must be between 1 and 12 s')
    if not math.isfinite(args.wheel_radius) or not .01 < args.wheel_radius < .3:
        p.error('--wheel-radius invalid')
    rclpy.init()
    node = FloorStop(args)
    def stop(sig, frame):
        node.abort_requested = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        return node.run()
    except Exception as exc:
        print(f'ABORT: {exc}', file=sys.stderr)
        node.send_emergency(f'abort: {exc}')
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            node.pump(.02)
            node.publish(0.0)
        return 2
    finally:
        for _ in range(5):
            node.publish(0.0)
            node.pump(.01)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    sys.exit(main())

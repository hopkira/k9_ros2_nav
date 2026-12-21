#!/usr/bin/env python3
"""Final velocity interlock; directional cliff protection and latched braking."""
from functools import partial
import time
import math

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import Bool, UInt8MultiArray
from std_srvs.srv import Trigger


CLIFF_STATES = '/k9/cliff/states'
# Rows follow CliffDetector.SENSOR_NAMES. Positive angular.z is a left spin.
BLOCKED_DIRECTIONS = (
    {'forward', 'left'},                    # front left
    {'forward', 'left', 'right'},           # front centre
    {'forward', 'right'},                   # front right
    {'reverse', 'right'},                   # rear left
    {'reverse', 'left', 'right'},           # rear centre
    {'reverse', 'left'},                    # rear right
)
ALL = {'forward', 'reverse', 'left', 'right'}


def permitted(twist, blocked):
    x, yaw = twist.linear.x, twist.angular.z
    return not ((x > 0 and 'forward' in blocked) or (x < 0 and 'reverse' in blocked)
                or (yaw > 0 and 'left' in blocked) or (yaw < 0 and 'right' in blocked))


class DriveSafetyGate(Node):
    def __init__(self):
        super().__init__('drive_safety_gate')
        topics = self.declare_parameter(
            'stop_topics', [CLIFF_STATES]).value
        if CLIFF_STATES not in topics or len(set(topics)) != len(topics):
            raise ValueError('stop_topics must include the cliff state vector and list distinct protective inputs')
        self.timeout = 0.65
        self.startup_timeout = float(
            self.declare_parameter('startup_timeout_s', 2.0).value
        )
        if (
            not math.isfinite(self.startup_timeout)
            or self.startup_timeout <= 0.0
        ):
            raise ValueError('startup_timeout_s must be finite and positive')
        self.started = time.monotonic()
        self.last_seen = {topic: None for topic in topics}
        self.asserted = set()
        self.directions = set()
        self.forwarded = None
        self.limited = None
        self.reason = ''
        self.brake_request = None
        self.last_request = float('-inf')
        self.acknowledged = False
        self.output = self.create_publisher(TwistStamped, '/diff_drive_controller/cmd_vel', 1)
        self.brake = self.create_client(Trigger, '/k9/drive/emergency_brake')
        self.create_subscription(Bool, '/k9/drive/emergency_brake_latched', self.drive_status, 1)
        for topic in topics:
            if topic == CLIFF_STATES:
                self.create_subscription(UInt8MultiArray, topic, self.cliffs, 1)
            else:
                self.create_subscription(Bool, topic, partial(self.observe, topic), 1)
        self.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel_out', self.feedback, 1)
        self.create_subscription(TwistStamped, '/k9/collision/cmd_vel', self.command, 1)
        self.create_service(Trigger, '/k9/safety_gate/reset', self.reset)
        self.create_timer(0.025, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def check_timeouts(self, now):
        for topic, last in self.last_seen.items():
            if last is None:
                if now - self.started > self.startup_timeout:
                    self.trip('Missing ' + topic)
            elif now - last > self.timeout:
                self.trip('Stale ' + topic)

    def heartbeat(self, topic):
        now = time.monotonic()
        self.check_timeouts(now)
        self.last_seen[topic] = now

    def cliffs(self, msg):
        self.heartbeat(CLIFF_STATES)
        if len(msg.data) != 6 or any(code > 3 for code in msg.data):
            self.directions = ALL.copy()
            self.trip('Invalid cliff state vector')
            return
        self.directions = set()
        for code, directions in zip(msg.data, BLOCKED_DIRECTIONS):
            if code in (2, 3):  # CLIFF or UNKNOWN
                self.directions.update(directions)
        if self.full_stop():
            self.trip('All directions blocked by protective inputs')
        elif self.moving_toward_hazard(time.monotonic()):
            self.trip('Cliff in the active direction of travel')

    def observe(self, topic, msg):
        self.heartbeat(topic)
        if msg.data:
            self.asserted.add(topic)
            self.trip('Protective stop: ' + topic)
        else:
            self.asserted.discard(topic)

    def full_stop(self):
        return bool(self.asserted) or self.directions == ALL

    def moving_toward_hazard(self, now):
        return any(sample and now - sample[0] < 0.3 and not permitted(sample[1], self.directions)
                   for sample in (self.forwarded, self.limited))

    def feedback(self, msg):
        now = time.monotonic()
        self.limited = (now, msg.twist)
        if not permitted(msg.twist, self.directions):
            self.trip('Drive controller still commanding motion toward a cliff')

    def zero(self):
        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        self.output.publish(msg)

    def trip(self, reason):
        if not self.reason:
            self.reason = reason
            self.zero()
            self.get_logger().error(reason + '; drive safety gate latched')
            self.request_brake()

    def drive_status(self, msg):
        if self.reason and not msg.data:
            self.acknowledged = False

    def request_brake(self):
        now = time.monotonic()
        if self.brake_request is not None:
            if self.brake_request.done():
                try:
                    self.acknowledged = self.brake_request.result().success
                except Exception as error:
                    self.get_logger().error(f'Emergency brake request failed: {error}')
            elif now - self.last_request < 1.0:
                return
            else:
                self.brake.remove_pending_request(self.brake_request)
            self.brake_request = None
        if self.acknowledged or now - self.last_request < 1.0 or not self.brake.service_is_ready():
            return
        self.last_request = now
        self.brake_request = self.brake.call_async(Trigger.Request())

    def blocked(self):
        self.check_timeouts(time.monotonic())
        return bool(self.reason) or None in self.last_seen.values()

    def command(self, msg):
        if self.blocked():
            return
        v = msg.twist
        components = (v.linear.x, v.linear.y, v.linear.z, v.angular.x, v.angular.y, v.angular.z)
        if (not all(math.isfinite(x) for x in components)
                or any((v.linear.y, v.linear.z, v.angular.x, v.angular.y))
                or not permitted(v, self.directions)):
            self.zero()
            return
        self.forwarded = (time.monotonic(), v)
        self.output.publish(msg)

    def tick(self):
        if self.blocked():
            self.zero()
        if self.reason:
            self.request_brake()

    def reset(self, _, response):
        now = time.monotonic()
        self.check_timeouts(now)
        fresh = all(last is not None and now - last <= self.timeout
                    for last in self.last_seen.values())
        if self.full_stop() or not fresh:
            response.message = 'Fresh protective inputs and at least one clear direction are required'
        elif not self.reason:
            response.message = 'Gate already clear'
            response.success = True
        elif not self.acknowledged:
            response.message = 'Waiting for the drive to acknowledge the emergency brake'
        else:
            self.zero()
            self.reason = ''
            self.acknowledged = False
            response.success = True
            response.message = 'Gate reset; RoboClaw brake and inhibit require separate operator release'
        return response


def main():
    rclpy.init()
    node = DriveSafetyGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

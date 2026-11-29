#!/usr/bin/env python3
"""Keep ownership with the Watch until the operator explicitly hands it back."""
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


class WatchHandover(Node):
    def __init__(self):
        super().__init__('watch_handover')
        self.manual = True
        self.stopped = True
        self.last_status = float('-inf')
        self.output = self.create_publisher(TwistStamped, '/k9/mux/watch', 1)
        self.owner = self.create_publisher(Bool, '/k9/mux/watch_control', 1)
        self.stop = self.create_publisher(Bool, '/k9/mux/stop', 1)
        self.create_subscription(Bool, '/bangle_teleop/stop', self.status, 1)
        self.create_subscription(TwistStamped, '/k9/teleop/cmd_vel', self.command, 1)
        self.create_service(SetBool, '/k9/mux/watch_mode', self.select)
        self.create_timer(0.05, self.update, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def blocked(self):
        return self.manual and (self.stopped or time.monotonic() - self.last_status > 0.2)

    def update(self):
        self.owner.publish(Bool(data=self.manual))
        self.stop.publish(Bool(data=self.blocked()))

    def status(self, msg):
        self.stopped = msg.data
        self.last_status = time.monotonic()
        self.update()

    def command(self, msg):
        stamp = msg.header.stamp
        age = self.get_clock().now().nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)
        if self.manual and not self.blocked() and 0 <= age < 250_000_000:
            self.output.publish(msg)

    def select(self, request, response):
        self.manual = request.data
        self.update()
        response.success = True
        response.message = 'Watch control' if self.manual else 'Logo and navigation enabled'
        return response


def main():
    rclpy.init()
    node = WatchHandover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Mask close LD06 self-returns and the measured forward blind sector.

The production K9 LD06 is mounted behind the head/back panel.  Survey_006
measured the real self-return/occlusion wedge in ``base_laser`` from about
-58.7 deg to +47.6 deg around forward +x (106.3 deg wide).  Returns in that
sector are replaced by NaN even if a raw value is above the cutoff, because
the robot cannot see through its own body; the raw scan topic is preserved.
"""
import copy
import math

DEFAULT_FORWARD_OCCLUSION_START_DEG = -58.7
DEFAULT_FORWARD_OCCLUSION_END_DEG = 47.6


def angle_in_sector(angle_rad, start_deg, end_deg):
    """Return True if angle_rad lies in the CCW sector start -> end."""
    two_pi = 2.0 * math.pi
    start = math.radians(float(start_deg)) % two_pi
    end = math.radians(float(end_deg)) % two_pi
    width = (end - start) % two_pi
    if width <= 0.0:
        return False
    offset = (float(angle_rad) - start) % two_pi
    return offset <= width


def filter_scan(
    scan,
    minimum_range,
    *,
    forward_occlusion_start_deg=DEFAULT_FORWARD_OCCLUSION_START_DEG,
    forward_occlusion_end_deg=DEFAULT_FORWARD_OCCLUSION_END_DEG,
):
    result = copy.deepcopy(scan)
    cutoff = max(minimum_range, scan.range_min)
    result.range_min = cutoff
    use_occlusion = (
        forward_occlusion_start_deg is not None
        and forward_occlusion_end_deg is not None
    )
    angle_min = float(getattr(scan, 'angle_min', 0.0))
    angle_increment = float(getattr(scan, 'angle_increment', 0.0))
    occluded = []
    for i, raw in enumerate(scan.ranges):
        mask = False
        if use_occlusion:
            angle = angle_min + i * angle_increment
            mask = angle_in_sector(
                angle,
                forward_occlusion_start_deg,
                forward_occlusion_end_deg,
            )
        if mask or raw < cutoff:
            occluded.append(math.nan)
        else:
            occluded.append(raw)
    result.ranges = occluded
    return result


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = Node('ld06_range_filter')
    cutoff = float(node.declare_parameter('minimum_range', 0.20).value)
    if not math.isfinite(cutoff) or cutoff <= 0:
        raise ValueError('minimum_range must be finite and positive')
    occlusion_enabled = bool(
        node.declare_parameter('forward_occlusion_enabled', True).value
    )
    start_deg = float(
        node.declare_parameter(
            'forward_occlusion_start_deg',
            DEFAULT_FORWARD_OCCLUSION_START_DEG,
        ).value
    )
    end_deg = float(
        node.declare_parameter(
            'forward_occlusion_end_deg',
            DEFAULT_FORWARD_OCCLUSION_END_DEG,
        ).value
    )
    if occlusion_enabled:
        if not (math.isfinite(start_deg) and math.isfinite(end_deg)):
            raise ValueError('forward occlusion angles must be finite')
        span = (math.radians(end_deg) - math.radians(start_deg)) % (
            2.0 * math.pi
        )
        if span <= 1e-6 or span >= 2.0 * math.pi - 1e-6:
            raise ValueError(
                'forward_occlusion_start_deg/end_deg must define a wedge'
            )
    publisher = node.create_publisher(
        LaserScan, '/scan', qos_profile_sensor_data
    )
    if occlusion_enabled:
        def callback(msg):
            publisher.publish(filter_scan(
                msg,
                cutoff,
                forward_occlusion_start_deg=start_deg,
                forward_occlusion_end_deg=end_deg,
            ))
    else:
        def callback(msg):
            publisher.publish(filter_scan(
                msg,
                cutoff,
                forward_occlusion_start_deg=None,
                forward_occlusion_end_deg=None,
            ))
    subscription = node.create_subscription(
        LaserScan, '/scan_raw', callback, qos_profile_sensor_data
    )
    node.get_logger().info(
        f'/scan_raw -> /scan: returns below {cutoff:.3f} m become NaN; '
        + (
            f'forward occlusion {start_deg:.1f}..{end_deg:.1f} deg masked'
            if occlusion_enabled else 'forward occlusion mask disabled'
        )
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        del subscription
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

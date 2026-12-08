#!/usr/bin/env python3
"""Conservative, optical-frame floor rejection for stationary-mount commissioning."""
import json
import math
import time
import numpy as np


def fit_floor(points, seed=42, min_support=.40):
    """Return (downward normal, camera height, support), or None on weak evidence."""
    candidates = points[(points[:, 1] > .06) & (points[:, 2] > .35)
                        & (points[:, 2] < 2.5) & (np.abs(points[:, 0]) < 1.2)]
    if len(candidates) < 250:
        return None
    rng = np.random.default_rng(seed)
    if len(candidates) > 1800:
        candidates = candidates[rng.choice(len(candidates), 1800, replace=False)]
    best = None
    for _ in range(500):
        a, b, c = candidates[rng.choice(len(candidates), 3, replace=False)]
        normal = np.cross(b-a, c-a)
        length = np.linalg.norm(normal)
        if length < 1e-8:
            continue
        normal /= length
        if normal[1] < 0:
            normal = -normal
        distance = float(normal @ a)
        if normal[1] < math.cos(math.radians(15)) or not .18 <= distance <= .34:
            continue
        mask = np.abs(candidates @ normal-distance) < .015
        count = int(mask.sum())
        if best is None or count > best[0]:
            best = count, mask
    if best is None or best[0] < max(250, min_support*len(candidates)):
        return None
    floor = candidates[best[1]]
    if np.ptp(floor[:, 0]) < .30 or np.ptp(floor[:, 2]) < .35:
        return None
    centre = floor.mean(axis=0)
    _, _, vectors = np.linalg.svd(floor-centre, full_matrices=False)
    normal = vectors[-1]
    if normal[1] < 0:
        normal = -normal
    distance = float(normal @ centre)
    if normal[1] < math.cos(math.radians(15)) or not .18 <= distance <= .34:
        return None
    return normal, distance, best[0]/len(candidates)


def split_cloud(points, floor_band=.025, min_support=.40):
    points = points[np.isfinite(points).all(axis=1)]
    # Bound work and visualisation to the forward camera region.
    points = points[(points[:, 2] >= .20) & (points[:, 2] <= 3.0)
                    & (np.abs(points[:, 0]) <= 1.5)]
    plane = fit_floor(points, min_support=min_support)
    if plane is None:
        # Never clear space from a failed or stale plane estimate.
        return points, np.empty((0, 3), dtype=np.float32), None
    normal, distance, support = plane
    height = distance-points @ normal
    floor = np.abs(height) <= floor_band
    # Retain below-plane anomalies too; these are not evidence of free space.
    return points[~floor], points[floor], plane


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import String, Header

    rclpy.init()
    node = Node('oak_floor_filter')
    node.declare_parameter('publish_obstacles', True)
    band = float(node.declare_parameter('floor_band_m', .025).value)
    rate = float(node.declare_parameter('max_rate_hz', 5.0).value)
    min_support = float(node.declare_parameter('min_floor_support', .40).value)
    if not .20 <= min_support <= 1.0:
        raise ValueError('min_floor_support must be [.20,1]')
    if not 0 < band <= .05 or not 0 < rate <= 15:
        raise ValueError('floor_band_m must be (0,.05], max_rate_hz (0,15]')
    incoming = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    outgoing = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)
    obstacles = node.create_publisher(PointCloud2, '/oak/obstacles', outgoing)
    floor_pub = node.create_publisher(PointCloud2, '/oak/floor', outgoing)
    clearing_pub = node.create_publisher(PointCloud2, '/oak/clearing', outgoing)
    status = node.create_publisher(String, '/oak/floor_filter/status', outgoing)
    pending = [None]
    last_input = [time.monotonic()]
    last_reconnect = [last_input[0]]
    reconnects = [0]
    def receive(message):
        pending[0] = message
        last_input[0] = time.monotonic()
    subscription = node.create_subscription(PointCloud2, '/oak/points', receive, incoming)
    def process():
        nonlocal subscription
        message, pending[0] = pending[0], None
        if message is None:
            now = time.monotonic()
            if now-last_input[0] >= 5.0 and now-last_reconnect[0] >= 5.0:
                # Rebuild a reader that may have missed camera startup/discovery.
                # Never republish old clouds or interpret absent input as free space.
                node.destroy_subscription(subscription)
                subscription = node.create_subscription(
                    PointCloud2, '/oak/points', receive, incoming)
                last_reconnect[0] = now
                reconnects[0] += 1
                node.get_logger().warning('No point cloud for %.1f s; reconnecting subscription'
                                          % (now-last_input[0]))
                status.publish(String(data=json.dumps({
                    'valid': False, 'state': 'waiting_for_cloud',
                    'input_age_s': round(now-last_input[0], 1),
                    'subscription_reconnects': reconnects[0]})))
            return

        if message.header.frame_id not in (
            'oak_rgb_camera_optical_frame',
            'oakd_link'
        ):
            status.publish(String(data=json.dumps({
                'valid': False,
                'error': 'unexpected frame',
                'frame': message.header.frame_id
            })))
            return

        started = time.monotonic()
        points = point_cloud2.read_points_numpy(
            message, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)

        if message.header.frame_id == 'oakd_link':
            points = np.column_stack((
                -points[:, 1],
                -points[:, 2],
                 points[:, 0]
            ))

        # All subsequent processing and published clouds use optical coordinates.
        output_header = Header()
        output_header.stamp = message.header.stamp
        output_header.frame_id = 'oak_rgb_camera_optical_frame'

        kept, removed, plane = split_cloud(points, band, min_support)

        if node.get_parameter('publish_obstacles').value:
            marking_points = kept
        else:
            marking_points = np.empty((0, 3), dtype=np.float32)

        obstacles.publish(
            point_cloud2.create_cloud_xyz32(
                output_header, marking_points))

        # Clearing uses all valid depth returns, including the floor.
        # Keep this independent of the 3 m obstacle/floor classifier.
        clearing = points[
            np.isfinite(points).all(axis=1)
            & (points[:, 2] >= 0.20)
            & (points[:, 2] <= 6.0)
            & (np.abs(points[:, 0]) <= 1.5)
        ]

        clearing_pub.publish(
            point_cloud2.create_cloud_xyz32(
                output_header, clearing))

        if floor_pub.get_subscription_count():
            floor_pub.publish(point_cloud2.create_cloud_xyz32(output_header, removed))
        report = {'valid': plane is not None, 'subscription_reconnects': reconnects[0], 'kept': len(kept), 'floor_points': len(removed),
                  'processing_ms': round((time.monotonic()-started)*1000, 1),
                  'source_stamp': message.header.stamp.sec + message.header.stamp.nanosec/1e9}
        if plane is not None:
            normal, distance, support = plane
            report.update(
                height_m=round(distance, 4),
                support=round(support, 3),
                tilt_deg=round(
                    math.degrees(math.acos(
                        float(np.clip(normal[1], -1, 1)))), 2),

                normal_x=round(float(normal[0]), 5),
                normal_y=round(float(normal[1]), 5),
                normal_z=round(float(normal[2]), 5),

                pitch_deg=round(math.degrees(
                    math.atan2(normal[2], normal[1])), 3),

                roll_deg=round(math.degrees(
                    math.atan2(normal[0], normal[1])), 3)
            )
        status.publish(String(data=json.dumps(report)))
    timer = node.create_timer(1/rate, process)
    node.get_logger().info('Publishing /oak/obstacles; floor band +/- %.3f m' % band)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

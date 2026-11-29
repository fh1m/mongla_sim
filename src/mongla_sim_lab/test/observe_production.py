#!/usr/bin/env python3
"""Record a bounded set of production consumers; never publish or command the graph."""

import argparse
import json
import math
import os
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped, Vector3Stamped
from mongla_interfaces.msg import MonglaState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import UInt8
from vision_msgs.msg import Detection2DArray


def finite(value):
    return value if math.isfinite(value) else None


def detection_results(message):
    """Keep geometry in the Humble message's pixel convention, with no filtering."""
    results = []
    for detection in message.detections:
        box = detection.bbox
        bounds = {
            'cx': finite(box.center.position.x), 'cy': finite(box.center.position.y),
            'width': finite(box.size_x), 'height': finite(box.size_y),
            'theta_rad': finite(box.center.theta),
        }
        results.extend({'id': h.hypothesis.class_id, 'confidence': finite(h.hypothesis.score),
                        'bbox_px': bounds} for h in detection.results)
    return {'results': results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--seconds', type=float, default=45.)
    args = parser.parse_args()
    if not 0 < args.seconds <= 180 or os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not os.environ.get('ROS_DOMAIN_ID'):
        parser.error('bounded duration and explicit localhost DDS domain required')
    rclpy.init(args=[])
    node = rclpy.create_node('mongla_sim_lab_observer')
    try:
        with args.output.open('x', buffering=1) as stream:
            def watch(message_type, topic, unpack):
                def receive(message):
                    stamp = message.header.stamp if hasattr(message, 'header') else None
                    row = {'topic': topic, 'monotonic_s': time.monotonic(),
                           'stamp_ns': stamp.sec * 10**9 + stamp.nanosec if stamp is not None else None,
                           **unpack(message)}
                    stream.write(json.dumps(row, allow_nan=False) + '\n')
                node.create_subscription(message_type, topic, receive, qos_profile_sensor_data)

            for camera in ('forward', 'downward'):
                ns = f'/mongla/vision/{camera}'
                watch(Image, f'{ns}/image_raw', lambda m: {'width': m.width, 'height': m.height})
                watch(Detection2DArray, f'{ns}/detections', detection_results)
            ns = '/mongla/vision/downward'
            watch(TwistWithCovarianceStamped, f'{ns}/velocity', lambda m: {
                'vx': finite(m.twist.twist.linear.x), 'vy': finite(m.twist.twist.linear.y)})
            watch(UInt8, f'{ns}/flow_quality', lambda m: {'quality': m.data})
            watch(MonglaState, '/mongla/state', lambda m: {'depth_m': finite(m.depth_m), 'armed': m.armed})
            watch(Vector3Stamped, '/mongla/imu_rates', lambda m: {
                'gyro': [finite(m.vector.x), finite(m.vector.y), finite(m.vector.z)]})
            watch(Odometry, '/mongla/odom', lambda m: {
                'position': [finite(m.pose.pose.position.x), finite(m.pose.pose.position.y),
                             finite(m.pose.pose.position.z)]})
            deadline = time.monotonic() + args.seconds
            while (remaining := deadline - time.monotonic()) > 0 and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=min(.1, remaining))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

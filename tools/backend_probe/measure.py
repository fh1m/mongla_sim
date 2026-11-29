#!/usr/bin/env python3
"""Observe real bridged pixels and stamps; do not mislabel arrival skew as frame age."""
import argparse
import json
from pathlib import Path
from typing import cast
import statistics
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--seconds', type=float, default=6)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--production-ingress', action='store_true')
    source.add_argument('--stonefish', action='store_true')
    parser.add_argument('--expect-motion', action='store_true',
                        help='require physical movement and changed pixels on both cameras')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('backend_camera_probe')
    samples = {key: [] for key in ('forward', 'downward')}
    pictures: dict[str, bytes] = {}
    latest: dict[str, tuple[float, bytes]] = {}
    truth: list[tuple[float, float, float, float, float]] = []

    def callback(name, msg: Image):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        arrival = time.monotonic()
        samples[name].append((arrival, stamp))
        new = name not in pictures
        if new or (args.expect_motion and arrival - latest[name][0] >= 0.3):
            encoding = 'bgr8' if args.production_ingress else 'rgb8'
            assert (msg.width, msg.height, msg.encoding, msg.step) == (1280, 720, encoding, 3840)
            pixels = bytes(msg.data)
            if encoding == 'bgr8':
                rgb = bytearray(len(pixels))
                rgb[0::3], rgb[1::3], rgb[2::3] = pixels[2::3], pixels[1::3], pixels[0::3]
                pixels = bytes(rgb)
            assert len(pixels) == msg.step * msg.height
            assert len(set(pixels[::307])) > 5, f'{name}: nearly constant frame'
            latest[name] = arrival, pixels
            if new:
                pictures[name] = pixels
                (args.output / f'{name}.ppm').write_bytes(b'P6\n1280 720\n255\n' + pixels)

    def observe_truth(msg: Odometry):
        position = msg.pose.pose.position
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        truth.append((stamp, position.x, position.y, position.z, msg.twist.twist.linear.x))

    if args.expect_motion:
        node.create_subscription(Odometry, '/backend_probe/moving_truth',
                                 observe_truth, qos_profile_sensor_data)

    for direction in samples:
        topic = (f'/mongla/vision/{direction}/image_raw' if args.production_ingress
                 else f'/backend_probe/{direction}' + ('/image_color' if args.stonefish else ''))
        node.create_subscription(Image, topic,
                                 lambda msg, name=direction: callback(name, cast(Image, msg)),
                                 qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 10
        while not all(samples.values()) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        assert len(pictures) == 2 and pictures['forward'] != pictures['downward']
        for points in samples.values():
            points.clear()
        truth.clear()
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        report = {}
        for name, points in samples.items():
            assert len(points) >= 10, f'{name}: stream stalled'
            gaps = [after[1] - before[1] for before, after in zip(points, points[1:])]
            assert min(gaps) > 0, f'{name}: duplicate or reversed sensor stamps'
            elapsed = points[-1][0] - points[0][0]
            ratio = (points[-1][1] - points[0][1]) / elapsed
            result = {'frames': len(points), 'wall_frame_hz': round((len(points)-1)/elapsed, 2),
                      'header_clock': ('ingress_wall' if args.production_ingress else
                                       'node_wall' if args.stonefish else 'sim'),
                      'header_to_wall_interval_ratio': round(ratio, 3),
                      'largest_header_gap_ms': round(max(gaps)*1e3, 2),
                      'median_header_gap_ms': round(statistics.median(gaps)*1e3, 2),
                      'gaps_over_1_5_periods': sum(gap > .05 for gap in gaps)}
            report[name] = result
        if args.expect_motion:
            import numpy as np
            assert len(truth) >= 10, 'moving truth stream absent or stalled'
            dt, dx, dy, dz, dv = (b-a for a, b in zip(truth[0], truth[-1], strict=True))
            assert dt > 0 and dx > .15 and max(abs(dy), abs(dz)) < .02, (dt, dx, dy, dz)
            assert abs(dv / dt - .24 / 10.2) < .001, (dv / dt, 'unexpected surge acceleration')
            for name, (_, last) in latest.items():
                before = np.frombuffer(pictures[name], np.uint8).reshape((-1, 3)).astype(np.int16)
                after = np.frombuffer(last, np.uint8).reshape((-1, 3)).astype(np.int16)
                changed = float((np.abs(after-before).max(axis=1) > 12).mean())
                assert changed > .004, f'{name}: only {changed:.3%} of pixels changed'
                report[name]['changed_pixel_fraction'] = round(changed, 5)
                (args.output / f'{name}-last.ppm').write_bytes(b'P6\n1280 720\n255\n' + last)
            report['truth'] = {'window_sim_s': dt, 'dx_m': dx, 'dy_m': dy, 'dz_m': dz,
                               'mean_surge_accel_m_s2': dv / dt}
        print(json.dumps(report, indent=2))
        (args.output / 'camera-report.json').write_text(json.dumps(report, indent=2) + '\n')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

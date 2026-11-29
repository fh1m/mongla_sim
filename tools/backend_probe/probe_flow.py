#!/usr/bin/env python3
"""Judge production flow against independent motion, then stop its depth feed.

Use solely with the level, surge-only moving fixture in a local ROS domain.
The virtual pressure port lies at the camera lens; the synthetic gyro is zero.
Truth velocity is read only for scoring and never published as an observation.
"""
import argparse
import json
import math
from pathlib import Path
import statistics
import time

import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped, Vector3Stamped
from mongla_interfaces.msg import MonglaState
from nav_msgs.msg import Odometry
from PIL import Image
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as ImageMsg
from std_msgs.msg import UInt8


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('flow_fixture_observations')
    start = time.monotonic()
    depth_off = start + 7.0
    flow: list[tuple[float, float, float]] = []
    truth: list[tuple[float, float]] = []
    quality: list[tuple[float, int]] = []
    late_frames = set()
    late_example = None
    depth = node.create_publisher(MonglaState, '/mongla/state', 10)
    gyro = node.create_publisher(Vector3Stamped, '/mongla/imu_rates', 10)

    def publish_observations():
        rates = Vector3Stamped()
        rates.header.frame_id = 'mongla'
        rates.header.stamp = node.get_clock().now().to_msg()
        gyro.publish(rates)
        if time.monotonic() < depth_off:
            state = MonglaState()
            state.header.stamp = rates.header.stamp
            # Virtual surface at z=2 m and colocated port at z=1-.08 = .92 m.
            # The floor is z=-.01 m, so surveyed depth is 2.01 m; scale height .93 m.
            state.depth_m = -1.08
            state.yaw_deg = math.nan
            depth.publish(state)

    def on_flow(msg: TwistWithCovarianceStamped):
        value = msg.twist.twist.linear
        assert msg.header.frame_id == 'downward_cam'
        assert math.isfinite(value.x) and math.isfinite(value.y)
        flow.append((time.monotonic(), value.x, value.y))

    def on_truth(msg: Odometry):
        truth.append((time.monotonic(), msg.twist.twist.linear.x))

    def on_quality(msg: UInt8):
        quality.append((time.monotonic(), msg.data))

    def on_image(msg: ImageMsg):
        nonlocal late_example
        if time.monotonic() > depth_off + 2.4:
            stamp = msg.header.stamp
            late_frames.add((stamp.sec, stamp.nanosec))
            if late_example is None:
                late_example = msg

    suffix = '/mongla/vision/downward'
    node.create_subscription(ImageMsg, suffix + '/image_raw', on_image, qos_profile_sensor_data)
    node.create_subscription(TwistWithCovarianceStamped, suffix + '/velocity', on_flow,
                             qos_profile_sensor_data)
    node.create_subscription(UInt8, suffix + '/flow_quality', on_quality, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/backend_probe/moving_truth', on_truth, qos_profile_sensor_data)
    node.create_timer(.02, publish_observations)
    try:
        deadline = start + 10.5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        # Align arrival times for this low-acceleration fixture only. This is not
        # a measurement of photon age or a generic flow-to-truth clock mapping.
        live = [(t, x, y) for t, x, y in flow if start+2 < t < depth_off]
        assert len(live) >= 10 and len(truth) >= 50, ('flow or truth stalled', len(live), len(truth))
        paired = [(x, y, min(truth, key=lambda p: abs(p[0]-t))[1]) for t, x, y in live]
        bias = statistics.median(x-u for x, _, u in paired)
        median_error = statistics.median(abs(x-u) for x, _, u in paired)
        assert all(x > 0 for x, _, _ in paired), 'flow estimated reverse motion during forward surge'
        assert median_error < .025 and statistics.median(abs(y) for _, y, _ in paired) < .015, paired
        late = [t for t, _, _ in flow if t > depth_off + 2.4]
        assert not late, 'velocity still published after depth expired'
        assert any(t > depth_off + 2.4 and q == 0 for t, q in quality), 'no refusal after depth expired'
        assert len(late_frames) >= 10 and late_example is not None, 'camera did not stay live after depth expired'
        assert late_example.encoding == 'bgr8', 'unexpected routed-camera encoding'
        Image.frombytes('RGB', (late_example.width, late_example.height), bytes(late_example.data),
                        'raw', 'BGR', late_example.step, 1).save(args.output / 'downward-depth-expired.png')
        report = {'matched_samples': len(paired),
                  'camera_frames_after_expiry_grace': len(late_frames), 'median_forward_bias_m_s': bias,
                  'median_abs_forward_error_m_s': median_error,
                  'last_flow_after_depth_stop_s': flow[-1][0] - depth_off,
                  'velocity_after_expiry_grace': len(late)}
        print('PASS: production floor flow and stale-depth refusal')
        print(json.dumps(report, indent=2))
        (args.output / 'flow-report.json').write_text(json.dumps(report, indent=2) + '\n')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

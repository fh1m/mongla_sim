#!/usr/bin/env python3
"""Check displacement acceleration in the real Gazebo physics path."""
import math
import statistics
import time

from nav_msgs.msg import Odometry
import rclpy


def main():
    expected = (1000 * 4/3 * math.pi * 0.1**3 / 4 - 1) * 9.81
    rclpy.init()
    node = rclpy.create_node('gazebo_hydrostatics_probe')
    points = []

    def observe(msg: Odometry):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        points.append((t, msg.twist.twist.linear.z))

    node.create_subscription(Odometry, '/backend_probe/buoyancy_odom', observe, 10)
    try:
        deadline = time.monotonic() + 8
        while len(points) < 110 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        assert len(points) >= 100, f'not enough simulation odometry: {len(points)}'
        accelerations = [(vb-va)/(tb-ta) for (ta, va), (tb, vb) in zip(points[5:], points[6:]) if tb > ta]
        assert accelerations
        observed = statistics.median(accelerations)
        error = abs(observed-expected)/expected
        print(f'Observed {observed:+.6f} vs analytic {expected:+.6f} m/s²; relative error {error:.3%}')
        assert observed > 0 and error < 0.01, 'buoyancy sign or magnitude disagrees with volume oracle'
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Black-box ROS probe; run alongside description_demo in local domain 173."""
from contextlib import contextmanager
import math
import os
import time

os.environ['ROS_DOMAIN_ID'] = '173'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


def main():
    with ros_context():
        node = rclpy.create_node('description_probe')
        signs = set()
        times = []
        coast = False
        joints = set()
        moving_frames = set()
        static_frames = set()
        previous: tuple[float, float, float] | None = None

        def joint(msg):
            nonlocal previous, coast
            assert len(msg.name) == len(msg.position) == len(msg.velocity) == 7
            assert all(math.isfinite(v) for v in list(msg.position) + list(msg.velocity))
            joints.update(msg.name)
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            v = msg.velocity[0]
            if previous:
                old_t, old_p, old_v = previous
                dt = t - old_t
                assert dt > 0
                observed = math.remainder(msg.position[0] - old_p, math.tau)
                assert abs(observed - dt * (old_v + v) / 2) < (0.001 if dt < 0.025 else 0.03)
                coast |= old_v > v > 0.3
                times.append(dt)
            previous = (t, msg.position[0], v)
            signs.add(1 if v > 1 else -1 if v < -1 else 0)

        node.create_subscription(JointState, '/mongla_preview/joint_states', joint, 10)
        def moving(msg: TFMessage):
            moving_frames.update(t.child_frame_id for t in msg.transforms)

        def fixed(msg: TFMessage):
            static_frames.update(t.child_frame_id for t in msg.transforms)

        node.create_subscription(TFMessage, '/tf', moving, 10)
        node.create_subscription(TFMessage, '/tf_static', fixed,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline and not (signs == {-1, 0, 1} and coast and len(moving_frames) == 7 and len(times) > 250 and len(static_frames) == 10):
            rclpy.spin_once(node, timeout_sec=0.25)
        node.destroy_node()
        assert signs == {-1, 0, 1} and coast and len(times) > 250, (signs, coast, len(times))
        assert moving_frames == {n.removesuffix('_spin') + '_propeller' for n in joints}, moving_frames
        assert static_frames == {'pressure_body', 'fairing_fore', 'fairing_aft'} | {n.removesuffix('_spin') + '_shroud' for n in joints}, static_frames
        print(f'PASS: seven rotating TF frames, seven fixed shrouds, idle/forward/reverse/coast; {len(times)} joint intervals, mean {1e3 * sum(times)/len(times):.2f} ms')


@contextmanager
def ros_context():
    rclpy.init()
    try:
        yield
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()

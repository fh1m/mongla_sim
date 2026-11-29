#!/usr/bin/env python3
"""Isolated visual joint-state fixture. Not firmware, calibrated RPM, or thrust."""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class RotorDemo(Node):
    def __init__(self):
        super().__init__('rotor_demo')
        self.declare_parameter('joints', [''])
        self.joints = list(self.get_parameter('joints').get_parameter_value().string_array_value)
        if len(set(self.joints)) != 7 or not all(j.endswith('_spin') for j in self.joints):
            raise ValueError('the fixture expects seven unique rotor joints')
        self.state = self.create_publisher(JointState, 'joint_states', 10)
        self.telemetry = self.create_publisher(Float64MultiArray, 'fixture_rpm', 10)
        now = self.get_clock().now()
        self.start_ns = self.last_ns = now.nanoseconds
        self.angles = [0.0] * 7
        self.rpm = [0.0] * 7
        self.create_timer(1/60, self.update)

    def update(self):
        now = self.get_clock().now()
        dt = (now.nanoseconds - self.last_ns) * 1e-9
        if dt <= 0 or dt > 0.25:
            self.start_ns = self.last_ns = now.nanoseconds
            self.rpm = [0.0] * 7
            self.angles = [0.0] * 7
            return
        self.last_ns = now.nanoseconds
        phase = ((now.nanoseconds - self.start_ns) * 1e-9) % 12
        target = 0.0 if phase < 1 or 5 <= phase < 7 or phase >= 11 else (42.0 if phase < 5 else -42.0)
        # Slow enough to see blades in a viewport. This response is a fixture,
        # not a substitute for measured A2212 shaft RPM.
        alpha = -math.expm1(-dt / 0.28)
        previous = self.rpm[:]
        for i in range(7):
            self.rpm[i] += alpha * (target * (1 + i/14) - self.rpm[i])
            self.angles[i] = math.remainder(self.angles[i] +
                (previous[i] + self.rpm[i]) / 2 * math.tau / 60 * dt, math.tau)
        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = self.joints
        msg.position = self.angles
        msg.velocity = [rpm * math.tau / 60 for rpm in self.rpm]
        self.state.publish(msg)
        rpm_msg = Float64MultiArray()
        rpm_msg.data = self.rpm
        self.telemetry.publish(rpm_msg)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.ALL)
    node = RotorDemo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

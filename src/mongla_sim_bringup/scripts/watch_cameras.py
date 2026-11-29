#!/usr/bin/env python3
"""Observe actual DDS delivery; never source operational data or drive motion."""
import argparse
import hashlib
import json
from pathlib import Path
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image


def watch(out):
    node = rclpy.create_node('mongla_sim_image_watch')
    latest = {}
    counts = dict.fromkeys(('forward', 'downward'), 0)
    started = time.monotonic()
    deadline_s = 12.0  # Includes renderer initialization and DDS discovery.
    stale_s = .75  # 15 nominal periods; smoke health, not a production latency budget.
    status = out / 'sensors.json'
    ready = False
    with (out / 'ros_frames.jsonl').open('x', buffering=1) as frames:
        def receive(name, msg):
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp <= latest.get(name, (0, 0))[0]:
                raise RuntimeError(f'{name}: non-increasing simulator acquisition stamp')
            if (msg.width, msg.height, msg.encoding, msg.step, len(msg.data)) != (640, 360, 'rgb8', 1920, 691200):
                raise RuntimeError(f'{name}: unexpected image layout')
            now = time.monotonic()
            latest[name] = (stamp, now)
            counts[name] += 1
            frames.write(json.dumps({'camera': name, 'sim_ns': stamp, 'arrival_monotonic_s': now,
                                     'frame_id': msg.header.frame_id,
                                     'rgb_sha256': hashlib.sha256(msg.data).hexdigest()}) + '\n')

        for name in counts:
            node.create_subscription(Image, f'/mongla_sim/cameras/{name}/image_raw',
                                     lambda msg, name=name: receive(name, msg), 10)
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.1)
                now = time.monotonic()
                if (out / 'timing.json').is_file():  # server.run has returned; stop testing liveness
                    if not ready:
                        raise RuntimeError('simulation ended before ROS images became fresh')
                    (out / 'images-ended').touch(exist_ok=False)
                    return
                fresh = {name for name, (_, arrival) in latest.items() if now - arrival < stale_s}
                if fresh == counts.keys() and min(counts.values()) >= 3:
                    if not ready:
                        node.get_logger().info('Both onboard images are fresh over ROS')
                        path = out / 'connection.json'
                        manifest = json.loads(path.read_text())
                        manifest.update(state='sensors_fresh', assets=json.loads((out/'assets.json').read_text()),
                                        image_qos='watcher: reliable, volatile, keep last 10')
                        stage = out / '.watch-connection.tmp'
                        stage.write_text(json.dumps(manifest, indent=2) + '\n')
                        stage.replace(path)
                    ready = True
                    pending = out / '.sensors.json.tmp'
                    pending.write_text(json.dumps({'fresh': True, 'frames': counts,
                                                   'checked_monotonic_s': now}))
                    pending.replace(status)
                elif ready or now - started > deadline_s:
                    raise RuntimeError(f'missing/stale ROS camera(s): {sorted(counts.keys() - fresh)}; {counts}')
        finally:
            pending = out / '.sensors.json.tmp'
            pending.write_text(json.dumps({'fresh': False, 'frames': counts, 'checked_monotonic_s': time.monotonic()}))
            pending.replace(status)
            node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    # Unwind on the watcher thread before invalidating Humble's DDS context.
    # An asynchronously torn-down context can race wait-set construction.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        watch(args.output)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

"""Attach stock perception and an optional read-only viewer to one live SITL run."""

import json
import math
import os
import re
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def detector_device(value):
    if value != 'cpu' and not re.fullmatch(r'cuda:(0|[1-9][0-9]*)', value):
        raise ValueError('detector_device must be cpu or an explicit cuda:N device; no automatic fallback')
    return value


def setup(context):
    def option(name):
        return LaunchConfiguration(name).perform(context)

    run = Path(option('run')).resolve(strict=True)
    receipt = json.loads((run / 'connection.json').read_text())
    if (receipt['run'] != run.name or receipt['state'] != 'sensors_fresh' or receipt['profile'] != 'sitl'
            or receipt['localhost_only'] is not True or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or os.environ.get('ROS_DOMAIN_ID') != str(receipt['domain'])
            or os.environ.get('RMW_IMPLEMENTATION') != receipt['rmw']
            or os.environ.get('SKIP_DEFAULT_XML') != '1'
            or any(os.environ.get(k) for k in ('ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                                               'FASTDDS_DEFAULT_PROFILES_FILE'))):
        raise ValueError('a live SITL run and its matching localhost-only DDS environment are required')
    if os.environ.get('MONGLA_BRINGUP') != 'none':
        raise ValueError('set MONGLA_BRINGUP=none to exclude physical deck configuration')
    sensors = json.loads((run / 'sensors.json').read_text())
    if sensors['fresh'] is not True or not 0 <= time.monotonic() - sensors['checked_monotonic_s'] < .35:
        raise ValueError('simulator camera receipt is not fresh')
    depth = float(option('pool_depth_m'))
    if not math.isfinite(depth) or not 0 < depth < 10:
        raise ValueError('set pool_depth_m to the applicable pool depth, in metres')
    calibration = run / 'downward-pinhole.json'
    if not calibration.is_file():
        raise ValueError('run does not provide ideal downward calibration')

    def toggle(key):
        value = option(key)
        if value not in ('true', 'false'):
            raise ValueError(f'{key} must be true or false')
        return value == 'true'

    def exited(event, launch_context):
        if not launch_context.is_shutdown:
            raise RuntimeError(f'perception subprocess exited unexpectedly: {event.action.name} ({event.returncode})')
        return []

    def node(package, executable, **kwargs):
        return Node(package=package, executable=executable, output='screen', on_exit=exited, **kwargs)

    model = None
    device = detector_device(option('detector_device'))
    if toggle('detectors'):
        configured = option('model')
        path = Path(configured) if configured else (
            Path(get_package_share_directory('mongla_vision')) / 'models/sauvc_sim.pt')
        model = path.resolve(strict=True)
        if model.suffix != '.pt' or not model.with_suffix('.yaml').is_file():
            raise ValueError('YOLO inference requires an explicit .pt file with its YAML sidecar')
    nodes = []
    for camera in ('forward', 'downward'):
        topic = f'/mongla_sim/cameras/{camera}/image_raw'
        if receipt['images'].get(camera) != topic:
            raise ValueError('unexpected simulation camera topic')
        nodes.append(node('mongla_vision', 'camera_node', name=f'mongla_camera_{camera}', parameters=[{
            'profile': '', 'source': 'ros_topic', 'name': camera, 'topic': topic,
        }]))
        if model is not None:
            nodes.append(node('mongla_vision', 'detector_node', name=f'mongla_detector_{camera}', parameters=[{
                'camera': camera, 'model_path': str(model), 'device': device, 'paused': False,
                'classes': option(f'{camera}_classes'), 'publish_debug_image': True, 'debug_image_hz': 10.,
            }]))
    nodes.extend([
        node('mongla_vision', 'flow_node', parameters=[{
            'camera': 'downward', 'medium': 'air', 'pool_depth_m': depth, 'calibration': str(calibration),
            'estimate_time_offset': False, 'time_offset_s': 0., 'caustic_suppression': False,
        }]),
        node('mongla_localization', 'localization_node'),
    ])
    if toggle('viewer'):
        web, bridge = (int(option(key)) for key in ('web_port', 'bridge_port'))
        if web == bridge or not all(1024 <= port <= 65535 for port in (web, bridge)):
            raise ValueError('viewer ports must be distinct unprivileged TCP ports')
        viewer = Path(get_package_prefix('mongla_sim_lab')) / 'lib/mongla_sim_lab/serve_viewer'
        nodes.extend([
            ExecuteProcess(name='viewer_http', cmd=[str(viewer), '--port', str(web), '--bridge-port', str(bridge)],
                           output='screen', on_exit=exited),
            node('foxglove_bridge', 'foxglove_bridge', parameters=[{
                'address': '127.0.0.1', 'port': bridge, 'capabilities': ['time'], 'topic_whitelist': [
                    r'^/mongla/vision/.*image_raw$', r'^/mongla/vision/.*detections$',
                    r'^/mongla/vision/.*flow_quality$', '^/mongla/state$', '^/mongla/odom$',
                ],
            }]),
        ])
    return nodes


def generate_launch_description():
    args = {'pool_depth_m': 'nan', 'detectors': 'true', 'detector_device': 'cpu', 'model': '',
            'forward_classes': 'qual_gate',
            'downward_classes': 'drum_red,drum_blue,drum_red_pinger', 'viewer': 'false',
            'web_port': '18096', 'bridge_port': '18796'}
    return LaunchDescription([DeclareLaunchArgument('run'),
                              *(DeclareLaunchArgument(name, default_value=value) for name, value in args.items()),
                              OpaqueFunction(function=setup)])

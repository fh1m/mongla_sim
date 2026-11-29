"""Bounded pool drive. Local archive supplies passive props; no firmware or device fallback."""
import fcntl
import hashlib
import json
import math
import os
import sys
import tempfile
from pathlib import Path
from typing import cast

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from mongla_sim_worlds.catalog import COURSES
from PIL import Image


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    profile = arg('profile')
    sitl = profile == 'sitl'
    live = profile in ('pool_drive', 'sitl')
    if arg('world') != 'pool_smoke' or profile not in ('pool_drive', 'fixture', 'sitl'):
        raise ValueError('Unknown world or profile; no fallback')
    course = arg('course')
    if course != 'gate' and (not live or (course != 'control' and course not in COURSES)):
        raise ValueError('choose gate for fixture, or a live course from ros2 run mongla_sim_worlds course_catalog')
    articulated = arg('articulated_props')
    if articulated not in ('true', 'false') or (articulated == 'true' and (not live or course not in COURSES)):
        raise ValueError('articulated_props must be false or true on a live competition course')
    spawn_z = arg('spawn_z') or ('-0.14' if sitl else '-0.82')
    seconds = float(arg('run_seconds'))
    if not math.isfinite(seconds) or seconds < 0 or (not live and seconds != 0) or (live and arg('omit_load') != 'false'):
        raise ValueError('run_seconds is for pool_drive; omit_load is for the bounded fixture only')
    archive = Path(arg('archive')).resolve(strict=True)
    domain = int(arg('domain'))
    if not 0 <= domain <= 101:
        raise ValueError('use a dedicated DDS domain in 0..101')
    if arg('omit_load') not in ('true', 'false'):
        raise ValueError('omit_load must be true or false')
    root = archive / '.local'
    if not (archive / '.git').exists() or not root.is_dir():
        raise ValueError('archive must be the Mongla_Sim workspace with its pinned local Git archive and .local directory')
    prerequisites = [arg('host_board'), arg('allocator_report')]
    if sitl:
        if not all(prerequisites):
            raise ValueError('sitl requires explicit host_board and allocator_report; no fallback')
        inputs = [Path(v).resolve(strict=True) for v in prerequisites]
        if not all(p.is_relative_to(root) and p.is_file() for p in inputs):
            raise ValueError('SITL build inputs must be under the simulation workspace .local')
    elif any(prerequisites):
        raise ValueError('board inputs are valid only with profile:=sitl')
    else:
        inputs = []
    lock = (Path(tempfile.gettempdir()) / f'mongla-pool-{os.getuid()}-{domain}.lock').open('a')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    out = Path(tempfile.mkdtemp(dir=root, prefix='pool-run.'))
    (out / 'fuel').mkdir()
    print(f'Mongla fixture run: {out}', flush=True)
    lib = Path(get_package_prefix('mongla_sim_bringup')) / 'lib/mongla_sim_bringup'
    bridge = Path(get_package_prefix('ros_gz_bridge')) / 'lib/ros_gz_bridge/parameter_bridge'
    share = Path(get_package_share_directory('mongla_description'))
    python = Path(arg('sim_python')).absolute()
    if not python.is_file():
        raise ValueError(f'missing Gazebo Python interpreter: {python}')
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1',
               RMW_IMPLEMENTATION='rmw_fastrtps_cpp', GZ_IP='127.0.0.1', GZ_PARTITION=out.name,
               GZ_SIM_RESOURCE_PATH=str(out), GZ_FUEL_CACHE_PATH=str(out / 'fuel'))
    for key in ('DISPLAY', 'GZ_SIM_SYSTEM_PLUGIN_PATH', 'ROS_DISCOVERY_SERVER',
                'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE'):
        env.pop(key, None)
    env['SKIP_DEFAULT_XML'] = '1'
    cameras = ['forward', 'downward']
    manifest = {'run': out.name, 'world': arg('world'), 'course': course, 'profile': profile, 'domain': domain,
                'localhost_only': True, 'rmw': env['RMW_IMPLEMENTATION'], 'gz_partition': out.name,
                'drive_authority': 'virtual_board' if sitl else 'leased_manual_stations' if live else 'synthetic_axial_only',
                'stations': list(yaml.safe_load((share / 'model/vehicle.yaml').read_text())['stations']),
                'board_status_file': 'board.json' if sitl else None,
                'state': 'starting',
                'clock': 'image stamps: Gazebo sim time; watchdog: local monotonic',
                'images': {n: f'/mongla_sim/cameras/{n}/image_raw' for n in cameras},
                'image_type': 'sensor_msgs/msg/Image', 'direction': 'Gazebo to ROS only'}

    def save():
        tmp = out / '.connection.tmp'
        tmp.write_text(json.dumps(manifest, indent=2) + '\n')
        tmp.replace(out / 'connection.json')
    save()

    def failed(reason):
        manifest.update(state='failed', reason=reason)
        save()
        raise RuntimeError(reason)

    finished = set()

    def exited(role):
        def on_exit(event, context):
            if context.is_shutdown:
                return []
            if role == 'camera_bridge' or event.returncode != 0:
                failed(f'{role} exited unexpectedly: {event.returncode}')
            if role == 'virtual_board' and seconds == 0:
                return [EmitEvent(event=Shutdown(reason='virtual board session ended'))]
            finished.add(role)
            expected = {'image_watch', 'plant', 'virtual_board'} if sitl else {'image_watch', 'plant'}
            if finished != expected:
                return []
            if live:
                if not (out / 'images-ended').exists():
                    failed('missing pool camera receipt')
                manifest.update(state='pool_drive_ended', assets=json.loads((out / 'assets.json').read_text()))
                save()
                return [EmitEvent(event=Shutdown(reason='requested pool duration elapsed'))]
            try:
                frames = json.loads((out / 'frames.json').read_text())
                seen = {(r['camera'], r['sim_ns']): r['rgb_sha256'] for line in
                        (out / 'ros_frames.jsonl').read_text().splitlines() if (r := json.loads(line))}
                pairs = 0
                for key, stamp in frames.items():
                    name, t = key.split('/')
                    if name not in cameras:
                        continue
                    with Image.open(out / f'{name}-{float(t):.1f}.png') as im:
                        digest = hashlib.sha256(im.tobytes()).hexdigest()
                    if seen.get((name, round(stamp*1e9))) != digest:
                        raise ValueError(f'ROS pixels or stamp differ from native sample {key}')
                    pairs += 1
                if pairs != 10 or not (out / 'sensors.json').is_file():
                    raise ValueError('incomplete camera receipt')
                manifest.update(state='fixture_passed', matched_ros_images=pairs,
                                assets=json.loads((out / 'assets.json').read_text()))
                save()
            except Exception as error:
                failed(str(error))
            # Keep the lock referenced through this callback until launch shuts down.
            assert not lock.closed
            return [EmitEvent(event=Shutdown(reason='bounded fixture passed'))]
        return on_exit

    def process(role, cmd):
        return ExecuteProcess(name=role, cmd=list(map(str, cmd)), cwd=str(out), env=cast(dict, env),
                              output='screen', on_exit=exited(role))
    topics = [f'/drive_pool/{n}@sensor_msgs/msg/Image[gz.msgs.Image' for n in cameras]
    remaps = [v for n in cameras for v in ['-r', f'/drive_pool/{n}:={manifest["images"][n]}']]
    plant = [python, '-I', lib / 'drive_pool.py', '--archive', archive, '--description', share, '--output', out]
    if arg('private_review_urdf'):
        plant.extend(['--private-review', Path(arg('private_review_urdf')).resolve(strict=True)])
    if arg('omit_load') == 'true':
        plant.append('--omit-load')
    if articulated == 'true':
        plant.append('--articulated-props')
    if course in COURSES:
        # Run the world importer in the same isolated interpreter as the plant.
        from importlib.util import find_spec
        spec = find_spec('mongla_sim_worlds')
        if spec is None or spec.origin is None:
            raise RuntimeError('mongla_sim_worlds is not installed')
        plant.extend(['--world-library', Path(spec.origin).parent.parent])
    plant.extend(['--profile', 'pool_drive' if live else 'fixture', '--seconds', str(seconds),
                  '--spawn-z', spawn_z, '--course', course])
    processes = [process('camera_bridge', [bridge, *topics, '--ros-args', *remaps]),
                 process('image_watch', [sys.executable, lib / 'watch_cameras.py', out]), process('plant', plant)]
    if sitl:
        processes.append(process('virtual_board', [sys.executable, '-I', lib / 'virtual_board', 'serve', out, *inputs]))
    deadline = [] if live and seconds == 0 else [TimerAction(period=50. + 2*seconds, actions=[OpaqueFunction(
        function=lambda _: failed('pool run exceeded wall deadline'))])]
    def stopping(event, _context):
        (out / 'stop-requested').touch()
        if manifest['state'] not in ('pool_drive_ended', 'fixture_passed', 'failed'):
            manifest.update(state='stopped', reason=str(event.reason))
            save()
        return []
    return [RegisterEventHandler(OnShutdown(on_shutdown=stopping)), *processes, *deadline]


def generate_launch_description():
    args = {'world': 'pool_smoke', 'course': 'gate', 'articulated_props': 'false',
            'profile': 'fixture', 'domain': '87',
            'archive': str(Path.cwd()), 'sim_python': os.getenv('MONGLA_SIM_PYTHON', '/usr/bin/python3'),
            'omit_load': 'false', 'run_seconds': '0', 'private_review_urdf': '', 'spawn_z': '',
            'host_board': '', 'allocator_report': ''}
    return LaunchDescription([*(DeclareLaunchArgument(k, default_value=v) for k, v in args.items()),
                              OpaqueFunction(function=setup)])

"""Operator lab tests: live receipt versus archive, truncated trace, replay scope."""

import json
import runpy
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

LAB = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts/lab'))
FLOW_SCORE = runpy.run_path(str(Path(__file__).with_name('score_live_flow.py')))


class LabTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.run_dir = Path(tmp.name)
        self.receipt = {'run': self.run_dir.name, 'localhost_only': True, 'profile': 'sitl',
                        'course': 'sauvc26_final', 'state': 'starting', 'domain': 96, 'images': {}}
        self.write_json('connection.json', self.receipt)

    def write_json(self, filename, value):
        (self.run_dir / filename).write_text(json.dumps(value))

    def test_camera_recency_and_complete_plant_sample(self):
        self.write_json('sensors.json', {'fresh': True, 'checked_monotonic_s': time.monotonic()})
        (self.run_dir / 'drive.csv').write_text('sim_s,monotonic_s,x_m\n2,10,-1\n3,')
        status = LAB['status'](self.run_dir)
        self.assertTrue(status['cameras_recent'])
        self.assertEqual(status['plant_sample']['x_m'], -1)
        self.receipt['state'] = 'pool_drive_ended'
        self.write_json('connection.json', self.receipt)
        self.assertFalse(LAB['status'](self.run_dir)['cameras_recent'])

    def test_wrong_run_and_false_localhost_refused(self):
        self.write_json('board.json', {'run': 'other', 'state': 'waiting_for_client'})
        with self.assertRaisesRegex(ValueError, 'another run'):
            LAB['status'](self.run_dir)
        self.receipt['localhost_only'] = False
        self.write_json('connection.json', self.receipt)
        with self.assertRaisesRegex(ValueError, 'not a matching localhost simulator run'):
            LAB['status'](self.run_dir)

    def test_perception_refuses_deck_before_constructing_nodes(self):
        from launch import LaunchContext

        preset = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'launch/perception.launch.py'))
        self.receipt.update(state='sensors_fresh', rmw='rmw_fastrtps_cpp')
        self.write_json('connection.json', self.receipt)
        self.write_json('sensors.json', {'fresh': False, 'checked_monotonic_s': time.monotonic()})
        context = LaunchContext()
        context.launch_configurations['run'] = str(self.run_dir)
        environment = {'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': '96', 'SKIP_DEFAULT_XML': '1',
                       'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp', 'MONGLA_BRINGUP': 'deck.yaml'}
        with patch.dict('os.environ', environment, clear=True):
            with self.assertRaisesRegex(ValueError, 'exclude physical deck'):
                preset['setup'](context)
            with patch.dict('os.environ', MONGLA_BRINGUP='none'):
                with self.assertRaisesRegex(ValueError, 'camera receipt is not fresh'):
                    preset['setup'](context)

    def test_gif_is_local_bounded_and_exclusive(self):
        from PIL import Image

        (self.run_dir / 'captures.csv').write_text(
            'image,sim_ns\nforward-000.png,50000000\nforward-001.png,1050000000\n')
        for i, color in enumerate(('red', 'blue')):
            Image.new('RGB', (32, 18), color).save(self.run_dir / f'forward-{i:03d}.png')
        with self.assertRaisesRegex(ValueError, 'finish the simulator run'):
            LAB['export_gif'](self.run_dir, 'forward', 0, 2)
        self.receipt['state'] = 'pool_drive_ended'
        self.write_json('connection.json', self.receipt)
        with self.assertRaisesRegex(ValueError, 'bounded'):
            LAB['export_gif'](self.run_dir, 'forward', 0, 121)
        result = LAB['export_gif'](self.run_dir, 'forward', 0, 2)
        output = self.run_dir / 'forward-replay.gif'
        self.assertEqual(result['path'], str(output))
        with Image.open(output) as gif:
            self.assertEqual(gif.info['duration'], 1000)
            gif.seek(1)
            with self.assertRaises(EOFError):
                gif.seek(2)
        before = output.read_bytes()
        with self.assertRaises(FileExistsError):
            LAB['export_gif'](self.run_dir, 'forward', 0, 2)
        self.assertEqual(output.read_bytes(), before)

    def test_viewer_only_binds_loopback_and_refuses_unknown_factory(self):
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        from types import SimpleNamespace

        viewer = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts/serve_viewer'))
        with viewer['LoopbackHTTPServer'](('0.0.0.0', 0), BaseHTTPRequestHandler) as server:
            self.assertEqual(server.socket.getsockname()[0], '127.0.0.1')

        def unknown(*args, **kwargs):
            self.fail('unverified factory must not be called')

        upstream = SimpleNamespace(ThreadingHTTPServer=ThreadingHTTPServer, make_server=unknown)
        with self.assertRaisesRegex(RuntimeError, 'unverified Batighor HTTP factory'):
            viewer['loopback_server'](upstream, 18096, self.run_dir, self.run_dir, 18796)

    def test_detector_device_has_no_automatic_fallback(self):
        preset = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'launch/perception.launch.py'))
        validate = preset['detector_device']
        self.assertEqual(validate('cpu'), 'cpu')
        self.assertEqual(validate('cuda:0'), 'cuda:0')
        for invalid in ('auto', 'cuda', 'cuda:-1', 'hailo', 'cuda:0,1'):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, 'explicit cuda:N'):
                validate(invalid)

    def test_frames_are_ordered_and_confined(self):
        table = self.run_dir / 'captures.csv'
        table.write_text('image,sim_ns\noverview-002.png,2050000000\nforward-000.png,50000000\n')
        for filename in ('overview-002.png', 'forward-000.png'):
            (self.run_dir / filename).touch()
        self.assertEqual([r['camera'] for r in LAB['frames'](self.run_dir)], ['forward', 'overview'])
        self.assertEqual(len(LAB['frames'](self.run_dir, 'overview')), 1)
        table.write_text('image,sim_ns\n../overview-002.png,2050000000\n')
        with self.assertRaisesRegex(ValueError, 'invalid camera record'):
            LAB['frames'](self.run_dir)


class FlowScoreTest(unittest.TestCase):
    def test_absent_and_inverted_estimates_do_not_pass_as_signed_coverage(self):
        rows = [{'sim_s': i * .2, 'monotonic_s': 10 + i * .2, 'axial_demand_rpm': 80 if i < 12 else -80,
                 'vx_world_m_s': .2 if i < 12 else -.2, 'vy_world_m_s': 0., 'yaw_rad': 0.,
                 'roll_rad': 0., 'pitch_rad': 0.} for i in range(24)]
        observations = [{'topic': FLOW_SCORE['FLOW'], 'monotonic_s': row['monotonic_s'],
                         'vx': row['vx_world_m_s'], 'vy': 0.} for row in rows]
        score = FLOW_SCORE['score']
        healthy = score(rows, observations)['directions']
        self.assertEqual(healthy['forward']['correct_sign'], 12)
        self.assertEqual(healthy['reverse']['coverage'], 1.)
        missing = score(rows, observations[:12])['directions']['reverse']
        self.assertEqual((missing['matched'], missing['eligible']), (0, 12))
        for sample in observations[12:]:
            sample['vx'] *= -1
        wrong = score(rows, observations)['directions']['reverse']
        self.assertEqual((wrong['matched'], wrong['correct_sign']), (12, 0))


if __name__ == '__main__':
    unittest.main()

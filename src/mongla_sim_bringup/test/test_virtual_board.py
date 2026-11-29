"""Contract tests for the installed board adapter; no Gazebo, ROS graph or hardware."""
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'virtual_board.py'
SPEC = importlib.util.spec_from_file_location('virtual_board', SCRIPT)
assert SPEC is not None and SPEC.loader is not None
BOARD = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(BOARD)


class BoardContract(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.local = Path(temp.name)
        self.pool = self.local / 'pool-run.contract'
        self.pool.mkdir()
        self.names = [f'station_{i}' for i in range(7)]
        self.manifest = {'profile': 'sitl', 'run': self.pool.name, 'stations': self.names}
        BOARD.save(self.pool / 'connection.json', self.manifest)

    def status(self, *, age=0., run=None, state='waiting_for_client', endpoint='tcp:127.0.0.1:44112'):
        now = time.monotonic()
        BOARD.save(self.pool / 'sensors.json', {'fresh': True, 'checked_monotonic_s': now})
        BOARD.save(self.pool / 'board.json', {'run': run or self.pool.name, 'state': state,
                                            'endpoint': endpoint, 'updated_monotonic_s': now - age})

    def test_endpoint_requires_waiting_fresh_local_run(self):
        self.status()
        self.assertEqual(BOARD.ready_endpoint(self.pool), 'tcp:127.0.0.1:44112')
        alternatives = {
            'expired': lambda: self.status(age=2),
            'future': lambda: self.status(age=-1),
            'wrong run': lambda: self.status(run='another'),
            'occupied': lambda: self.status(state='client_accepted'),
            'non-loopback': lambda: self.status(endpoint='tcp:192.0.2.1:44112'),
            'serial': lambda: self.status(endpoint='/dev/ttyUSB0'),
            'bad port': lambda: self.status(endpoint='tcp:127.0.0.1:70000'),
        }
        for case, configure in alternatives.items():
            with self.subTest(case=case):
                configure()
                with self.assertRaises(ValueError):
                    BOARD.ready_endpoint(self.pool)
        self.status()
        BOARD.save(self.pool / 'sensors.json', {'fresh': False, 'checked_monotonic_s': time.monotonic()})
        with self.assertRaises(ValueError):
            BOARD.ready_endpoint(self.pool)

    def test_allocator_rejects_changed_vehicle_and_binary(self):
        report = self.local / 'report.json'
        exe = self.local / 'probe'
        exe.write_bytes(b'fixture; never execute')
        content = {'model_sha256': 'model-one', 'names': self.names,
                   'candidate_executable_sha256': hashlib.sha256(exe.read_bytes()).hexdigest()}
        BOARD.save(report, content)
        BOARD.save(self.pool / 'assets.json', {'vehicle_model_sha256': 'model-one'})
        self.assertEqual(BOARD.checked_allocator(report, self.pool, self.manifest), (exe, self.names))
        BOARD.save(self.pool / 'assets.json', {'vehicle_model_sha256': 'model-two'})
        with self.assertRaises(ValueError):
            BOARD.checked_allocator(report, self.pool, self.manifest)
        BOARD.save(self.pool / 'assets.json', {'vehicle_model_sha256': 'model-one'})
        exe.write_bytes(b'changed binary fixture')
        with self.assertRaises(ValueError):
            BOARD.checked_allocator(report, self.pool, self.manifest)

    def test_partial_axis_record_cannot_keep_board_alive(self):
        self.status()
        out = self.pool / 'verify-axis-stall'
        out.mkdir()
        host_code = ('import time; print("20 1 0 0.3 0 0 0 0", flush=True); '
                     'print("40 1", end="", flush=True); time.sleep(10)')
        solver_code = ('import sys; print("1 1 1 1 1 1", flush=True); '
                       'sys.stdin.readline(); print("1 .25 0 0 0 0 0 0", flush=True); sys.stdin.readline()')
        with subprocess.Popen([sys.executable, '-I', '-c', host_code], stdout=subprocess.PIPE, text=True) as host:
            with subprocess.Popen([sys.executable, '-I', '-c', solver_code], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, text=True) as allocator:
                try:
                    with self.assertRaisesRegex(RuntimeError, 'board axis stream missed its record deadline'):
                        BOARD.drive(host, allocator, self.names, self.pool, out)
                    self.assertIsNone(host.poll(), 'must time out before board exit')
                finally:
                    host.kill()
                    allocator.kill()
        self.assertIn('20,1,', (out / 'allocated.csv').read_text())
        self.assertEqual(json.loads((self.pool / 'manual.json').read_bytes())['rpm'], {})

    def test_stalled_allocator_withdraws_lease(self):
        self.status()
        out = self.pool / 'verify-allocator'
        out.mkdir()
        BOARD.lease(self.pool, out, {'station_0': 150})
        host_code = 'print("20 1 0 0.3 0 0 0 0", flush=True)'
        stall_code = ('import sys; print("1 1 1 1 1 1", flush=True); sys.stdin.readline(); '
                      'print("1 .2", end="", flush=True); sys.stdin.readline()')
        with subprocess.Popen([sys.executable, '-I', '-c', host_code], stdout=subprocess.PIPE, text=True) as host:
            with subprocess.Popen([sys.executable, '-I', '-c', stall_code], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, text=True) as allocator:
                try:
                    with self.assertRaisesRegex(RuntimeError, 'deadline'):
                        BOARD.drive(host, allocator, self.names, self.pool, out)
                finally:
                    allocator.kill()
        self.assertEqual(json.loads((self.pool / 'manual.json').read_bytes())['rpm'], {})


if __name__ == '__main__':
    unittest.main()

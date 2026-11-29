#!/usr/bin/env python3
"""Single-session, run-local Hengla bridge. It cannot open a hardware endpoint."""
import argparse
import csv
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import tempfile
import time


def save(path, values):
    stage = path.with_suffix('.tmp')
    stage.write_text(json.dumps(values) + '\n')
    stage.replace(path)


def lease(pool, out, rpm):
    save_to = out / 'lease.json'
    save(save_to, {'run': pool.name, 'issued_s': time.monotonic(), 'rpm': rpm})
    save_to.replace(pool / 'manual.json')


def checked_allocator(report_path, pool, manifest):
    report_path = report_path.resolve(strict=True)
    if not report_path.is_relative_to(pool.parent):
        raise ValueError('allocator report must be inside the simulation workspace .local')
    report = json.loads(report_path.read_bytes())
    exe = (report_path.parent / 'probe').resolve(strict=True)
    names = report['names']
    assets = json.loads((pool / 'assets.json').read_bytes())
    if (not exe.is_relative_to(pool.parent) or len(names) != 7 or set(names) != set(manifest['stations'])
            or assets['vehicle_model_sha256'] != report['model_sha256']
            or hashlib.sha256(exe.read_bytes()).hexdigest() != report['candidate_executable_sha256']):
        raise ValueError('allocator executable, vehicle model or station contract mismatch')
    return exe, names


class PipeRecords:
    """Read complete, bounded records even if a child stalls mid-line."""

    def __init__(self, stream, label):
        self.fd = stream.fileno()
        self.label = label
        self.pending = b''

    def read(self, deadline):
        while True:
            line, sep, rest = self.pending.partition(b'\n')
            if len(line) > 256:
                raise RuntimeError(f'oversized {self.label} record')
            if sep:
                self.pending = rest
                return line.decode('ascii')
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([self.fd], [], [], remaining)[0]:
                raise RuntimeError(f'{self.label} missed its record deadline; restart required')
            data = os.read(self.fd, 4096)
            if not data:
                if self.pending:
                    raise RuntimeError(f'truncated {self.label} record')
                return None
            self.pending += data


def drive(board, allocator, names, pool, out):
    """Bridge real controller axes, not the old firmware's physical slot numbering."""
    if board.stdout is None or allocator.stdin is None or allocator.stdout is None:
        raise RuntimeError('virtual board and allocator need dedicated pipes')
    axes_pipe = PipeRecords(board.stdout, 'board axis stream')
    solver_pipe = PipeRecords(allocator.stdout, 'allocator')

    try:
        if len((solver_pipe.read(time.monotonic() + 2.) or '').split()) != 6:
            raise RuntimeError('allocator did not report its expected header')
        with (out / 'allocated.csv').open('x', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['board_ms', 'enabled', 'sway', 'surge', 'heave', 'pitch', 'roll', 'yaw_frd', 'yaw_rfu', *names])
            last = None
            while (line := axes_pipe.read(time.monotonic() + 2. if last is None else last + .35)) is not None:
                now = time.monotonic()
                if allocator.poll() is not None:
                    raise RuntimeError('allocator exited; restart required')
                if last is not None and now - last >= .35:
                    raise RuntimeError('board axis stream stalled; restart required')
                last = now
                tick, enabled, *axes = line.split()
                if len(axes) != 6 or enabled not in ('0', '1') or not all(
                        math.isfinite(float(x)) and abs(float(x)) <= 1.00001 for x in axes):
                    raise RuntimeError('invalid controller axes')
                # Hengla positive yaw is around FRD down; solver yaw is around RFU up.
                # The normalized thrust axis already uses an up-positive convention.
                yaw_rfu = -float(axes[-1])
                u = [0.] * 7
                if enabled == '1':
                    allocator.stdin.write(' '.join([*axes[:-1], str(yaw_rfu)]) + '\n')
                    allocator.stdin.flush()
                    response = solver_pipe.read(time.monotonic() + .25)
                    if response is None:
                        raise RuntimeError('allocator pipe closed; restart required')
                    scale, *u = map(float, response.split())
                    if not 0 <= scale <= 1.00001 or len(u) != 7 or not all(abs(x) <= 1 for x in u):
                        raise RuntimeError('invalid allocator response')
                if time.monotonic() - now >= .35:
                    raise RuntimeError('controller result exceeded the renewal window; restart required')
                if not fresh(pool):
                    raise RuntimeError('camera receipt stale; restart required')
                lease(pool, out, {n: math.copysign(180 * math.sqrt(abs(x)), x) for n, x in zip(names, u)})
                writer.writerow([tick, enabled, *axes, yaw_rfu, *u])
    finally:
        lease(pool, out, {})


def fresh(pool):
    try:
        health = json.loads((pool / 'sensors.json').read_bytes())
        return health['fresh'] and 0 <= time.monotonic() - health['checked_monotonic_s'] < .35
    except (OSError, KeyError, ValueError, TypeError):
        return False


def ready_endpoint(pool):
    status = json.loads((pool / 'board.json').read_bytes())
    age = time.monotonic() - status['updated_monotonic_s']
    endpoint = status['endpoint']
    if (status['run'] != pool.name or status['state'] != 'waiting_for_client' or not 0 <= age < .75
            or not fresh(pool) or not isinstance(endpoint, str) or not endpoint.startswith('tcp:127.0.0.1:')):
        raise ValueError('no fresh, local virtual board waiting for this run')
    port = endpoint.removeprefix('tcp:127.0.0.1:')
    if not port.isascii() or not port.isdecimal() or not 0 < int(port) <= 65535:
        raise ValueError('invalid virtual board port')
    return endpoint


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    serve = commands.add_parser('serve', help='start the run-local board (sim launch uses this)')
    serve.add_argument('pool', type=Path)
    serve.add_argument('host', type=Path)
    serve.add_argument('allocator_report', type=Path)
    endpoint_cmd = commands.add_parser('endpoint', help='print the fresh loopback endpoint without connecting')
    endpoint_cmd.add_argument('pool', type=Path)
    args = parser.parse_args()
    pool = args.pool.resolve(strict=True)
    manifest = json.loads((pool / 'connection.json').read_bytes())
    if args.command == 'endpoint':
        if manifest['profile'] != 'sitl' or manifest['run'] != pool.name:
            parser.error('not a SITL run manifest')
        try:
            print(ready_endpoint(pool))
        except (OSError, ValueError, TypeError, KeyError) as exc:
            parser.error(str(exc))
        return
    host = args.host.resolve(strict=True)
    if (manifest['profile'] != 'sitl' or manifest['run'] != pool.name or os.getenv('GZ_PARTITION') != pool.name
            or os.getenv('GZ_IP') != '127.0.0.1' or not host.is_relative_to(pool.parent)
            or not os.access(host, os.X_OK)):
        raise ValueError('requires the run-local SITL launch and an explicit local host build')
    out = Path(tempfile.mkdtemp(prefix='virtual-board.', dir=pool))
    endpoint = None
    status = pool / 'board.json'

    def report(state, **extra):
        save(status, dict(run=pool.name, state=state, endpoint=endpoint, receipt=out.name,
                          updated_monotonic_s=time.monotonic(), **extra))

    def stop(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    with (pool / 'manual.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        board = allocator = None
        lease(pool, out, {})
        report('waiting_for_sensors')
        try:
            deadline = time.monotonic() + 30
            fresh_since = None
            while (now := time.monotonic()) < deadline:
                if (pool / 'timing.json').is_file() and (pool / 'images-ended').is_file():
                    report('simulation_complete_without_client')
                    return
                if fresh(pool):
                    if fresh_since is None:
                        fresh_since = now
                    elif now - fresh_since >= 2.:
                        break
                else:
                    fresh_since = None
                time.sleep(.05)
            else:
                raise RuntimeError('camera readiness did not stay fresh before virtual board bind')
            exe, names = checked_allocator(args.allocator_report, pool, manifest)
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
                listener.bind(('127.0.0.1', 0))
                listener.listen(1)
                listener.settimeout(.2)
                endpoint = f'tcp:127.0.0.1:{listener.getsockname()[1]}'
                print(f'Virtual board endpoint: {endpoint} (domain {manifest["domain"]})', flush=True)
                while fresh(pool):
                    report('waiting_for_client')
                    try:
                        client, _ = listener.accept()
                        break
                    except socket.timeout:
                        continue
                else:
                    if (pool / 'timing.json').is_file() and (pool / 'images-ended').is_file():
                        report('simulation_complete_without_client')
                        return
                    raise RuntimeError('camera readiness expired while waiting for client')
            with client:
                (out / 'virtual-interlock.txt').write_text('clear\n')
                allocator = subprocess.Popen(['stdbuf', '-oL', exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                             text=True, cwd=out)
                board = subprocess.Popen([host, 'virtual_board'], stdin=client.fileno(), stdout=subprocess.PIPE,
                                         text=True, cwd=out, env={**os.environ, 'MONGLA_AXIS_PIPE': '1'})
            report('client_accepted')
            drive(board, allocator, names, pool, out)
            if board.wait(timeout=3) != 4:
                raise RuntimeError('board exited without a disarmed disconnect')
            # State observed on disconnect does not prove a particular disarm transaction.
            report('disconnected_disarmed')
        except KeyboardInterrupt:
            report('stopped')
        except Exception as exc:
            report('failed', reason=str(exc))
            raise
        finally:
            for child in (board, allocator):
                if child is not None and child.poll() is None:
                    child.kill()
                    child.wait(timeout=3)
            lease(pool, out, {})


if __name__ == '__main__':
    main()

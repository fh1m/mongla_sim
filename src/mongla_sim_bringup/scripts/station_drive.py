#!/usr/bin/python3
"""A leased, simulation-only manual station demand. No ROS or hardware endpoints."""
import argparse
import fcntl
import json
import math
from pathlib import Path
import time


def demands(record, run, names, now):
    if record['run'] != run or not 0 <= now - record['issued_s'] < .35:
        raise ValueError('wrong run or expired manual demand')
    values = record['rpm']
    if not isinstance(values, dict) or not values.keys() <= set(names) or not all(
            type(v) in (float, int) and math.isfinite(v) and abs(v) <= 220 for v in values.values()):
        raise ValueError('unknown station or invalid synthetic RPM (limit ±220)')
    return values


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('connection', type=Path)
    p.add_argument('setpoint', nargs='+', help='station=rpm (body placement convention, not a wiring map)')
    p.add_argument('--seconds', type=float, default=1.)
    a = p.parse_args()
    manifest = json.loads(a.connection.read_text())
    out = a.connection.parent
    if manifest['profile'] != 'pool_drive' or not 0 < a.seconds <= 30:
        p.error('requires an active pool_drive simulation and duration in (0,30] seconds')
    vals = {name: float(rpm) for name, rpm in (s.split('=', 1) for s in a.setpoint)}
    with (out / 'manual.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        def write(values):
            now = time.monotonic()
            data = {'run': manifest['run'], 'issued_s': now, 'rpm': values}
            demands(data, out.name, manifest['stations'], now)
            tmp = out / '.manual.tmp'
            tmp.write_text(json.dumps(data))
            tmp.replace(out / 'manual.json')
        stop = time.monotonic() + a.seconds
        try:
            while time.monotonic() < stop:
                sensor = json.loads((out / 'sensors.json').read_text())
                if not sensor['fresh'] or not 0 <= time.monotonic()-sensor['checked_monotonic_s'] < .35:
                    raise RuntimeError('no live camera receipt; refusing demand')
                write(vals)
                time.sleep(.08)
        finally:
            write({})


if __name__ == '__main__':
    main()

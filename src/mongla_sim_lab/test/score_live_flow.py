#!/usr/bin/env python3
"""Score signed axial flow at near-level, powered truth samples on host receipt time.

This is a simulator motion-coverage measure, not the bench success-rate protocol
or a measurement of optical frame age. It never feeds truth back into ROS.
"""

import argparse
import bisect
import csv
import json
import math
import statistics
from collections import Counter
from pathlib import Path

FLOW = '/mongla/vision/downward/velocity'
# Acceptance criteria, not calibration; see docs/operator-lab.md.
MIN_SAMPLES = 10
MIN_COVERAGE = 0.98
MAX_MEDIAN_ERROR_M_S = 0.05


def score(rows, observations):
    flow = [r for r in observations if r['topic'] == FLOW and r['vx'] is not None and r['vy'] is not None]
    times = [r['monotonic_s'] for r in flow]
    segments = {-1: [], 1: []}
    # One truth sample per 0.20 simulated seconds. Count missing matches, not
    # just the accuracy of intervals the estimator elected to publish.
    next_sample = 0.
    for r in rows:
        if r['sim_s'] + 1e-6 < next_sample:
            continue
        next_sample += .2
        yaw = r['yaw_rad']
        vx = math.cos(yaw) * r['vx_world_m_s'] + math.sin(yaw) * r['vy_world_m_s']
        vy = -math.sin(yaw) * r['vx_world_m_s'] + math.cos(yaw) * r['vy_world_m_s']
        if abs(r['axial_demand_rpm']) <= 25 or abs(vx) < .07 or abs(vy) > .03:
            continue
        if max(abs(r['roll_rad']), abs(r['pitch_rad']), abs(yaw)) > math.radians(5):
            continue
        t = r['monotonic_s']
        index = bisect.bisect_left(times, t)
        contenders = [i for i in (index-1, index) if 0 <= i < len(flow)]
        if contenders:
            selected = min(contenders, key=lambda i: abs(times[i] - t))
            if abs(times[selected] - t) <= .15:
                est = flow[selected]
                segments[1 if vx > 0 else -1].append((abs(est['vx'] - vx), est['vx'] * vx > 0))
                continue
        segments[1 if vx > 0 else -1].append(None)
    by_direction = {}
    for name, sign in [('forward', 1), ('reverse', -1)]:
        eligible = segments[sign]
        matched = [entry for entry in eligible if entry is not None]
        by_direction[name] = {
            'eligible': len(eligible), 'matched': len(matched),
            'coverage': len(matched) / len(eligible) if eligible else None,
            'correct_sign': sum(right_sign for _, right_sign in matched),
            'median_absolute_surge_error_m_s': statistics.median(e for e, _ in matched) if matched else None,
        }
    return {'directions': by_direction, 'topic_samples': dict(Counter(r['topic'] for r in observations)),
            'forward_class_ids': dict(Counter(str(h['id']) for r in observations
                if r['topic'] == '/mongla/vision/forward/detections' for h in r['results'])),
            'downward_class_ids': dict(Counter(str(h['id']) for r in observations
                if r['topic'] == '/mongla/vision/downward/detections' for h in r['results'])),
            'zero_quality_samples': sum(r.get('quality') == 0 for r in observations)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('drive_csv', type=Path)
    parser.add_argument('observations', type=Path)
    args = parser.parse_args()
    with args.drive_csv.open() as source:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(source)]
    observations = [json.loads(line) for line in args.observations.read_text().splitlines()]
    result = score(rows, observations)
    gates = []
    for values in result['directions'].values():
        gates.append(values['eligible'] >= MIN_SAMPLES and values['coverage'] >= MIN_COVERAGE
                     and values['correct_sign'] == values['matched']
                     and values['median_absolute_surge_error_m_s'] <= MAX_MEDIAN_ERROR_M_S)
    result['simulated_axial_gate_passed'] = all(gates)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if all(gates) else 1)


if __name__ == '__main__':
    main()

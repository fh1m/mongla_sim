#!/usr/bin/env python3
"""Load the staged RoboSub mechanisms in DART and check anchored load response."""

import argparse
import json
import math
import os
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

from defusedxml import ElementTree as SafeET


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive', type=Path, required=True)
    parser.add_argument('--world-library', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True, help='empty private directory')
    parser.add_argument('--omit-load', action='store_true', help='must fail the motion checks')
    args = parser.parse_args()
    out = args.output.resolve(strict=True)
    require(not any(out.iterdir()), 'use an empty evidence directory')
    os.environ.update(GZ_PARTITION=f'mongla-articulation-{os.getpid()}', GZ_IP='127.0.0.1')
    sys.path.append(str(args.world_library.resolve(strict=True)))
    from gz.math7 import Vector3d
    from gz.sim8 import Link, Model, TestFixture, World, world_entity
    from mongla_sim_worlds.archive import stage_course

    receipt = stage_course(args.archive, out, 'robosub26_full', articulated=True)
    sdf = ET.Element('sdf', version='1.10')
    world = ET.SubElement(sdf, 'world', name='articulation_probe')
    # Zero gravity isolates the joint and anchor from uncertain wet trim; this
    # test is not a validation of the archived prop's underwater coefficients.
    ET.SubElement(world, 'gravity').text = '0 0 0'
    physics = ET.SubElement(world, 'physics', name='bounded', type='dart')
    ET.SubElement(physics, 'max_step_size').text = '0.005'
    ET.SubElement(physics, 'real_time_factor').text = '0'
    ET.SubElement(world, 'plugin', filename='gz-sim-physics-system', name='gz::sim::systems::Physics')
    scene = SafeET.parse(out / 'scenery.sdf', forbid_dtd=True).getroot()
    if scene is None:
        raise ValueError('staged scenery is empty')
    selected = {'robosub_gate': ('divider', 'top_bar', 1),
                'robosub_slalom': ('pipe_left', 'pipe_left_anchor', 0)}
    cases = {}
    for prop in receipt['props']:
        name = prop['name']
        if name not in receipt['articulated_instances']:
            continue
        element = scene.find(f"model[@name='{name}']")
        if element is None:
            raise ValueError(f'missing staged model: {name}')
        world.append(element)
        cases[name] = selected[prop['model']]
    require(set(cases) == {'gate', 'slalom_1', 'slalom_2', 'slalom_3'}, 'expected full RoboSub mechanism inventory')
    path = out / 'mechanisms.sdf'
    ET.ElementTree(sdf).write(path, encoding='utf-8', xml_declaration=True)

    links, origin, measures = {}, {}, {}

    def pre(info, ecm):
        if not links:
            owner = World(world_entity(ecm))
            for name, (moving, anchor, axis) in cases.items():
                model = Model(owner.model_by_name(ecm, name))
                link, fixed = (Link(model.link_by_name(ecm, n)) for n in (moving, anchor))
                require(link.valid(ecm) and fixed.valid(ecm), f'{name}: missing link')
                links[name] = (link, fixed, axis)
                measures[name] = {'max_angle_rad': 0., 'max_anchor_drift_m': 0.}
        if not args.omit_load and 20 <= info.iterations < 60:
            for link, _, axis in links.values():
                moment = Vector3d(1, 0, 0) if axis == 0 else Vector3d(0, 1, 0)
                link.add_world_wrench(ecm, Vector3d(0, 0, 0), moment)

    def post(_info, ecm):
        for name, (link, fixed, axis) in links.items():
            rot = link.world_pose(ecm).rot()
            value = rot.roll() if axis == 0 else rot.pitch()
            pos = fixed.world_pose(ecm).pos()
            initial, pin = origin.setdefault(name, (value, pos))
            delta = abs(math.remainder(value - initial, math.tau))
            data = measures[name]
            data['max_angle_rad'] = max(data['max_angle_rad'], delta)
            data['max_anchor_drift_m'] = max(data['max_anchor_drift_m'], (pos - pin).length())
            data['final_angle_rad'] = delta

    fixture = TestFixture(str(path))
    fixture.on_pre_update(pre)
    fixture.on_post_update(post)
    fixture.finalize()
    require(fixture.server().run(True, 240, False), 'Gazebo did not finish the mechanism probe')
    for name, data in measures.items():
        data['passes'] = (0.03 <= data['max_angle_rad'] <= 1.25 and data['max_anchor_drift_m'] < 0.001)
    result = {'load_omitted': args.omit_load, 'step_s': 0.005, 'torque_Nm': 0 if args.omit_load else 1,
              'observations': measures, 'passed': measures.keys() == cases.keys() and all(d['passes'] for d in measures.values())}
    (out / 'result.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result['passed'] else 1)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Step a local Gazebo Harmonic/DART vehicle fixture and check all signed station loads.

Synthetic neutral displacement, centered CG/CB, no drag, current or contacts. Inputs
are newtons, not ESC/RPM commands. The added-mass axial case is a solver oracle,
not a fitted coefficient. Uses fixed Gz sim steps with no ROS or hardware access.
"""
import argparse
import csv
import math
import os
from pathlib import Path
import tempfile
from xml.etree import ElementTree as ET

import yaml


DT = 0.002
RHO = 1000.0
FORCE_N = 2.0
SURGE_ADDED_MASS_KG = 3.0
LOAD_ITERATION = 4
# Harmonic 8.15.0 exposed the response at either of two consecutive post-step
# samples. Require the whole impulse by the next iteration, never over two steps.
LAST_RESPONSE_ITERATION = LOAD_ITERATION + 1


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def vector_text(values):
    return ' '.join(str(v) for v in values)


def add_model(world, name, index, mass, inertia, added_mass):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'pose').text = f'{2 * index} 0 -10 0 0 0'
    link = ET.SubElement(model, 'link', name='body')
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'mass').text = str(mass)
    tensor = ET.SubElement(inertial, 'inertia')
    for key, value in zip(('ixx', 'iyy', 'izz'), inertia, strict=True):
        ET.SubElement(tensor, key).text = str(value)
    if added_mass:
        ET.SubElement(ET.SubElement(inertial, 'fluid_added_mass'), 'xx').text = str(added_mass)
    # The only collision is an immersed analytic displaced volume, with no other
    # contacts in this world. It is not the vehicle's unknown wetted boundary.
    collision = ET.SubElement(link, 'collision', name='neutral_volume')
    box = ET.SubElement(ET.SubElement(collision, 'geometry'), 'box')
    ET.SubElement(box, 'size').text = vector_text((0.4, 0.16, mass / (RHO * 0.4 * 0.16)))


def axis_of_rpy(rpy):
    r, p, y = rpy
    sr, cr, sp, cp, sy, cy = (math.sin(r), math.cos(r), math.sin(p),
                             math.cos(p), math.sin(y), math.cos(y))
    return cy*sp*cr + sy*sr, sy*sp*cr - cy*sr, cp*cr


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--omit-load', action='store_true',
                        help='negative control: retain expectations but suppress injection')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    local = root / '.local'
    local.mkdir(exist_ok=True, mode=0o700)
    out = Path(tempfile.mkdtemp(prefix='vehicle-wrench.', dir=local))
    os.environ['GZ_PARTITION'] = f'mongla-vehicle-wrench-{os.getpid()}'
    os.environ['GZ_IP'] = '127.0.0.1'
    # Import transport-backed bindings only after selecting the local partition.
    from gz.math7 import Vector3d
    from gz.sim8 import Link, Model, TestFixture, world_entity

    canonical = yaml.safe_load((root / 'src/mongla_description/model/vehicle.yaml').read_text())
    body = canonical['body']
    mass = body['nominal_mass']
    a, b, c = (body[key] / 2 for key in ('length', 'width', 'height'))
    inertia = (mass*(b*b+c*c)/5, mass*(a*a+c*c)/5, mass*(a*a+b*b)/5)
    sdf = ET.Element('sdf', version='1.11')
    world = ET.SubElement(sdf, 'world', name='vehicle_wrench_probe')
    ET.SubElement(world, 'gravity').text = '0 0 -9.81'
    physics = ET.SubElement(world, 'physics', name='fixed_step', type='dart')
    ET.SubElement(physics, 'max_step_size').text = str(DT)
    ET.SubElement(physics, 'real_time_factor').text = '0'
    ET.SubElement(world, 'plugin', filename='gz-sim-physics-system', name='gz::sim::systems::Physics')
    buoyancy = ET.SubElement(world, 'plugin', filename='gz-sim-buoyancy-system',
                             name='gz::sim::systems::Buoyancy')
    ET.SubElement(buoyancy, 'uniform_fluid_density').text = str(RHO)
    cases = {'idle': (Vector3d(0, 0, 0), Vector3d(0, 0, 0), 0.0)}
    for name, station in canonical['stations'].items():
        pos = Vector3d(*station['xyz'])
        for sign, label in ((1, 'positive'), (-1, 'negative')):
            f = Vector3d(*axis_of_rpy(station['rpy'])) * (sign * FORCE_N)
            cases[f'{name}_{label}'] = (f, pos.cross(f), 0.0)
    cases['axial_added_mass'] = (Vector3d(FORCE_N, 0, 0), Vector3d(0, 0, 0), SURGE_ADDED_MASS_KG)
    for i, (name, (_, _, added_mass)) in enumerate(cases.items()):
        add_model(world, name, i, mass, inertia, added_mass)
    scene = out / 'wrenches.sdf'
    ET.indent(sdf)
    ET.ElementTree(sdf).write(scene, encoding='utf-8', xml_declaration=True)
    print(f'Fixture: {scene}', flush=True)

    link_map, samples = {}, {}

    def pre_step(info, ecm):
        if not link_map:
            # World/model discovery uses the test fixture ECM, never transport or hardware discovery.
            from gz.sim8 import World
            w = World(world_entity(ecm))
            for name in cases:
                model = Model(w.model_by_name(ecm, name))
                link = Link(model.link_by_name(ecm, 'body'))
                require(link.valid(ecm), f'missing dynamical link: {name}')
                link.enable_velocity_checks(ecm)
                link_map[name] = link
        if not args.omit_load and not info.paused and info.iterations == LOAD_ITERATION:
            for name, link in link_map.items():
                f, moment, _ = cases[name]
                attitude = link.world_pose(ecm).rot()
                link.add_world_wrench(ecm, attitude.rotate_vector(f), attitude.rotate_vector(moment))

    def post_step(info, ecm):
        if LOAD_ITERATION - 1 <= info.iterations <= LAST_RESPONSE_ITERATION + 1:
            samples[info.iterations] = {
                name: (link.world_linear_velocity(ecm), link.world_angular_velocity(ecm))
                for name, link in link_map.items()}

    fixture = TestFixture(str(scene))
    fixture.on_pre_update(pre_step)
    fixture.on_post_update(post_step)
    fixture.finalize()
    require(fixture.server().run(True, LAST_RESPONSE_ITERATION + 1, False), 'Gazebo run failed')
    max_linear, max_angular = 0.0, 0.0
    response_phases = set()
    trace = []

    def components(vector):
        return vector.x(), vector.y(), vector.z()

    for name, (f, torque, added_mass) in cases.items():
        v0, w0 = samples[LOAD_ITERATION - 1][name]
        v1, w1 = samples[LAST_RESPONSE_ITERATION][name]
        v2, w2 = samples[LAST_RESPONSE_ITERATION + 1][name]
        require(v0.length() < 1e-8 and w0.length() < 1e-8,
                f'{name}: not neutral before load: v {v0}; w {w0}, {w1}, {w2}')
        desired_v = Vector3d(f.x() / (mass + added_mass), f.y() / mass, f.z() / mass)
        desired_w = Vector3d(torque.x() / inertia[0], torque.y() / inertia[1], torque.z() / inertia[2])
        measured_v = (v1 - v0) / DT
        measured_w = (w1 - w0) / DT
        e_v = (measured_v - desired_v).length()
        e_w = (measured_w - desired_w).length()
        max_linear, max_angular = max(max_linear, e_v), max(max_angular, e_w)
        require(e_v < 1e-3 and e_w < 1e-3,
                f'{name}: mismatch: {e_v:g} m/s², {e_w:g} rad/s²; velocities {v0}, {v1}, {v2}')
        require((v2-v1).length() < 1e-5 and (w2-w1).length() < 1e-5,
                f'{name}: impulse did not clear after one step')
        if name != 'idle':
            vm, wm = samples[LOAD_ITERATION][name]
            if (vm-v0).length() < 1e-8 and (wm-w0).length() < 1e-8:
                response_phases.add(1)
            else:
                require((vm-v1).length() < 1e-5 and (wm-w1).length() < 1e-5,
                        f'{name}: wrench response appears split over multiple steps')
                response_phases.add(0)
        trace.append((mass, *inertia, added_mass, *components(f), *components(torque),
                      *components(measured_v), *components(measured_w)))
        if name in ('axial_positive', 'axial_added_mass'):
            print(f'{name}: surge acceleration {measured_v.x():.6f} m/s²')
    trace_file = out / 'accelerations.csv'
    with trace_file.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(('mass_kg', 'ixx_kg_m2', 'iyy_kg_m2', 'izz_kg_m2', 'surge_added_kg',
                         'fx_n', 'fy_n', 'fz_n', 'mx_nm', 'my_nm', 'mz_nm',
                         'ax_m_s2', 'ay_m_s2', 'az_m_s2', 'alphax_rad_s2',
                         'alphay_rad_s2', 'alphaz_rad_s2'))
        writer.writerows(trace)
    print(f'Acceleration trace: {trace_file}')
    print(f'PASS: {len(cases)} cases, max acceleration errors {max_linear:.3g} m/s², '
          f'{max_angular:.3g} rad/s²; one-step loads cleared; '
          f'observed response lags {sorted(response_phases)} steps')


if __name__ == '__main__':
    main()

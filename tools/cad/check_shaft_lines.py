#!/usr/bin/env python3
"""Check the pinned STEP shaft lines against the credential-free proxy (requires PyYAML)."""
import argparse
import itertools
import json
import math
from pathlib import Path

import yaml

STEP_SHA256 = 'fb40ca91c049cd775404469b8e07210a1bba38f2d2957cabf4bce9238b1b7575'
LINE_TOLERANCE_M = 2e-6  # Proxy anchors rounded to micrometres; not a manufacturing tolerance.
ANGLE_TOLERANCE_RAD = 1e-5


def require(condition, message):
    if not condition:
        raise ValueError(message)


def cad_to_flu(v):
    return -v[1], v[0], v[2]


def subtract(a, b):
    return tuple(x-y for x, y in zip(a, b, strict=True))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y*w-z*v, z*u-x*w, x*v-y*u


def axis_of_rpy(rpy):
    r, p, y = rpy
    sr, cr, sp, cp, sy, cy = (math.sin(r), math.cos(r), math.sin(p),
                             math.cos(p), math.sin(y), math.cos(y))
    return cy*sp*cr + sy*sr, sy*sp*cr - cy*sr, cp*cr


def cylinder(part, radius_m):
    matches = [face for face in part['cylinders']
               if abs(face['radius_m'] - radius_m) < 1e-8]
    require(matches, f"{part['path']}: no cylinder of {radius_m:g} m radius")
    point, axis = matches[0]['axis_point_m'], matches[0]['axis_direction']
    for face in matches:
        other_axis = face['axis_direction']
        require(abs(math.hypot(*other_axis) - 1) < 1e-10 and
                math.hypot(*cross(axis, other_axis)) < ANGLE_TOLERANCE_RAD and
                math.hypot(*cross(subtract(face['axis_point_m'], point), axis)) < LINE_TOLERANCE_M,
                f"{part['path']}: cylinder faces at {radius_m:g} m are not coaxial")
    return point, axis


def match_lines(sources, candidates):
    """Match unoriented lines globally; reject missing, shared or ambiguous matches."""
    matches = {}
    for name, (point, axis) in sources.items():
        eligible = []
        for candidate, (other_point, other_axis) in candidates.items():
            sine = math.hypot(*cross(axis, other_axis))
            distance = math.hypot(*cross(subtract(other_point, point), axis))
            if sine < ANGLE_TOLERANCE_RAD and distance < LINE_TOLERANCE_M:
                eligible.append((candidate, distance))
        require(len(eligible) == 1, f'{name}: expected one matching line, got {len(eligible)}')
        matches[name] = eligible[0]
    require(len({candidate for candidate, _ in matches.values()}) == len(candidates) == len(matches),
            'expected a one-to-one shaft-line map')
    return matches


def make_animated_review(directory, proxy_urdf, leaves, matches, axial_origin, proxy_origin):
    """Keep the installed TF tree; replace the geometry with private, posed STEP meshes."""
    from xml.etree import ElementTree as ET

    from defusedxml import ElementTree as SafeET
    import numpy as np
    from scipy.spatial.transform import Rotation

    def xyz(values):
        return ' '.join(f'{float(value):.16g}' for value in values)

    def child(node, tag):
        element = node.find(tag)
        if element is None:
            raise ValueError(f'missing {tag} in {node.tag}')
        return element

    robot = SafeET.parse(proxy_urdf, forbid_dtd=True).getroot()
    if robot is None or robot.tag != 'robot':
        raise ValueError('expected an expanded URDF')
    robot.set('name', 'mongla_private_animated_visual_only')
    links = {link.attrib['name']: link for link in robot.findall('link')}
    joints = {joint.attrib['name']: joint for joint in robot.findall('joint')}
    for link in links.values():
        for element in list(link):
            link.remove(element)  # Inertia/collisions are not part of a visual review.
    cad_rotation = Rotation.from_euler('z', math.pi / 2)
    cad_translation = np.asarray(proxy_origin) - np.asarray(axial_origin)
    rotors = {key: name for name, (key, _) in matches.items()}
    require(len(rotors) == 7, 'expected seven separately animated rotor meshes')
    for leaf in leaves:
        key = tuple(leaf['path'])
        name = 'occ-' + '-'.join(map(str, key))
        mesh = directory / (name + '.stl')
        require(mesh.is_file() and mesh.resolve().parent == directory,
                f'{name}: expected mesh inside the private review')
        if key in rotors:
            station = rotors[key]
            mount = joints[station + '_mount']
            spin = joints[station + '_spin']
            require(mount.attrib['type'] == 'fixed' and
                    child(mount, 'parent').attrib['link'] == 'base_link' and
                    child(mount, 'child').attrib['link'] == child(spin, 'parent').attrib['link'] and
                    spin.attrib['type'] == 'continuous' and spin.find('origin') is None and
                    tuple(map(float, child(spin, 'axis').attrib['xyz'].split())) == (0, 0, 1),
                    f'{station}: unexpected installed mount/spin convention')
            origin = child(mount, 'origin')
            mount_pos = np.asarray(origin.attrib['xyz'].split(), dtype=float)
            mount_rot = Rotation.from_euler('xyz', list(map(float, origin.attrib['rpy'].split())))
            shaft_point, shaft_direction = cylinder(leaf, .0381)
            mesh_axis = cad_rotation.apply(shaft_direction)
            joint_axis = mount_rot.apply((0, 0, 1))
            residual = math.hypot(*np.cross(cad_rotation.apply(shaft_point) + cad_translation - mount_pos,
                                           joint_axis))
            require(residual < LINE_TOLERANCE_M and
                    math.hypot(*np.cross(joint_axis, mesh_axis)) < ANGLE_TOLERANCE_RAD,
                    f'{station}: installed joint does not match CAD line')
            # Inverse joint rest pose: world-posed CAD coordinates -> rotor frame.
            local_rotation = mount_rot.inv() * cad_rotation
            translation = mount_rot.inv().apply(cad_translation - mount_pos)
            parent = links[child(spin, 'child').attrib['link']]
            material = 'prop_cyan'
        else:
            local_rotation, translation = cad_rotation, cad_translation
            parent, material = links['base_link'], 'top_plate'
        # SciPy warns on non-unique Euler solutions, not invalid rotations. Verify
        # the serialized Euler triple reconstructs the intended rotation at a pole.
        import warnings
        with warnings.catch_warnings():
            warnings.filterwarnings('ignore', message='Gimbal lock detected.*', category=UserWarning)
            rpy = local_rotation.as_euler('xyz')
        require(np.allclose(Rotation.from_euler('xyz', rpy).as_matrix(), local_rotation.as_matrix(),
                            atol=1e-12, rtol=0), 'could not represent mesh rotation in URDF')
        visual = ET.SubElement(parent, 'visual', name=name)
        ET.SubElement(visual, 'origin', xyz=xyz(translation), rpy=xyz(rpy))
        ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh', filename=mesh.as_uri(),
                      scale='0.001 0.001 0.001')
        ET.SubElement(visual, 'material', name=material)
    ET.indent(robot)
    output = directory / 'animated.urdf'
    with output.open('xb') as file:
        ET.ElementTree(robot).write(file, encoding='utf-8', xml_declaration=True)
    print('Generated private visual-only URDF with seven independently rotating STEP occurrences.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path)
    parser.add_argument('--vehicle', type=Path, default=Path(__file__).resolve().parents[2] /
                        'src/mongla_description/model/vehicle.yaml')
    parser.add_argument('--animate-from', type=Path,
                        help='expanded preview URDF; create animated.urdf in the private mesh directory')
    args = parser.parse_args()
    report = json.loads(args.report.read_text(encoding='utf-8'))
    require(report['source_sha256'] == STEP_SHA256, 'expected the pinned review export')
    root, = report['roots']
    leaves = root['leaves']
    require(len(leaves) == len({tuple(part['path']) for part in leaves}) == 72,
            'expected 72 unique occurrence paths')
    extent = [root['bbox_m'][i+3] - root['bbox_m'][i] for i in range(3)]
    require(math.dist(extent, (0.31951276, 0.702, 0.17109232)) < LINE_TOLERANCE_M,
            'placed STEP spans changed; check units and placements')
    for i, fn in enumerate(itertools.chain([min]*3, [max]*3)):
        require(abs(root['bbox_m'][i] - fn(part['bbox_m'][i] for part in leaves)) < LINE_TOLERANCE_M,
                'leaf union does not match root bounds')

    propellers = {tuple(p['path']): p for p in leaves if p['name'].startswith('T200-THRUSTER-R1')}
    propeller_axes = {key: cylinder(p, .0381) for key, p in propellers.items()}
    motor_axes = {tuple(p['path']): cylinder(p, .0045) for p in leaves
                  if p['name'].startswith('A2212')}
    require(len(propeller_axes) == len(motor_axes) == 7, 'expected seven motors and seven propellers')
    require(all(p['solid_count'] == 1 for p in propellers.values()),
            'expected each propeller to be a single separate solid')
    motor_matches = match_lines(propeller_axes, motor_axes)
    require(sum(len(path) > 2 for path in propeller_axes) == 1, 'expected one nested propeller')
    require(all(propeller[:-1] == motor[:-1] for propeller, (motor, _) in motor_matches.items()),
            'a propeller/motor pair is split across assembly nodes')

    # Check relative station placement under the stated bow/up convention. Register
    # on the axial mount anchor; this does not independently certify the body datum.
    axial, = [key for key, (_, axis) in propeller_axes.items() if abs(axis[1]) > .99]
    axial_origin = cad_to_flu([row[3] for row in propellers[axial]['transform_m'][:3]])
    proxy = yaml.safe_load(args.vehicle.read_text(encoding='utf-8'))['stations']
    proxy_origin = proxy['axial']['xyz']
    cad_relative = {key: (subtract(cad_to_flu(point), axial_origin), cad_to_flu(axis))
                    for key, (point, axis) in propeller_axes.items()}
    proxy_relative = {key: (subtract(s['xyz'], proxy_origin), axis_of_rpy(s['rpy']))
                      for key, s in proxy.items()}
    proxy_matches = match_lines(proxy_relative, cad_relative)
    print('PASS: pinned STEP, 72 unique leaves and root/leaf bounds agreement')
    for name, (key, residual) in proxy_matches.items():
        print(f'PASS: {name}: proxy-to-propeller {residual*1e6:.2f} µm; '
              f'propeller-to-motor {motor_matches[key][1]*1e6:.2f} µm')
    print('Checks relative unoriented shaft lines only, not force application points, sign, or wiring.')
    if args.animate_from:
        private = Path(__file__).resolve().parents[2] / '.local'
        report_path = args.report.resolve()
        directory = report_path.with_name(report_path.name + '.review')
        require(directory.resolve() == directory and directory.is_relative_to(private),
                'animated output must stay inside the private review')
        make_animated_review(directory, args.animate_from, leaves, proxy_matches,
                             axial_origin, proxy_origin)


if __name__ == '__main__':
    main()

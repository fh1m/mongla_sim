#!/usr/bin/env python3
"""Verify the installed description, including its assets and all signed unit wrenches."""
import math
from pathlib import Path
import struct
from defusedxml import ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory
from model.geometry import unit_wrench

# Expected from the assembly shaft-line hypothesis, FLU and +joint-Z, NOT wiring.
# Each entry is [force direction; signed moment about base_link].
EXPECTED = {
    'axial': (1, 0, 0, 0, 0, 0),
    'tunnel_fore_sway': (0, 1, 0, .001061, 0, .178359),
    'tunnel_aft_sway': (0, -1, 0, -.001061, 0, .174699),
    'tunnel_fore_heave': (0, 0, -1, 0, .2595, 0),
    'tunnel_aft_heave': (0, 0, 1, 0, .2595, 0),
    'outboard_port': (0, 0, -1, -.115571, .003222, 0),
    'outboard_starboard': (0, 0, 1, -.115941, -.002383, 0),
}


def triple(element, key):
    values = tuple(float(v) for v in element.attrib[key].split())
    assert len(values) == 3
    return values


def main():
    share = Path(get_package_share_directory('mongla_description'))
    model = str(share / 'urdf/mongla.urdf.xacro')
    for case, expected_mass in [('nominal', 10.2), ('light', 8.0), ('heavy', 13.6)]:
        urdf = ET.fromstring(xacro.process(model, mappings={'mass_case': case}))
        masses = urdf.findall('.//mass')
        assert len(masses) == 1 and float(masses[0].attrib['value']) == expected_mass
        inertia = urdf.find('.//inertia')
        assert inertia is not None
        moments = [float(inertia.attrib[key]) for key in ('ixx', 'iyy', 'izz')]
        assert all(0 < moment < sum(moments)-moment for moment in moments)
        joints = {joint.attrib['name']: joint for joint in urdf.findall('joint')}
        assert {name for name, j in joints.items() if j.attrib['type'] == 'continuous'} == {
            name + '_spin' for name in EXPECTED}
        for name, expected in EXPECTED.items():
            fixed = joints[name + '_mount']
            rotor = joints[name + '_spin']
            parent, axis = rotor.find('parent'), rotor.find('axis')
            assert parent is not None and parent.attrib['link'] == name + '_shroud'
            assert axis is not None and triple(axis, 'xyz') == (0, 0, 1)
            assert fixed.attrib['type'] == 'fixed'
            origin = fixed.find('origin')
            assert origin is not None
            roll, pitch, yaw = triple(origin, 'rpy')
            sr, cr, sp, cp, sy, cy = (math.sin(roll), math.cos(roll), math.sin(pitch),
                                     math.cos(pitch), math.sin(yaw), math.cos(yaw))
            direction = (cy*sp*cr + sy*sr, sy*sp*cr - cy*sr, cp*cr)
            got = unit_wrench(triple(origin, 'xyz'), direction)
            assert max(abs(a-b) for a,b in zip(got, expected)) < 1e-8, (name, got, expected)
        for mesh in urdf.findall('.//mesh'):
            uri = mesh.attrib['filename']
            assert uri.startswith('package://mongla_description/meshes/')
            data = (share / uri.removeprefix('package://mongla_description/')).read_bytes()
            count, = struct.unpack_from('<I', data, 80)
            assert len(data) == 84 + 50 * count and count > 0 and not data.startswith(b'solid')
        print(f'PASS: {case} inertia, seven signed wrench columns, binary meshes')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Build a neutral, surge-loaded variant of the camera ingress fixture.

The cameras are fixture mounts. The force is synthetic; no actuator, mission,
calibrated optics or physical transport is used.
"""
import argparse
import json
import math
import random
from pathlib import Path
from xml.etree import ElementTree as ET

from defusedxml import ElementTree as SafeET
import yaml

from probe_vehicle_wrenches import add_model, RHO


FORCE_X_N = 0.24


def add_flow_fixture(world, downward, out):
    # A seeded non-periodic pattern gives the planar tracker held-out corners.
    # Shapes are below the gate and do not contact the moving body.
    surface = ET.SubElement(world, 'model', name='fixture_floor_features')
    ET.SubElement(surface, 'static').text = 'true'
    link = ET.SubElement(surface, 'link', name='floor_features')
    rng = random.Random(91)
    for i in range(160):
        x, y = rng.uniform(-.9, 1.9), rng.uniform(-.95, .95)
        visual = ET.SubElement(link, 'visual', name=f'F{i}')
        ET.SubElement(visual, 'pose').text = f'{x:.5f} {y:.5f} -0.008 0 0 {rng.uniform(-3.14, 3.14):.5f}'
        box = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = '0.024 0.041 0.002'
        material = ET.SubElement(visual, 'material')
        shade = rng.uniform(.1, .9)
        for term in ('ambient', 'diffuse'):
            ET.SubElement(material, term).text = f'{shade} {shade} {shade} 1'
    width = int(downward.findtext('camera/image/width') or '0')
    height = int(downward.findtext('camera/image/height') or '0')
    hfov = float(downward.findtext('camera/horizontal_fov') or '0')
    if min(width, height, hfov) <= 0:
        raise ValueError('could not derive fixture intrinsics')
    f = width / 2 / math.tan(hfov / 2)
    calibration = {'applies_to': ['downward'], 'medium': 'air',
                   'image_width': width, 'image_height': height,
                   'camera_matrix': [[f, 0, width/2], [0, f, height/2], [0, 0, 1]],
                   'distortion_coefficients': [0.0]*5,
                   'method': 'generated from Gazebo ideal pinhole FOV; fixture only'}
    with (out / 'pinhole-calibration.json').open('x', encoding='utf-8') as stream:
        json.dump(calibration, stream, indent=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--flow-fixture', action='store_true')
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    root = here.parents[1]
    if not args.output.resolve().is_relative_to(root / '.local'):
        parser.error('write fixture output under the workspace .local directory')
    with (root / 'src/mongla_description/model/vehicle.yaml').open() as stream:
        body = yaml.safe_load(stream)['body']
    tree = SafeET.parse(here / 'dual_camera.sdf', forbid_dtd=True)
    world = tree.find('world')
    if world is None:
        raise ValueError('source camera world not found')
    original = world.find("model[@name='rig']")
    if original is None:
        raise ValueError('source rig not found')
    mass = body['nominal_mass']
    a, b, c = (body[key] / 2 for key in ('length', 'width', 'height'))
    inertia = (mass*(b*b+c*c)/5, mass*(a*a+c*c)/5, mass*(a*a+b*b)/5)
    add_model(world, 'moving_rig', 0, mass, inertia, 0)
    model = world.find("model[@name='moving_rig']")
    if model is None or (pose := model.find('pose')) is None or (link := model.find('link')) is None:
        raise ValueError('could not create immersed model and body')
    pose.text = '0 0 1 0 0 0'
    for camera in original.findall('link/sensor'):
        link.append(camera)
    if args.flow_fixture:
        downward = link.find("sensor[@name='downward']")
        if downward is None:
            raise ValueError('downward camera not found')
        add_flow_fixture(world, downward, args.output.parent)
    world.remove(original)
    # Set one source for each force: neutral hydrostatics and a constant surge input.
    buoyancy = ET.SubElement(world, 'plugin', filename='gz-sim-buoyancy-system',
                             name='gz::sim::systems::Buoyancy')
    ET.SubElement(buoyancy, 'uniform_fluid_density').text = str(RHO)
    wrench = ET.SubElement(world, 'plugin', filename='gz-sim-apply-link-wrench-system',
                           name='gz::sim::systems::ApplyLinkWrench')
    force = ET.SubElement(wrench, 'persistent')
    for name, value in [('entity_name', 'moving_rig'), ('entity_type', 'model'),
                        ('force', f'{FORCE_X_N} 0 0')]:
        ET.SubElement(force, name).text = value
    odom = ET.SubElement(model, 'plugin', filename='gz-sim-odometry-publisher-system',
                         name='gz::sim::systems::OdometryPublisher')
    for name, value in [('odom_topic', '/backend_probe/moving_truth'),
                        ('odom_publish_frequency', '25'), ('dimensions', '3')]:
        ET.SubElement(odom, name).text = value
    ET.indent(tree)
    with args.output.open('xb') as stream:
        tree.write(stream, encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    main()

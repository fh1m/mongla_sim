#!/usr/bin/env python3
"""Installed Gazebo server for the passive pool and seven-station Mongla model.

fixture: bounded axial regression without water. pool_drive: leased manual RPM,
neutral-buoyancy prior, native gravity/drag/IMU and ideal water pressure. Neither
profile executes firmware or reads hardware. All numerical loads are synthetic.
"""
import argparse
import copy
import csv
import hashlib
import json
import math
import os
import re
import subprocess
import sys
import threading
import time
from pathlib import Path
from xml.etree import ElementTree as ET

from defusedxml import ElementTree as SafeET
from PIL import Image

PIN = 'f836cf73d64e94b5533a92309b80c11890f2017e'
LEGACY = 'src/duburi_sim_worlds/'
DT = .002
CAMERAS = ('forward', 'downward', 'overview', 'rotor')
SAMPLES = (.8, 4.8, 5.5, 9.2, 10.8)


def sample_times(camera):
    return (*SAMPLES, 4.9) if camera == 'rotor' else SAMPLES


def need(value, label):
    if not value:
        raise RuntimeError(label)
    return value


def put(parent, tag, text=None, **attrs):
    elm = ET.SubElement(parent, tag, attrs)
    if text is not None:
        elm.text = str(text)
    return elm


def find(node, path):
    child = node.find(path)
    if child is None:
        raise ValueError(f'missing {path} within {node.tag}')
    return child


def legacy(repo, path, manifest):
    data = subprocess.check_output(['git', '-C', str(repo), 'show', f'{PIN}:{LEGACY}{path}'])
    manifest[LEGACY + path] = hashlib.sha256(data).hexdigest()
    return data


def localize_materials(repo, node, out, manifest):
    for child in node.iter():
        text = child.text or ''
        if text.startswith('model://'):
            name = text.removeprefix('model://')
            need(re.fullmatch(r'robosub_textures/[a-z_]+\.png', name), f'unexpected asset: {text}')
            asset = out / Path(name).name
            if not asset.exists():
                asset.write_bytes(legacy(repo, 'models/' + name, manifest))
            child.text = str(asset)
        elif child.tag in {'uri', 'albedo_map', 'normal_map', 'roughness_map', 'metalness_map'}:
            raise ValueError(f'unapproved archive resource: {text}')


def add_camera(link, name, pose):
    sensor = put(link, 'sensor', name=name, type='camera')
    put(sensor, 'pose', pose)
    put(sensor, 'topic', f'/drive_pool/{name}')
    put(sensor, 'update_rate', 20)
    put(sensor, 'always_on', 'true')
    camera = put(sensor, 'camera')
    put(camera, 'horizontal_fov', 1.10)
    image = put(camera, 'image')
    put(image, 'width', 640)
    put(image, 'height', 360)
    put(image, 'format', 'R8G8B8')
    clip = put(camera, 'clip')
    put(clip, 'near', .04)
    put(clip, 'far', 30)


def apply_private_visuals(robot, review, repo, manifest):
    """Import only reviewed appearances, never inertials, joints, plugins or collisions."""
    review = review.resolve(strict=True)
    need(review.is_relative_to(repo.resolve()/'.local/private-cad') and review.name=='animated.urdf',
         'private visual overlay must be an animated review under .local/private-cad')
    data=review.read_bytes(); cad=SafeET.fromstring(data,forbid_dtd=True)
    manifest['private_visual_urdf']=hashlib.sha256(data).hexdigest()
    def signature(node): return (node.tag, sorted(node.attrib.items()), [signature(c) for c in node])
    need([signature(j) for j in robot.findall('joint')]==[signature(j) for j in cad.findall('joint')],
         'private overlay joint frames differ from installed description')
    for m in cad.findall('material'):
        if re.fullmatch(r'cad_color_\d+',m.attrib['name']):
            rgba=list(map(float,find(m,'color').attrib['rgba'].split())); need(len(rgba)==4 and all(0<=x<=1 for x in rgba),'invalid CAD color')
            robot.append(copy.deepcopy(m))
    occurrences=set(); assets={}; prop_links={j.find('child').attrib['link'] for j in robot.findall("joint[@type='continuous']")}
    for link in robot.findall('link'):
        name=link.attrib['name']; source=find(cad,f"link[@name='{name}']")
        visuals=source.findall('visual')
        leaves={v.attrib['name'].split('_c')[0] for v in visuals}; need(not occurrences.intersection(leaves),'occurrence split across links'); occurrences.update(leaves)
        need(len(leaves)==(65 if name=='base_link' else 1 if name in prop_links else 0),'wrong private visual count: '+name)
        for old in link.findall('visual'): link.remove(old)
        for v in visuals:
            mesh=find(v,'geometry/mesh'); occurrence=v.attrib['name']; need(re.fullmatch(r'occ-(?:\d+-)*\d+(?:_c\d+)?',occurrence),'bad occurrence name')
            asset=(review.parent/(occurrence+'.stl')).resolve(strict=True); uri=mesh.attrib['filename']
            need(asset.parent==review.parent and uri==asset.as_uri() and uri not in assets and
                 mesh.get('scale')=='0.001 0.001 0.001','invalid private mesh location, duplicate or units')
            assets[uri]=asset; manifest[occurrence]=hashlib.sha256(asset.read_bytes()).hexdigest()
            link.append(copy.deepcopy(v))
    need(len(occurrences)==72,'missing assembly occurrences')
    return assets


def add_urdf_visual(link, urdf, pose, share, colors, name, private_assets):
    origin = urdf.find('origin')
    xyz = origin.get('xyz', '0 0 0') if origin is not None else '0 0 0'
    rpy = origin.get('rpy', '0 0 0') if origin is not None else '0 0 0'
    visual = put(link, 'visual', name=name)
    attrs = {'relative_to': pose} if pose else {}
    put(visual, 'pose', f'{xyz} {rpy}', **attrs)
    g = put(visual, 'geometry')
    shape, = find(urdf, 'geometry')
    form = put(g, shape.tag)
    if shape.tag == 'mesh':
        filename = shape.attrib['filename'].removeprefix('package://mongla_description/')
        if filename in private_assets:
            asset=private_assets[filename]
            put(form,'scale',shape.attrib['scale'])
        else:
            asset = (share / filename).resolve()
            need(asset.is_relative_to(share.resolve()) and asset.is_file(), f'bad mesh: {filename}')
        put(form, 'uri', str(asset))
    elif shape.tag == 'box':
        put(form, 'size', shape.attrib['size'])
    elif shape.tag == 'cylinder':
        put(form, 'radius', shape.attrib['radius'])
        put(form, 'length', shape.attrib['length'])
    else:
        raise ValueError(shape.tag)
    color = colors[find(urdf, 'material').attrib['name']]
    material = put(visual, 'material')
    put(material, 'ambient', color)
    put(material, 'diffuse', color)


# ENU starts in the same archived pool. The control lane leaves the gate
# outside the nominal legs and gives the longer westbound leg headroom.
COURSE_STARTS = {'gate': (-3., .70), 'control': (1.5, 2.6)}


def fixture_scenery(repo, out, manifest):
    def parse_archive(path):
        # Legacy comments contain XML-forbidden double hyphens. Strip comments
        # from these pinned blobs only, then parse with DTDs/entities forbidden.
        data = re.sub(rb'<!--.*?-->', b'', legacy(repo, path, manifest), flags=re.DOTALL)
        return SafeET.fromstring(data, forbid_dtd=True)

    old = parse_archive('worlds/rs_task_gate.world')
    gate = find(parse_archive('models/robosub_gate/model.sdf'), 'model')
    find(gate, 'static').text = 'true'
    put(gate, 'pose', '-1 0 0 0 0 0')
    # Retain the passive gate geometry; no tethers/buoyancy/plugin behavior.
    for child in list(gate):
        if child.tag not in {'link', 'static', 'pose'} or child.get('name', '').startswith('mooring'):
            gate.remove(child)
    pool = find(old, "world/model[@name='robosub_pool']")
    pool.remove(find(pool, "link[@name='water_surface']"))
    for node in (pool, gate):
        need(not any(elm.tag in {'plugin', 'include'} for elm in node.iter()),
             'unexpected dependency in passive archive geometry')
        localize_materials(repo, node, out, manifest)

    # Original high-contrast floor marker; fixture aid, not a competition prop.
    floor = find(pool, "link[@name='floor']")
    stripe = put(floor, 'visual', name='fixture_stripe')
    put(stripe, 'pose', '-1.7 .7 .018 0 0 0')
    put(put(put(stripe, 'geometry'), 'box'), 'size', '.14 .95 .006')
    put(put(stripe, 'material'), 'diffuse', '1 .35 .01 1')
    scenery = ET.Element('scenery')
    scenery.extend([*old.findall('world/light')[:2], pool, gate])
    return scenery


def make_scene(repo, share, out, water=False, private_review=None, spawn_z=-.82, course='gate',
               *, articulated=False):
    manifest = {}
    if course in COURSE_STARTS:
        spawn_x, spawn_y = COURSE_STARTS[course]
        roll = pitch = yaw = 0.
        scenery = fixture_scenery(repo, out, manifest)
        overview_pose = '-1.6 -3.6 1.2 0 .43 1.57'
    else:
        from mongla_sim_worlds.archive import stage_course

        receipt = stage_course(repo, out, course, articulated=articulated)
        spawn_x, spawn_y, _, roll, pitch, yaw = receipt['source_start']
        manifest.update(receipt['inputs_sha256'])
        scenery = SafeET.parse(out / 'scenery.sdf', forbid_dtd=True).getroot()
        if scenery is None:
            raise ValueError('missing staged course scenery')
        # Bird's-eye survey of the entire layout; the onboard views follow Mongla.
        overview_pose = '0 0 26 0 1.5707963267948966 1.5707963267948966'
    sdf = ET.Element('sdf', version='1.10')
    world = put(sdf, 'world', name='mongla_pool_smoke')
    put(world, 'gravity', '0 0 -9.80665' if water else '0 0 0')
    p = put(world, 'physics', name='bounded', type='dart')
    put(p, 'max_step_size', DT)
    put(p, 'real_time_factor', 1)
    for filename, name in [('physics', 'Physics'), ('scene-broadcaster', 'SceneBroadcaster'), ('sensors', 'Sensors')]:
        plugin = put(world, 'plugin', filename=f'gz-sim-{filename}-system', name=f'gz::sim::systems::{name}')
        if filename == 'sensors':
            put(plugin, 'render_engine', 'ogre2')
    if water:
        put(world, 'plugin', filename='gz-sim-imu-system', name='gz::sim::systems::Imu')
    world.extend(scenery)
    if world.find('scene') is None:
        scene = put(world, 'scene')
        put(scene, 'ambient', '0.65 0.65 0.65 1')
        put(scene, 'background', '0.08 0.26 0.4 1')
    overview = put(world, 'model', name='fixture_view')
    put(overview, 'static', 'true')
    add_camera(put(overview, 'link', name='view'), 'overview', overview_pose)

    raw = subprocess.check_output(['xacro', str(share / 'urdf/mongla.urdf.xacro'),
                                   f'model_file:={share / "model/vehicle.yaml"}'])
    (out / 'installed.urdf').write_bytes(raw)
    urdf = SafeET.fromstring(raw, forbid_dtd=True)
    private_assets = apply_private_visuals(urdf,private_review,repo,manifest) if private_review else {}
    if private_assets: ET.ElementTree(urdf).write(out/'assembly.urdf',encoding='utf-8',xml_declaration=True)
    colors = {m.attrib['name']: find(m, 'color').attrib['rgba'] for m in urdf.findall('material')}
    links = {l.attrib['name']: l for l in urdf.findall('link')}
    model = put(world, 'model', name='mongla')
    put(model, 'pose', f'{spawn_x} {spawn_y} {spawn_z} {roll} {pitch} {yaw}')
    body = put(model, 'link', name='pressure_body')
    inertia_urdf = find(links['pressure_body'], 'inertial')
    mass = float(find(inertia_urdf, 'mass').attrib['value'])
    inertial = put(body, 'inertial')
    rotor_mass = .001  # numerical rotor links, not measured motor or prop mass
    put(inertial, 'mass', mass - 7*rotor_mass)
    # Center the fixture CG on the axial shaft for a surge-only oracle. The
    # provisional description CG is intentionally not used in this test plant.
    cg = find(inertia_urdf, 'origin').attrib['xyz'] if water else '0 0 0'
    put(inertial, 'pose', cg + ' 0 0 0')
    if water:
        imu = put(body, 'sensor', name='board_imu', type='imu')
        put(imu, 'always_on', 'true')
        put(imu, 'update_rate', 100)
        put(imu, 'topic', '/mongla_sim/board/imu')
        # Synthetic drag coefficients, not measured A2212/hull parameters.
        hydro = put(model, 'plugin', filename='gz-sim-hydrodynamics-system',
                    name='gz::sim::systems::Hydrodynamics')
        put(hydro, 'link_name', 'pressure_body')
        for term, linear, quadratic in [('xU', -1.5, -5.), ('yV', -3., -18.), ('zW', -3., -18.),
                                        ('kP', -.05, -.05), ('mQ', -.25, -.2), ('nR', -.25, -.2)]:
            put(hydro, term, linear)
            put(hydro, term + 'abs' + term[1], quadratic)
    tensor = put(inertial, 'inertia')
    for k, v in find(inertia_urdf, 'inertia').attrib.items():
        put(tensor, k, v)
    add_camera(body, 'forward', '.40 0 0 0 0 0')
    add_camera(body, 'downward', '0 0 -.09 0 1.5707963267948966 0')
    downward = find(body, "sensor[@name='downward']/camera")
    width = int(need(downward.findtext('image/width'), 'missing camera width'))
    height = int(need(downward.findtext('image/height'), 'missing camera height'))
    hfov = float(need(downward.findtext('horizontal_fov'), 'missing camera fov'))
    focal = width / (2 * math.tan(hfov / 2))
    (out / 'downward-pinhole.json').write_text(json.dumps({
        'applies_to': ['downward'], 'medium': 'air', 'image_width': width, 'image_height': height,
        'camera_matrix': [[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]],
        'distortion_coefficients': [0.0] * 5, 'method': 'Gazebo ideal pinhole; not a wet calibration',
    }, indent=2) + '\n')
    add_camera(body, 'rotor', '.58 0 0 0 0 3.141592653589793')
    for j, v in enumerate(links['pressure_body'].findall('visual')+links['base_link'].findall('visual')):
        add_urdf_visual(body, v, '', share, colors, f'body_{j}',private_assets)
    for j, obj in enumerate(links['pressure_body'].findall('collision')):
        col = put(body, 'collision', name=f'hull_{j}')
        origin = obj.find('origin')
        if origin is not None:
            put(col, 'pose', origin.get('xyz', '0 0 0') + ' ' + origin.get('rpy', '0 0 0'))
        put(put(put(col, 'geometry'), 'box'), 'size', find(obj, 'geometry/box').attrib['size'])
    mounts = {}
    for j in urdf.findall('joint'):
        name = j.attrib['name']
        if not name.endswith('_mount') or name == 'body_mount':
            continue
        child = find(j, 'child').attrib['link']
        origin = j.find('origin')
        mount = put(model, 'frame', name=name, attached_to='pressure_body')
        xyz = origin.attrib['xyz'] if origin is not None else '0 0 0'
        rpy = origin.attrib['rpy'] if origin is not None else '0 0 0'
        put(mount, 'pose', f'{xyz} {rpy}')
        for i, v in enumerate(links[child].findall('visual')):
            add_urdf_visual(body, v, name, share, colors, f'{child}_{i}',private_assets)
        if child.endswith('_shroud'):
            mounts[name.removesuffix('_mount')] = (name, xyz, rpy)
    need(len(mounts) == 7, 'seven mount frames required')
    for j in urdf.findall("joint[@type='continuous']"):
        name = j.attrib['name']
        mount = mounts[name.removesuffix('_spin')][0]
        child = find(j, 'child').attrib['link']
        rotor = put(model, 'link', name=child)
        put(rotor, 'pose', '0 0 0 0 0 0', relative_to=mount)
        it = put(rotor, 'inertial')
        put(it, 'mass', rotor_mass)
        inertia = put(it, 'inertia')
        for k in ('ixx', 'iyy', 'izz'):
            put(inertia, k, '5e-7')
        for i, v in enumerate(links[child].findall('visual')):
            add_urdf_visual(rotor, v, '', share, colors, f'prop_{i}',private_assets)
        joint = put(model, 'joint', name=name, type='revolute')
        put(joint, 'parent', 'pressure_body')
        put(joint, 'child', child)
        axis = put(joint, 'axis')
        put(axis, 'xyz', find(j, 'axis').attrib['xyz'])
        limit = put(axis, 'limit')
        put(limit, 'lower', -1e8)
        put(limit, 'upper', 1e8)
        put(limit, 'effort', 1e6)
    ET.indent(sdf)
    xml = out / 'pool.sdf'
    ET.ElementTree(sdf).write(xml, encoding='utf-8', xml_declaration=True)
    (out / 'assets.json').write_text(json.dumps({'archive': PIN, 'inputs_sha256': manifest,
        'vehicle_model_sha256': hashlib.sha256((share / 'model/vehicle.yaml').read_bytes()).hexdigest(),
        'installed_urdf_sha256': hashlib.sha256(raw).hexdigest(), 'world_sha256': hashlib.sha256(xml.read_bytes()).hexdigest()}, indent=2))
    return xml, mounts, mass


def drive_station(ecm, body, joint, attitude, arm, axis, demand, rpm, apply):
    # One actuator state feeds both the joint animation and signed load.
    target = demand if abs(demand) > 25 else 0.
    rpm += (target-rpm) * -math.expm1(-DT/.28)
    load = 4 * (rpm / 180.) * abs(rpm / 180.)
    joint.set_velocity(ecm, [rpm * math.tau / 60])
    if apply:
        force = axis * load
        body.add_world_wrench(ecm, attitude.rotate_vector(force), attitude.rotate_vector(arm.cross(force)))
    return rpm, load


def run(out, scene, mounts, omit_load):
    from gz.math7 import Quaterniond, Vector3d
    from gz.msgs10.image_pb2 import Image as GzImage
    from gz.sim8 import Joint, Link, Model, TestFixture, World, world_entity
    from gz.transport13 import Node

    lock = threading.Lock()
    frames = {}
    transport = Node()

    def record(name, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        for t in sample_times(name):
            if t <= stamp < t + (.10 if name == 'rotor' else .15):
                with lock:
                    frames.setdefault((name, t), msg)

    for name in CAMERAS:
        transport.subscribe(GzImage, f'/drive_pool/{name}', lambda msg, name=name: record(name, msg))

    plant = None
    rpm = 0.
    records = []
    _, xyz, rpy = mounts['axial']
    r = Vector3d(*map(float, xyz.split()))
    d = Quaterniond(*map(float, rpy.split())).rotate_vector(Vector3d(0, 0, 1))

    def pre(info, ecm):
        nonlocal plant, rpm, demand, thrust
        if plant is None:
            world = World(world_entity(ecm))
            model = Model(world.model_by_name(ecm, 'mongla'))
            body = Link(model.link_by_name(ecm, 'pressure_body'))
            body.enable_velocity_checks(ecm)
            joints = {s: Joint(model.joint_by_name(ecm, s + '_spin')) for s in mounts}
            for joint in joints.values():
                need(joint.valid(ecm), 'missing simulated rotor joint')
                joint.enable_velocity_check(ecm)
            plant = body, joints
        if info.paused:
            return
        t = info.sim_time.total_seconds()
        demand = 180. if 1 <= t < 5 else -220. if 5 <= t < 10 else 0.
        # Test-only RPM intentionally slow enough to see the propeller in captures.
        body, joints = plant
        rpm, thrust = drive_station(ecm, body, joints['axial'], body.world_pose(ecm).rot(),
                                    r, d, demand, rpm, not omit_load)
        for name, joint in joints.items():
            if name != 'axial':
                joint.set_velocity(ecm, [0.])

    def post(info, ecm):
        if info.iterations % 10 or info.paused or plant is None:
            return
        body, joints = plant
        pose, velocity = body.world_pose(ecm), body.world_linear_velocity(ecm)
        if pose is not None and velocity is not None:
            actual = joints['axial'].velocity(ecm)
            if actual:
                records.append((info.sim_time.total_seconds(), demand, rpm, actual[0]*60/math.tau,
                                0. if omit_load else thrust, pose.pos().x(), pose.pos().y(), pose.pos().z(), velocity.x()))

    demand = thrust = 0.
    fixture = TestFixture(str(scene))
    fixture.on_pre_update(pre)
    fixture.on_post_update(post)
    fixture.finalize()
    wall_start = time.monotonic()
    need(fixture.server().run(True, int(11/DT), False), 'Gazebo run failed')
    (out / 'timing.json').write_text(json.dumps({'server_wall_s': time.monotonic() - wall_start}))
    with (out / 'drive.csv').open('x', newline='') as stream:
        w = csv.writer(stream)
        w.writerow(('sim_s', 'demand_rpm', 'model_rpm', 'joint_rpm', 'applied_N', 'x_m', 'y_m', 'z_m', 'vx_m_s'))
        w.writerows(records)
    captured = {}
    with lock:
        for (name, t), msg in frames.items():
            image = Image.frombytes('RGB', (msg.width, msg.height), msg.data, 'raw', 'RGB', msg.step, 1)
            image.save(out / f'{name}-{t:.1f}.png')
            captured[f'{name}/{t}'] = msg.header.stamp.sec + msg.header.stamp.nsec*1e-9
    (out / 'frames.json').write_text(json.dumps(captured, indent=2))
    near = lambda t: min(records, key=lambda row: abs(row[0]-t))
    idle, forward, reverse, coast = (near(t) for t in (.8, 4.8, 9.2, 10.8))
    need(len(records) > 500, 'missing dynamics samples')
    need(abs(idle[-1]) < .02, 'nonzero idle surge')
    need(forward[-1] > 1.0 and forward[5] > -1, f'did not cross gate in forward motion: {forward}')
    need(reverse[-1] < -.2, f'no physical reversal: {reverse}')
    need(forward[3] > 100 and reverse[3] < -100 and abs(coast[3]) < 20, 'rotor did not follow signed profile')
    need(max(abs(row[6]-.7) for row in records) < .08 and max(abs(row[7]+.82) for row in records) < .08,
         'unexpected lateral or vertical motion')
    need(len(captured) == sum(len(sample_times(name)) for name in CAMERAS),
         f'missing camera frames: {captured}')
    for name in CAMERAS:
        pngs = [out / f'{name}-{t:.1f}.png' for t in sample_times(name)]
        need(len({hashlib.sha256(p.read_bytes()).digest() for p in pngs}) >= 4, f'frozen {name} camera')
    need((out / 'rotor-4.8.png').read_bytes() != (out / 'rotor-4.9.png').read_bytes(),
         'forward rotor close-ups are identical')
    print(f'PASS: signed axial drive, gate crossing, reverse/coast and {len(captured)} simulator images')


def run_pool_drive(out, scene, mounts, mass, duration):
    """Continuous manual plant, initially idle. Intentionally independent of firmware."""
    import sys
    # -I omits even the trusted installed scripts directory. Never import from the asset/run directory.
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from importlib import import_module
    from typing import Any
    demands = import_module('station_drive').demands
    from gz.math7 import Quaterniond, Vector3d
    from gz.msgs10.fluid_pressure_pb2 import FluidPressure
    from gz.msgs10.image_pb2 import Image as GzImage
    from gz.sim8 import Joint, Link, Model, TestFixture, World, world_entity
    from gz.transport13 import Node

    transport = Node()
    barometer = transport.advertise('/mongla_sim/board/pressure', FluidPressure)
    last_capture = {}
    capture_lock = threading.Lock()
    (out/'captures.csv').write_text('image,sim_ns\n')
    def capture(name, msg):
        second = msg.header.stamp.sec
        scheduled = second % 2 == 0 if second <= 20 else 0 < duration and second % 5 == 0
        if scheduled and last_capture.get(name) != second:
            last_capture[name] = second
            filename = f'{name}-{second:03d}.png'
            Image.frombytes('RGB', (msg.width, msg.height), msg.data, 'raw', 'RGB', msg.step, 1).save(out/filename)
            with capture_lock, (out/'captures.csv').open('a') as f:
                csv.writer(f).writerow((filename, second*10**9 + msg.header.stamp.nsec))
    for name in CAMERAS:
        transport.subscribe(GzImage, f'/drive_pool/{name}', lambda msg, n=name: capture(n, msg))
    axes = {n: (Vector3d(*map(float, xyz.split())), Quaterniond(*map(float, rpy.split())).rotate_vector(
            Vector3d(0, 0, 1))) for n, (_, xyz, rpy) in mounts.items()}
    state = dict.fromkeys(axes, 0.)
    loads = state.copy()
    command = {}
    body = None
    joints = {}
    with (out / 'drive.csv').open('x', buffering=1) as stream:
        trace = csv.writer(stream)
        trace.writerow(['sim_s', 'monotonic_s', 'x_m', 'y_m', 'z_m', 'roll_rad', 'pitch_rad', 'yaw_rad',
                        'vx_world_m_s', 'vy_world_m_s', 'vz_world_m_s', *[f'{n}_{k}' for n in axes for k in
                        ('demand_rpm', 'model_rpm', 'joint_rpm', 'force_N')]])
        def tick(info, ecm):
            nonlocal body, command
            if body is None:
                model = Model(World(world_entity(ecm)).model_by_name(ecm, 'mongla'))
                body = Link(model.link_by_name(ecm, 'pressure_body'))
                body.enable_velocity_checks(ecm)
                for n in axes:
                    joint = Joint(model.joint_by_name(ecm, n + '_spin'))
                    need(joint.valid(ecm), f'missing station {n}')
                    joint.enable_velocity_check(ecm)
                    joints[n] = joint
            if info.paused:
                command = {}
                return
            now = time.monotonic()
            if info.iterations % 10 == 1:
                try:
                    health = json.loads((out / 'sensors.json').read_text())
                    need(health['fresh'] and 0 <= now - health['checked_monotonic_s'] < .35, 'camera lease stale')
                    command = demands(json.loads((out / 'manual.json').read_text()), out.name, axes, now)
                except (OSError, KeyError, ValueError, TypeError, RuntimeError):
                    command = {}
            pose = body.world_pose(ecm)
            rot, pos = pose.rot(), pose.pos()
            if info.iterations % 25 == 0 and not (out / 'fault-drop-pressure').exists():
                # A run-local fault can withhold samples without altering their values,
                # the IMU, the cameras, or the plant state.
                # Ideal colocated port, still fresh water (1000 kg/m³), surface z=0 ENU.
                sample: Any = FluidPressure()  # fields generated by the installed protobuf runtime
                sample.pressure = 101325. + 1000.*9.80665*max(0., -pos.z())
                stamp = round(info.sim_time.total_seconds()*1e9)
                sample.header.stamp.sec, sample.header.stamp.nsec = divmod(stamp, 10**9)
                entry = sample.header.data.add(); entry.key = 'frame_id'; entry.value.append('pressure_body')
                barometer.publish(sample)
            # Provisional neutral displacement m/rho, CB at link origin, CG below it.
            # Linear waterline clipping across a 0.17 m slab, NOT a sealed CAD volume.
            fraction = min(1., max(0., .5 - pos.z()/.17))
            body.add_world_wrench(ecm, Vector3d(0, 0, mass*9.80665*fraction), Vector3d(0, 0, 0))
            for n, (arm, axis) in axes.items():
                state[n], loads[n] = drive_station(ecm, body, joints[n], rot, arm, axis,
                                                   command.get(n, 0.), state[n], True)
            velocity = body.world_linear_velocity(ecm)
            if velocity is not None and info.iterations % 25 == 0:
                trace.writerow([info.sim_time.total_seconds(), now, pos.x(), pos.y(), pos.z(), rot.roll(),
                                rot.pitch(), rot.yaw(), velocity.x(), velocity.y(), velocity.z(),
                                *[v for n in axes for v in (command.get(n, 0.), state[n],
                                  joints[n].velocity(ecm)[0]*60/math.tau, loads[n])]])
        fixture = TestFixture(str(scene))
        fixture.on_pre_update(tick)
        fixture.finalize()
        started = time.monotonic()
        count = 0
        while duration == 0 or count < round(duration/DT):
            if (out / 'stop-requested').exists():
                return  # do not restart Gazebo after the launch supervisor requests stop
            steps = 250 if duration == 0 else min(250, round(duration/DT)-count)
            need(fixture.server().run(True, steps, False), 'pool drive server stopped unexpectedly')
            count += steps
        (out / 'timing.json').write_text(json.dumps({'server_wall_s': time.monotonic()-started, 'sim_s': count*DT}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', choices=['fixture', 'pool_drive'], default='fixture')
    parser.add_argument('--seconds', type=float, default=0.)
    parser.add_argument('--spawn-z', type=float, default=-.82, help='pool spawn datum in metres, ENU')
    parser.add_argument('--course', default='gate')
    parser.add_argument('--articulated-props', action='store_true')
    parser.add_argument('--world-library', type=Path, help='installed worlds package search path')
    parser.add_argument('--archive', type=Path, required=True)
    parser.add_argument('--description', type=Path, required=True)
    parser.add_argument('--private-review', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--omit-load', action='store_true', help='negative control, must fail the crossing assertion')
    args = parser.parse_args()
    out = args.output.resolve(strict=True)
    need(os.environ.get('GZ_IP') == '127.0.0.1' and os.environ.get('GZ_PARTITION'),
         'explicit loopback Gazebo partition required')
    water = args.profile == 'pool_drive'
    need(-1.5 <= args.spawn_z <= -.05 and (water or args.spawn_z == -.82), 'invalid spawn depth')
    need(water or args.course == 'gate', 'the bounded fixture requires the gate course')
    need(not args.articulated_props or (water and args.course not in COURSE_STARTS),
         'articulated props require a live competition course')
    if args.course not in COURSE_STARTS:
        if args.world_library is None:
            parser.error('an installed worlds package path is required for competition courses')
        sys.path.append(str(args.world_library.resolve(strict=True)))
    scene, mounts, mass = make_scene(args.archive, args.description, out, water, args.private_review, args.spawn_z,
                                     args.course, articulated=args.articulated_props)
    if water:
        need(not args.omit_load and math.isfinite(args.seconds) and args.seconds >= 0, 'invalid manual profile')
        run_pool_drive(out, scene, mounts, mass, args.seconds)
    else:
        run(out, scene, mounts, args.omit_load)


if __name__ == '__main__':
    main()

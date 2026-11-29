"""Materialize pinned course geometry and selected mechanical joints; never run archive code."""

import hashlib
import json
import math
import re
import subprocess
from pathlib import Path
from xml.etree import ElementTree as ET

from defusedxml import ElementTree as SafeET

from .catalog import ARCHIVE_PACKAGE, ARCHIVE_PIN, COURSES, PROPS

RESOURCE = re.compile(
    r'model://((?:robosub_textures|sauvc_textures)/[a-z0-9_]+\.png|'
    r'robosub_meshes/meshes/(?:crate_wall|torpedo_plate)\.obj)'
)
RESOURCE_TAGS = {'uri', 'albedo_map', 'normal_map', 'roughness_map', 'metalness_map'}
EXCLUDED = {'plugin', 'joint', 'inertial', 'enable_wind'}
JOINT_TYPES = {'robosub_gate': 'revolute', 'robosub_slalom': 'universal'}
UNEXPECTED = {'include', 'sensor', 'actor', 'particle_emitter', 'script', 'model'}


class Archive:
    def __init__(self, repo, assets):
        self.repo = repo
        self.assets = assets.resolve()
        self.inputs = {}

    def read(self, path):
        path = ARCHIVE_PACKAGE + path
        data = subprocess.check_output(['git', '-C', str(self.repo), 'show', f'{ARCHIVE_PIN}:{path}'])
        self.inputs[path] = hashlib.sha256(data).hexdigest()
        return data

    def xml(self, path, tag):
        # A few pinned files contain XML-forbidden double hyphens in comments.
        root = SafeET.fromstring(re.sub(rb'<!--.*?-->', b'', self.read(path), flags=re.DOTALL), forbid_dtd=True)
        element = root.find(tag)
        if root.tag != 'sdf' or element is None:
            raise ValueError(f'expected SDF {tag} in {path}')
        return element

    def localize(self, node):
        for child in node.iter():
            text = (child.text or '').strip()
            if child.tag not in RESOURCE_TAGS and '://' not in text:
                continue
            match = RESOURCE.fullmatch(text)
            if not match:
                raise ValueError(f'unsupported archive resource: {text!r}')
            rel = match[1]
            asset = self.assets / rel
            if ARCHIVE_PACKAGE + 'models/' + rel not in self.inputs:
                asset.parent.mkdir(parents=True, exist_ok=True)
                with asset.open('xb') as stream:
                    stream.write(self.read('models/' + rel))
            child.text = str(asset)

    def prepare(self, model, joint_type=None):
        excluded = EXCLUDED - {'joint', 'inertial'} if joint_type else EXCLUDED
        for parent in list(model.iter()):
            for child in list(parent):
                if child.tag in excluded:
                    parent.remove(child)
        if any(child.tag in UNEXPECTED for child in model.iter() if child is not model):
            raise ValueError(f'unsupported executable or nested content in {model.get("name")}')
        static = model.find('static')
        if static is None:
            static = ET.SubElement(model, 'static')
        if joint_type:
            validate_joints(model, joint_type)
        static.text = 'false' if joint_type else 'true'
        self.localize(model)
        return model

    def prop(self, model_id, articulated=False):
        if model_id not in PROPS:
            raise ValueError(f'unknown archive prop: {model_id}')
        model = self.xml(f'models/{model_id}/model.sdf', 'model')
        return self.prepare(model, JOINT_TYPES.get(model_id) if articulated else None)


def validate_joints(model, joint_type):
    """Admit just the pinned, world-anchored mechanism, never a loose prop."""
    links = {link.attrib['name'] for link in model.findall('link')}
    parents = {}
    moving = 0
    for joint in model.findall('joint'):
        parent, child = joint.findtext('parent', ''), joint.findtext('child', '')
        kind = joint.get('type')
        if (kind not in ('fixed', joint_type) or child not in links or child in parents
                or (parent != 'world' and parent not in links) or (parent == 'world' and kind != 'fixed')):
            raise ValueError(f'invalid articulated prop joint: {joint.get("name")}')
        parents[child] = parent
        if kind == 'fixed':
            continue
        moving += 1
        for axis in ('axis', 'axis2') if kind == 'universal' else ('axis',):
            direction = tuple(map(float, joint.findtext(f'{axis}/xyz', '').split()))
            lower = float(joint.findtext(f'{axis}/limit/lower', 'nan'))
            upper = float(joint.findtext(f'{axis}/limit/upper', 'nan'))
            if (len(direction) != 3 or not math.isclose(math.hypot(*direction), 1.)
                    or not -math.pi <= lower < 0 < upper <= math.pi):
                raise ValueError(f'invalid articulated prop axis: {joint.get("name")}')
    if moving != 3 or parents.keys() != links:
        raise ValueError('incomplete articulated prop mechanism')
    for link in links:
        seen = set()
        while link != 'world':
            if link in seen:
                raise ValueError('unanchored articulated prop joint cycle')
            seen.add(link)
            link = parents[link]


def stage_course(repo: Path, out: Path, course: str, *, articulated=False):
    """Write scenery only. The plant inserts its own physics, sensors and vehicle."""
    if course not in COURSES:
        raise ValueError(f'unknown course: {course}')
    archive = Archive(repo, out / 'course-assets')
    source = archive.xml(f'worlds/{course}.world', 'world')
    if source.get('name') != course:
        raise ValueError('archive course name mismatch')
    pools = [m for m in source.findall('model') if m.get('name') in {'robosub_pool', 'sauvc_pool'}]
    if len(pools) != 1:
        raise ValueError('expected one known pool shell')
    pool, = pools
    surface = pool.find("link[@name='water_surface']")
    if surface is not None:
        pool.remove(surface)  # Keep the overview and onboard optical paths unobstructed.
    scene = ET.Element('scenery')
    scene.append(archive.prepare(pool))
    scene.extend(source.findall('light'))
    settings = source.find('scene')
    if settings is not None:
        appearance = ET.SubElement(scene, 'scene')
        appearance.extend(child for child in settings if child.tag in {'ambient', 'background'})
    names = {pool.attrib['name'], 'mongla', 'fixture_view'}
    spawn = None
    props = []
    mechanisms = []
    for include in source.findall('include'):
        if any(child.tag not in {'name', 'uri', 'pose'} or child.attrib for child in include):
            raise ValueError('unexpected archive include override')
        name = include.findtext('name', '')
        uri = include.findtext('uri', '')
        pose = include.findtext('pose', '')
        values = tuple(map(float, pose.split()))
        if (not re.fullmatch(r'[a-z][a-z0-9_]*', name) or name in names or not uri.startswith('model://')
                or len(values) != 6 or not all(map(math.isfinite, values))):
            raise ValueError(f'invalid archive placement: {name}, {uri}, {pose}')
        names.add(name)
        if uri == 'model://duburi_heavy':
            if spawn is not None:
                raise ValueError('multiple legacy vehicle starts')
            spawn = values
            continue
        model_id = uri.removeprefix('model://')
        model = archive.prop(model_id, articulated=articulated)
        if articulated and model_id in JOINT_TYPES:
            mechanisms.append(name)
        model.set('name', name)
        placement = model.find('pose')
        if placement is None:
            placement = ET.SubElement(model, 'pose')
        placement.text = pose
        scene.append(model)
        props.append({'name': name, 'model': model_id, 'pose': values})
    if spawn is None:
        raise ValueError('missing archive vehicle start')
    if articulated and not mechanisms:
        raise ValueError('this course has no admitted RoboSub articulated props')
    ET.indent(scene)
    path = out / 'scenery.sdf'
    ET.ElementTree(scene).write(path, encoding='utf-8', xml_declaration=True)
    receipt = {'archive': ARCHIVE_PIN, 'course': course, 'pool': pool.attrib['name'], 'source_start': spawn,
               'props': props, 'prop_mode': 'anchored_articulation' if articulated else 'passive_static',
               'articulated_instances': mechanisms, 'inputs_sha256': archive.inputs,
               'scenery_sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
    (out / 'course.json').write_text(json.dumps(receipt, indent=2) + '\n')
    return receipt

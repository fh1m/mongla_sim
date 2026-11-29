"""Check the complete pinned catalog and enforce the scenery-only boundary."""

import hashlib
import subprocess
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
from mongla_sim_worlds.archive import (
    EXCLUDED,
    RESOURCE_TAGS,
    UNEXPECTED,
    Archive,
    stage_course,
    validate_joints,
)
from mongla_sim_worlds.catalog import ARCHIVE_PACKAGE, ARCHIVE_PIN, COURSES, PROPS

REPO = Path(__file__).resolve().parents[3]


@pytest.fixture(scope='module')
def archive_paths():
    result = subprocess.run(['git', '-C', str(REPO), 'ls-tree', '-r', '--name-only', ARCHIVE_PIN,
                             ARCHIVE_PACKAGE], capture_output=True, text=True, check=False)
    if result.returncode:
        pytest.skip('pinned archive not present; fetch archive/pixhawk-jetson to exercise asset tests')
    return [Path(path) for path in result.stdout.splitlines()]


def test_catalog_inventory(archive_paths):
    assert set(COURSES) == {path.stem for path in archive_paths if path.suffix == '.world'}
    assert PROPS == {path.parent.name for path in archive_paths if path.name == 'model.sdf'} - {'robosub_meshes'}


@pytest.mark.parametrize('course', COURSES)
def test_stage_course(tmp_path, archive_paths, course):
    receipt = stage_course(REPO, tmp_path, course)
    assert receipt['archive'] == ARCHIVE_PIN
    source = Archive(REPO, tmp_path / 'unused').xml(f'worlds/{course}.world', 'world')
    root = ET.parse(tmp_path / 'scenery.sdf').getroot()
    assert all(node.tag not in EXCLUDED | (UNEXPECTED - {'model'}) for node in root.iter())
    models = {model.attrib['name']: model for model in root.findall('model')}
    assert len(models) == len(source.findall('include'))  # One pool instead of the retired vehicle.
    assert 'duburi' not in models and 'mongla' not in models
    for entry in source.findall('include'):
        name = entry.findtext('name')
        if name == 'duburi':
            assert receipt['source_start'] == tuple(map(float, entry.findtext('pose').split()))
        else:
            assert models[name].findtext('pose') == entry.findtext('pose')
    for model in models.values():
        assert model.findtext('static') == 'true'
    for child in root.iter():
        if child.tag in RESOURCE_TAGS:
            file = Path(child.text)
            relative = file.relative_to(tmp_path / 'course-assets')
            expected = receipt['inputs_sha256'][ARCHIVE_PACKAGE + 'models/' + relative.as_posix()]
            assert hashlib.sha256(file.read_bytes()).hexdigest() == expected


@pytest.mark.parametrize('prop', sorted(PROPS))
def test_passive_prop(tmp_path, archive_paths, prop):
    model = Archive(REPO, tmp_path / 'assets').prop(prop)
    assert model.get('name') == prop and model.findtext('static') == 'true'
    assert model.find('.//visual') is not None
    assert all(node.tag not in EXCLUDED | UNEXPECTED for node in model.iter() if node is not model)


def test_refusals(tmp_path):
    with pytest.raises(ValueError, match='unknown course'):
        stage_course(REPO, tmp_path, '../rs_task_gate')
    archive = Archive(REPO, tmp_path / 'assets')
    with pytest.raises(ValueError, match='unknown archive prop'):
        archive.prop('duburi_heavy')
    for uri in ('https://example.invalid/pool.png', 'model://robosub_textures/../outside.png'):
        with pytest.raises(ValueError, match='unsupported archive resource'):
            archive.localize(ET.fromstring(f'<material><albedo_map>{uri}</albedo_map></material>'))
    with pytest.raises(ValueError, match='unsupported executable'):
        archive.prepare(ET.fromstring('<model><link><sensor/></link></model>'))


def test_articulated_course_preserves_only_pinned_mechanisms(tmp_path, archive_paths):
    receipt = stage_course(REPO, tmp_path, 'robosub26_full', articulated=True)
    scene = ET.parse(tmp_path / 'scenery.sdf').getroot()
    moving = {m.attrib['name']: m for m in scene.findall('model') if m.findtext('static') == 'false'}
    assert set(receipt['articulated_instances']) == set(moving)
    assert receipt['prop_mode'] == 'anchored_articulation'
    assert not scene.findall('.//plugin')
    props = {p['name']: p['model'] for p in receipt['props']}
    assert {props[name] for name in moving} == {'robosub_gate', 'robosub_slalom'}
    archive = Archive(REPO, tmp_path / 'unused')
    for name, model in moving.items():
        source = archive.xml(f'models/{props[name]}/model.sdf', 'model')
        assert [ET.tostring(j).split() for j in model.findall('joint')] == [
            ET.tostring(j).split() for j in source.findall('joint')]


def test_articulation_refuses_a_detached_chain(tmp_path, archive_paths):
    archive = Archive(REPO, tmp_path / 'unused')
    gate = archive.xml('models/robosub_gate/model.sdf', 'model')
    validate_joints(gate, 'revolute')
    anchor = gate.find("joint[@name='gate_mooring']/parent")
    assert anchor is not None
    anchor.text = 'divider'  # Valid name, but closes a loop instead of reaching world.
    with pytest.raises(ValueError, match='unanchored'):
        validate_joints(gate, 'revolute')


def test_articulation_requires_a_known_mechanism(tmp_path, archive_paths):
    with pytest.raises(ValueError, match='no admitted'):
        stage_course(REPO, tmp_path, 'sauvc26_qualification', articulated=True)

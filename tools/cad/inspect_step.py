#!/usr/bin/env python3
"""Inspect private STEP with cadquery-ocp-novtk 7.9.3.1.1; no Onshape credentials.

Keep output private: this produces source labels, dimensions and exact placements.
STEPCAF transfers using OpenCascade's millimetre system; SI conversion is explicit.
No material assumptions: reported solid volume is neither mass nor displaced volume.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
from xml.etree import ElementTree as ET

# Optional CAD venv; the OCP wheel re-exports its extension symbols without stubs.
from OCP.Bnd import Bnd_Box  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.BRep import BRep_Tool  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.BRepAdaptor import BRepAdaptor_Surface  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.BRepBndLib import BRepBndLib  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.BRepGProp import BRepGProp  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.BRepMesh import BRepMesh_IncrementalMesh  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.GProp import GProp_GProps  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.GeomAbs import GeomAbs_Cylinder  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.IFSelect import IFSelect_RetDone  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.STEPCAFControl import STEPCAFControl_Reader  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.StlAPI import StlAPI_Writer  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.TDataStd import TDataStd_Name  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.TDF import TDF_Label, TDF_LabelSequence, TDF_Tool  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.TDocStd import TDocStd_Document  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.TopExp import TopExp_Explorer  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.TopLoc import TopLoc_Location  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.TopoDS import TopoDS  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool  # pyright: ignore[reportMissingImports, reportAttributeAccessIssue]


def label_name(label):
    name = TDataStd_Name()
    return name.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), name) else ''


def label_items(items):
    return (items.Value(i) for i in range(1, items.Length() + 1))


def shape_box(shape):
    box = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, box, False, False)
    if box.IsVoid():
        raise ValueError('STEP contains unexpected empty shape')
    return [value * 1e-3 for value in box.Get()]


def subshapes(shape, kind):
    explorer = TopExp_Explorer(shape, kind)
    while explorer.More():
        yield explorer.Current()
        explorer.Next()


def cylinder_faces(shape):
    for item in subshapes(shape, TopAbs_FACE):
        face = TopoDS.Face_s(item)
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() == GeomAbs_Cylinder:
            cylinder = surface.Cylinder()
            origin = cylinder.Location()
            direction = cylinder.Axis().Direction()
            yield {'radius_m': cylinder.Radius() * 1e-3,
                   'axis_point_m': [q * 1e-3 for q in (origin.X(), origin.Y(), origin.Z())],
                   'axis_direction': [direction.X(), direction.Y(), direction.Z()],
                   'face_bbox_m': shape_box(face)}


def placed_leaves(definition, parent_pose, path, instance_name=''):
    components = TDF_LabelSequence()
    if XCAFDoc_ShapeTool.GetComponents_s(definition, components):
        for i, component in enumerate(label_items(components), 1):
            referred = TDF_Label()
            if not XCAFDoc_ShapeTool.GetReferredShape_s(component, referred):
                raise ValueError(f'unresolved STEP component at {path}/{i}')
            local = XCAFDoc_ShapeTool.GetLocation_s(component)
            yield from placed_leaves(referred, parent_pose.Multiplied(local), (*path, i),
                                     label_name(component))
        return
    shape = XCAFDoc_ShapeTool.GetShape_s(definition)
    yield definition, parent_pose, path, instance_name, shape.Moved(parent_pose)


def describe_leaf(definition, parent_pose, path, instance_name, placed):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(placed, props)
    com = props.CentreOfMass()
    transform = parent_pose.Transformation()
    entry = TCollection_AsciiString()
    TDF_Tool.Entry_s(definition, entry)
    return {'path': path, 'name': label_name(definition), 'instance_name': instance_name,
            'definition_label': entry.ToCString(), 'cylinders': list(cylinder_faces(placed)),
            'solid_count': sum(1 for _ in subshapes(placed, TopAbs_SOLID)),
            'bbox_m': shape_box(placed), 'solid_volume_m3': props.Mass() * 1e-9,
            'solid_centroid_m': [value * 1e-3 for value in (com.X(), com.Y(), com.Z())],
            'transform_m': [[transform.Value(i, j) * (1e-3 if j == 4 else 1)
                              for j in range(1, 5)] for i in range(1, 4)] + [[0, 0, 0, 1]]}


def export_static_review(directory, placed):
    """Tessellate in posed CAD millimetres; URDF applies mm→m and CAD→FLU once."""
    directory.mkdir(mode=0o700)
    robot = ET.Element('robot', name='mongla_private_cad_review')
    link = ET.SubElement(robot, 'link', name='review_body')
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    # Diagnostic colors by part class, not CAD or production appearances.
    materials = {'hull': '0.68 0.73 0.79 1', 'propeller': '0.09 0.51 0.66 1',
                 'motor': '0.85 0.47 0.10 1', 'battery': '0.51 0.33 0.66 1'}
    for name, color in materials.items():
        ET.SubElement(ET.SubElement(robot, 'material', name=name), 'color', rgba=color)
    mesh_warnings = []
    for label, _, path, _, shape in placed:
        part = label_name(label)
        group = ('propeller' if part.startswith('T200') else 'motor' if part.startswith('A2212')
                 else 'battery' if part in {'bat1', 'bat2'} else 'hull')
        name = 'occ-' + '-'.join(map(str, path))
        f = directory / (name + '.stl')
        mesher = BRepMesh_IncrementalMesh(shape, .15, False, .25, False)
        if not mesher.IsDone():
            raise RuntimeError(f'tessellation failed at {name}')
        missing = sum(BRep_Tool.Triangulation_s(TopoDS.Face_s(face), TopLoc_Location()) is None
                      for face in subshapes(shape, TopAbs_FACE))
        if missing:
            mesh_warnings.append({'path': path, 'name': part, 'missing_face_meshes': missing})
        if not writer.Write(shape, str(f)):
            raise RuntimeError(f'STL write failed at {name}')
        visual = ET.SubElement(link, 'visual', name=name)
        # CAD→FLU is +90° about Z: x'=-y, y'=x. No simulation datum claim.
        ET.SubElement(visual, 'origin', rpy='0 0 1.5707963267948966')
        ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh', filename=f.as_uri(),
                      scale='0.001 0.001 0.001')
        ET.SubElement(visual, 'material', name=group)
    ET.indent(robot)
    ET.ElementTree(robot).write(directory / 'review.urdf', encoding='utf-8', xml_declaration=True)
    return mesh_warnings


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--static-review', action='store_true',
                        help='also create a private visual-only URDF and binary STL meshes')
    args = parser.parse_args()
    private = Path(__file__).resolve().parents[2] / '.local'
    output = args.output.resolve()
    if not output.is_relative_to(private):
        parser.error('output must stay under this workspace\'s ignored .local directory')
    if args.output.exists() or args.output.is_symlink():
        parser.error('refusing to overwrite an existing report')
    doc = TDocStd_Document(TCollection_ExtendedString('BinXCAF'))
    reader = STEPCAFControl_Reader()
    if reader.ReadFile(str(args.step)) != IFSelect_RetDone:
        raise RuntimeError('could not read STEP assembly')
    reader.ChangeReader().SetSystemLengthUnit(1.0)  # mm per internal unit
    if reader.Reader().SystemLengthUnit() != 1.0 or not reader.Transfer(doc):
        raise RuntimeError('could not transfer STEP assembly in millimetres')
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    result = {'source_sha256': hashlib.sha256(args.step.read_bytes()).hexdigest(), 'roots': []}
    placed = []
    for i, root in enumerate(label_items(roots), 1):
        root_shape = XCAFDoc_ShapeTool.GetShape_s(root)
        occurrences = list(placed_leaves(root, TopLoc_Location(), (i,)))
        placed.extend(occurrences)
        result['roots'].append({'name': label_name(root), 'bbox_m': shape_box(root_shape),
                                'leaves': [describe_leaf(*occurrence) for occurrence in occurrences]})
    if not placed:
        raise RuntimeError('STEP has no free assembly shapes')
    if args.static_review:
        result['review_mesh_warnings'] = export_static_review(output.with_name(output.name + '.review'), placed)
    # Refuse overwrite. This is private derived data, not part of the workspace release.
    payload = json.dumps(result, indent=2, allow_nan=False) + '\n'
    with open(args.output, 'x', encoding='utf-8',
              opener=lambda path, flags: os.open(path, flags, 0o600)) as file:
        file.write(payload)
    print(f'Inspected {sum(len(r["leaves"]) for r in result["roots"])} placed leaves')


if __name__ == '__main__':
    main()

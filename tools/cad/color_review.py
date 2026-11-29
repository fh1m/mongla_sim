"""Rebuild a shaft-verified private animated review with AP214 solid and face appearances."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import runpy
import tempfile
import xml.etree.ElementTree as ET
from OCP.BRep import BRep_Builder
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Quantity import Quantity_ColorRGBA, Quantity_TOC_sRGB
from OCP.TopoDS import TopoDS_Compound
from OCP.XCAFDoc import XCAFDoc_ColorSurf, XCAFDoc_ColorGen


def main():
    p=argparse.ArgumentParser(description=__doc__); p.add_argument('step',type=Path); p.add_argument('review',type=Path); a=p.parse_args()
    here=Path(__file__).resolve().parent; private=here.parents[1]/'.local/private-cad'; src=a.review.resolve(strict=True)
    assert src.is_relative_to(private) and src.name=='animated.urdf'
    sha=hashlib.sha256(a.step.read_bytes()).hexdigest(); assert sha==json.loads(src.parent.with_suffix('').read_text())['source_sha256']
    m=runpy.run_path(str(here/'inspect_step.py')); doc=m['TDocStd_Document'](m['TCollection_ExtendedString']('BinXCAF'))
    r=m['STEPCAFControl_Reader'](); r.SetColorMode(True); assert r.ReadFile(str(a.step))==m['IFSelect_RetDone']; r.ChangeReader().SetSystemLengthUnit(1.); assert r.Transfer(doc)
    D=m['XCAFDoc_DocumentTool']; colors=D.ColorTool_s(doc.Main()); roots=m['TDF_LabelSequence'](); D.ShapeTool_s(doc.Main()).GetFreeShapes(roots); assert roots.Length()==1
    robot=ET.parse(src); links={v.attrib['name']:(link,v) for link in robot.findall('link') for v in link.findall('visual')}; assert len(links)==72
    out=Path(tempfile.mkdtemp(prefix='appearance.',dir=private)); writer=m['StlAPI_Writer'](); writer.ASCIIMode=False; palette={}; faces=overrides=0
    def appearance(shape):
        q=Quantity_ColorRGBA()
        if any(colors.GetColor(shape,k,q) for k in (XCAFDoc_ColorSurf,XCAFDoc_ColorGen)):
            return tuple(round(v,7) for v in (*q.GetRGB().Values(Quantity_TOC_sRGB),q.Alpha()))
    for label,pose,path,_,_ in m['placed_leaves'](roots.Value(1),m['TopLoc_Location'](),(1,)):
        name='occ-'+'-'.join(map(str,path)); link,v=links.pop(name); link.remove(v)
        shape=m['XCAFDoc_ShapeTool'].GetShape_s(label); base=appearance(shape); groups={}; builder=BRep_Builder()
        for f in m['subshapes'](shape,m['TopAbs_FACE']):
            override=appearance(f); rgba=override or base; assert rgba is not None; faces+=1; overrides+=int(override is not None)
            if rgba not in groups:
                groups[rgba]=TopoDS_Compound(); builder.MakeCompound(groups[rgba])
            builder.Add(groups[rgba],f.Moved(pose))
        for i,(rgba,part) in enumerate(groups.items()):
            n=name+f'_c{i}'; mesh=out/(n+'.stl'); assert BRepMesh_IncrementalMesh(part,.15,False,.25,False).IsDone() and writer.Write(part,str(mesh))
            if rgba not in palette:
                mat=palette[rgba]='cad_color_'+str(len(palette)); ET.SubElement(ET.SubElement(robot.getroot(),'material',name=mat),'color',rgba=' '.join(map(str,rgba)))
            child=copy.deepcopy(v); child.set('name',n); child.find('geometry/mesh').set('filename',mesh.as_uri()); child.find('material').set('name',palette[rgba]); link.append(child)
    assert not links; robot.write(out/'animated.urdf',encoding='utf-8',xml_declaration=True)
    (out/'appearance.json').write_text(json.dumps(dict(step_sha256=sha,faces=faces,face_overrides=overrides,srgb_rgba=list(palette)),indent=2)); print(out,faces,overrides,len(palette))

if __name__=='__main__': main()

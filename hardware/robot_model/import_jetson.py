#!/usr/bin/env python3
"""Takes the outside parts from NVIDIA's Jetson AGX Orin developer kit model, for `build.py private`.

  python3 import_jetson.py 00_top_lvl_p3737_01142022.stp

The model (P3730_DevKit_3D_CAD_STEP_Model.7z) needs an NVIDIA developer login. Its parts go to vendor/private/, which git ignores,
because this repo is public and the model is not ours to share. Each part stays a separate STEP file.
Frame of the saved parts: origin under the middle of the kit, 40-pin side toward +x, button side toward +y, up is +z, mm.
"""
import sys
from pathlib import Path
import cadquery as cq
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool as T

OUT = Path(__file__).resolve().parent / 'vendor' / 'private' / 'jetson'
MID = (48.0, 41.75, -23.6)           # middle of the kit and bottom of its rubber feet, in NVIDIA's frame
WANT = {'FOOT_CONCORD': 'base', 'FOOT_CONCORD_BUTTON_RUBBER': 'buttons', 'FOOT_RUBBER_CONCORD': 'rubber_foot_rear', 'FOOT_RUBBER_CONCORD_2': 'rubber_foot_rear',
        'FAN_COVER_CONCORD_COLLAPSIBLE': 'cover', 'PCIE_COVER_CONCORD': 'pcie_cover', '600-13737-0000-A01': 'carrier_board', '7014_IMPELLER_CONCORD': 'fan',
        'SCREW_M2_5_25_3': 'case_screw', '065-0738-000': 'usb_a', '064-0535-000': 'barrel_jack', '080-1931-000': 'usb_c', '064-0531-000': 'ethernet',
        '080-1898-000': 'displayport', '080-1926-000': 'micro_usb', '080-1690-000': 'header_40_pin', '080-1749-000': 'microsd'}


def name(label):
    a = TDataStd_Name()
    return a.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), a) else ''


def leaves(label, loc, path):
    if T.IsReference_s(label):
        loc, ref = loc.Multiplied(T.GetLocation_s(label)), TDF_Label()
        T.GetReferredShape_s(label, ref); label = ref
    if T.IsAssembly_s(label):
        s = TDF_LabelSequence(); T.GetComponents_s(label, s)
        for i in range(1, s.Length() + 1):
            yield from leaves(s.Value(i), loc, path + [name(label) + f'#{i}'])
    else:
        yield path, name(label), T.GetShape_s(label).Moved(loc)


def main(src):
    doc = TDocStd_Document(TCollection_ExtendedString('jetson')); r = STEPCAFControl_Reader(); r.SetNameMode(True)
    r.ReadFile(str(src)); r.Transfer(doc)
    top = TDF_LabelSequence(); XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()).GetFreeShapes(top)
    got = {}
    for path, n, shape in leaves(top.Value(1), TopLoc_Location(), []):
        part = WANT.get(n)                      # connectors are small assemblies or single parts named <number>_<variant>
        for q in (n, path[-1].split('#')[0] if path else ''):
            k = q.rsplit('_', 1)[0]
            if part is None and k.count('-') == 2 and k != '600-13737-0000-A01':
                part = WANT.get(k)
        if part is None:
            continue
        b = Bnd_Box(); BRepBndLib.Add_s(shape, b)
        if b.IsVoid() or max(b.Get()[k + 3] - b.Get()[k] for k in range(3)) < 7.5:
            continue                            # contacts and springs inside the connectors
        where = (round((b.Get()[0] + b.Get()[3]) / 2 / 25), b.Get()[1] > MID[1]) if part in ('usb_a', 'usb_c', 'case_screw', 'rubber_foot_rear') else 0
        got.setdefault((part, where), []).append(cq.Shape.cast(shape))
    OUT.mkdir(parents=True, exist_ok=True)
    for f in OUT.glob('*.step'):
        f.unlink()
    for (part, where), shapes in sorted(got.items(), key=str):
        s = cq.Compound.makeCompound(shapes).translate(cq.Vector(*[-v for v in MID])).rotate(cq.Vector(), cq.Vector(0, 0, 1), -90)
        b = s.BoundingBox(); f = OUT / f"{part}{'' if not where else '_front' if b.center.x > 0 else '_rear'}{'_' + ('left' if b.center.y > 0 else 'right') if part == 'case_screw' else ''}.step"
        f = Path(str(f).replace('rubber_foot_rear_', 'rubber_foot_')); assert not f.exists(), f
        cq.exporters.export(cq.Workplane(obj=s), str(f))
        print(f'{f.name:28s} x {b.xmin:6.1f} {b.xmax:6.1f}  y {b.ymin:6.1f} {b.ymax:6.1f}  z {b.zmin:5.1f} {b.zmax:5.1f}  {f.stat().st_size // 1000} kB')


if __name__ == '__main__':
    main(sys.argv[1])

"""Juris octagonal set-screw knob + matching toggle tip, drawn from the insignia (nine-patch octagon).

The insignia: a regular octagon whose two vertical and two horizontal gutters run vertex to vertex, cutting it into
nine panes (a square, four rectangles, four corner triangles), inside a thin border. On the knob:
  octagon      -> the knob's plan; flats square to the guitar
  gutters      -> four grooves across the top face, ending exactly at the eight corners
  border       -> the chamfer round the top edge
  index        -> a groove down the centre of the front flat (the only thing the mark doesn't supply)
Writes STEP + STL + GLB for each part to knobs/. Units mm. Drawing: knobs_sheet.py."""
import math, json, os, numpy as np, trimesh
from OCP.gp import gp_Pnt, gp_Vec, gp_Ax2, gp_Dir
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism, BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse, BRepAlgoAPI_Cut
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.Interface import Interface_Static

T225 = math.tan(math.pi / 8)
KNOB = dict(name='knob', af=19.05, h=15.0, ch_top=0.6, ch_bot=0.4, gw=0.8, gd=0.5,
            idx_w=0.8, idx_d=0.5, idx_l=6.0,
            bore_d=6.35, bore_l=12.0,                 # 1/4in solid-shaft pot
            ss_d=2.26, ss_z=5.0)                      # 4-40 set screw (#43 tap drill), radial through the back flat
TIP = dict(name='tip', af=8.0, h=13.5, ch_top=0.4, ch_bot=0.3, gw=0.4, gd=0.3,
           idx_w=0, idx_d=0, idx_l=0,
           bore_d=3.45, bore_l=9.0,                   # 8-32 UNC blind tapped hole: #29 tap drill (3.45), thread 7 deep
           ss_d=0, ss_z=0)

def oct_pts(af, z):
    r = af / 2 / math.cos(math.pi / 8)
    return [(r * math.cos(math.pi / 8 + k * math.pi / 4), r * math.sin(math.pi / 8 + k * math.pi / 4), z) for k in range(8)]

def wire(pts):
    w = BRepBuilderAPI_MakePolygon()
    for p in pts: w.Add(gp_Pnt(*p))
    w.Close(); return w.Wire()

def frustum(af0, z0, af1, z1):
    ts = BRepOffsetAPI_ThruSections(True, True)
    ts.AddWire(wire(oct_pts(af0, z0))); ts.AddWire(wire(oct_pts(af1, z1))); ts.Build(); return ts.Shape()

def box(x0, y0, z0, x1, y1, z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()

def fuse(a, b): return BRepAlgoAPI_Fuse(a, b).Shape()
def cut(a, b): return BRepAlgoAPI_Cut(a, b).Shape()

def build(P):
    af, h, ct, cb = P['af'], P['h'], P['ch_top'], P['ch_bot']
    s = frustum(af - 2 * cb, 0, af, cb)
    s = fuse(s, frustum(af, cb, af, h - ct))
    s = fuse(s, frustum(af, h - ct, af - 2 * ct, h))
    side = af * T225; R = af                       # gutters on the vertex lines, x/y = +-side/2
    for c in (-side / 2, side / 2):
        s = cut(s, box(c - P['gw'] / 2, -R, h - P['gd'], c + P['gw'] / 2, R, h + 1))
        s = cut(s, box(-R, c - P['gw'] / 2, h - P['gd'], R, c + P['gw'] / 2, h + 1))
    if P['idx_w']:                                 # index groove down the front (+y) flat
        s = cut(s, box(-P['idx_w'] / 2, af / 2 - P['idx_d'], h - P['idx_l'], P['idx_w'] / 2, af / 2 + 1, h + 1))
    s = cut(s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1)), P['bore_d'] / 2, P['bore_l'] + 1).Shape())
    if P['ss_d']:                                  # set screw through the back (-y) flat into the bore
        s = cut(s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, P['ss_z']), gp_Dir(0, -1, 0)), P['ss_d'] / 2, af).Shape())
    u = ShapeUpgrade_UnifySameDomain(s, True, True, True); u.Build(); return u.Shape()

def volume(s):
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g); return g.Mass()

def to_mesh(s, defl=0.01):
    BRepMesh_IncrementalMesh(s, defl, False, 0.2, True)
    V, F, off = [], [], 0
    ex = TopExp_Explorer(s, TopAbs_FACE)
    while ex.More():
        f = TopoDS.Face(ex.Current()); loc = TopLoc_Location(); tri = BRep_Tool.Triangulation_s(f, loc)
        if tri is not None:
            tr = loc.Transformation()
            for i in range(1, tri.NbNodes() + 1):
                p = tri.Node(i).Transformed(tr); V.append((p.X(), p.Y(), p.Z()))
            rev = f.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                F.append((off + a - 1, off + c - 1, off + b - 1) if rev else (off + a - 1, off + b - 1, off + c - 1))
            off += tri.NbNodes()
        ex.Next()
    return trimesh.Trimesh(np.array(V), np.array(F), process=True)

def write_step(s, path):
    w = STEPControl_Writer(); Interface_Static.SetCVal_s('write.step.unit', 'MM'); w.Transfer(s, STEPControl_AsIs); w.Write(path)

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'knobs')

if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True); rep = {}
    for P in (KNOB, TIP):
        s = build(P); v = volume(s); m = to_mesh(s)
        write_step(s, os.path.join(OUT, f"juris_{P['name']}.step")); m.export(os.path.join(OUT, f"juris_{P['name']}.stl")); m.export(os.path.join(OUT, f"juris_{P['name']}.glb"))
        rep[P['name']] = dict(volume_mm3=round(v, 1), brass_g=round(v * 8.5e-3, 1), stainless_g=round(v * 8.0e-3, 1),
                              alu_g=round(v * 2.7e-3, 1), watertight=m.is_watertight, tris=len(m.faces))
    print(json.dumps(rep, indent=1)); json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)

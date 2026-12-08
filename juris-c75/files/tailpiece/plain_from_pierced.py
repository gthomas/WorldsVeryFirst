"""Plain C-75 plate tailpiece STEP: the pierced part's exact bent solid with its nine insignia windows filled back in.
(Same outline, bends and holes as the plain plate that was ordered; only the windows differ.)"""
import sys
from OCP.STEPControl import STEPControl_Reader, STEPControl_Writer, STEPControl_AsIs
from OCP.Interface import Interface_Static
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE, TopAbs_WIRE
from OCP.TopoDS import TopoDS
from OCP.BRepTools import BRepTools
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakeOffset
from OCP.GeomAbs import GeomAbs_Arc
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Plane
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.gp import gp_Vec
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
T = 3.175
r = STEPControl_Reader(); r.ReadFile(sys.argv[1]); r.TransferRoots(); s = r.OneShape()
def area(sh):
    g = GProp_GProps(); BRepGProp.SurfaceProperties_s(sh, g); return g.Mass()
def vol(sh):
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(sh, g); return g.Mass()
# planar face with the most inner loops = the paddle's top (or bottom) face
best = None; ex = TopExp_Explorer(s, TopAbs_FACE)
while ex.More():
    f = TopoDS.Face_s(ex.Current()) if hasattr(TopoDS, 'Face_s') else TopoDS.Face(ex.Current())
    if BRepAdaptor_Surface(f).GetType() == GeomAbs_Plane:
        outer = BRepTools.OuterWire_s(f); n = 0; ew = TopExp_Explorer(f, TopAbs_WIRE)
        while ew.More(): n += 1; ew.Next()
        if best is None or n > best[1]: best = (f, n)
    ex.Next()
f, n = best; outer = BRepTools.OuterWire_s(f)
pl = BRepAdaptor_Surface(f).Plane(); nrm = pl.Axis().Direction()
print('face loops', n)
plugs = []; ew = TopExp_Explorer(f, TopAbs_WIRE)
while ew.More():
    w = TopoDS.Wire_s(ew.Current()) if hasattr(TopoDS, 'Wire_s') else TopoDS.Wire(ew.Current())
    if not w.IsSame(outer):
        pf0 = BRepBuilderAPI_MakeFace(pl, w, True).Face(); a = area(pf0)
        if a > 12.0:                                  # grow the window 0.05 mm so the plug overlaps the plate and fuses into it
            for d in (0.05, -0.05):
                off = BRepOffsetAPI_MakeOffset(BRepBuilderAPI_MakeFace(pl, w, True).Face(), GeomAbs_Arc); off.Perform(d)
                pf = BRepBuilderAPI_MakeFace(pl, TopoDS.Wire(off.Shape()), True).Face()
                if area(pf) > a: break
            plugs.append(pf)                          # windows; string holes are ~8 mm2 and stay open
    ew.Next()
print('windows found', len(plugs))
v0 = vol(s)
for pf in plugs:
    for sgn in (1, -1):                               # extrude into the plate whichever side it lies
        pr = BRepPrimAPI_MakePrism(pf, gp_Vec(nrm.X() * T * sgn, nrm.Y() * T * sgn, nrm.Z() * T * sgn)).Shape()
        s2 = BRepAlgoAPI_Fuse(s, pr).Shape()
        gain = vol(s2) - vol(s)
        if vol(pr) * 0.5 < gain < vol(pr) * 0.999: s = s2; break      # the plug went into the plate, not beside it
u = ShapeUpgrade_UnifySameDomain(s, True, True, True); u.Build(); s = u.Shape()
print('vol before %.0f after %.0f  mass 304: %.1f g' % (v0, vol(s), vol(s) * 7.93e-3))
w = STEPControl_Writer(); Interface_Static.SetCVal_s('write.step.unit', 'MM'); w.Transfer(s, STEPControl_AsIs); w.Write(sys.argv[2])

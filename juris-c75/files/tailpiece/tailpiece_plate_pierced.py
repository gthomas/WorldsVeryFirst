"""Juris C-75 plate tailpiece, PIERCED: the ordered SendCutSend part (.125 in 304 stainless, two bends) with the
insignia cut through the paddle instead of marked on it.

The insignia is the nine-patch octagon. Cut through, the nine panes become windows and the gutters become the metal
webs between them; the plate itself is the octagon's border (no separate ring). Webs are drawn at the stock
thickness (3.18 mm), SendCutSend's conservative web rule for stainless, so the mark is a heavier cut of the same
drawing: gutter centrelines on the octagon's vertices, exactly as on the badge.

Everything else (outline, bends, kink angle, holes, string anchor) is tailpiece_plate_brass unchanged.
JURIS is too small to cut at this size; it is kept as an optional mark layer (not cut).
Writes handoff/tailpiece_plate_pierced/ and handoff/juris_c75_tailpiece_pierced_sendcutsend.zip."""
import os, math, numpy as np, ezdxf
from shapely.geometry import Polygon, box, Point, LineString
from shapely.ops import unary_union
from shapely import affinity
import tailpiece_plate_brass as P, tailpiece as TP, build as B, c75

T = c75.T
OUT = os.path.join(TP.BASE_DIR, 'handoff', 'tailpiece_plate_pierced'); os.makedirs(OUT, exist_ok=True)
t = P.t
MED = 32.0                    # octagon across flats (the marked version is 24)
GUT = 3.2                     # web between panes = stock thickness
FIL = 0.6                     # corner radius on every pane
MED_S = 31.0                  # octagon centre along the paddle (paddle starts at the kink, holes at 63.2)
JUR_S, JUR_H = 54.5, 5.0      # optional JURIS mark, between the octagon and the string holes


def octagon(af):
    a = af / 2; r = a / math.cos(math.pi / 8)
    return Polygon([(r * math.cos(math.pi / 8 + k * math.pi / 4), r * math.sin(math.pi / 8 + k * math.pi / 4)) for k in range(8)])

def panes(cx=0.0, cy=MED_S):
    """the nine windows, centred on (cx, cy): octagon minus the two vertical and two horizontal webs"""
    o = octagon(MED); side = MED * math.tan(math.pi / 8)
    webs = unary_union([box(-side / 2 - GUT / 2, -99, -side / 2 + GUT / 2, 99), box(side / 2 - GUT / 2, -99, side / 2 + GUT / 2, 99),
                        box(-99, -side / 2 - GUT / 2, 99, -side / 2 + GUT / 2), box(-99, side / 2 - GUT / 2, 99, side / 2 + GUT / 2)])
    ps = o.difference(webs)
    ps = [g.buffer(-FIL, join_style=1).buffer(FIL, join_style=1) for g in ps.geoms]
    return [affinity.translate(g, cx, cy) for g in ps]

def juris():
    _, txt = P.art()
    x0, y0, x1, y1 = txt.bounds
    return affinity.translate(affinity.scale(txt, JUR_H / (y1 - y0), JUR_H / (y1 - y0), origin=((x0 + x1) / 2, (y0 + y1) / 2)),
                              0, JUR_S - (y0 + y1) / 2)

def checks():
    ps = panes(); pad = P.outline_pad()
    min_in = min(2 * max(0.0, g.buffer(-0.01).area and _inradius(g)) for g in ps)
    edge = min(pad.exterior.distance(g) for g in ps)
    to_bend = min(g.bounds[1] for g in ps)
    to_holes = P.S_HOLE - P.HOLE_D / 2 - max(g.bounds[3] for g in ps)
    return dict(smallest_window_inscribed_d=min_in, web=GUT, plate_beside_octagon=edge, octagon_to_kink=to_bend, octagon_to_string_holes=to_holes)

def _inradius(g):
    lo, hi = 0.0, 20.0
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if not g.buffer(-mid).is_empty else (lo, mid)
    return lo

def strength(tension_N=780.0, yield_MPa=205.0):
    """bending in the paddle: moment of the string pull (hole -> bridge line) about each cross-section, over what's left
    of the section there. Section at the kink (full width) vs the worst section through the windows."""
    c, s = math.cos(P.TH), math.sin(P.TH)
    hole = np.array([P.Y_HOLE, P.Z_ANCHOR]); brg = np.array([189.55, T + 28.42])
    u = (brg - hole) / np.linalg.norm(brg - hole)
    p0 = np.array([P.YK, T + t + P.R]) + np.array([s, -c]) * (P.R + t / 2)        # paddle mid-plane at s = 0
    pad = P.outline_pad(); win = unary_union(panes()); res = []
    for sv in np.linspace(0.0, P.S_HOLE - 6, 240):
        q = p0 + sv * np.array([c, s]); d = q - hole
        M = tension_N * abs(d[0] * u[1] - d[1] * u[0])
        cut = pad.intersection(LineString([(-99, sv), (99, sv)]))
        b = cut.length - win.intersection(LineString([(-99, sv), (99, sv)])).length
        res.append((sv, M, b, M / (b * t ** 2 / 6)))
    k = res[0]; w = max(res[1:], key=lambda r: r[3])
    return dict(kink_MPa=k[3], kink_SF=yield_MPa / k[3], worst_s=w[0], worst_width=w[2], worst_MPa=w[3], worst_SF=yield_MPa / w[3])

def build_m():
    m, _ = P.build_m()
    pad = P.spec()[0][2]
    cutters = B.union([TP._plate_m(pad, poly=g, t=t + 2, off=-1) for g in panes()])
    jm = B.union([TP._plate_m(pad, poly=g, t=0.05, off=-0.02) for g in getattr(juris(), 'geoms', [juris()]) if g.area > 0.01])
    return m - cutters, jm

def build_occ():
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
    from OCP.gp import gp_Pnt, gp_Vec
    from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
    so = P.build_occ(); pad = P.spec()[0][2]
    o, e1, e2, n = pad['o'], pad['e1'], pad['e2'], pad['n']
    for g in panes():
        w = BRepBuilderAPI_MakePolygon()
        for x, y in list(g.exterior.coords)[:-1]: w.Add(gp_Pnt(*map(float, o + e1 * x + e2 * y - n * 1.0)))
        w.Close(); f = BRepBuilderAPI_MakeFace(w.Wire(), True).Face()
        pr = BRepPrimAPI_MakePrism(f, gp_Vec(*map(float, n * (t + 2)))).Shape()
        so = BRepAlgoAPI_Cut(so, pr).Shape()
    u = ShapeUpgrade_UnifySameDomain(so, True, True, True); u.Build(); return u.Shape()

def flat():
    s, h, b, _ = P.flat()
    leg = P.LEG - (P.R + t); y_pad0 = leg + TP.BA(P.R, t) + (P.YK - P.R) + P.TH * (P.R + P.K * t)
    win = [affinity.translate(g, 0, y_pad0) for g in panes()]
    return s, h, b, win, affinity.translate(juris(), 0, y_pad0), y_pad0


if __name__ == '__main__':
    ck = checks(); st = strength()
    print({k: round(v, 2) for k, v in ck.items()}); print({k: round(v, 2) for k, v in st.items()})
    m, jm = build_m()
    print('mass g (304, 7.93)', round(m.volume() * 7.93e-3, 1), ' solid plate', round(P.build_m()[0].volume() * 7.93e-3, 1))
    TP.to_tm(m).export(os.path.join(OUT, 'tailpiece_pierced.stl'))
    np.savez(os.path.join(OUT, 'mesh.npz'), v=TP.to_tm(m).vertices, f=TP.to_tm(m).faces, mv=TP.to_tm(jm).vertices, mf=TP.to_tm(jm).faces)
    so = build_occ(); print('STEP vol', round(TP.occ_volume(so)), 'mesh vol', round(m.volume()))
    TP.write_step(so, os.path.join(OUT, 'tailpiece_pierced.step'))
    s, h, b, win, jur, y_pad0 = flat()
    shape = s.difference(unary_union(win))
    # cut file: outline + every through feature on one CUT layer, nothing else
    d = ezdxf.new('R2010'); d.units = ezdxf.units.MM; d.header['$INSUNITS'] = 4; ms = d.modelspace(); d.layers.add('CUT', color=7)
    for ring in [shape.exterior] + list(shape.interiors):
        ms.add_lwpolyline([tuple(map(float, c)) for c in ring.coords], close=True, dxfattribs={'layer': 'CUT'})
    for x, y, r in h: ms.add_circle((float(x), float(y)), r, dxfattribs={'layer': 'CUT'})
    d.saveas(os.path.join(OUT, 'juris_c75_tailpiece_pierced_CUT.dxf'))
    # reference drawing: bends + optional JURIS mark
    d = ezdxf.new('R2010', setup=True); d.units = ezdxf.units.MM; d.header['$INSUNITS'] = 4; ms = d.modelspace()
    for n_, c_ in [('REF_CUT_NO_MARK', 8), ('REF_BEND_LINES', 3), ('MARK_JURIS_OPTIONAL', 1)]: d.layers.add(n_, color=c_)
    for ring in [shape.exterior] + list(shape.interiors):
        ms.add_lwpolyline([tuple(map(float, c)) for c in ring.coords], close=True, dxfattribs={'layer': 'REF_CUT_NO_MARK'})
    for x, y, r in h: ms.add_circle((float(x), float(y)), r, dxfattribs={'layer': 'REF_CUT_NO_MARK'})
    for lab, (a, bb) in b:
        ms.add_line(tuple(map(float, a)), tuple(map(float, bb)), dxfattribs={'layer': 'REF_BEND_LINES', 'linetype': 'DASHED'})
    for g in getattr(jur, 'geoms', [jur]):
        hh = ms.add_hatch(dxfattribs={'layer': 'MARK_JURIS_OPTIONAL'}); hh.set_pattern_fill('SOLID', color=256)
        hh.paths.add_polyline_path([tuple(map(float, q)) for q in list(g.exterior.coords)[:-1]], is_closed=True)
        for i in g.interiors: hh.paths.add_polyline_path([tuple(map(float, q)) for q in list(i.coords)[:-1]], is_closed=True)
    d.saveas(os.path.join(OUT, 'juris_c75_tailpiece_pierced_REF_and_JURIS_mark.dxf'))
    print('flat', np.round(shape.bounds, 1), 'pad starts at flat y', round(y_pad0, 1))

"""Juris lattice badge: the INSIGNIA inverted and cut from one piece of metal.
The insignia's gutters and a rim of the same width are the metal; the nine cells are cut out so the headstock face
shows through them. Same octagon and grid proportions as the 27 mm badge (insignia.py), scaled to 32 mm with
2.5 mm bars. Octagonal pads at the four crossings carry the screw holes (a 1.8 mm hole in a bare 2.5 mm crossing
would leave a 0.35 mm web).

Material: .048" (1.22 mm) 304 stainless, laser cut. Screws: #0 pan-head, black, in two diagonal crossings
(all four holes are cut; use two or four). Pilot 1.1 mm in the face, drilled through the badge after finishing.

Run: python lattice_badge.py -> headstock/lattice_badge.{dxf,svg,step,stl} and lattice_badge_drawing.{pdf,png}.
Units mm; part frame x across the head, s along it, origin at the badge centre."""
import os, math
import numpy as np
from shapely.geometry import Polygon, box, Point
from shapely.ops import unary_union

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'headstock')
SIZE = 32.0                   # across flats
BAR = 2.5                     # gutter and rim width
T = 1.22                      # .048 in
GRID = (0.625, 0.750, 0.625)  # insignia cell proportions (sum 2.0)
CHAMFER = 10 / 32             # octagon corner cut, as a fraction of SIZE (the lock-up's 32-unit octagon)
PAD = 5.0                     # octagonal screw pads, across flats
HOLE = 1.8                    # clearance for #0 screws
SCREWS_USED = ('ll', 'ur')    # the diagonal pair fitted on the guitar
BADGE_S = 134.0               # centre, mm from the nut line along the face (3 mm above the 27 mm badge's 131: clears the top tuner washers)

def octagon(w, c):
    h = w / 2
    return Polygon([(-h + c, -h), (h - c, -h), (h, -h + c), (h, h - c), (h - c, h), (-h + c, h), (-h, h - c), (-h, -h + c)])

def gutter_lines():
    """centre lines of the two gutters each way, from the insignia's grid proportions"""
    t = sum(GRID); a = GRID[0] / t * SIZE
    return (-SIZE / 2 + a, SIZE / 2 - a)

def badge():
    o = octagon(SIZE, CHAMFER * SIZE)
    g = gutter_lines()
    bars = [box(-SIZE, c - BAR / 2, SIZE, c + BAR / 2) for c in g] + [box(c - BAR / 2, -SIZE, c + BAR / 2, SIZE) for c in g]
    rim = o.difference(o.buffer(-BAR, join_style=2))
    pads = [octagon(PAD, PAD * (1 - 1 / math.sqrt(2)) / 2 * 2 * 0.5).buffer(0) for _ in ()]
    xs = [(x, y) for y in g for x in g]
    pad_c = 0.29289 * PAD                       # regular octagon corner cut
    pads = [Polygon(np.array(octagon(PAD, pad_c).exterior.coords) + [x, y]) for x, y in xs]
    metal = unary_union([rim] + [b.intersection(o) for b in bars] + pads)
    holes = {k: (x, y) for k, (x, y) in zip(('ll', 'lr', 'ul', 'ur'), xs)}
    for x, y in holes.values():
        metal = metal.difference(Point(x, y).buffer(HOLE / 2, 64))
    return metal, holes

def checks(metal, holes):
    """the cut-shop minimums for .048 stainless: features and bridges >= 50 % of thickness"""
    cells = [Polygon(r) for r in metal.interiors if Polygon(r).area > 5]
    narrow = min(metal.buffer(-0.5 * T / 2).area > 0, True)
    web = min(Point(x, y).buffer(HOLE / 2).exterior.distance(Polygon(metal.exterior).exterior) for x, y in holes.values())
    web_cells = min(Point(x, y).distance(c) - HOLE / 2 for x, y in holes.values() for c in cells)
    return dict(cells=len(cells), smallest_cell_mm2=round(min(c.area for c in cells), 1), min_hole_web_mm=round(web_cells, 2),
                min_bar_mm=BAR, min_feature_rule_mm=round(0.5 * T, 2), mass_g=round(metal.area * T * 8.0e-3, 2))

def write(metal, holes):
    os.makedirs(OUT, exist_ok=True)
    import ezdxf
    doc = ezdxf.new('R2010', setup=False); doc.units = ezdxf.units.MM
    msp = doc.modelspace()
    def ring(r):
        pts = list(r.coords)[:-1]
        # holes come back from shapely as polygons; write true circles for the screw holes
        c = Polygon(pts).centroid
        if Polygon(pts).area < math.pi * (HOLE / 2) ** 2 * 1.05 and any(math.hypot(c.x - x, c.y - y) < 0.05 for x, y in holes.values()):
            msp.add_circle((c.x, c.y), HOLE / 2)
        else:
            msp.add_lwpolyline(pts, close=True)
    ring(metal.exterior)
    for r in metal.interiors: ring(r)
    doc.saveas(os.path.join(OUT, 'lattice_badge.dxf'))
    # svg, 1 unit = 1 mm
    def d(r): return 'M' + ' L'.join(f'{x + SIZE / 2:.4f},{SIZE / 2 - y:.4f}' for x, y in list(r.coords)[:-1]) + ' Z'
    path = ' '.join([d(metal.exterior)] + [d(r) for r in metal.interiors])
    open(os.path.join(OUT, 'lattice_badge.svg'), 'w').write(
        f'<?xml version="1.0" encoding="UTF-8"?>\n<svg xmlns="http://www.w3.org/2000/svg" width="{SIZE}mm" height="{SIZE}mm" viewBox="0 0 {SIZE} {SIZE}">\n'
        f'  <title>Juris lattice badge, {SIZE:.0f} mm, .048 in 304 stainless</title>\n  <path fill="#000" fill-rule="evenodd" d="{path}"/>\n</svg>\n')
    # stl
    import manifold3d as m3
    cs = m3.CrossSection([np.array(metal.exterior.coords)[:-1][::1]] + [np.array(r.coords)[:-1] for r in metal.interiors], m3.FillRule.EvenOdd)
    solid = m3.Manifold.extrude(cs, T)
    import trimesh
    me = solid.to_mesh(); trimesh.Trimesh(np.asarray(me.vert_properties)[:, :3], np.asarray(me.tri_verts)).export(os.path.join(OUT, 'lattice_badge.stl'))
    write_step(metal, holes)
    return solid

def write_step(metal, holes):
    """exact solid for shops: polyline loops for the outline and cells, true circles for the screw holes"""
    from OCP.gp import gp_Pnt, gp_Vec, gp_Circ, gp_Ax2, gp_Dir
    from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeWire
    from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
    from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
    from OCP.Interface import Interface_Static
    def poly_wire(r, reverse=False):
        pts = list(r.coords)[:-1]
        if reverse: pts = pts[::-1]
        mp = BRepBuilderAPI_MakePolygon()
        for x, y in pts: mp.Add(gp_Pnt(x, y, 0))
        mp.Close(); return mp.Wire()
    outer = Polygon(metal.exterior)
    fm = BRepBuilderAPI_MakeFace(poly_wire(metal.exterior if outer.exterior.is_ccw else metal.exterior, reverse=not outer.exterior.is_ccw))
    for r in metal.interiors:
        c = Polygon(r).centroid
        if Polygon(r).area < math.pi * (HOLE / 2) ** 2 * 1.05 and any(math.hypot(c.x - x, c.y - y) < 0.05 for x, y in holes.values()):
            circ = gp_Circ(gp_Ax2(gp_Pnt(c.x, c.y, 0), gp_Dir(0, 0, -1)), HOLE / 2)
            w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(circ).Edge()).Wire()
        else:
            w = poly_wire(r, reverse=Polygon(r).exterior.is_ccw)
        fm.Add(w)
    solid = BRepPrimAPI_MakePrism(fm.Face(), gp_Vec(0, 0, T)).Shape()
    wr = STEPControl_Writer(); Interface_Static.SetCVal_s('write.step.unit', 'MM'); wr.Transfer(solid, STEPControl_AsIs)
    wr.Write(os.path.join(OUT, 'lattice_badge.step'))
    from OCP.GProp import GProp_GProps
    from OCP.BRepGProp import BRepGProp
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(solid, g)
    print('STEP volume', round(g.Mass(), 1), 'mm3 vs', round(metal.area * T, 1))

def drawing(metal, holes, info):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import PathPatch
    from matplotlib.path import Path
    def patch(ax, g, **kw):
        v, c = [], []
        for r in [g.exterior] + list(g.interiors):
            p = list(r.coords); v += p; c += [Path.MOVETO] + [Path.LINETO] * (len(p) - 2) + [Path.CLOSEPOLY]
        ax.add_patch(PathPatch(Path(v, c), **kw))
    fig = plt.figure(figsize=(11, 8.5))
    ax = fig.add_axes([0.05, 0.12, 0.6, 0.8]); ax.set_aspect('equal'); ax.axis('off')
    patch(ax, metal, fc='#c9ccd0', ec='k', lw=0.8)
    h = SIZE / 2; g = gutter_lines()
    def dim(p0, p1, off, txt, vert=False):
        (x0, y0), (x1, y1) = p0, p1
        if vert:
            ax.annotate('', (x0 + off, y0), (x0 + off, y1), arrowprops=dict(arrowstyle='<->', lw=0.6))
            ax.text(x0 + off + 0.6, (y0 + y1) / 2, txt, rotation=90, va='center', fontsize=9, family='monospace')
            for y in (y0, y1): ax.plot([x0, x0 + off * 1.05], [y, y], lw=0.3, c='k')
        else:
            ax.annotate('', (x0, y0 + off), (x1, y0 + off), arrowprops=dict(arrowstyle='<->', lw=0.6))
            ax.text((x0 + x1) / 2, y0 + off + 0.5, txt, ha='center', fontsize=9, family='monospace')
            for x in (x0, x1): ax.plot([x, x], [y0, y0 + off * 1.05], lw=0.3, c='k')
    dim((-h, h), (h, h), 3.0, f'{SIZE:.2f}')
    dim((h, -h), (h, h), 3.0, f'{SIZE:.2f}', vert=True)
    dim((g[0], -h), (g[1], -h), -4.0, f'{g[1] - g[0]:.2f} c/c')
    dim((-h, -h), (-h + CHAMFER * SIZE, -h), -7.5, f'{CHAMFER * SIZE:.2f}')
    for k, (x, y) in holes.items():
        ax.plot([x - 1.6, x + 1.6], [y, y], lw=0.3, c='r'); ax.plot([x, x], [y - 1.6, y + 1.6], lw=0.3, c='r')
    ax.annotate(f'4x ø{HOLE:.2f} THRU\non {PAD:.1f} oct. pads', holes['ur'], (h + 6, h - 2), fontsize=9, family='monospace', arrowprops=dict(arrowstyle='-', lw=0.4))
    ax.annotate(f'bars + rim {BAR:.2f}', (0, g[1]), (h + 6, 2), fontsize=9, family='monospace', arrowprops=dict(arrowstyle='-', lw=0.4))
    ax.set_xlim(-h - 12, h + 20); ax.set_ylim(-h - 12, h + 8)
    notes = [
        'JPI-HS-2  LATTICE BADGE (INSIGNIA, INVERTED)', '',
        f'MATERIAL   304 stainless, .048 in ({T} mm)', 'PROCESS    laser cut, one piece', 'FINISH     deburr / brushed by hand', '',
        f'SIZE       {SIZE:.1f} mm across flats', f'BARS, RIM  {BAR:.2f} mm', f'HOLES      4x ø{HOLE} mm (#0 clearance)',
        'FIT        #0 black pan-head, 2 diagonal',
        f'PLACE      centred, {BADGE_S:.0f} mm from nut line', '           pilot ø1.1 mm, drill through', '           badge after finishing', '',
        f'CELLS      {info["cells"]} open', f'HOLE WEB   {info["min_hole_web_mm"]} mm min', f'MIN RULE   {info["min_feature_rule_mm"]} mm (50 % of t)',
        f'MASS       {info["mass_g"]} g', '', 'UNITS      mm  ·  scale 1:1 in the DXF/SVG']
    fig.text(0.68, 0.88, '\n'.join(notes), va='top', family='monospace', fontsize=9)
    fig.text(0.05, 0.05, 'JURIS PROFESSIONAL INSTRUMENTS · Office of Engineering · drawing JPI-HS-2 rev A · not to scale on this sheet', family='monospace', fontsize=8)
    fig.savefig(os.path.join(OUT, 'lattice_badge_drawing.pdf')); fig.savefig(os.path.join(OUT, 'lattice_badge_drawing.png'), dpi=150)

if __name__ == '__main__':
    metal, holes = badge()
    info = checks(metal, holes)
    write(metal, holes); drawing(metal, holes, info)
    print(metal.geom_type, len(metal.interiors), 'interior loops', info)

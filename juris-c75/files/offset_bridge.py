"""Juris offset bridge: one-piece compensated bar for Jazzmaster / Jaguar thimbles (American Vintage size).

The same Juris bar as bridge_top.py (octagonal pads, stepped crown with flanks at the body's bevel angle, 60 deg V string
notches), reworked for offsets:
  - two integral legs at 73 mm (2-7/8") that drop into the body thimbles, sized to rock in American Vintage thimbles
    (about .312-.316" / 7.9-8.0 mm inside) the way a vintage offset bridge is meant to rock with the vibrato;
  - height set by an M4 set screw in the foot of each leg, reached from the top with a 2 mm hex key through the pad;
  - 9.5" radius, 52.5 mm E to E, compensation for a 25.5" scale with the thimbles at the scale length (as Fender places
    them: the centre of the intonation range sits 25.5" from the nut).
Thimble placement varies a little between guitars; the bar can be set rocked slightly back or forward, and each break
point sits on a ridge with material either side for filing at setup.

Run: python offset_bridge.py [brass|stainless|6061] [p11|w11]  ->  offset_bridge/<preset>/<material>/
Units mm. Origin: centre of the bar on its bottom face, on the leg line. X across the strings (bass -, treble +),
+Y toward the neck, Z up (Z0 = bar bottom)."""
import math, os, sys, json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MATERIAL = sys.argv[1] if len(sys.argv) > 1 else 'brass'
PRESET = sys.argv[2] if len(sys.argv) > 2 else 'p11'
MAT = {'brass': dict(name='C360 BRASS', density=8.50e-3, finish='TUMBLE OR BRUSH, LIGHTLY AGED, WAXED'),
       'stainless': dict(name='303 STAINLESS', density=8.00e-3, finish='TUMBLE'),
       '6061': dict(name='6061-T6 ALUMINUM', density=2.70e-3, finish='BEAD BLAST OR HARD ANODIZE (MASK THE M4 THREADS)')}[MATERIAL]
PRESETS = {   # low E .. high E: gauges (in), break point past the 25.5" scale (mm), typical starting values
    'p11': dict(label='.010-.011 SETS, PLAIN G; SUITS 9s-12s', gauges_in=[0.049, 0.038, 0.028, 0.018, 0.014, 0.011], comp=[4.3, 3.5, 2.9, 3.6, 3.0, 1.6]),
    'w11': dict(label='.011-.012 SETS AND FLATS, WOUND G; SUITS 11s-13s', gauges_in=[0.050, 0.040, 0.030, 0.022, 0.015, 0.011], comp=[4.3, 3.5, 2.9, 2.6, 3.0, 1.6]),
}
PS = PRESETS[PRESET]
OUT = os.path.join(HERE, 'offset_bridge', PRESET, MATERIAL); os.makedirs(OUT, exist_ok=True)
STRINGS = ['E6', 'A', 'D', 'G', 'B', 'E1']

P = dict(
    scale=647.7, leg_line_comp=0.0,           # thimbles at the scale length
    comp=PS['comp'], gauges_in=PS['gauges_in'],
    e_to_e=52.5, radius=241.3,                # 9.5"
    leg_spacing=73.0,                         # 2-7/8"
    leg_d=7.6,                                # rocks in .312-.316" (7.9-8.0) American Vintage thimbles; check yours
    leg_len=13.0,                             # below the bar
    screw='M4 x 0.7', screw_tap=3.3, screw_depth=9.0,   # height screw tapped into the foot of each leg
    key_hole=2.6,                             # through the pad and leg, for a 2 mm hex key from the top
    bar_w=12.0,                               # deeper than the TOM top: break points sit 1.6-4.3 mm behind the leg line
    pad_af=14.0, body_h=7.5, land=0.8,
    crown_h=11.0,                             # crown at x = 0 over the bar bottom
    flank_angle=math.degrees(math.atan2(15.875, 21.0)),
    crown_overhang=3.0, notch_angle=60.0, notch_seat=0.35,
)
X_STR = np.linspace(-P['e_to_e'] / 2, P['e_to_e'] / 2, 6)
Y_STR = [P['leg_line_comp'] - c for c in P['comp']]
def crown_z(x): return P['crown_h'] - (P['radius'] - math.sqrt(P['radius'] ** 2 - x ** 2))
GAUGE = [g * 25.4 for g in P['gauges_in']]
_ha = math.radians(P['notch_angle'] / 2)
NOTCH_D = [d * P['notch_seat'] + (d / 2 / math.sin(_ha) - d / 2) for d in GAUGE]

from OCP.gp import gp_Pnt, gp_Vec, gp_Ax2, gp_Dir
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism, BRepPrimAPI_MakeCylinder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse, BRepAlgoAPI_Common
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain

def prism(pts3, vec):
    poly = BRepBuilderAPI_MakePolygon()
    for p in pts3: poly.Add(gp_Pnt(*map(float, p)))
    poly.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(*map(float, vec))).Shape()
def op(cls, a, b):
    o = cls(a, b); o.Build(); return o.Shape()
def cyl(x, y, z, r, h): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, z), gp_Dir(0, 0, 1)), r, h).Shape()
def octagon(cx, cy, af):
    r = af / 2 / math.cos(math.radians(22.5))
    return [(cx + r * math.cos(math.radians(22.5 + 45 * k)), cy + r * math.sin(math.radians(22.5 + 45 * k))) for k in range(8)]

def build():
    W, hb = P['bar_w'], P['body_h']; t = math.tan(math.radians(P['flank_angle'])); xs = P['leg_spacing'] / 2
    s = prism([(x, y, 0) for x, y in [(-xs, -W / 2), (xs, -W / 2), (xs, W / 2), (-xs, W / 2)]], (0, 0, hb))
    for sx in (-1, 1):
        s = op(BRepAlgoAPI_Fuse, s, prism([(x, y, 0) for x, y in octagon(sx * xs, 0, P['pad_af'])], (0, 0, hb)))
        s = op(BRepAlgoAPI_Fuse, s, cyl(sx * xs, 0, -P['leg_len'], P['leg_d'] / 2, P['leg_len'] + 0.5))
    edges = [X_STR[0] - P['crown_overhang']] + list((X_STR[:-1] + X_STR[1:]) / 2) + [X_STR[-1] + P['crown_overhang']]
    for i in range(6):
        x0, x1 = edges[i], edges[i + 1]; yc = Y_STR[i]; zt = crown_z(X_STR[i]) + 0.6
        yl, yr = yc - P['land'] / 2, yc + P['land'] / 2
        zl = zt - (yl + W / 2) * t; zr = zt - (W / 2 - yr) * t
        sec = [(-W / 2, hb - 0.01), (W / 2, hb - 0.01), (W / 2, max(zr, hb)), (yr, zt), (yl, zt), (-W / 2, max(zl, hb))]
        s = op(BRepAlgoAPI_Fuse, s, prism([(x0, y, z) for y, z in sec], (x1 - x0, 0, 0)))
    R = P['radius']
    big = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, -50, P['crown_h'] - R), gp_Dir(0, 1, 0)), R, 100).Shape()
    s = op(BRepAlgoAPI_Common, s, big)
    for x, d, nd in zip(X_STR, GAUGE, NOTCH_D):
        za = crown_z(x) - nd; zt = crown_z(x) + 2.0; w = (zt - za) * math.tan(_ha)
        s = op(BRepAlgoAPI_Cut, s, prism([(x, -W, za), (x + w, -W, zt), (x - w, -W, zt)], (0, 2 * W, 0)))
    for sx in (-1, 1):   # tapped foot for the height screw + key access from the top
        s = op(BRepAlgoAPI_Cut, s, cyl(sx * xs, 0, -P['leg_len'] - 1, P['screw_tap'] / 2, P['screw_depth'] + 1))
        s = op(BRepAlgoAPI_Cut, s, cyl(sx * xs, 0, -P['leg_len'], P['key_hole'] / 2, P['leg_len'] + hb + 1))
    u = ShapeUpgrade_UnifySameDomain(s, True, True, True); u.Build()
    return u.Shape()

def main():
    s = build(); assert BRepCheck_Analyzer(s).IsValid()
    w = STEPControl_Writer(); w.Transfer(s, STEPControl_AsIs); w.Write(os.path.join(OUT, 'juris_offset_bridge.step'))
    BRepMesh_IncrementalMesh(s, 0.03, False, 0.15, True)
    StlAPI_Writer().Write(s, os.path.join(OUT, 'juris_offset_bridge.stl'))
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g)
    rep = dict(units='mm', material=MAT['name'], preset=PRESET, preset_label=PS['label'], mass_g=round(g.Mass() * MAT['density'], 1),
               strings={n: dict(x=round(float(x), 2), break_y=round(y, 2), comp_past_scale=c, crown_z=round(crown_z(x), 2), gauge_in=gi, notch_depth=round(nd, 2))
                        for n, x, y, c, gi, nd in zip(STRINGS, X_STR, Y_STR, P['comp'], P['gauges_in'], NOTCH_D)},
               params={k: (round(v, 3) if isinstance(v, float) else v) for k, v in P.items()})
    json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)
    drawing(); preview()
    print(json.dumps({k: rep[k] for k in ('material', 'preset', 'mass_g')}))

def drawing():
    import ezdxf
    from ezdxf.enums import TextEntityAlignment
    W, hb = P['bar_w'], P['body_h']; xs = P['leg_spacing'] / 2; ll = P['leg_len']; rl = P['leg_d'] / 2
    doc = ezdxf.new('R2010', setup=True); doc.units = ezdxf.units.MM; m = doc.modelspace()
    for n, c in (('OUTLINE', 7), ('HIDDEN', 8), ('CENTER', 1), ('DIM', 5), ('TEXT', 7)): doc.layers.add(n, color=c)
    doc.layers.get('HIDDEN').dxf.linetype = 'DASHED'; doc.layers.get('CENTER').dxf.linetype = 'CENTER'
    def pl(pts, layer='OUTLINE', close=True): m.add_lwpolyline(pts, close=close, dxfattribs={'layer': layer})
    def txt(s, p, h=2.5): m.add_text(s, height=h, dxfattribs={'layer': 'TEXT'}).set_placement(p, align=TextEntityAlignment.MIDDLE_LEFT)
    ov = {'dimtxt': 2.2, 'dimasz': 1.8, 'dimexo': 0.8, 'dimexe': 1.0, 'dimdec': 2, 'dimgap': 0.6, 'dimlfac': 1.0}
    def dim(p1, p2, base, angle=0): m.add_linear_dim(base=base, p1=p1, p2=p2, angle=angle, dimstyle='EZDXF', override=ov, dxfattribs={'layer': 'DIM'}).render()
    ex = X_STR[-1] + P['crown_overhang']; xo = xs + P['pad_af'] / 2
    # front elevation with legs
    pts = [(-xo, 0), (-xs - rl, 0), (-xs - rl, -ll), (-xs + rl, -ll), (-xs + rl, 0), (xs - rl, 0), (xs - rl, -ll), (xs + rl, -ll), (xs + rl, 0),
           (xo, 0), (xo, hb), (ex, hb)] + [(x, crown_z(x)) for x in np.linspace(ex, -ex, 41)] + [(-ex, hb), (-xo, hb)]
    pl(pts)
    for sx in (-1, 1):
        c = sx * xs; r = P['screw_tap'] / 2; k = P['key_hole'] / 2
        pl([(c - r, -ll), (c - r, -ll + P['screw_depth']), (c + r, -ll + P['screw_depth']), (c + r, -ll)], 'HIDDEN', False)
        pl([(c - k, -ll + P['screw_depth']), (c - k, hb), (c + k, hb), (c + k, -ll + P['screw_depth'])], 'HIDDEN', False)
        m.add_line((c, -ll - 4), (c, hb + 4), dxfattribs={'layer': 'CENTER'})
    for x, nd in zip(X_STR, NOTCH_D):
        w = nd * math.tan(_ha); pl([(x - w, crown_z(x)), (x, crown_z(x) - nd), (x + w, crown_z(x))], close=False)
    dim((-xo, 0), (xo, 0), (0, -ll - 8)); dim((-xs, -ll), (xs, -ll), (0, -ll - 15))
    dim((X_STR[0], crown_z(X_STR[0])), (X_STR[-1], crown_z(X_STR[-1])), (0, P['crown_h'] + 8))
    dim((xs + rl, -ll), (xs + rl, 0), (xs + rl + 6, 0), 90); dim((xo, 0), (xo, hb), (xo + 12, 0), 90); dim((0, 0), (0, P['crown_h']), (6, 0), 90)
    dim((-xs - rl, -ll + 2), (-xs + rl, -ll + 2), (-xs, -ll - 3))
    txt(f'FRONT ELEVATION  -  CROWN R{P["radius"]:.1f} (9.5 IN)', (-xo, -ll - 24), 3.2)
    # plan
    oy = 55
    for sx in (-1, 1):
        pl(octagon(sx * xs, oy, P['pad_af'])); m.add_circle((sx * xs, oy), P['key_hole'] / 2, dxfattribs={'layer': 'OUTLINE'})
        m.add_circle((sx * xs, oy), rl, dxfattribs={'layer': 'HIDDEN'})
    pl([(-xs, oy - W / 2), (xs, oy - W / 2)], close=False); pl([(-xs, oy + W / 2), (xs, oy + W / 2)], close=False)
    edges = [X_STR[0] - P['crown_overhang']] + list((X_STR[:-1] + X_STR[1:]) / 2) + [X_STR[-1] + P['crown_overhang']]
    ridge = []
    for i in range(6): ridge += [(edges[i], oy + Y_STR[i]), (edges[i + 1], oy + Y_STR[i])]
    pl(ridge, close=False); m.add_line((-xo - 2, oy), (xo + 2, oy), dxfattribs={'layer': 'CENTER'})
    for i, (x, n) in enumerate(zip(X_STR, STRINGS)):
        m.add_line((x, oy - W / 2 - 2), (x, oy + W / 2 + 2), dxfattribs={'layer': 'CENTER'}); txt(n, (x - 1.5, oy + W / 2 + 10 + (i % 2) * 4), 2.2)
    dim((-xo, oy - W / 2), (-xo, oy + W / 2), (-xo - 6, oy), 90)
    txt('PLAN  -  STEPPED LINE = STRING BREAK POINTS; CENTER LINE = LEG LINE (25.5 IN FROM NUT); +Y TOWARD NECK', (-xo, oy + W / 2 + 24), 3.0)
    ty = -ll - 40
    txt('STRING   X        BREAK Y (FROM LEG LINE)   COMP PAST SCALE   CROWN Z   GAUGE   NOTCH DEPTH', (-xo, ty), 2.4)
    for i, (n, x, y, c) in enumerate(zip(STRINGS, X_STR, Y_STR, P['comp'])):
        txt(f'{n:<8} {x:+7.2f}   {y:+6.2f}                     {c:4.1f}              {crown_z(x):6.2f}     .{int(round(P["gauges_in"][i] * 1000)):03d}     {NOTCH_D[i]:.2f}', (-xo, ty - 4.5 * (i + 1)), 2.4)
    notes = [f'JURIS OFFSET BRIDGE  -  MATERIAL: {MAT["name"]}  -  FINISH: {MAT["finish"]}',
             f'2X INTEGRAL LEGS {P["leg_d"]} DIA x {ll} AT {P["leg_spacing"]:.0f} CTRS (AMERICAN VINTAGE THIMBLES, ROCKING FIT); TURN OR MILL TO SIZE, CONCENTRIC TO PAD',
             f'EACH LEG FOOT: {P["screw"]} TAPPED {P["screw_depth"]:.0f} DEEP ({P["screw_tap"]} DRILL); {P["key_hole"]} THRU FROM PAD TOP FOR 2 MM HEX KEY',
             f'COMPENSATION + NOTCHES: {PS["label"]}. 25.5 IN SCALE, LEG LINE AT SCALE LENGTH. 60 DEG V NOTCHES, DEPTHS PER TABLE',
             f'CROWN FLANKS {P["flank_angle"]:.1f} DEG TO HORIZONTAL; {P["land"]} LAND AT EACH BREAK POINT. BREAK SHARP EDGES 0.2 MAX EXCEPT THE LANDS',
             'UNITS MM. ORIGIN: BAR BOTTOM, CENTER, ON LEG LINE. SUPPLY 2X M4 x 10 CUP- OR DOG-POINT SET SCREWS (HEIGHT)']
    for i, n in enumerate(notes): txt(n, (-xo, ty - 36 - 5 * i), 2.4)
    doc.saveas(os.path.join(OUT, 'juris_offset_bridge.dxf'))
    import matplotlib; matplotlib.use('Agg')
    from ezdxf.addons.drawing import matplotlib as dm
    dm.qsave(doc.modelspace(), os.path.join(OUT, 'juris_offset_bridge_drawing.pdf'), bg='#FFFFFF')
    dm.qsave(doc.modelspace(), os.path.join(OUT, 'juris_offset_bridge_drawing.png'), bg='#FFFFFF', dpi=220)

def preview():
    import trimesh, matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    _argv = sys.argv; sys.argv = [sys.argv[0], '6061']
    import bridge_base as BB
    sys.argv = _argv
    mesh = trimesh.load(os.path.join(OUT, 'juris_offset_bridge.stl'))
    views = [('offset bridge', 22, -30, 1.0, (0, 0, 0)), ('front', 2, 0, 1.0, (0, 0, 0)), ('crown and notches, bass side', 38, -20, 2.4, (-12, 0, 9))]
    fig, axs = plt.subplots(3, 1, figsize=(9, 9), dpi=150)
    for ax, (t, el, az, z, c) in zip(axs, views):
        ax.imshow(BB._render(mesh, el, az, zoom=z, center=c), cmap='gray', vmin=0, vmax=1); ax.set_axis_off(); ax.set_title(t, fontsize=9)
    fig.suptitle(f'Juris offset bridge: {MAT["name"].lower()}, 9.5" radius, 73 mm legs, {PS["label"].lower()}', fontsize=9)
    plt.tight_layout(); plt.savefig(os.path.join(OUT, 'juris_offset_bridge.png'), facecolor='white'); plt.close(fig)

if __name__ == '__main__':
    main()

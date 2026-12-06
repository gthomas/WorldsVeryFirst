"""Juris tune-o-matic-style bridge (JPI-T1): solid body, six individually intonated brass saddles, nothing that rattles.

  - BODY: machined from solid (no cast channel to sag), octagonal pads over 4.4 mm post holes at 74 mm, front and back
    walls cut at the C-75 body's bevel angle (37.1 deg). Six separate saddle pockets divided by thin ribs, so each saddle
    is guided on both sides and cannot twist or buzz. M3 set screws in the pad ends lock the body to the posts.
  - SADDLES: solid brass blocks topped with the Juris crown (ridge, 0.8 mm land, flanks at 37.1 deg) and a 60 deg V notch
    sized to the string; 12" radius across the six.
  - NO RETAINING WIRE: each saddle is moved by an M2.5 intonation screw from the back (heads low on the rear face, well
    below the strings) and clamped by an M2 screw from underneath through a slot in its pocket floor.
  - TRAVEL: about +/-2.2 mm per saddle around a pocket centre set 3.0 mm past the scale: 0.8 to 5.2 mm of compensation,
    which covers any gauge with a wound or plain G.

Run: python tom_bridge.py [6061|stainless|brass] [p11|w11|flats12p]   (body material; saddles are always brass)
     -> tom_bridge/<preset>/<material>/  (body + six saddle STEPs and STLs, drawing PDF/DXF, preview PNG, report.json)
Units mm. Origin: centre of the body's bottom face on the post line. X across the strings, +Y toward the neck, Z up."""
import math, os, sys, json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MATERIAL = sys.argv[1] if len(sys.argv) > 1 else '6061'
PRESET = sys.argv[2] if len(sys.argv) > 2 else 'p11'
MAT = {'6061': dict(name='6061-T6 ALUMINUM', density=2.70e-3), 'stainless': dict(name='303 STAINLESS', density=8.00e-3),
       'brass': dict(name='C360 BRASS', density=8.50e-3)}[MATERIAL]
BRASS = 8.50e-3
PRESETS = {
    'p11': dict(label='.010-.011 SETS, PLAIN G', gauges_in=[0.049, 0.038, 0.028, 0.018, 0.014, 0.011], comp=[4.3, 3.5, 2.9, 3.6, 3.0, 1.6]),
    'w11': dict(label='.011-.012 SETS AND FLATS, WOUND G', gauges_in=[0.050, 0.040, 0.030, 0.022, 0.015, 0.011], comp=[4.3, 3.5, 2.9, 2.6, 3.0, 1.6]),
    'flats12p': dict(label='.012 FLATWOUNDS, PLAIN .020 G', gauges_in=[0.052, 0.042, 0.032, 0.020, 0.016, 0.012], comp=[4.5, 3.7, 3.1, 3.9, 3.1, 1.5]),
}
PS = PRESETS[PRESET]
OUT = os.path.join(HERE, 'tom_bridge', PRESET, MATERIAL); os.makedirs(OUT, exist_ok=True)
STRINGS = ['E6', 'A', 'D', 'G', 'B', 'E1']

P = dict(
    post_line_comp=2.5, comp=PS['comp'], gauges_in=PS['gauges_in'], e_to_e=52.4, radius=304.8,
    stud_spacing=74.0, post_hole=4.4, lock_tap=2.5, lock_z=4.0,          # M3 post lock set screws from the pad ends
    bridge_h=28.42, base_top_at_stud=10.64, wheel_gap=1.5, wheel_t=3.2,  # string height: same stack as the Juris bar
    body_w=16.0, body_h=7.5, pad_af=16.0, floor=2.5, pocket_y=11.0, pocket_comp=3.0, rib=1.2,   # pockets centred 3.0 past scale
    bevel_angle=math.degrees(math.atan2(15.875, 21.0)), bevel_drop=2.0,  # top edges of the front/back walls
    saddle_len=6.6, saddle_fit=0.05, land=0.8,
    flank_angle=math.degrees(math.atan2(15.875, 21.0)),
    into_tap=2.05, into_clear=2.7, into_z=4.6, into_depth=5.0,         # M2.5 intonation screws
    clamp_tap=1.6, clamp_slot_w=2.3, clamp_depth=4.0,                   # M2 clamp screws from below
    notch_angle=60.0, notch_seat=0.35,
)
X_STR = np.linspace(-P['e_to_e'] / 2, P['e_to_e'] / 2, 6)
PITCH = X_STR[1] - X_STR[0]
SAD_W = PITCH - P['rib'] - 2 * P['saddle_fit']                     # saddle width across the strings
POCKET_Y = P['pocket_y']                                           # pocket length along the strings
POCKET_C = P['post_line_comp'] - P['pocket_comp']                  # pocket centre, behind the post line
BACK_WALL = P['body_w'] / 2 + POCKET_C - POCKET_Y / 2
TRAVEL = (POCKET_Y - P['saddle_len']) / 2
Y_STR = [P['post_line_comp'] - c for c in P['comp']]               # nominal break points (+Y toward neck)
Z0 = P['base_top_at_stud'] + P['wheel_gap'] + P['wheel_t']
H_C = P['bridge_h'] - Z0
def crown_z(x): return H_C - (P['radius'] - math.sqrt(P['radius'] ** 2 - x ** 2))
GAUGE = [g * 25.4 for g in P['gauges_in']]
_ha = math.radians(P['notch_angle'] / 2)
NOTCH_D = [d * P['notch_seat'] + (d / 2 / math.sin(_ha) - d / 2) for d in GAUGE]

from OCP.gp import gp_Pnt, gp_Vec, gp_Ax2, gp_Dir
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeBox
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
def box(x0, y0, z0, dx, dy, dz): return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), dx, dy, dz).Shape()
def cyl(p, d, r, h): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*p), gp_Dir(*d)), r, h).Shape()
def clean(s):
    u = ShapeUpgrade_UnifySameDomain(s, True, True, True); u.Build(); return u.Shape()
def octagon(cx, cy, af):
    r = af / 2 / math.cos(math.radians(22.5))
    return [(cx + r * math.cos(math.radians(22.5 + 45 * k)), cy + r * math.sin(math.radians(22.5 + 45 * k))) for k in range(8)]

def body():
    W, H, xs = P['body_w'], P['body_h'], P['stud_spacing'] / 2
    s = box(-xs, -W / 2, 0, 2 * xs, W, H)
    for sx in (-1, 1): s = op(BRepAlgoAPI_Fuse, s, prism([(x, y, 0) for x, y in octagon(sx * xs, 0, P['pad_af'])], (0, 0, H)))
    # bevel the top edges of the front and back walls at the body angle
    t = math.tan(math.radians(P['bevel_angle'])); d = P['bevel_drop']; run = d / t
    for sy in (-1, 1):
        wedge = [(-xs - 10, sy * (W / 2 - run), H), (-xs - 10, sy * (W / 2 + 1), H - d - (1 * t)), (-xs - 10, sy * (W / 2 + 1), H + 2), (-xs - 10, sy * (W / 2 - run), H + 2)]
        s = op(BRepAlgoAPI_Cut, s, prism(wedge, (2 * xs + 20, 0, 0)))
    # six pockets, ribs between
    pw = PITCH - P['rib']
    for x in X_STR:
        s = op(BRepAlgoAPI_Cut, s, box(x - pw / 2, POCKET_C - POCKET_Y / 2, P['floor'], pw, POCKET_Y, H))
        # intonation screw clearance through the back wall, and clamp slot through the floor
        s = op(BRepAlgoAPI_Cut, s, cyl((x, -W / 2 - 1, P['into_z']), (0, 1, 0), P['into_clear'] / 2, BACK_WALL + 2))
        sl = P['clamp_slot_w']; L = 2 * TRAVEL + sl
        s = op(BRepAlgoAPI_Cut, s, box(x - sl / 2, POCKET_C - L / 2 + sl / 2, -1, sl, L - sl, P['floor'] + 2))
        for sy in (-1, 1): s = op(BRepAlgoAPI_Cut, s, cyl((x, POCKET_C + sy * (L / 2 - sl / 2), -1), (0, 0, 1), sl / 2, P['floor'] + 2))
    for sx in (-1, 1):
        s = op(BRepAlgoAPI_Cut, s, cyl((sx * xs, 0, -1), (0, 0, 1), P['post_hole'] / 2, H + 2))
        s = op(BRepAlgoAPI_Cut, s, cyl((sx * (xs + P['pad_af'] / 2 + 1), 0, P['lock_z']), (-sx, 0, 0), P['lock_tap'] / 2, P['pad_af'] / 2 + 1))
    return clean(s)

def saddle(i):
    """saddle i in the body frame at its nominal position (ridge at the string's nominal break point)"""
    x = X_STR[i]; L = P['saddle_len']; w = SAD_W; z0 = P['floor']; yc = Y_STR[i]
    t = math.tan(math.radians(P['flank_angle']))
    y_lo, y_hi = yc - L / 2, yc + L / 2
    zt = crown_z(x) + 0.6; yl, yr = yc - P['land'] / 2, yc + P['land'] / 2
    zl = zt - (yl - y_lo) * t; zr = zt - (y_hi - yr) * t
    sec = [(y_lo, z0), (y_hi, z0), (y_hi, max(zr, z0 + 3)), (yr, zt), (yl, zt), (y_lo, max(zl, z0 + 3))]
    s = prism([(x - w / 2, y, z) for y, z in sec], (w, 0, 0))
    R = P['radius']
    s = op(BRepAlgoAPI_Common, s, cyl((0, -50, H_C - R), (0, 1, 0), R, 100))
    nd = NOTCH_D[i]; za = crown_z(x) - nd; ztop = crown_z(x) + 2; ww = (ztop - za) * math.tan(_ha)
    s = op(BRepAlgoAPI_Cut, s, prism([(x, y_lo - 1, za), (x + ww, y_lo - 1, ztop), (x - ww, y_lo - 1, ztop)], (0, L + 2, 0)))
    s = op(BRepAlgoAPI_Cut, s, cyl((x, y_lo - 1, P['into_z']), (0, 1, 0), P['into_tap'] / 2, P['into_depth'] + 1))   # intonation, tapped
    s = op(BRepAlgoAPI_Cut, s, cyl((x, yc, z0 - 1), (0, 0, 1), P['clamp_tap'] / 2, P['clamp_depth'] + 1))             # clamp, tapped
    return clean(s)

def save(shape, name, density):
    assert BRepCheck_Analyzer(shape).IsValid(), name
    w = STEPControl_Writer(); w.Transfer(shape, STEPControl_AsIs); w.Write(os.path.join(OUT, name + '.step'))
    BRepMesh_IncrementalMesh(shape, 0.02, False, 0.15, True); StlAPI_Writer().Write(shape, os.path.join(OUT, name + '.stl'))
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(shape, g); return round(g.Mass() * density, 1)

def main():
    mb = save(body(), 'juris_tom_body', MAT['density'])
    ms = [save(saddle(i), f'juris_tom_saddle_{n}', BRASS) for i, n in enumerate(STRINGS)]
    rep = dict(units='mm', body_material=MAT['name'], saddles='C360 BRASS', preset=PRESET, preset_label=PS['label'],
               mass_g=dict(body=mb, saddles=round(sum(ms), 1), total=round(mb + sum(ms) + 1.5, 1)),   # + ~1.5 g of screws
               travel_each_way=round(TRAVEL, 2), saddle_width=round(SAD_W, 2), z0=round(Z0, 2),
               strings={n: dict(x=round(float(x), 2), nominal_break_y=round(y, 2), comp_past_scale=c, crown_z=round(crown_z(x), 2),
                                gauge_in=g, notch_depth=round(nd, 2), range_past_scale=[round(P['pocket_comp'] - TRAVEL, 2), round(P['pocket_comp'] + TRAVEL, 2)])
                        for n, x, y, c, g, nd in zip(STRINGS, X_STR, Y_STR, P['comp'], P['gauges_in'], NOTCH_D)},
               params={k: (round(v, 3) if isinstance(v, float) else v) for k, v in P.items()})
    json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)
    drawing(rep); preview()
    print(json.dumps(rep['mass_g']), 'travel +/-', rep['travel_each_way'])

def drawing(rep):
    import ezdxf
    from ezdxf.enums import TextEntityAlignment
    doc = ezdxf.new('R2010', setup=True); doc.units = ezdxf.units.MM; m = doc.modelspace()
    for n, c in (('OUTLINE', 7), ('HIDDEN', 8), ('CENTER', 1), ('DIM', 5), ('TEXT', 7)): doc.layers.add(n, color=c)
    doc.layers.get('HIDDEN').dxf.linetype = 'DASHED'; doc.layers.get('CENTER').dxf.linetype = 'CENTER'
    def pl(pts, layer='OUTLINE', close=True): m.add_lwpolyline(pts, close=close, dxfattribs={'layer': layer})
    def txt(s, p, h=2.4): m.add_text(s, height=h, dxfattribs={'layer': 'TEXT'}).set_placement(p, align=TextEntityAlignment.MIDDLE_LEFT)
    ov = {'dimtxt': 2.2, 'dimasz': 1.8, 'dimexo': 0.8, 'dimexe': 1.0, 'dimdec': 2, 'dimgap': 0.6, 'dimlfac': 1.0}
    def dim(p1, p2, base, angle=0): m.add_linear_dim(base=base, p1=p1, p2=p2, angle=angle, dimstyle='EZDXF', override=ov, dxfattribs={'layer': 'DIM'}).render()
    W, H, xs = P['body_w'], P['body_h'], P['stud_spacing'] / 2; xo = xs + P['pad_af'] / 2; pw = PITCH - P['rib']
    # front elevation: body with pockets (hidden) + saddles
    pl([(-xo, 0), (xo, 0), (xo, H), (-xo, H)])
    for x in X_STR:
        pl([(x - pw / 2, H), (x - pw / 2, P['floor']), (x + pw / 2, P['floor']), (x + pw / 2, H)], 'HIDDEN', False)
        ztop = crown_z(x); pl([(x - SAD_W / 2, P['floor']), (x - SAD_W / 2, ztop - 0.6), (x + SAD_W / 2, ztop - 0.6), (x + SAD_W / 2, P['floor'])], close=False)
        i = list(X_STR).index(x); nd = NOTCH_D[i]; w = nd * math.tan(_ha)
        pl([(x - w, ztop), (x, ztop - nd), (x + w, ztop)], close=False)
        m.add_line((x, ztop + 1), (x, ztop + 5), dxfattribs={'layer': 'CENTER'})
    for sx in (-1, 1):
        m.add_line((sx * xs, -3), (sx * xs, H + 4), dxfattribs={'layer': 'CENTER'})
        pl([(sx * xs - P['post_hole'] / 2, 0), (sx * xs - P['post_hole'] / 2, H), (sx * xs + P['post_hole'] / 2, H), (sx * xs + P['post_hole'] / 2, 0)], 'HIDDEN', False)
    dim((-xo, 0), (xo, 0), (0, -8)); dim((-xs, 0), (xs, 0), (0, -14)); dim((X_STR[0], crown_z(X_STR[0])), (X_STR[-1], crown_z(X_STR[-1])), (0, H_C + 8))
    dim((xo, 0), (xo, H), (xo + 6, 0), 90); dim((0, 0), (0, H_C), (4, 0), 90)
    txt(f'FRONT ELEVATION - SADDLES AT NOMINAL, CROWN R{P["radius"]:.1f} (12 IN)', (-xo, -24), 3.0)
    # plan
    oy = 45
    pl([(-xs, oy - W / 2), (xs, oy - W / 2)], close=False); pl([(-xs, oy + W / 2), (xs, oy + W / 2)], close=False)
    for sx in (-1, 1):
        pl([(x, y + oy) for x, y in octagon(sx * xs, 0, P['pad_af'])]); m.add_circle((sx * xs, oy), P['post_hole'] / 2, dxfattribs={'layer': 'OUTLINE'})
    for i, x in enumerate(X_STR):
        pl([(x - pw / 2, oy + POCKET_C - POCKET_Y / 2), (x + pw / 2, oy + POCKET_C - POCKET_Y / 2), (x + pw / 2, oy + POCKET_C + POCKET_Y / 2), (x - pw / 2, oy + POCKET_C + POCKET_Y / 2)], 'HIDDEN')
        yc = Y_STR[i]; pl([(x - SAD_W / 2, oy + yc - P['saddle_len'] / 2), (x + SAD_W / 2, oy + yc - P['saddle_len'] / 2), (x + SAD_W / 2, oy + yc + P['saddle_len'] / 2), (x - SAD_W / 2, oy + yc + P['saddle_len'] / 2)])
        m.add_line((x - SAD_W / 2, oy + yc), (x + SAD_W / 2, oy + yc), dxfattribs={'layer': 'OUTLINE'})
        txt(STRINGS[i], (x - 1.5, oy + W / 2 + 4 + (i % 2) * 4), 2.0)
    dim((-xo, oy - W / 2), (-xo, oy + W / 2), (-xo - 6, oy), 90)
    dim((X_STR[2] - pw / 2, oy + POCKET_C - POCKET_Y / 2), (X_STR[2] - pw / 2, oy + POCKET_C + POCKET_Y / 2), (X_STR[2] - pw / 2 - 3, oy), 90)
    txt('PLAN - SADDLES AT NOMINAL; LINE ACROSS EACH = BREAK POINT; +Y TOWARD NECK', (-xo, oy + W / 2 + 15), 3.0)
    ty = -36
    txt('STRING   GAUGE   NOMINAL PAST SCALE   RANGE PAST SCALE   NOTCH DEPTH', (-xo, ty), 2.4)
    for i, (n, v) in enumerate(rep['strings'].items()):
        txt(f'{n:<8} .{int(round(v["gauge_in"] * 1000)):03d}    {v["comp_past_scale"]:4.1f}                 {v["range_past_scale"][0]:4.1f} - {v["range_past_scale"][1]:4.1f}         {v["notch_depth"]:.2f}', (-xo, ty - 4.5 * (i + 1)), 2.4)
    notes = [f'JURIS JPI-T1  -  BODY: {MAT["name"]}  -  SADDLES: C360 BRASS (6, EACH NOTCHED FOR ITS STRING)  -  {PS["label"]}',
             f'BODY: 6 POCKETS {pw:.2f} x {POCKET_Y:.1f}, FLOOR {P["floor"]}, RIBS {P["rib"]}. WALL TOPS BEVELLED {P["bevel_angle"]:.1f} DEG x {P["bevel_drop"]} DEEP. POSTS {P["post_hole"]} THRU AT {P["stud_spacing"]:.0f} CTRS',
             f'BODY: 6X {P["into_clear"]} THRU REAR WALL AT Z {P["into_z"]} (INTONATION); 6X CLAMP SLOTS {P["clamp_slot_w"]} WIDE THRU FLOOR; 2X M3 TAPPED FROM PAD ENDS INTO POST HOLES (LOCK)',
             f'SADDLES: {SAD_W:.2f} x {P["saddle_len"]} (FIT {P["saddle_fit"]} PER SIDE IN POCKET). M2.5 TAPPED {P["into_depth"]:.0f} DEEP FROM REAR FACE; M2 TAPPED {P["clamp_depth"]:.0f} DEEP FROM BOTTOM',
             f'TRAVEL +/-{TRAVEL:.1f} PER SADDLE. HARDWARE: 6X M2.5 x 8 PAN HEAD (INTONATION), 6X M2 x 4 SOCKET CAP (CLAMP, FROM BELOW), 2X M3 x 4 SET SCREW (POST LOCK)',
             'UNITS MM. ORIGIN: BODY BOTTOM, CENTER, ON POST LINE. BREAK SHARP EDGES 0.2 MAX EXCEPT THE SADDLE LANDS']
    for i, n in enumerate(notes): txt(n, (-xo, ty - 36 - 5 * i), 2.4)
    doc.saveas(os.path.join(OUT, 'juris_tom_drawing.dxf'))
    import matplotlib; matplotlib.use('Agg')
    from ezdxf.addons.drawing import matplotlib as dm
    dm.qsave(doc.modelspace(), os.path.join(OUT, 'juris_tom_drawing.pdf'), bg='#FFFFFF')
    dm.qsave(doc.modelspace(), os.path.join(OUT, 'juris_tom_drawing.png'), bg='#FFFFFF', dpi=200)

def preview():
    import trimesh, matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    _argv = sys.argv; sys.argv = [sys.argv[0], '6061']
    import bridge_base as BB
    sys.argv = _argv
    parts = [trimesh.load(os.path.join(OUT, 'juris_tom_body.stl'))] + [trimesh.load(os.path.join(OUT, f'juris_tom_saddle_{n}.stl')) for n in STRINGS]
    asm = trimesh.util.concatenate(parts)
    views = [('from behind: intonation screw holes low in the rear wall', 26, -30, 1.0, (0, 0, 6)), ('from the neck side', 22, -150, 1.0, (0, 0, 6)), ('saddles, bass side', 38, -20, 2.4, (-14, 0, 9))]
    fig, axs = plt.subplots(3, 1, figsize=(9, 9), dpi=150)
    for ax, (t, el, az, z, c) in zip(axs, views):
        ax.imshow(BB._render(asm, el, az, zoom=z, center=c), cmap='gray', vmin=0, vmax=1); ax.set_axis_off(); ax.set_title(t, fontsize=9)
    fig.suptitle(f'Juris JPI-T1: {MAT["name"].lower()} body, brass saddles, {PS["label"].lower().replace(' g', ' G')}', fontsize=9)
    plt.tight_layout(); plt.savefig(os.path.join(OUT, 'juris_tom.png'), facecolor='white'); plt.close(fig)

if __name__ == '__main__':
    main()

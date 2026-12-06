"""Juris adjustable offset bridge: Juris bar on a folded stainless plate, for Jazzmaster / Jaguar thimbles.

Unlike the one-piece offset bridge (offset_bridge.py), the bar here intonates on any guitar, wherever its thimbles sit:
  - PLATE: laser-cut, 304 stainless (SendCutSend-style). Two ears at the rear corners fold up, outboard of the legs and
    clear of the string path, and carry the two intonation screws. Leg holes are slotted +/-0.5 mm so one plate fits 72.5-73.5 mm thimble spacing (MIJ and US).
  - BAR: the Juris crown (stepped per-string ridges at the body's bevel angle, 60 deg V notches), running out over the
    legs (underside relief clears the leg screws) to the ears, with two M3 height screws (Tele style: tips on the plate, adjusted from the top) and two tapped M3
    holes in its rear face for the intonation screws. Springs over the intonation screws push the bar toward the neck;
    the screws pull it back. Turn both to move it, one to angle it: about +/-3 mm of travel.
  - LEGS: two short turned legs, M4 tapped both ends: screwed to the plate from the top, with an M4 set screw in the
    foot for coarse height. Leg diameter is per guitar (THIMBLES below); the assembly rocks in the thimbles.

Run: python offset_plate.py [brass|stainless|6061] [p11|w11] [r9.5|r7.25] [av|mij]
     -> offset_plate/<preset>-<radius>/<material>/  (bar STEP, plate STEP + flat DXF, leg STEP, drawing PDF, render)
Units mm. Origin: centre of the plate's top face on the leg line. X across strings, +Y toward the neck, Z up."""
import math, os, sys, json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
A = sys.argv[1:] + [None] * 4
MATERIAL = A[0] or 'brass'; PRESET = A[1] or 'p11'; RAD = A[2] or 'r9.5'; THIM = A[3] or 'av'
MAT = {'brass': dict(name='C360 BRASS', density=8.50e-3), 'stainless': dict(name='303 STAINLESS', density=8.00e-3),
       '6061': dict(name='6061-T6 ALUMINUM', density=2.70e-3)}[MATERIAL]
PRESETS = {
    'p11': dict(label='.010-.011 SETS, PLAIN G; SUITS 9s-12s', gauges_in=[0.049, 0.038, 0.028, 0.018, 0.014, 0.011], comp=[4.3, 3.5, 2.9, 3.6, 3.0, 1.6]),
    'w11': dict(label='.011-.012 SETS AND FLATS, WOUND G; SUITS 11s-13s', gauges_in=[0.050, 0.040, 0.030, 0.022, 0.015, 0.011], comp=[4.3, 3.5, 2.9, 2.6, 3.0, 1.6]),
}
RADII = {'r9.5': 241.3, 'r7.25': 184.15}
# thimble standards. 'av' from Fender's American Vintage spec (.312" inside); 'mij' is a PLACEHOLDER until measured.
THIMBLES = {'av': dict(label='AMERICAN VINTAGE (.312 IN ID), 73 MM', leg_d=7.6, spacing=73.0),
            'mij': dict(label='MIJ - PLACEHOLDER, MEASURE THIMBLE ID + SPACING', leg_d=7.6, spacing=72.5)}
PS, TH = PRESETS[PRESET], THIMBLES[THIM]
OUT = os.path.join(HERE, 'offset_plate', f'{PRESET}-{RAD}', MATERIAL); os.makedirs(OUT, exist_ok=True)
STRINGS = ['E6', 'A', 'D', 'G', 'B', 'E1']

P = dict(
    comp=PS['comp'], gauges_in=PS['gauges_in'], radius=RADII[RAD], e_to_e=52.5,
    # plate (304 stainless .060")
    t=1.524, bend_r=1.524, k=0.44, relief_w=1.6, plate_x=47.5, plate_front=9.0, chamfer=5.0,
    leg_line_y=0.0, leg_spacing=TH['spacing'], leg_slot=4.4, leg_slot_play=0.5,
    # intonation ears: folded up at the plate's rear corners, OUTSIDE the leg line and well clear of the strings
    tab_y=-15.0, tab_h=10.0, ear_x0=40.5, into_x=43.5, into_slot_w=3.4, into_slot_h=6.0,
    # bar
    bar_x=46.5, bar_w=12.0, bar_body=6.0, crown_h=9.0, land=0.8,
    channel_x0=32.0, channel_x1=41.0, channel_d=2.6,           # underside relief over the leg screws' button heads
    flank_angle=math.degrees(math.atan2(15.875, 21.0)), crown_overhang=2.0, end_chamfer=4.0,
    notch_angle=60.0, notch_seat=0.35,
    height_x=43.5, height_y=3.0, height_tap=2.5, gap=3.0,      # M3 height screws (tap 2.5), bar sits 3 mm over the plate
    into_tap=2.5, into_depth=7.0, into_z=3.5,                  # M3 intonation screws into the bar's rear face, at the ends
    # legs
    leg_d=TH['leg_d'], leg_len=14.0, leg_top_tap=3.3, leg_top_depth=6.0, leg_foot_tap=3.3, leg_foot_depth=7.0,
)
X_STR = np.linspace(-P['e_to_e'] / 2, P['e_to_e'] / 2, 6)
Y_STR = [-c for c in P['comp']]                     # break points behind the leg line (thimbles at the scale length)
GAUGE = [g * 25.4 for g in P['gauges_in']]
_ha = math.radians(P['notch_angle'] / 2)
NOTCH_D = [d * P['notch_seat'] + (d / 2 / math.sin(_ha) - d / 2) for d in GAUGE]
def crown_z(x): return P['crown_h'] - (P['radius'] - math.sqrt(P['radius'] ** 2 - x ** 2))   # bar frame (z0 = bar bottom)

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
def cyl(p, d, r, h): return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*p), gp_Dir(*d)), r, h).Shape()
def clean(s):
    u = ShapeUpgrade_UnifySameDomain(s, True, True, True); u.Build(); return u.Shape()
def slot2d(cx, cy, w, l, n=10, axis='x'):
    """stadium outline: width w, overall length l along axis"""
    r = w / 2; h = (l - w) / 2; pts = []
    for sgn in (1, -1):
        for k in range(n + 1):
            a = math.pi / 2 - sgn * math.pi / 2 + math.pi * k / n * 1 - math.pi / 2
            a = (-math.pi / 2 + math.pi * k / n) if sgn == 1 else (math.pi / 2 + math.pi * k / n)
            px, py = sgn * h + r * math.cos(a), r * math.sin(a)
            pts.append((cx + px, cy + py) if axis == 'x' else (cx + py, cy + px))
    return pts

# ---------------- bar
def bar():
    W, hb, bx = P['bar_w'], P['bar_body'], P['bar_x']; c = P['end_chamfer']; t = math.tan(math.radians(P['flank_angle']))
    plan = [(-bx + c, -W / 2), (bx - c, -W / 2), (bx, -W / 2 + c), (bx, W / 2 - c), (bx - c, W / 2), (-bx + c, W / 2), (-bx, W / 2 - c), (-bx, -W / 2 + c)]
    s = prism([(x, y, 0) for x, y in plan], (0, 0, hb))
    edges = [X_STR[0] - P['crown_overhang']] + list((X_STR[:-1] + X_STR[1:]) / 2) + [X_STR[-1] + P['crown_overhang']]
    for i in range(6):
        x0, x1 = edges[i], edges[i + 1]; yc = Y_STR[i] + 2.95; zt = crown_z(X_STR[i]) + 0.6   # bar centred on its ridge band
        yl, yr = yc - P['land'] / 2, yc + P['land'] / 2
        zl = zt - (yl + W / 2) * t; zr = zt - (W / 2 - yr) * t
        sec = [(-W / 2, hb - 0.01), (W / 2, hb - 0.01), (W / 2, max(zr, hb)), (yr, zt), (yl, zt), (-W / 2, max(zl, hb))]
        s = op(BRepAlgoAPI_Fuse, s, prism([(x0, y, z) for y, z in sec], (x1 - x0, 0, 0)))
    R = P['radius']
    s = op(BRepAlgoAPI_Common, s, cyl((0, -50, P['crown_h'] - R), (0, 1, 0), R, 100))
    for x, nd in zip(X_STR, NOTCH_D):
        za = crown_z(x) - nd; zt = crown_z(x) + 2.0; w = (zt - za) * math.tan(_ha)
        s = op(BRepAlgoAPI_Cut, s, prism([(x, -W, za), (x + w, -W, zt), (x - w, -W, zt)], (0, 2 * W, 0)))
    for sx in (-1, 1):
        x0 = P['channel_x0'] if sx > 0 else -P['channel_x1']
        s = op(BRepAlgoAPI_Cut, s, BRepPrimAPI_MakeBox(gp_Pnt(x0, -W, -1), P['channel_x1'] - P['channel_x0'], 2 * W, 1 + P['channel_d']).Shape())
        s = op(BRepAlgoAPI_Cut, s, cyl((sx * P['height_x'], P['height_y'], -1), (0, 0, 1), P['height_tap'] / 2, 30))  # height screw, thru
        s = op(BRepAlgoAPI_Cut, s, cyl((sx * P['into_x'], -W / 2 - 1, P['into_z']), (0, 1, 0), P['into_tap'] / 2, P['into_depth'] + 1))
    return clean(s)
BAR_Y = -2.95     # bar centre behind the leg line at nominal (so the break points land at -comp)

# ---------------- plate (formed) + flat pattern
def plate_outline():
    X, F, c = P['plate_x'], P['plate_front'], P['chamfer']; yb = P['tab_y']
    return [(-X, yb), (X, yb), (X, F - c), (X - c, F), (-X + c, F), (-X, F - c)]
def plate():
    t = P['t']
    s = prism([(x, y, -t) for x, y in plate_outline()], (0, 0, t))
    rd = P['bend_r'] + t; e0, X = P['ear_x0'], P['plate_x']
    for sx in (-1, 1):   # ears (outboard of the legs), each with a bend relief on its inner side
        xa, xb = (e0, X) if sx > 0 else (-X, -e0)
        s = op(BRepAlgoAPI_Fuse, s, prism([(xa, P['tab_y'], -t), (xb, P['tab_y'], -t), (xb, P['tab_y'], P['tab_h']), (xa, P['tab_y'], P['tab_h'])], (0, -t, 0)))
        xr = e0 - P['relief_w'] if sx > 0 else -e0
        s = op(BRepAlgoAPI_Cut, s, BRepPrimAPI_MakeBox(gp_Pnt(xr, P['tab_y'], -t - 1), P['relief_w'], rd, t + 2).Shape())
    for sx in (-1, 1):
        s = op(BRepAlgoAPI_Cut, s, prism([(x, y, -t - 1) for x, y in slot2d(sx * P['leg_spacing'] / 2, 0, P['leg_slot'], P['leg_slot'] + 2 * P['leg_slot_play'])], (0, 0, t + 2)))
        zc = P['gap'] + P['into_z']   # intonation screw height at nominal; slot lets the bar move up and down
        sl = [(x, z) for x, z in slot2d(sx * P['into_x'], zc, P['into_slot_w'], P['into_slot_h'], axis='y')]
        s = op(BRepAlgoAPI_Cut, s, prism([(x, P['tab_y'] + 1, z) for x, z in sl], (0, -t - 2, 0)))
    return clean(s)
def flat_pattern_dxf(path):
    """unfolded plate for laser cutting: tab laid out behind the bend; bend allowance from k-factor"""
    import ezdxf
    t, r, k = P['t'], P['bend_r'], P['k']
    ba = math.pi / 2 * (r + k * t)                     # bend allowance, 90 deg
    # flange length measured from the plate's outer mould line: tab outside height = tab_h + t
    flange = (P['tab_h'] + t) - (r + t) + ba - 0.0     # flat length past the bend start
    yb = P['tab_y'] - t + (r + t)                      # bend starts r+t in from the outside back face
    doc = ezdxf.new('R2010'); doc.units = ezdxf.units.MM; m = doc.modelspace()
    doc.layers.add('CUT', color=7); doc.layers.add('BEND', color=1); doc.layers.add('TEXT', color=3)
    X, F, c, e0 = P['plate_x'], P['plate_front'], P['chamfer'], P['ear_x0']
    rw, rd = P['relief_w'], r + t                     # bend relief on the inner side of each ear
    pts = [(-X, yb - flange), (-e0, yb - flange), (-e0, yb + rd), (-e0 + rw, yb + rd), (-e0 + rw, yb),
           (e0 - rw, yb), (e0 - rw, yb + rd), (e0, yb + rd), (e0, yb - flange), (X, yb - flange),
           (X, F - c), (X - c, F), (-X + c, F), (-X, F - c)]
    m.add_lwpolyline(pts, close=True, dxfattribs={'layer': 'CUT'})
    for sx in (-1, 1):
        m.add_lwpolyline(slot2d(sx * P['leg_spacing'] / 2, 0, P['leg_slot'], P['leg_slot'] + 2 * P['leg_slot_play']), close=True, dxfattribs={'layer': 'CUT'})
        zc = P['gap'] + P['into_z'] + t                # height above the plate's bottom face
        yc = yb - ((zc - (r + t)) + ba) if zc > r + t else yb - zc
        m.add_lwpolyline(slot2d(sx * P['into_x'], yc, P['into_slot_w'], P['into_slot_h'], axis='y'), close=True, dxfattribs={'layer': 'CUT'})
    for sx in (-1, 1): m.add_line((sx * e0, yb - ba / 2), (sx * X, yb - ba / 2), dxfattribs={'layer': 'BEND'})
    m.add_text(f'304 SS {t} MM (.060 IN). 2 EARS: BEND UP 90 DEG ON BEND LAYER, INSIDE R {r}. K {k}', height=2.0, dxfattribs={'layer': 'TEXT', 'insert': (-X, F + 4)})
    doc.saveas(path)

# ---------------- leg
def leg():
    s = cyl((0, 0, 0), (0, 0, 1), P['leg_d'] / 2, P['leg_len'])
    s = op(BRepAlgoAPI_Cut, s, cyl((0, 0, P['leg_len'] - P['leg_top_depth']), (0, 0, 1), P['leg_top_tap'] / 2, P['leg_top_depth'] + 1))
    s = op(BRepAlgoAPI_Cut, s, cyl((0, 0, -1), (0, 0, 1), P['leg_foot_tap'] / 2, P['leg_foot_depth'] + 1))
    return clean(s)

def save(shape, name, density=None):
    assert BRepCheck_Analyzer(shape).IsValid(), name
    w = STEPControl_Writer(); w.Transfer(shape, STEPControl_AsIs); w.Write(os.path.join(OUT, name + '.step'))
    BRepMesh_IncrementalMesh(shape, 0.03, False, 0.15, True); StlAPI_Writer().Write(shape, os.path.join(OUT, name + '.stl'))
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(shape, g); return round(g.Mass() * density, 1) if density else None

def main():
    mb = save(bar(), 'juris_offset_plate_bar', MAT['density'])
    mp = save(plate(), 'juris_offset_plate_plate', 8.0e-3)
    ml = save(leg(), 'juris_offset_plate_leg', 8.5e-3)
    flat_pattern_dxf(os.path.join(OUT, 'juris_offset_plate_plate_flat.dxf'))
    rep = dict(units='mm', bar_material=MAT['name'], preset=PRESET, preset_label=PS['label'], radius=RAD, thimbles=TH['label'],
               mass_g=dict(bar=mb, plate=mp, legs=round(2 * ml, 1), total=round(mb + mp + 2 * ml, 1)),
               strings={n: dict(x=round(float(x), 2), break_y_from_leg_line=round(y, 2), comp=c, gauge_in=g, notch_depth=round(nd, 2))
                        for n, x, y, c, g, nd in zip(STRINGS, X_STR, Y_STR, P['comp'], P['gauges_in'], NOTCH_D)},
               params={k: (round(v, 3) if isinstance(v, float) else v) for k, v in P.items()})
    json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)
    drawing(); preview()
    print(json.dumps(rep['mass_g']))

def drawing():
    import ezdxf
    from ezdxf.enums import TextEntityAlignment
    doc = ezdxf.new('R2010', setup=True); doc.units = ezdxf.units.MM; m = doc.modelspace()
    for n, c in (('OUTLINE', 7), ('HIDDEN', 8), ('CENTER', 1), ('DIM', 5), ('TEXT', 7)): doc.layers.add(n, color=c)
    doc.layers.get('HIDDEN').dxf.linetype = 'DASHED'; doc.layers.get('CENTER').dxf.linetype = 'CENTER'
    def pl(pts, layer='OUTLINE', close=True): m.add_lwpolyline(pts, close=close, dxfattribs={'layer': layer})
    def txt(s, p, h=2.4): m.add_text(s, height=h, dxfattribs={'layer': 'TEXT'}).set_placement(p, align=TextEntityAlignment.MIDDLE_LEFT)
    ov = {'dimtxt': 2.2, 'dimasz': 1.8, 'dimexo': 0.8, 'dimexe': 1.0, 'dimdec': 2, 'dimgap': 0.6, 'dimlfac': 1.0}
    def dim(p1, p2, base, angle=0): m.add_linear_dim(base=base, p1=p1, p2=p2, angle=angle, dimstyle='EZDXF', override=ov, dxfattribs={'layer': 'DIM'}).render()
    W, hb, bx = P['bar_w'], P['bar_body'], P['bar_x']; ex = X_STR[-1] + P['crown_overhang']
    # BAR front elevation
    pl([(-bx, 0), (bx, 0), (bx, hb), (ex, hb)] + [(x, crown_z(x)) for x in np.linspace(ex, -ex, 41)] + [(-ex, hb), (-bx, hb)])
    for sx in (-1, 1):
        x = sx * P['height_x']; r = P['height_tap'] / 2
        pl([(x - r, 0), (x - r, hb), (x + r, hb), (x + r, 0)], 'HIDDEN', False)
        m.add_line((sx * P['into_x'], P['into_z']), (sx * P['into_x'], P['into_z']), dxfattribs={'layer': 'HIDDEN'})
        m.add_circle((sx * P['into_x'], P['into_z']), P['into_tap'] / 2, dxfattribs={'layer': 'HIDDEN'})
    for x, nd in zip(X_STR, NOTCH_D):
        w = nd * math.tan(_ha); pl([(x - w, crown_z(x)), (x, crown_z(x) - nd), (x + w, crown_z(x))], close=False)
    dim((-bx, 0), (bx, 0), (0, -7)); dim((-P['height_x'], 0), (P['height_x'], 0), (0, -13)); dim((-P['into_x'], P['into_z']), (P['into_x'], P['into_z']), (0, -19))
    dim((X_STR[0], crown_z(X_STR[0])), (X_STR[-1], crown_z(X_STR[-1])), (0, P['crown_h'] + 7)); dim((bx, 0), (bx, hb), (bx + 5, 0), 90); dim((0, 0), (0, P['crown_h']), (5, 0), 90)
    txt(f'BAR - FRONT ELEVATION (CROWN R{P["radius"]:.2f})  -  {MAT["name"]}', (-bx, -28), 3.0)
    # BAR plan
    oy = 40; c = P['end_chamfer']
    pl([(-bx + c, oy - W / 2), (bx - c, oy - W / 2), (bx, oy - W / 2 + c), (bx, oy + W / 2 - c), (bx - c, oy + W / 2), (-bx + c, oy + W / 2), (-bx, oy + W / 2 - c), (-bx, oy - W / 2 + c)])
    edges = [X_STR[0] - P['crown_overhang']] + list((X_STR[:-1] + X_STR[1:]) / 2) + [X_STR[-1] + P['crown_overhang']]
    ridge = []
    for i in range(6): ridge += [(edges[i], oy + Y_STR[i] + 2.95), (edges[i + 1], oy + Y_STR[i] + 2.95)]
    pl(ridge, close=False)
    for sx in (-1, 1):
        m.add_circle((sx * P['height_x'], oy + P['height_y']), P['height_tap'] / 2, dxfattribs={'layer': 'OUTLINE'})
        pl([(sx * P['channel_x0'], oy - W / 2), (sx * P['channel_x0'], oy + W / 2)], 'HIDDEN', False); pl([(sx * P['channel_x1'], oy - W / 2), (sx * P['channel_x1'], oy + W / 2)], 'HIDDEN', False)
    for i, (x, n) in enumerate(zip(X_STR, STRINGS)): txt(n, (x - 1.5, oy + W / 2 + 4 + (i % 2) * 4), 2.0)
    dim((-bx, oy - W / 2), (-bx, oy + W / 2), (-bx - 5, oy), 90)
    txt('BAR - PLAN (STEPPED LINE = BREAK POINTS)', (-bx, oy + W / 2 + 15), 3.0)
    # PLATE plan + tab elevation, to the right
    ox = 120
    pl([(x + ox, y) for x, y in plate_outline()])
    for sx in (-1, 1): pl([(x + ox, y) for x, y in slot2d(sx * P['leg_spacing'] / 2, 0, P['leg_slot'], P['leg_slot'] + 2 * P['leg_slot_play'])])
    m.add_line((ox - P['plate_x'] - 2, 0), (ox + P['plate_x'] + 2, 0), dxfattribs={'layer': 'CENTER'})
    for sx in (-1, 1): pl([(ox + sx * P['ear_x0'], P['tab_y']), (ox + sx * P['plate_x'], P['tab_y'])], 'HIDDEN', False)
    dim((ox - P['plate_x'], P['tab_y']), (ox + P['plate_x'], P['tab_y']), (ox, P['tab_y'] - 7))
    dim((ox - P['leg_spacing'] / 2, 0), (ox + P['leg_spacing'] / 2, 0), (ox, P['plate_front'] + 6))
    dim((ox + P['plate_x'], P['tab_y']), (ox + P['plate_x'], P['plate_front']), (ox + P['plate_x'] + 6, 0), 90)
    txt('PLATE - PLAN (LEG LINE = 25.5 IN FROM NUT)', (ox - P['plate_x'], P['plate_front'] + 15), 3.0)
    ty = P['tab_y'] - 22
    X, e0, H = P['plate_x'], P['ear_x0'], P['tab_h'] + P['t']
    pl([(ox - X, ty), (ox + X, ty), (ox + X, ty + H), (ox + e0, ty + H), (ox + e0, ty + P['t']), (ox - e0, ty + P['t']), (ox - e0, ty + H), (ox - X, ty + H)])
    for sx in (-1, 1): pl([(x + ox, z + ty + P['t']) for x, z in slot2d(sx * P['into_x'], P['gap'] + P['into_z'], P['into_slot_w'], P['into_slot_h'], axis='y')])
    for x in X_STR: m.add_line((ox + x, ty + P['t']), (ox + x, ty + H + 4), dxfattribs={'layer': 'CENTER'})
    dim((ox - P['into_x'], ty), (ox + P['into_x'], ty), (ox, ty - 5)); dim((ox + X, ty), (ox + X, ty + H), (ox + X + 5, ty), 90)
    dim((ox + X_STR[-1], ty + H + 2), (ox + e0, ty + H + 2), (ox + 36, ty + H + 7))
    txt('PLATE - FROM BEHIND: EARS OUTSIDE THE STRINGS (CENTER LINES)', (ox - X, ty - 12), 3.0)
    # LEG
    lx, ly = ox + 70, 20; r = P['leg_d'] / 2
    pl([(lx - r, ly), (lx + r, ly), (lx + r, ly + P['leg_len']), (lx - r, ly + P['leg_len'])])
    pl([(lx - P['leg_top_tap'] / 2, ly + P['leg_len']), (lx - P['leg_top_tap'] / 2, ly + P['leg_len'] - P['leg_top_depth']), (lx + P['leg_top_tap'] / 2, ly + P['leg_len'] - P['leg_top_depth']), (lx + P['leg_top_tap'] / 2, ly + P['leg_len'])], 'HIDDEN', False)
    pl([(lx - P['leg_foot_tap'] / 2, ly), (lx - P['leg_foot_tap'] / 2, ly + P['leg_foot_depth']), (lx + P['leg_foot_tap'] / 2, ly + P['leg_foot_depth']), (lx + P['leg_foot_tap'] / 2, ly)], 'HIDDEN', False)
    dim((lx - r, ly), (lx + r, ly), (lx, ly - 5)); dim((lx + r, ly), (lx + r, ly + P['leg_len']), (lx + r + 5, ly), 90)
    txt('LEG (2X)', (lx - r, ly - 12), 3.0)
    notes = [f'JURIS ADJUSTABLE OFFSET BRIDGE  -  {PS["label"]}  -  THIMBLES: {TH["label"]}',
             f'BAR: {MAT["name"]}. 2X M3 x 0.5 TAPPED THRU AT X +/-{P["height_x"]}, Y {P["height_y"]:+} (HEIGHT SET SCREWS, TIPS ON PLATE). 2X M3 TAPPED {P["into_depth"]:.0f} DEEP IN REAR FACE AT X +/-{P["into_x"]}, Z {P["into_z"]}',
             f'BAR UNDERSIDE: {P["channel_d"]} DEEP RELIEF AT X +/-{P["channel_x0"]}-{P["channel_x1"]}, FULL DEPTH, CLEARING THE LEG SCREW HEADS',
             f'PLATE: 304 SS {P["t"]} MM (.060 IN), LASER CUT FROM THE FLAT DXF, TWO 90 DEG BENDS (EARS UP). LEG SLOTS {P["leg_slot"]} WIDE, +/-{P["leg_slot_play"]} MM ALONG X (72.5-73.5 MM SPACING)',
             f'LEGS: TURN FROM BRASS OR STEEL, {P["leg_d"]} DIA x {P["leg_len"]}, M4 x 0.7 TAPPED {P["leg_top_depth"]:.0f} DEEP TOP AND {P["leg_foot_depth"]:.0f} DEEP FOOT. LEG DIA PER THIMBLE: CHECK BEFORE ORDERING',
             'HARDWARE: 2X M4 x 6 BUTTON HEAD (LEG TO PLATE), 2X M4 x 10 SET SCREW (LEG FOOT, COARSE HEIGHT), 2X M3 x 8 SET SCREW (BAR HEIGHT),',
             '2X M3 x 16 PAN HEAD + 2X TELE-STYLE INTONATION SPRINGS (EARS TO BAR ENDS). UNITS MM.']
    for i, n in enumerate(notes): txt(n, (-bx, -60 - 5 * i), 2.4)
    doc.saveas(os.path.join(OUT, 'juris_offset_plate_drawing.dxf'))
    import matplotlib; matplotlib.use('Agg')
    from ezdxf.addons.drawing import matplotlib as dm
    dm.qsave(doc.modelspace(), os.path.join(OUT, 'juris_offset_plate_drawing.pdf'), bg='#FFFFFF')
    dm.qsave(doc.modelspace(), os.path.join(OUT, 'juris_offset_plate_drawing.png'), bg='#FFFFFF', dpi=200)

def preview():
    import trimesh, matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    _argv = sys.argv; sys.argv = [sys.argv[0], '6061']
    import bridge_base as BB
    sys.argv = _argv
    L = lambda n: trimesh.load(os.path.join(OUT, n + '.stl'))
    b = L('juris_offset_plate_bar').apply_translation([0, BAR_Y, P['gap']]); p = L('juris_offset_plate_plate')
    parts = [b, p]
    for sx in (-1, 1):
        parts.append(L('juris_offset_plate_leg').apply_translation([sx * P['leg_spacing'] / 2, 0, -P['t'] - P['leg_len']]))
        parts.append(trimesh.creation.cylinder(radius=3.8, height=2.2, sections=32).apply_translation([sx * P['leg_spacing'] / 2, 0, 1.1]))   # button heads
        sc = trimesh.creation.cylinder(radius=1.5, height=abs(P['tab_y'] - P['t'] - BAR_Y) + 6, sections=16)
        sc.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
        parts.append(sc.apply_translation([sx * P['into_x'], (P['tab_y'] + BAR_Y - P['bar_w'] / 2) / 2, P['gap'] + P['into_z']]))
    asm = trimesh.util.concatenate(parts)
    views = [('from behind: intonation screws through the ears, outside the strings', 24, -32, 1.0, (0, -2, 0)), ('from the neck side', 18, -150, 1.0, (0, -2, 0)),
             ('bar crown and notches', 38, -20, 2.4, (-12, BAR_Y, 9))]
    fig, axs = plt.subplots(3, 1, figsize=(9, 9), dpi=150)
    for ax, (t, el, az, z, c) in zip(axs, views):
        mesh = b if t.startswith('bar') else asm
        ax.imshow(BB._render(mesh, el, az, zoom=z, center=c), cmap='gray', vmin=0, vmax=1); ax.set_axis_off(); ax.set_title(t, fontsize=9)
    fig.suptitle(f'Juris adjustable offset bridge: {MAT["name"].lower()} bar on a stainless plate, {RAD[1:]}" radius, {PS["label"].lower()}', fontsize=9)
    plt.tight_layout(); plt.savefig(os.path.join(OUT, 'juris_offset_plate.png'), facecolor='white'); plt.close(fig)

if __name__ == '__main__':
    main()

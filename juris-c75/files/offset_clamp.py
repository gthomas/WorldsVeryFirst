"""Juris clamped offset bridge (JPI-O3): Juris bar clamped flat to a flat stainless plate, for Jazzmaster / Jaguar thimbles.

A simpler mechanism than the eared plate (offset_plate.py, JPI-O2): no bends, no springs, no intonation screws.
  - BAR: the Juris crown (stepped per-string ridges at the body's bevel angle, 60 deg V notches) on a solid body that
    sits flat on the plate. Two M3 clamp screws pass down through slots at the bar ends into tapped holes in the
    plate. Loosen them, slide or angle the bar (+/-2 mm at each end), tighten: the bar and plate become one piece.
    Access slots over the legs let a 2 mm hex key reach the height studs whatever the bar's setting.
  - PLATE: laser-cut 304 stainless, .120 in, flat. Tapped M4 at the legs and M3 at the clamp screws (SendCutSend-style
    cutting and tapping in one order). One plate per thimble spacing (THIMBLES below).
  - LEGS: turned, one piece: a foot that rocks in the thimble and an M4 stud threaded up through the plate, with a
    2 mm hex socket in its top. Turn a stud from above to set that side's height, strings on (as the originals do).

Run: python offset_clamp.py [brass|stainless|6061] [p11|w11] [r9.5|r7.25] [av|mij]
     -> offset_clamp/<preset>-<radius>/<material>/  (bar, plate, leg STEP + STL, plate DXF, drawing PDF, render)
Units mm. Origin: center of the plate's top face on the leg line. X across strings, +Y toward the neck, Z up."""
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
OUT = os.path.join(HERE, 'offset_clamp', f'{PRESET}-{RAD}', MATERIAL); os.makedirs(OUT, exist_ok=True)
STRINGS = ['E6', 'A', 'D', 'G', 'B', 'E1']

P = dict(
    comp=PS['comp'], gauges_in=PS['gauges_in'], radius=RADII[RAD], e_to_e=52.5,
    # plate: 304 SS .120", flat
    t=3.048, plate_x=49.5, plate_front=8.0, plate_back=-14.0, chamfer=5.0, leg_spacing=TH['spacing'], leg_tap=3.3, clamp_tap=2.5,
    # bar: sits on the plate; crown over the bar bottom
    bar_x=48.5, bar_w=15.0, bar_body=8.0, crown_h=12.0, land=0.8, end_chamfer=4.0,
    flank_angle=math.degrees(math.atan2(15.875, 21.0)), crown_overhang=2.0, notch_angle=60.0, notch_seat=0.35,
    travel=2.0,                                    # each end slides this far either way along Y
    clamp_x=44.0, clamp_slot_w=3.4,                # M3 clamp screws through Y slots at the bar ends
    stud_relief_x=(33.0, 40.0), stud_relief_d=3.6, # underside relief over the leg studs (their tops rise as the bar comes down)
    key_slot_w=2.8,                                # hex-key access slot over each stud, through the bar
    # legs: foot in the thimble + M4 stud through the plate
    leg_d=TH['leg_d'], foot_len=12.0, stud_d=4.0, stud_len=6.6, hex_af=2.0, hex_depth=2.5,
)
P['height_range'] = round(P['stud_len'] - P['t'], 2)   # stud top from 0 (flush with the plate top) to this far above it
BAR_Y = -2.95                                          # bar center behind the leg line at nominal
X_STR = np.linspace(-P['e_to_e'] / 2, P['e_to_e'] / 2, 6)
Y_STR = [-c for c in P['comp']]                        # break points behind the leg line (thimbles at the scale length)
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
def slot2d(cx, cy, w, l, n=12):
    """stadium outline along Y: width w, overall length l"""
    r = w / 2; h = (l - w) / 2; pts = []
    for k in range(n + 1): a = math.pi * k / n; pts.append((cx + r * math.cos(a), cy + h + r * math.sin(a)))
    for k in range(n + 1): a = math.pi + math.pi * k / n; pts.append((cx + r * math.cos(a), cy - h + r * math.sin(a)))
    return pts
def slot(cx, cy, w, l, z0, h): return prism([(x, y, z0) for x, y in slot2d(cx, cy, w, l)], (0, 0, h))

# ---------------- bar (its own frame: center at the origin, bottom at z = 0)
def bar_plan(bx, W, c):
    return [(-bx + c, -W / 2), (bx - c, -W / 2), (bx, -W / 2 + c), (bx, W / 2 - c), (bx - c, W / 2), (-bx + c, W / 2), (-bx, W / 2 - c), (-bx, -W / 2 + c)]
def bar():
    W, hb, bx = P['bar_w'], P['bar_body'], P['bar_x']; t = math.tan(math.radians(P['flank_angle']))
    s = prism([(x, y, 0) for x, y in bar_plan(bx, W, P['end_chamfer'])], (0, 0, hb))
    edges = [X_STR[0] - P['crown_overhang']] + list((X_STR[:-1] + X_STR[1:]) / 2) + [X_STR[-1] + P['crown_overhang']]
    for i in range(6):
        x0, x1 = edges[i], edges[i + 1]; yc = Y_STR[i] - BAR_Y; zt = crown_z(X_STR[i]) + 0.6
        yl, yr = yc - P['land'] / 2, yc + P['land'] / 2
        zl = zt - (yl + W / 2) * t; zr = zt - (W / 2 - yr) * t
        sec = [(-W / 2, hb - 0.01), (W / 2, hb - 0.01), (W / 2, max(zr, hb)), (yr, zt), (yl, zt), (-W / 2, max(zl, hb))]
        s = op(BRepAlgoAPI_Fuse, s, prism([(x0, y, z) for y, z in sec], (x1 - x0, 0, 0)))
    R = P['radius']
    s = op(BRepAlgoAPI_Common, s, cyl((0, -50, P['crown_h'] - R), (0, 1, 0), R, 100))
    for x, nd in zip(X_STR, NOTCH_D):
        za = crown_z(x) - nd; zt = crown_z(x) + 2.0; w = (zt - za) * math.tan(_ha)
        s = op(BRepAlgoAPI_Cut, s, prism([(x, -W, za), (x + w, -W, zt), (x - w, -W, zt)], (0, 2 * W, 0)))
    a = P['travel']; xs = P['leg_spacing'] / 2; r0, r1 = P['stud_relief_x']
    for sx in (-1, 1):
        x0 = r0 if sx > 0 else -r1
        s = op(BRepAlgoAPI_Cut, s, BRepPrimAPI_MakeBox(gp_Pnt(x0, -W, -1), r1 - r0, 2 * W, 1 + P['stud_relief_d']).Shape())
        # clamp slot (thru) and hex-key access slot (thru, over the stud); both long enough for the full travel
        s = op(BRepAlgoAPI_Cut, s, slot(sx * P['clamp_x'], 0, P['clamp_slot_w'], P['clamp_slot_w'] + 2 * a, -1, hb + 2))   # screws on the bar's center line
        s = op(BRepAlgoAPI_Cut, s, slot(sx * xs, -BAR_Y, P['key_slot_w'], P['key_slot_w'] + 2 * a, -1, hb + 2))
    return clean(s)

# ---------------- plate (flat)
def plate_outline():
    X, F, B, c = P['plate_x'], P['plate_front'], P['plate_back'], P['chamfer']
    return [(-X + c, B), (X - c, B), (X, B + c), (X, F - c), (X - c, F), (-X + c, F), (-X, F - c), (-X, B + c)]
def plate():
    t = P['t']; s = prism([(x, y, -t) for x, y in plate_outline()], (0, 0, t))
    for sx in (-1, 1):
        s = op(BRepAlgoAPI_Cut, s, cyl((sx * P['leg_spacing'] / 2, 0, -t - 1), (0, 0, 1), P['leg_tap'] / 2, t + 2))
        s = op(BRepAlgoAPI_Cut, s, cyl((sx * P['clamp_x'], BAR_Y, -t - 1), (0, 0, 1), P['clamp_tap'] / 2, t + 2))
    return clean(s)
def plate_dxf(path):
    import ezdxf
    doc = ezdxf.new('R2010'); doc.units = ezdxf.units.MM; m = doc.modelspace()
    doc.layers.add('CUT', color=7); doc.layers.add('TEXT', color=3)
    m.add_lwpolyline(plate_outline(), close=True, dxfattribs={'layer': 'CUT'})
    for sx in (-1, 1):
        m.add_circle((sx * P['leg_spacing'] / 2, 0), P['leg_tap'] / 2, dxfattribs={'layer': 'CUT'})
        m.add_circle((sx * P['clamp_x'], BAR_Y), P['clamp_tap'] / 2, dxfattribs={'layer': 'CUT'})
    m.add_text(f'304 SS .120 IN. TAP: 2X M4 x 0.7 AT {P["leg_spacing"]} CTRS (LEGS), 2X M3 x 0.5 AT {2 * P["clamp_x"]} CTRS (CLAMP). NO BENDS',
               height=2.0, dxfattribs={'layer': 'TEXT', 'insert': (-P['plate_x'], P['plate_front'] + 4)})
    doc.saveas(path)

# ---------------- leg (z0 = top of the foot, i.e. the shoulder; stud above, foot below)
def leg():
    s = cyl((0, 0, -P['foot_len']), (0, 0, 1), P['leg_d'] / 2, P['foot_len'])
    s = op(BRepAlgoAPI_Fuse, s, cyl((0, 0, 0), (0, 0, 1), P['stud_d'] / 2, P['stud_len']))
    r = P['hex_af'] / 2 / math.cos(math.radians(30))
    hexa = [(r * math.cos(math.radians(60 * k)), r * math.sin(math.radians(60 * k)), P['stud_len'] - P['hex_depth']) for k in range(6)]
    s = op(BRepAlgoAPI_Cut, s, prism(hexa, (0, 0, P['hex_depth'] + 1)))
    return clean(s)

def save(shape, name, density):
    assert BRepCheck_Analyzer(shape).IsValid(), name
    w = STEPControl_Writer(); w.Transfer(shape, STEPControl_AsIs); w.Write(os.path.join(OUT, name + '.step'))
    BRepMesh_IncrementalMesh(shape, 0.03, False, 0.15, True); StlAPI_Writer().Write(shape, os.path.join(OUT, name + '.stl'))
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(shape, g); return round(g.Mass() * density, 1)

def main():
    mb = save(bar(), 'juris_offset_clamp_bar', MAT['density'])
    mp = save(plate(), 'juris_offset_clamp_plate', 8.0e-3)
    ml = save(leg(), 'juris_offset_clamp_leg', 8.5e-3)
    plate_dxf(os.path.join(OUT, 'juris_offset_clamp_plate.dxf'))
    a = P['travel']
    rep = dict(units='mm', bar_material=MAT['name'], preset=PRESET, preset_label=PS['label'], radius=RAD, thimbles=TH['label'],
               mass_g=dict(bar=mb, plate=mp, legs=round(2 * ml, 1), total=round(mb + mp + 2 * ml, 1)),
               travel_each_end=a, max_end_difference=2 * a, max_angle_deg=round(math.degrees(math.atan2(2 * a, 2 * P['clamp_x'])), 1),
               height_range=P['height_range'], bar_y=BAR_Y,
               strings={n: dict(x=round(float(x), 2), break_y_from_leg_line=round(y, 2), comp=c, gauge_in=g, notch_depth=round(nd, 2))
                        for n, x, y, c, g, nd in zip(STRINGS, X_STR, Y_STR, P['comp'], P['gauges_in'], NOTCH_D)},
               params={k: (round(v, 3) if isinstance(v, float) else v) for k, v in P.items()})
    json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)
    drawing(rep); preview()
    print(json.dumps(rep['mass_g']), rep['max_angle_deg'], rep['height_range'])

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
    W, hb, bx = P['bar_w'], P['bar_body'], P['bar_x']; ex = X_STR[-1] + P['crown_overhang']; a = P['travel']; xs = P['leg_spacing'] / 2
    r0, r1 = P['stud_relief_x']; rd = P['stud_relief_d']
    # BAR front elevation (relief over the studs, slots hidden)
    out = [(-bx, 0), (-r1, 0), (-r1, rd), (-r0, rd), (-r0, 0), (r0, 0), (r0, rd), (r1, rd), (r1, 0), (bx, 0), (bx, hb), (ex, hb)]
    pl(out + [(x, crown_z(x)) for x in np.linspace(ex, -ex, 41)] + [(-ex, hb), (-bx, hb)])
    for sx in (-1, 1):
        for xc, w in ((sx * P['clamp_x'], P['clamp_slot_w']), (sx * xs, P['key_slot_w'])):
            pl([(xc - w / 2, rd if xc == sx * xs else 0), (xc - w / 2, hb)], 'HIDDEN', False); pl([(xc + w / 2, rd if xc == sx * xs else 0), (xc + w / 2, hb)], 'HIDDEN', False)
    for x, nd in zip(X_STR, NOTCH_D):
        w = nd * math.tan(_ha); pl([(x - w, crown_z(x)), (x, crown_z(x) - nd), (x + w, crown_z(x))], close=False)
    dim((-bx, 0), (bx, 0), (0, -7)); dim((-P['clamp_x'], 0), (P['clamp_x'], 0), (0, -13)); dim((-xs, 0), (xs, 0), (0, -19))
    dim((X_STR[0], crown_z(X_STR[0])), (X_STR[-1], crown_z(X_STR[-1])), (0, P['crown_h'] + 7)); dim((bx, 0), (bx, hb), (bx + 5, 0), 90); dim((0, 0), (0, P['crown_h']), (5, 0), 90)
    dim((r0, 0), (r1, 0), (36, -3)); dim((r1, 0), (r1, rd), (r1 + 2, 0), 90)
    txt(f'BAR - FRONT ELEVATION (CROWN R{P["radius"]:.2f})  -  {MAT["name"]}', (-bx, -28), 3.0)
    # BAR plan: slots, ridge
    oy = 42
    pl([(x, y + oy) for x, y in bar_plan(bx, W, P['end_chamfer'])])
    edges = [X_STR[0] - P['crown_overhang']] + list((X_STR[:-1] + X_STR[1:]) / 2) + [X_STR[-1] + P['crown_overhang']]
    ridge = []
    for i in range(6): ridge += [(edges[i], oy + Y_STR[i] - BAR_Y), (edges[i + 1], oy + Y_STR[i] - BAR_Y)]
    pl(ridge, close=False)
    for sx in (-1, 1):
        pl(slot2d(sx * P['clamp_x'], oy, P['clamp_slot_w'], P['clamp_slot_w'] + 2 * a)); pl(slot2d(sx * xs, oy - BAR_Y, P['key_slot_w'], P['key_slot_w'] + 2 * a))
    m.add_line((-bx - 2, oy), (bx + 2, oy), dxfattribs={'layer': 'CENTER'}); m.add_line((-bx - 2, oy - BAR_Y), (bx + 2, oy - BAR_Y), dxfattribs={'layer': 'CENTER'})
    for i, (x, n) in enumerate(zip(X_STR, STRINGS)): txt(n, (x - 1.5, oy + W / 2 + 4 + (i % 2) * 4), 2.0)
    dim((-bx, oy - W / 2), (-bx, oy + W / 2), (-bx - 5, oy), 90)
    cs = P['clamp_slot_w'] + 2 * a; dim((P['clamp_x'] + 1.7, oy - cs / 2), (P['clamp_x'] + 1.7, oy + cs / 2), (bx + 6, oy), 90)
    txt('BAR - PLAN (STEPPED LINE = BREAK POINTS; CENTER LINES = CLAMP SCREWS, LEG LINE)', (-bx, oy + W / 2 + 15), 3.0)
    # PLATE plan
    ox = 125
    pl([(x + ox, y) for x, y in plate_outline()])
    for sx in (-1, 1):
        m.add_circle((ox + sx * xs, 0), P['leg_tap'] / 2, dxfattribs={'layer': 'OUTLINE'}); m.add_circle((ox + sx * P['clamp_x'], BAR_Y), P['clamp_tap'] / 2, dxfattribs={'layer': 'OUTLINE'})
    m.add_line((ox - P['plate_x'] - 2, 0), (ox + P['plate_x'] + 2, 0), dxfattribs={'layer': 'CENTER'})
    dim((ox - P['plate_x'], P['plate_back']), (ox + P['plate_x'], P['plate_back']), (ox, P['plate_back'] - 7))
    dim((ox - xs, 0), (ox + xs, 0), (ox, P['plate_front'] + 6)); dim((ox - P['clamp_x'], BAR_Y), (ox + P['clamp_x'], BAR_Y), (ox, P['plate_back'] - 13))
    dim((ox + P['plate_x'], P['plate_back']), (ox + P['plate_x'], P['plate_front']), (ox + P['plate_x'] + 6, 0), 90)
    txt('PLATE - PLAN (LEG LINE = SCALE LENGTH)  -  304 SS .120 IN, FLAT', (ox - P['plate_x'], P['plate_front'] + 15), 3.0)
    # LEG
    lx, ly = ox + 72, 0; r = P['leg_d'] / 2; rs = P['stud_d'] / 2
    pl([(lx - r, ly - P['foot_len']), (lx + r, ly - P['foot_len']), (lx + r, ly), (lx + rs, ly), (lx + rs, ly + P['stud_len']), (lx - rs, ly + P['stud_len']), (lx - rs, ly), (lx - r, ly)])
    dim((lx - r, ly - P['foot_len']), (lx + r, ly - P['foot_len']), (lx, ly - P['foot_len'] - 5)); dim((lx + r, ly - P['foot_len']), (lx + r, ly), (lx + r + 5, ly - 5), 90)
    dim((lx + rs, ly), (lx + rs, ly + P['stud_len']), (lx + r + 5, ly + 3), 90)
    txt('LEG (2X)', (lx - r, ly - P['foot_len'] - 12), 3.0)
    notes = [f'JURIS CLAMPED OFFSET BRIDGE (JPI-O3)  -  {PS["label"]}  -  THIMBLES: {TH["label"]}',
             f'BAR: {MAT["name"]}. 2X {P["clamp_slot_w"]} x {P["clamp_slot_w"] + 2 * a:.1f} SLOTS THRU AT X +/-{P["clamp_x"]} (CLAMP). 2X {P["key_slot_w"]} x {P["key_slot_w"] + 2 * a:.1f} SLOTS THRU AT X +/-{xs} (HEX KEY ACCESS).',
             f'BAR UNDERSIDE: {rd} DEEP RELIEF AT X +/-{r0}-{r1}, FULL DEPTH, CLEARING THE LEG STUDS AT THEIR HIGHEST',
             f'PLATE: 304 SS .120 IN ({P["t"]} MM), LASER CUT FROM THE DXF, FLAT. 2X M4 x 0.7 TAPPED THRU (LEGS), 2X M3 x 0.5 TAPPED THRU (CLAMP)',
             f'LEGS: TURN FROM BRASS OR STEEL: {P["leg_d"]} DIA x {P["foot_len"]} FOOT, M4 x 0.7 x {P["stud_len"]} STUD, {P["hex_af"]} HEX SOCKET {P["hex_depth"]} DEEP IN THE STUD TOP. FOOT DIA PER THIMBLE',
             f'ADJUST: INTONATION - LOOSEN CLAMP SCREWS, SLIDE OR ANGLE THE BAR (+/-{a} EACH END, UP TO {rep["max_angle_deg"]} DEG), TIGHTEN. HEIGHT - 2 MM HEX THROUGH THE ACCESS SLOTS, {P["height_range"]} RANGE PER SIDE',
             f'HARDWARE: 2X M3 x 12 BUTTON HEAD + 2X M3 WASHER (CLAMP). UNITS MM. ORIGIN: PLATE TOP, CENTER, ON THE LEG LINE']
    for i, n in enumerate(notes): txt(n, (-bx, -60 - 5 * i), 2.4)
    doc.saveas(os.path.join(OUT, 'juris_offset_clamp_drawing.dxf'))
    import matplotlib; matplotlib.use('Agg')
    from ezdxf.addons.drawing import matplotlib as dm
    dm.qsave(doc.modelspace(), os.path.join(OUT, 'juris_offset_clamp_drawing.pdf'), bg='#FFFFFF')
    dm.qsave(doc.modelspace(), os.path.join(OUT, 'juris_offset_clamp_drawing.png'), bg='#FFFFFF', dpi=200)

def assembly_meshes(stud_up=None):
    """bar, plate, legs, clamp screws as positioned on the guitar frame used here (plate top at z = 0)"""
    import trimesh
    L = lambda n: trimesh.load(os.path.join(OUT, n + '.stl'))
    up = P['height_range'] / 2 if stud_up is None else stud_up        # stud top above the plate top
    shoulder = up - P['stud_len']                                       # leg shoulder z
    out = dict(bar=L('juris_offset_clamp_bar').apply_translation([0, BAR_Y, 0]), plate=L('juris_offset_clamp_plate'), legs=[], screws=[])
    for sx in (-1, 1):
        out['legs'].append(L('juris_offset_clamp_leg').apply_translation([sx * P['leg_spacing'] / 2, 0, shoulder]))
        h = trimesh.creation.cylinder(radius=2.85, height=1.65, sections=24).apply_translation([sx * P['clamp_x'], BAR_Y, P['bar_body'] + 0.5 + 0.825])
        w = trimesh.creation.annulus(r_min=1.6, r_max=3.5, height=0.5, sections=24).apply_translation([sx * P['clamp_x'], BAR_Y, P['bar_body'] + 0.25])
        sh = trimesh.creation.cylinder(radius=1.5, height=12, sections=16).apply_translation([sx * P['clamp_x'], BAR_Y, P['bar_body'] - 6])
        out['screws'].append(trimesh.util.concatenate([h, w, sh]))
    return out

def preview():
    import trimesh, matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    _argv = sys.argv; sys.argv = [sys.argv[0], '6061']
    import bridge_base as BB
    sys.argv = _argv
    am = assembly_meshes(); asm = trimesh.util.concatenate([am['bar'], am['plate']] + am['legs'] + am['screws'])
    views = [('assembly: bar clamped to the plate, legs in the thimbles', 24, -32, 1.0, (0, -2, 0)), ('from the neck side', 18, -150, 1.0, (0, -2, 0)),
             ('bar crown and notches', 38, -20, 2.4, (-12, BAR_Y, 12))]
    fig, axs = plt.subplots(3, 1, figsize=(9, 9), dpi=150)
    for ax, (t, el, az, z, c) in zip(axs, views):
        mesh = am['bar'] if t.startswith('bar') else asm
        ax.imshow(BB._render(mesh, el, az, zoom=z, center=c), cmap='gray', vmin=0, vmax=1); ax.set_axis_off(); ax.set_title(t, fontsize=9)
    fig.suptitle(f'Juris clamped offset bridge: {MAT["name"].lower()} bar on a stainless plate, {RAD[1:]}" radius, {PS["label"].lower()}', fontsize=9)
    plt.tight_layout(); plt.savefig(os.path.join(OUT, 'juris_offset_clamp.png'), facecolor='white'); plt.close(fig)

if __name__ == '__main__':
    main()

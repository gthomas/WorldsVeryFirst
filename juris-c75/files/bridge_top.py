"""Juris C-75 bridge top: one-piece compensated bar (Compton-style) for the Juris bridge base.

Sits on two M4 thumbwheels at the base's 74 mm stud spacing. The crown follows the C-75's 12" fingerboard radius and
steps for intonation per string, from a string preset (default: .011 sets with a plain G, which covers roughly
9s to 13s; see PRESETS). Each break point sits on a ridge with material either side, so setup can move it: file the neck-side flank
to move it back, the tail-side flank to move it forward.

Rocking bar by default (for Bigsby guitars, fine without one): a shallow V bottom pivots on the wheels along a
line through the post centers, and the post holes flare upward so the tilt clears the posts. Set rocking=False for a
fixed bar with a flat bottom.

Juris details: octagonal pads over the posts (the insignia's angles) and crown flanks cut at the body's bevel angle
(37.1 deg), so the top reads with the bevelled base and the body.

Run: python bridge_top.py [brass|stainless|6061] [p11|w11|flats12p] [fixed] [ginsert] [eccentric|slotted]
  ->  bridge_top/<preset>/<material>[-fixed][-ginsert][-eccentric|-slotted]/
(STEP, STL, dimensioned DXF + PDF, preview PNG). Default: brass, p11.
Units mm. Origin: center of the bar on its bottom face, on the post line. X across the strings (bass -, treble +),
+Y toward the neck, Z up."""
import math, os, sys, json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MATERIAL = sys.argv[1] if len(sys.argv) > 1 else 'brass'
PRESET = sys.argv[2] if len(sys.argv) > 2 else 'p11'
FLAGS = set(sys.argv[3:])   # any of: fixed (flat-bottomed, non-rocking bar), ginsert (reversible G insert),
                            # eccentric (eccentric sleeves over fixed posts; implies fixed),
                            # slotted (slotted post holes + opposed grub screws to set and lock the angle; implies fixed)
GINSERT = 'ginsert' in FLAGS; ECC = 'eccentric' in FLAGS; SLOT = 'slotted' in FLAGS
assert not (ECC and SLOT), 'eccentric and slotted are alternatives'
FIXED = 'fixed' in FLAGS or ECC or SLOT
# string presets (low E .. high E): gauges in inches, and break point past the scale length in mm (typical starting
# values for a 24.75" scale; finish by filing the ridge flanks at setup). Notches and compensation sit mid-range at .011,
# so one bridge covers roughly 9s to 13s; the plain/wound G step is the one thing a single pattern can't straddle.
PRESETS = {
    'p11': dict(label='.011 SETS, PLAIN G (11-49, .018 G); SUITS 9s-13s', gauges_in=[0.049, 0.038, 0.028, 0.018, 0.014, 0.011], comp=[4.3, 3.5, 2.9, 3.6, 3.0, 1.6]),
    'w11': dict(label='.011 SETS, WOUND G (11-50, .022W G); SUITS 10s-13s', gauges_in=[0.050, 0.040, 0.030, 0.022, 0.015, 0.011], comp=[4.3, 3.5, 2.9, 2.6, 3.0, 1.6]),
    'flats12p': dict(label='.012 FLATWOUNDS, PLAIN .020 G (THE C-75 PROTOTYPE)', gauges_in=[0.052, 0.042, 0.032, 0.020, 0.016, 0.012], comp=[4.5, 3.7, 3.1, 3.9, 3.1, 1.5]),
}
PS = PRESETS[PRESET]
MAT = {'brass': dict(name='C360 BRASS', density=8.50e-3, finish='TUMBLE OR BRUSH; LEAVE UNPLATED TO AGE'),
       'stainless': dict(name='303 STAINLESS', density=8.00e-3, finish='TUMBLE TO MATCH THE TAILPIECE'),
       '6061': dict(name='6061-T6 ALUMINUM', density=2.70e-3, finish='BEAD BLAST OR TUMBLE')}[MATERIAL]
_suffix = ''.join('-' + f for f in ('fixed', 'ginsert', 'eccentric', 'slotted') if f in FLAGS or (f == 'fixed' and FIXED))
OUT = os.path.join(HERE, 'bridge_top', PRESET, MATERIAL + _suffix); os.makedirs(OUT, exist_ok=True)
# reversible G insert: break point past the scale for the two G settings (plain, wound) for each preset family
G_FLIP = {'p11': (3.6, 2.6), 'w11': (3.6, 2.6), 'flats12p': (3.9, 2.9)}[PRESET]

STRINGS = ['E6', 'A', 'D', 'G', 'B', 'E1']
P = dict(
    scale=628.65,            # 24.75"
    post_line_comp=2.5,      # post line sits this far past the scale length (as in the C-75 model)
    comp=PS['comp'],         # break point past the scale length, per string (low E .. high E), from the preset
    e_to_e=52.4,             # outer string centers: standard tune-o-matic 2-1/16" (as in the C-75 model)
    radius=304.8,            # 12"
    stud_spacing=74.0, post_hole=4.4,           # M4 posts, clearance (at the pivot)
    rocking=not FIXED,       # rocking bar (default): V bottom pivots on the wheels, post holes flare toward the top
    rock_angle=4.0,          # V bottom: each half rises this many degrees from the pivot line, so the bar tilts +/- this
    flare_angle=5.0,         # post holes open by this half-angle from the pivot (bottom) upward, so tilt clears the posts
    bridge_h=28.42,          # string height over the guitar top at the center (C-75 model)
    base_top_at_stud=10.64,  # Juris base height at the studs (bridge_base.py)
    wheel_gap=1.5, wheel_t=3.2,                 # wheel above the base, wheel thickness: sets the bar's mid-travel height
    bar_w=9.5,               # front-back depth of the bar between the pads
    pad_af=14.0,             # pads over the posts: octagon, across flats
    body_h=8.5,              # bar height below the crown (also the pad height)
    land=0.8,                # flat at each string's break point (file to a point, or notch, at setup)
    flank_angle=math.degrees(math.atan2(15.875, 21.0)),   # crown flanks at the body's bevel angle
    crown_overhang=3.0,      # crown runs this far past the outer strings
    # string notches: 60 deg V (one engraving cutter does all six), deep enough that each string sits this fraction of
    # its diameter below the land
    gauges_in=PS['gauges_in'],
    notch_angle=60.0, notch_seat=0.35,
    # reversible G insert (option 'ginsert'): double-D pin through the bar under the G string, its ridge 0.5 mm off its axis
    g_d=6.0, g_flats=5.0, g_fit=0.015, g_setscrew='M2', g_ss_tap=1.6,
    # eccentric sleeves (option 'eccentric'): sit on the wheels in enlarged pad holes; a nut on the post clamps the flange
    ecc_od=7.5, ecc_bore=4.1, ecc_e=1.0, ecc_hole=7.55, ecc_flange_d=10.0, ecc_flange_t=1.2,
    # slotted post holes (option 'slotted'): each hole runs fore-aft so either end can move; two opposed M3 grub screws per
    # pad (front and back faces, on the post axis) push the bar along the post and lock it
    slot_travel=1.3, grub='M3', grub_tap=2.5, grub_len=5, grub_z=None,
)
if P['grub_z'] is None: P['grub_z'] = P['body_h'] / 2
X_STR = np.linspace(-P['e_to_e'] / 2, P['e_to_e'] / 2, 6)
Y_STR = [P['post_line_comp'] - c for c in P['comp']]          # +Y toward neck
XG = float(X_STR[3])
YG_C = P['post_line_comp'] - (G_FLIP[0] + G_FLIP[1]) / 2       # insert axis, midway between the two G break points
G_E = (G_FLIP[0] - G_FLIP[1]) / 2                              # ridge offset from the insert axis (0.5 mm)
Z0 = P['base_top_at_stud'] + P['wheel_gap'] + P['wheel_t']      # bar bottom over the guitar top, at mid travel
H_C = P['bridge_h'] - Z0                                        # crown height over the bar bottom, at x = 0
def crown_z(x): return H_C - (P['radius'] - math.sqrt(P['radius'] ** 2 - x ** 2))
GAUGE = [g * 25.4 for g in P['gauges_in']]
# V apex depth below the land: string bottom at notch_seat*d below the land; in a V of half-angle a the string's bottom
# sits r/sin(a) - r above the apex
_ha = math.radians(P['notch_angle'] / 2)
NOTCH_D = [d * P['notch_seat'] + (d / 2 / math.sin(_ha) - d / 2) for d in GAUGE]

from OCP.gp import gp_Pnt, gp_Vec, gp_Ax2, gp_Dir
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeCone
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

def octagon(cx, cy, af):
    r = af / 2 / math.cos(math.radians(22.5))
    return [(cx + r * math.cos(math.radians(22.5 + 45 * k)), cy + r * math.sin(math.radians(22.5 + 45 * k))) for k in range(8)]

def build():
    W, hb = P['bar_w'], P['body_h']; t = math.tan(math.radians(P['flank_angle'])); xs = abs(P['stud_spacing'] / 2)
    s = prism([(x, y, 0) for x, y in [(-xs, -W / 2), (xs, -W / 2), (xs, W / 2), (-xs, W / 2)]], (0, 0, hb))
    for sx in (-1, 1):
        s = op(BRepAlgoAPI_Fuse, s, prism([(x, y, 0) for x, y in octagon(sx * xs, 0, P['pad_af'])], (0, 0, hb)))
    # crown: one roof segment per string, ridge at that string's break point, flanks at the body's bevel angle
    edges = [X_STR[0] - P['crown_overhang']] + list((X_STR[:-1] + X_STR[1:]) / 2) + [X_STR[-1] + P['crown_overhang']]
    for i in range(6):
        x0, x1 = edges[i], edges[i + 1]; yc = Y_STR[i]; zt = crown_z(X_STR[i]) + 0.6   # + trimmed by the radius below
        yl, yr = yc - P['land'] / 2, yc + P['land'] / 2
        zl = zt - (yl + W / 2) * t; zr = zt - (W / 2 - yr) * t
        sec = [(-W / 2, hb - 0.01), (W / 2, hb - 0.01), (W / 2, max(zr, hb)), (yr, zt), (yl, zt), (-W / 2, max(zl, hb))]
        s = op(BRepAlgoAPI_Fuse, s, prism([(x0, y, z) for y, z in sec], (x1 - x0, 0, 0)))
    # 12" radius over the whole top (axis along Y)
    R = P['radius']
    cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, -50, H_C - R), gp_Dir(0, 1, 0)), R, 100).Shape()
    s = op(BRepAlgoAPI_Common, s, cyl)
    for sx in (-1, 1):
        hole = P['ecc_hole'] if ECC else P['post_hole']
        s = op(BRepAlgoAPI_Cut, s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(sx * xs, 0, -1), gp_Dir(0, 0, 1)), hole / 2, 40).Shape())
        if SLOT:   # stadium slot along Y, plus tapped grub holes in from the pad's front and back faces
            a = P['slot_travel']; r = P['post_hole'] / 2
            for sy in (-1, 1):
                s = op(BRepAlgoAPI_Cut, s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(sx * xs, sy * a, -1), gp_Dir(0, 0, 1)), r, 40).Shape())
            s = op(BRepAlgoAPI_Cut, s, prism([(sx * xs - r, -a, -1), (sx * xs + r, -a, -1), (sx * xs + r, a, -1), (sx * xs - r, a, -1)], (0, 0, 40)))
            s = op(BRepAlgoAPI_Cut, s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(sx * xs, -P['pad_af'], P['grub_z']), gp_Dir(0, 1, 0)), P['grub_tap'] / 2, 2 * P['pad_af']).Shape())
        if P['rocking']:   # flare from the pivot (z = 0) to the top of the pad
            r0 = P['post_hole'] / 2; ht = hb + 1.0; r1 = r0 + ht * math.tan(math.radians(P['flare_angle']))
            s = op(BRepAlgoAPI_Cut, s, BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(sx * xs, 0, 0), gp_Dir(0, 0, 1)), r0, r1, ht).Shape())
    if P['rocking']:       # shallow V bottom: pivot line along X through the post centers (z = 0), rising to front and back
        ta = math.tan(math.radians(P['rock_angle'])); Y = P['pad_af']; L = xs + P['pad_af']
        for sy in (-1, 1):
            s = op(BRepAlgoAPI_Cut, s, prism([(-L, 0, 0), (-L, sy * Y, Y * ta), (-L, sy * Y, -1), (-L, 0, -1)], (2 * L, 0, 0)))
    # string notches: V channels along Y through the crown
    for x, d, nd in zip(X_STR, GAUGE, NOTCH_D):
        za = crown_z(x) - nd; zt = crown_z(x) + 2.0; w = (zt - za) * math.tan(_ha)
        s = op(BRepAlgoAPI_Cut, s, prism([(x, -W, za), (x + w, -W, zt), (x - w, -W, zt)], (0, 2 * W, 0)))
    if GINSERT:   # double-D bore through the bar under the G string, plus an M2 set screw from the front face
        s = op(BRepAlgoAPI_Cut, s, prism([(x, y, -1) for x, y in double_d(XG, YG_C, P['g_d'] / 2 + P['g_fit'], P['g_flats'] / 2 + P['g_fit'])], (0, 0, 40)))
        s = op(BRepAlgoAPI_Cut, s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(XG, W, hb / 2), gp_Dir(0, -1, 0)), P['g_ss_tap'] / 2, W - YG_C).Shape())
    u = ShapeUpgrade_UnifySameDomain(s, True, True, True); u.Build()
    return u.Shape()

def double_d(cx, cy, r, hf, n=48):
    """circle of radius r with two flats at x = cx +/- hf (keys the insert to 0 or 180 degrees)"""
    pts = []
    for k in range(n):
        a = 2 * math.pi * k / n; x, y = r * math.cos(a), r * math.sin(a)
        pts.append((cx + max(-hf, min(hf, x)), cy + y))
    return pts

def g_insert():
    """reversible G insert, in the bar's frame as installed for a WOUND G (ridge toward the neck); turn it 180 deg for PLAIN"""
    W = P['bar_w']; t = math.tan(math.radians(P['flank_angle']))
    yc = YG_C + G_E; zt = crown_z(XG) + 0.6; yl, yr = yc - P['land'] / 2, yc + P['land'] / 2
    zl = zt - (yl + W / 2) * t; zr = zt - (W / 2 - yr) * t
    sec = [(-W / 2, 0), (W / 2, 0), (W / 2, max(zr, 0)), (yr, zt), (yl, zt), (-W / 2, max(zl, 0))]
    s = prism([(XG - 5, y, z) for y, z in sec], (10, 0, 0))
    R = P['radius']
    s = op(BRepAlgoAPI_Common, s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, -50, H_C - R), gp_Dir(0, 1, 0)), R, 100).Shape())
    nd = NOTCH_D[3]; za = crown_z(XG) - nd; ztop = crown_z(XG) + 2.0; w = (ztop - za) * math.tan(_ha)
    s = op(BRepAlgoAPI_Cut, s, prism([(XG, -W, za), (XG + w, -W, ztop), (XG - w, -W, ztop)], (0, 2 * W, 0)))
    s = op(BRepAlgoAPI_Common, s, prism([(x, y, 0) for x, y in double_d(XG, YG_C, P['g_d'] / 2, P['g_flats'] / 2)], (0, 0, 40)))
    u = ShapeUpgrade_UnifySameDomain(s, True, True, True); u.Build()
    return u.Shape()

def ecc_sleeve():
    """eccentric sleeve, local frame: outer axis at the origin, post bore offset ecc_e toward -Y; flange on top with
    12 index notches (30 deg apart) for repeatable settings"""
    hb = P['body_h']; ro, rf = P['ecc_od'] / 2, P['ecc_flange_d'] / 2
    s = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), ro, hb).Shape()
    s = op(BRepAlgoAPI_Fuse, s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, hb), gp_Dir(0, 0, 1)), rf, P['ecc_flange_t']).Shape())
    s = op(BRepAlgoAPI_Cut, s, BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, -P['ecc_e'], -1), gp_Dir(0, 0, 1)), P['ecc_bore'] / 2, hb + 5).Shape())
    for k in range(12):
        a = math.radians(30 * k); ca, sa = math.cos(a), math.sin(a)
        tri = [(rf * ca - 0.6 * ca - 0.25 * sa, rf * sa - 0.6 * sa + 0.25 * ca), (rf * ca + 1 * ca, rf * sa + 1 * sa), (rf * ca - 0.6 * ca + 0.25 * sa, rf * sa - 0.6 * sa - 0.25 * ca)]
        s = op(BRepAlgoAPI_Cut, s, prism([(x, y, hb + P['ecc_flange_t'] - 0.4) for x, y in tri], (0, 0, 1)))
    u = ShapeUpgrade_UnifySameDomain(s, True, True, True); u.Build()
    return u.Shape()

def save_part(shape, name):
    assert BRepCheck_Analyzer(shape).IsValid(), name
    w = STEPControl_Writer(); w.Transfer(shape, STEPControl_AsIs); w.Write(os.path.join(OUT, name + '.step'))
    BRepMesh_IncrementalMesh(shape, 0.02, False, 0.15, True); StlAPI_Writer().Write(shape, os.path.join(OUT, name + '.stl'))

def main():
    s = build(); assert BRepCheck_Analyzer(s).IsValid()
    w = STEPControl_Writer(); w.Transfer(s, STEPControl_AsIs); w.Write(os.path.join(OUT, 'juris_c75_bridge_top.step'))
    BRepMesh_IncrementalMesh(s, 0.03, False, 0.15, True)
    StlAPI_Writer().Write(s, os.path.join(OUT, 'juris_c75_bridge_top.stl'))
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g)
    rep = dict(units='mm', material=MAT['name'], preset=PRESET, preset_label=PS['label'], mass_g=round(g.Mass() * MAT['density'], 1),
               bar_bottom_over_top=round(Z0, 2), crown_over_bar_bottom_centre=round(H_C, 2),
               strings={n: dict(x=round(float(x), 2), break_y=round(y, 2), comp_past_scale=c, crown_z=round(crown_z(x), 2), gauge_in=g, notch_depth=round(nd, 2))
                        for n, x, y, c, g, nd in zip(STRINGS, X_STR, Y_STR, P['comp'], P['gauges_in'], NOTCH_D)},
               params={k: (round(v, 3) if isinstance(v, float) else v) for k, v in P.items()})
    if GINSERT:
        save_part(g_insert(), 'juris_c75_bridge_top_g_insert')
        rep['g_insert'] = dict(axis=[round(XG, 2), round(YG_C, 2)], ridge_offset=G_E, comp_plain=G_FLIP[0], comp_wound=G_FLIP[1],
                               note='as installed in the STEP: wound G (ridge toward the neck); turn 180 deg for plain G')
    if ECC:
        save_part(ecc_sleeve(), 'juris_c75_bridge_top_ecc_sleeve')
        rep['eccentric'] = dict(offset=P['ecc_e'], range='+/-1 mm fore-aft per end (with up to 1 mm side shift at 0/180 deg)')
    if SLOT:
        a = P['slot_travel']
        rep['slotted'] = dict(travel_each_end=a, max_end_difference=round(2 * a, 2), max_angle_deg=round(math.degrees(math.atan2(2 * a, P['stud_spacing'])), 2),
                              grub=f"{P['grub']} x {P['grub_len']} cup point (or brass tip), 4 per bridge", hex_key='1.5 mm',
                              wall=round((P['pad_af'] - P['post_hole'] - 2 * a) / 2, 2))
    json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)
    drawing(); preview()
    print(json.dumps({k: rep[k] for k in ('material', 'mass_g', 'bar_bottom_over_top', 'crown_over_bar_bottom_centre')}))

def drawing():
    import ezdxf
    from ezdxf.enums import TextEntityAlignment
    W, hb = P['bar_w'], P['body_h']; xs = P['stud_spacing'] / 2; t = math.tan(math.radians(P['flank_angle']))
    doc = ezdxf.new('R2010', setup=True); doc.units = ezdxf.units.MM; m = doc.modelspace()
    for n, c in (('OUTLINE', 7), ('HIDDEN', 8), ('CENTER', 1), ('DIM', 5), ('TEXT', 7)): doc.layers.add(n, color=c)
    doc.layers.get('HIDDEN').dxf.linetype = 'DASHED'; doc.layers.get('CENTER').dxf.linetype = 'CENTER'
    def pl(pts, layer='OUTLINE', close=True): m.add_lwpolyline(pts, close=close, dxfattribs={'layer': layer})
    def txt(s, p, h=2.5): m.add_text(s, height=h, dxfattribs={'layer': 'TEXT'}).set_placement(p, align=TextEntityAlignment.MIDDLE_LEFT)
    ov = {'dimtxt': 2.2, 'dimasz': 1.8, 'dimexo': 0.8, 'dimexe': 1.0, 'dimdec': 2, 'dimgap': 0.6, 'dimlfac': 1.0}
    def dim(p1, p2, base, angle=0): m.add_linear_dim(base=base, p1=p1, p2=p2, angle=angle, dimstyle='EZDXF', override=ov, dxfattribs={'layer': 'DIM'}).render()
    # front elevation (XZ): pads, bar, radiused crown
    ex = X_STR[0] - P['crown_overhang']
    xo = xs + P['pad_af'] / 2
    pl([(-xo, 0), (xo, 0), (xo, hb), (-ex + 2 * ex, hb)] + [(x, crown_z(x)) for x in np.linspace(ex, -ex, 41)] + [(-ex, hb), (-xo, hb)])
    for sx in (-1, 1):
        pl([(sx * xs - P['post_hole'] / 2, 0), (sx * xs - P['post_hole'] / 2, hb), (sx * xs + P['post_hole'] / 2, hb), (sx * xs + P['post_hole'] / 2, 0)], 'HIDDEN', False)
        m.add_line((sx * xs, -3), (sx * xs, hb + 4), dxfattribs={'layer': 'CENTER'})
    for x, nd in zip(X_STR, NOTCH_D):
        m.add_line((x, crown_z(x) + 1), (x, crown_z(x) + 5), dxfattribs={'layer': 'CENTER'})
        w = nd * math.tan(_ha); pl([(x - w, crown_z(x)), (x, crown_z(x) - nd), (x + w, crown_z(x))], close=False)
    dim((-xo, 0), (xo, 0), (0, -9)); dim((-xs, 0), (xs, 0), (0, -16)); dim((X_STR[0], crown_z(X_STR[0])), (X_STR[-1], crown_z(X_STR[-1])), (0, H_C + 9))
    dim((xo, 0), (xo, hb), (xo + 6, 0), 90); dim((0, 0), (0, H_C), (8, 0), 90)
    txt(f'FRONT ELEVATION  -  CROWN R{P["radius"]:.1f} (12 IN)', (-xo, -26), 3.2)
    # plan (XY) above: outline + ridge (break) line with steps
    oy = 50
    pts = []
    for sx in (-1, 1):
        oc = octagon(sx * xs, oy, P['pad_af']); pl(oc)
        if SLOT:
            a = P['slot_travel']; r = P['post_hole'] / 2; cx = sx * xs
            m.add_arc((cx, oy + a), r, 0, 180, dxfattribs={'layer': 'OUTLINE'}); m.add_arc((cx, oy - a), r, 180, 360, dxfattribs={'layer': 'OUTLINE'})
            m.add_line((cx - r, oy - a), (cx - r, oy + a), dxfattribs={'layer': 'OUTLINE'}); m.add_line((cx + r, oy - a), (cx + r, oy + a), dxfattribs={'layer': 'OUTLINE'})
            rg = P['grub_tap'] / 2; ha = P['pad_af'] / 2
            for y0, y1 in ((oy + a + r, oy + ha), (oy - ha, oy - a - r)):
                m.add_line((cx - rg, y0), (cx - rg, y1), dxfattribs={'layer': 'HIDDEN'}); m.add_line((cx + rg, y0), (cx + rg, y1), dxfattribs={'layer': 'HIDDEN'})
            if sx > 0: dim((cx + r, oy - a - r), (cx + r, oy + a + r), (cx + ha + 6, oy), 90)
        else:
            m.add_circle((sx * xs, oy), P['post_hole'] / 2, dxfattribs={'layer': 'OUTLINE'})
    pl([(-xs, oy - W / 2), (xs, oy - W / 2)], close=False); pl([(-xs, oy + W / 2), (xs, oy + W / 2)], close=False)
    edges = [X_STR[0] - P['crown_overhang']] + list((X_STR[:-1] + X_STR[1:]) / 2) + [X_STR[-1] + P['crown_overhang']]
    ridge = []
    for i in range(6): ridge += [(edges[i], oy + Y_STR[i]), (edges[i + 1], oy + Y_STR[i])]
    pl(ridge, close=False)
    for i, (x, n) in enumerate(zip(X_STR, STRINGS)):
        m.add_line((x, oy - W / 2 - 2), (x, oy + W / 2 + 2), dxfattribs={'layer': 'CENTER'})
        txt(n, (x - 1.5, oy + W / 2 + 12 + (i % 2) * 4), 2.2)
    dim((-xo, oy - W / 2), (-xo, oy + W / 2), (-xo - 6, oy), 90)
    m.add_line((-xo - 2, oy), (xo + 2, oy), dxfattribs={'layer': 'CENTER'})
    txt('PLAN  -  STEPPED LINE = STRING BREAK POINTS; +Y TOWARD NECK', (-xo, oy + W / 2 + 26), 3.2)
    if P['rocking']:   # section through a pad, at a post center (YZ), to the right of the elevation
        ox = xo + 40; ha = P['pad_af'] / 2; ta = math.tan(math.radians(P['rock_angle'])); r0 = P['post_hole'] / 2
        r1 = r0 + hb * math.tan(math.radians(P['flare_angle']))
        pl([(ox - ha, ha * ta), (ox, 0), (ox + ha, ha * ta), (ox + ha, hb), (ox - ha, hb)])
        pl([(ox - r0, 0), (ox - r1, hb)], 'HIDDEN', False); pl([(ox + r0, 0), (ox + r1, hb)], 'HIDDEN', False)
        m.add_line((ox, -3), (ox, hb + 4), dxfattribs={'layer': 'CENTER'})
        dim((ox - ha, ha * ta), (ox + ha, ha * ta), (ox, -6)); dim((ox - r1, hb), (ox + r1, hb), (ox, hb + 5))
        txt(f'PAD SECTION: V BOTTOM {P["rock_angle"]:.0f} DEG EACH SIDE,', (ox - ha, -14), 2.2)
        txt(f'HOLE {P["post_hole"]} AT PIVOT, {P["flare_angle"]:.0f} DEG FLARE UP', (ox - ha, -18), 2.2)
    # compensation table
    ty = -40
    txt('STRING   X        BREAK Y (FROM POST LINE)   COMP PAST SCALE   CROWN Z   GAUGE   NOTCH DEPTH', (-xo, ty), 2.4)
    for i, (n, x, y, c) in enumerate(zip(STRINGS, X_STR, Y_STR, P['comp'])):
        txt(f'{n:<8} {x:+7.2f}   {y:+6.2f}                      {c:4.1f}              {crown_z(x):6.2f}     .{int(round(P["gauges_in"][i] * 1000)):03d}     {NOTCH_D[i]:.2f}', (-xo, ty - 4.5 * (i + 1)), 2.4)
    notes = [f'JURIS C-75 BRIDGE TOP  -  MATERIAL: {MAT["name"]}  -  FINISH: {MAT["finish"]}',
             *([f'G INSERT: DOUBLE-D BORE {P["g_d"] + 2 * P["g_fit"]:.3f} DIA x {P["g_flats"] + 2 * P["g_fit"]:.3f} ACROSS FLATS, THRU, AXIS AT X {XG:+.2f} Y {YG_C:+.2f}; INSERT {P["g_d"]:.3f} x {P["g_flats"]:.3f} (+0/-0.01). M2 SET SCREW FROM FRONT FACE.',
                f'G INSERT RIDGE {G_E} OFF ITS AXIS: TOWARD NECK = WOUND G ({G_FLIP[1]} PAST SCALE); TURNED 180 DEG = PLAIN G ({G_FLIP[0]} PAST SCALE).'] if GINSERT else []),
             *([f'ECCENTRIC SLEEVES: PAD HOLES {P["ecc_hole"]} THRU. SLEEVE {P["ecc_od"]} OD x {P["body_h"]}, BORE {P["ecc_bore"]} OFFSET {P["ecc_e"]}; FLANGE {P["ecc_flange_d"]} x {P["ecc_flange_t"]} WITH 12 INDEX NOTCHES. LOCK WITH M4 NUT ON POST.'] if ECC else []),
             *([f'SLOTTED POST HOLES: {P["post_hole"]} WIDE x {P["post_hole"] + 2 * P["slot_travel"]:.1f} LONG (ALONG Y), THRU, CENTERED ON THE POST LINE. +/-{P["slot_travel"]} TRAVEL EACH END.',
                f'4X {P["grub"]} TAPPED ({P["grub_tap"]} DRILL) IN FROM THE PAD FRONT AND BACK FACES ON THE POST AXIS, Z {P["grub_z"]:.2f}, THRU TO THE SLOT. {P["grub"]} x {P["grub_len"]} CUP-POINT GRUB SCREWS: OPPOSED PAIRS SET AND LOCK EACH END.'] if SLOT else []),
             (f'ROCKING BAR: BOTTOM IS A {P["rock_angle"]:.0f} DEG-PER-SIDE V, PIVOT LINE THROUGH THE POST CENTERS; POST HOLES {P["post_hole"]} AT THE PIVOT, FLARED {P["flare_angle"]:.0f} DEG TO THE TOP' if P['rocking'] else 'FIXED BAR: FLAT BOTTOM'),
             f'2X {P["post_hole"]} {"SLOT" if SLOT else "THRU"} (M4 POST CLEARANCE) AT {P["stud_spacing"]:.0f} CTRS. CROWN FLANKS {P["flank_angle"]:.1f} DEG TO HORIZONTAL; {P["land"]} LAND AT EACH BREAK POINT',
             f'COMPENSATION + NOTCHES: {PS["label"]}. INTONATE AT SETUP BY FILING THE RIDGE FLANKS.',
             f'STRING NOTCHES: {P["notch_angle"]:.0f} DEG INCLUDED V, DEPTHS PER TABLE FROM THE LAND, RUN ALONG Y THROUGH THE CROWN (ONE ENGRAVING CUTTER)',
             'UNITS MM. ORIGIN: BAR BOTTOM, CENTER, ON POST LINE. BREAK SHARP EDGES 0.2 MAX EXCEPT THE CROWN LANDS']
    for i, n in enumerate(notes): txt(n, (-xo, ty - 36 - 5 * i), 2.4)
    doc.saveas(os.path.join(OUT, 'juris_c75_bridge_top.dxf'))
    import matplotlib; matplotlib.use('Agg')
    from ezdxf.addons.drawing import matplotlib as dm
    dm.qsave(doc.modelspace(), os.path.join(OUT, 'juris_c75_bridge_top_drawing.pdf'), bg='#FFFFFF')
    dm.qsave(doc.modelspace(), os.path.join(OUT, 'juris_c75_bridge_top_drawing.png'), bg='#FFFFFF', dpi=220)

def preview():
    """the top alone, and the full stack (base + wheels + posts + top) as it sits on the guitar"""
    import trimesh, matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    _argv = sys.argv; sys.argv = [sys.argv[0], '6061']
    import bridge_base as BB
    sys.argv = _argv
    top = trimesh.load(os.path.join(OUT, 'juris_c75_bridge_top.stl'))
    base = trimesh.load(os.path.join(HERE, 'bridge_base', 'juris_c75_bridge_base.stl'))
    xs = P['stud_spacing'] / 2; parts = [base, top.copy().apply_translation([0, 0, Z0])]
    for sx in (-1, 1):
        parts.append(trimesh.creation.cylinder(radius=10.0, height=P['wheel_t'], sections=48).apply_translation([sx * xs, 0, Z0 - P['wheel_t'] / 2]))
        parts.append(trimesh.creation.cylinder(radius=1.95, height=Z0 + P['body_h'] - 1.0, sections=16).apply_translation([sx * xs, 0, (Z0 + P['body_h'] - 1.0) / 2]))
    stack = trimesh.util.concatenate(parts)
    views = [('bridge top', top, 26, -30, 1.0, (0, 0, 8)), ('crown and notches, bass side', top, 38, -20, 2.6, (-12, 0, 12)),
             ('on the Juris base (wheels at mid travel)', stack, 16, -24, 1.0, (0, 0, 14))]
    fig, axs = plt.subplots(3, 1, figsize=(9, 9), dpi=150)
    for ax, (t, mesh, el, az, z, c) in zip(axs, views):
        ax.imshow(BB._render(mesh, el, az, zoom=z, center=c), cmap='gray', vmin=0, vmax=1); ax.set_axis_off(); ax.set_title(t, fontsize=9)
    fig.suptitle(f'Juris C-75 bridge top: {MAT["name"].lower()}, 12" radius, {PS["label"].lower()}', fontsize=9)
    plt.tight_layout(); plt.savefig(os.path.join(OUT, 'juris_c75_bridge_top.png'), facecolor='white'); plt.close(fig)

if __name__ == '__main__':
    main()

"""Juris "The Seal" — rev 2: aluminum, 1.5", a faceted top that floats under the bridge (Dec 2026).

Shape: the Juris mark (insignia.BADGE_POLY: a square with 45 deg chamfers, chamfer leg = 0.3126 x width, gutters
through the facet ends), stretched along the neck axis to the C-75's 442 mm, 320 mm wide. The upper treble diagonal is
pushed in, parallel to itself, for the cutaway; the heel cheek drops straight from the neck facet.

Shell: one sheet of 5052-H32 aluminum, .063 in. It makes the top, a strap folded around the 120 mm tail facet, and the
back. The top also folds down a few degrees along the two long gutters: a flat centre panel (bridge, pickups,
tailpiece) and two sloping wings, a faceted arch that stiffens the top along its length. Four bends, all the same way.
The other seven facets are open.

Frame: the mark's gutters. Spruce beams under the two fold lines and spruce ribs on the two cross gutters; a mahogany
tail block inside the fold and a mahogany heel block for the set neck and neck pickup. There is no centre block. Between
the cross rib at the tail end and the heel block, the beams stand clear of the top, so the top there is held only at its
ends and the bridge drives it (floating bridge, trapeze tailpiece). The bridge pickup hangs from a spruce rail between the
beams and sits in an oversize opening, so it isn't on the moving plate. The rosewood bridge base's feet are fitted to the
wing facets, as an archtop base is fitted to its arch.

Top surface stays at the C-75's z = T, so the neck, bridge and hardware are the C-75's; the body is 1.5" deep below it.

Run:  python seal.py  -> out_seal/  (juris_seal.glb, meta.json, report.json, juris_seal_flat.dxf, juris_seal_flat.png)"""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import steel as Sx
import manifold3d as m3
from shapely.geometry import Polygon, Point, box
from shapely.ops import unary_union
from shapely import affinity

B, C, CG = Sx.B, Sx.C, Sx.CG
T = CG.T
OUT = os.path.join(HERE, 'out_seal'); os.makedirs(OUT, exist_ok=True)
IN = 25.4

S = dict(
    W=320.0, L=float(CG.Y_END), chamfer_ratio=8.44 / 27.0, cut_x=28.0, cut_y=392.0,
    depth=1.5 * IN,                        # body depth below the top surface
    wing_deg=6.0,                          # wings fold down this much along the long gutters
    stock='.063 in 5052-H32 aluminum', t=0.063 * IN, R=0.063 * IN, K=0.44,   # confirm R and K in SendCutSend's bending calculator
    member=12.0, y_tail=45.0, y_heel=300.0,
    free=(112.0, 296.0),                   # beams stand clear of the top over this span
    beam_gap=2.0,
    rail_w=60.0, pu_gap=2.0,               # bridge pickup rail width (along y); clearance round the floating ring
    port_af=56.0, port_c=(-110.0, 220.0), jack=(135.0, 200.0),
    rho=dict(alu=2.68e-3, steel=7.85e-3, spruce=0.42e-3, mahogany=0.56e-3),
)
t, R, K = S['t'], S['R'], S['K']
W, L = S['W'], S['L']; c = S['chamfer_ratio'] * W; F = W / 2 - c
Z0 = T - S['depth']                         # back outer face
TH = math.radians(S['wing_deg']); TAN = math.tan(TH)
Y0 = t + R
BA = lambda th: th * (R + K * t)
BD = lambda th: 2 * (R + t) * math.tan(th / 2) - BA(th)
LS = (T - Z0) - 2 * t - 2 * R

def outline():
    k = S['cut_x'] + S['cut_y']
    return Polygon([(-F, 0), (F, 0), (W / 2, c), (W / 2, k - W / 2), (S['cut_x'], S['cut_y']), (S['cut_x'], L),
                    (-F, L), (-W / 2, L - c), (-W / 2, c)])

POLY = outline()
GUTTERS_X = (-F, F); GUTTERS_Y = (c, L - c)

def ztop(x):
    """outer top surface height at plan x"""
    return T - max(0.0, abs(x) - F) * TAN

# holes, in plan
PANES, PORT = Sx.port_panes(af=S['port_af'], web=3.2 * S['port_af'] / 50, c=S['port_c'])
RING = (86.0, 46.0)
HOLE_PU_B = Sx.rrect_poly(RING[0] + 2 * S['pu_gap'], RING[1] + 2 * S['pu_gap'], 4.0, CG.PU_BRIDGE)   # ring floats in this
HOLE_PU_N = Sx.rrect_poly(74.0, 41.0, 3.0, CG.PU_NECK)
CENTRE_HOLES = [HOLE_PU_B, HOLE_PU_N, Polygon(CG.MORTISE).intersection(POLY.buffer(1))]
WING_HOLES = ([Sx.circle(p, 9.6) for p, _ in C.KNOBS] + [Sx.circle(C.TOGGLE, 12.3), Sx.circle(C.TONE_SW, 12.3),
              Sx.circle(S['jack'], 9.6)] + PANES)
def clip(Pg): return Pg.intersection(box(-500, Y0, 500, 1000))
TOP_PLAN = clip(POLY).difference(unary_union(CENTRE_HOLES + WING_HOLES))
BACK_PLAN = clip(POLY)

# ------------------------------------------------------------------ 3D
def rot_about_fold(m, side):
    """rotate a wing solid (built flat with u = distance from the fold) down about its fold line"""
    a = -S['wing_deg'] if side > 0 else S['wing_deg']
    return m.translate([-side * F, 0, -T]).rotate([0, a, 0]).translate([side * F, 0, T])

def wing_solid(side):
    half = TOP_PLAN.intersection(box(F, -10, 500, 1000) if side > 0 else box(-500, -10, -F, 1000))
    flat = affinity.scale(half, 1 / math.cos(TH), 1, origin=(side * F, 0))      # plan -> along-surface
    return rot_about_fold(Sx.pr(flat, T - t, T), side)

def bend(zc, up, xs):
    tube = m3.Manifold.cylinder(2 * xs, R + t, R + t, 64) - m3.Manifold.cylinder(2 * xs + 2, R, R, 64).translate([0, 0, -1])
    tube = tube.translate([0, 0, -xs]).rotate([0, 90, 0]).translate([0, Y0, zc])
    q = B.hull([(sx * xs, y, z) for sx in (-1, 1) for y in (Y0 - R - t - 1, Y0) for z in ((zc, zc + R + t + 1) if up else (zc - R - t - 1, zc))])
    return tube ^ q

def build_shell():
    centre = Sx.pr(TOP_PLAN.intersection(box(-F, -10, F, 1000)), T - t, T)
    top = centre + wing_solid(1) + wing_solid(-1)
    back = Sx.pr(BACK_PLAN, Z0, Z0 + t)
    strap = B.hull([(sx * F, y, z) for sx in (-1, 1) for y in (0.0, t) for z in (Z0 + t + R, T - t - R)])
    return top + back + strap + bend(T - t - R, True, F) + bend(Z0 + t + R, False, F)

def interior():
    """space inside the shell: between the skins, under the faceted top"""
    sp = Sx.pr(POLY.buffer(-2.0, join_style=2), Z0 + t, T - t)
    for side in (1, -1):
        x0 = side * F; x1 = side * 400.0
        cut = B.hull([(x, y, z) for y in (-50, 600) for x, z in ((x0, T - t), (x1, T - t - (400 - F) * TAN), (x1, T + 50), (x0, T + 50))])
        sp = sp - cut
    return sp

def chassis_profile():
    """the chassis in plan: tail block, two beams and heel block as one ladder, all inside the flat centre panel"""
    bw = S['member']
    return unary_union([box(-F, Y0 + 0.5, F, S['y_tail']),                       # tail block (inside the fold)
                        box(-F, Y0 + 0.5, -F + bw, L), box(F - bw, Y0 + 0.5, F, L), # beams, outer faces on the folds
                        box(-F, S['y_heel'], F, L)]).intersection(POLY).difference(  # heel block, beam to beam
                        box(-27.5, CG.MORTISE[0][1], 40.0, 1000))                        # mortise cut through (open to the treble cheek): the tenon lands on the back skin

CHASSIS_POCKETS = lambda: [                                                       # (outline, depth from the chassis top)
    (box(-F - 1, S['free'][0], F + 1, S['free'][1]), S['beam_gap'] + 1.0),       # beams clear of the top over the free span
    (HOLE_PU_N, CG.ROUTE_D - t)]                                                   # neck pickup route

def build_chassis():
    """one part: cut from a single 1-3/8 in board, flat top and bottom, profile + three pockets from the top face"""
    zA, zB = Z0 + t, T - t
    ch = interior() ^ Sx.pr(chassis_profile(), zA, zB)
    for g, d in CHASSIS_POCKETS():
        ch = ch - Sx.pr(g, zB - d, T + 5)
    return ch

BRK = dict(t=0.063 * IN, deck_y=RING[1] + 4.0, clear=1.0, leg=18.0)
def bracket_geometry():
    """bridge pickup bracket: a 5052 U, deck under the floating ring, legs screwed to the beams' inner faces"""
    xi = F - S['member']                                  # beam inner face
    zt = T - t - BRK['clear']                             # deck top: 1 mm under the top skin
    return xi, zt

def build_bracket():
    bt = BRK['t']; xi, zt = bracket_geometry(); y0, y1 = CG.PU_BRIDGE[1] - BRK['deck_y'] / 2, CG.PU_BRIDGE[1] + BRK['deck_y'] / 2
    deck = Sx.pr(box(-xi, y0, xi, y1).difference(Sx.rrect_poly(72.0, 39.0, 3.0, CG.PU_BRIDGE)), zt - bt, zt)
    legs = B.union([Sx.pr(box(sx * xi - (bt if sx > 0 else 0), y0, sx * xi + (0 if sx > 0 else bt), y1), zt - bt - BRK['leg'], zt) for sx in (-1, 1)])
    return deck + legs

def bracket_flat():
    """flat pattern of the bracket (outer face = the face against the beams and under the ring)"""
    bt = BRK['t']; xi, zt = bracket_geometry(); dy = BRK['deck_y']
    ba = BA(math.pi / 2); deck_in = 2 * xi - 2 * bt - 2 * R      # straight of the deck between bends (inside)
    leg_in = BRK['leg'] - R
    x0 = -(deck_in / 2 + ba + leg_in)
    body = box(x0, -dy / 2, -x0, dy / 2)
    hole = Sx.rrect_poly(72.0, 39.0, 3.0, (0, 0))
    screws = [Sx.circle((sx * (deck_in / 2 + ba + leg_in * 0.55), yy), 3.4) for sx in (-1, 1) for yy in (-dy / 4, dy / 4)]
    part = body.difference(unary_union([hole] + screws))
    bends = [(sx * (deck_in / 2 + ba / 2), -dy / 2, sx * (deck_in / 2 + ba / 2), dy / 2, 90.0) for sx in (-1, 1)]
    return part, bends

def place_on_wing(mesh_m, x, y):
    """drop a part built at z = T onto the wing at (x, y) and tilt it with the facet"""
    side = 1 if x > 0 else -1
    if abs(x) <= F: return mesh_m
    a = -S['wing_deg'] if side > 0 else S['wing_deg']
    return mesh_m.translate([-x, -y, -T]).rotate([0, a, 0]).translate([x, y, ztop(x)])

def split_controls():
    sw = C.build_controls()[1]; out = []
    for p in (C.TOGGLE, C.TONE_SW):
        part = sw ^ Sx.pr(Point(*p).buffer(25), 0, 200)
        out.append(place_on_wing(part, *p))
    return B.union(out)

def build_jack():
    x, y = S['jack']
    nut = m3.Manifold.cylinder(2.4, 7.33, 7.33, 6).translate([x, y, T])
    barrel = (m3.Manifold.cylinder(26.0, 4.7, 4.7, 32) - m3.Manifold.cylinder(30, 3.2, 3.2, 32).translate([0, 0, -1])).translate([x, y, T - 24])
    return place_on_wing(nut, x, y), place_on_wing(barrel, x, y)

def fitted_bridge(base):
    """fill under the base's feet down to the wing facets"""
    x0, y0, z0, x1, y1, z1 = base.bounding_box()
    feet = []
    for side in (1, -1):
        xa, xb = side * F, side * x1
        feet.append(B.hull([(x, y, z) for y in (y0 + 0.5, y1 - 0.5) for x, z in ((xa, T), (xb, T), (xb, ztop(x1)))]))
    return base + B.union(feet)

# ------------------------------------------------------------------ flat pattern
def flat_pattern():
    """outer face up. Top: centre panel in plan, each wing stretched to its true width and pulled in by its bend
    deduction. Strap and back as before (back mirrored past the strap)."""
    cen = TOP_PLAN.intersection(box(-F, -10, F, 1000))
    wings = []
    for side in (1, -1):
        half = TOP_PLAN.intersection(box(F, -10, 500, 1000) if side > 0 else box(-500, -10, -F, 1000))
        g = affinity.scale(half, 1 / math.cos(TH), 1, origin=(side * F, 0))
        wings.append(affinity.translate(g, -side * BD(TH), 0))
    top = affinity.translate(unary_union([cen] + wings), 0, -Y0)
    Lf = 2 * BA(math.pi / 2) + LS
    strap = box(-F, -Lf, F, 0)
    back = affinity.translate(affinity.scale(BACK_PLAN, 1, -1, origin=(0, 0)), 0, Y0 - Lf)
    shell = unary_union([top.buffer(1e-3), strap, back]).buffer(-1e-3)
    # corner reliefs. Top corners: the tail bend (B1) and a wing fold (B3/B4) meet there, so a slot across both bend
    # zones lets each bend line end on a cut edge. Back corners: a plain relief beside the strap.
    rel = []
    for sx in (-1, 1):
        xa, xb = sx * (F - 0.8), sx * (F + 1.6)
        rel.append(box(min(xa, xb), -BA(math.pi / 2) - 0.5, max(xa, xb), R + t))
        x0, x1 = sx * F, sx * (F + max(t, 1.0))
        rel.append(box(min(x0, x1), -Lf - (R + t), max(x0, x1), -Lf))
    shell = shell.difference(unary_union(rel))
    if shell.geom_type != 'Polygon': shell = max(shell.geoms, key=lambda g: g.area)
    ymax = top.bounds[3]
    h = BA(math.pi / 2) / 2                     # bend centrelines, half a bend allowance in from each tangent line
    bends = [(-F, -h, F, -h, 90.0), (-F, -Lf + h, F, -Lf + h, 90.0)]
    for side in (1, -1):
        xb = side * (F - BD(TH) / 2)
        bends.append((xb, Y0 - Y0, xb, ymax, S['wing_deg']))
    return shell, bends, Lf

def write_dxf(shell, bends, path):
    import ezdxf
    doc = ezdxf.new('R2010', setup=True); doc.units = ezdxf.units.MM; msp = doc.modelspace()
    doc.layers.add('CUT', color=7); doc.layers.add('BEND', color=5, linetype='DASHED'); doc.header['$LTSCALE'] = 0.2
    for ring in [shell.exterior] + list(shell.interiors):
        msp.add_lwpolyline(list(ring.coords), close=True, dxfattribs={'layer': 'CUT'})
    from shapely.geometry import LineString
    for i, (x0, y0, x1, y1, d) in enumerate(bends):
        seg = LineString([(x0, y0), (x1, y1)]).intersection(shell)
        for sg in getattr(seg, 'geoms', [seg]):
            if sg.is_empty or sg.geom_type != 'LineString': continue
            msp.add_line(sg.coords[0], sg.coords[-1], dxfattribs={'layer': 'BEND', 'linetype': 'DASHED', 'color': 5})
    doc.saveas(path)                                  # cut geometry and bend centrelines only (SendCutSend reads nothing else)

def write_chassis(dxf_path, png_path):
    """CNC drawing for the chassis: profile, and each pocket on a layer named with its depth from the top face"""
    import ezdxf
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    prof = chassis_profile(); th = (T - t) - (Z0 + t)
    doc = ezdxf.new('R2010', setup=True); doc.units = ezdxf.units.MM; msp = doc.modelspace()
    doc.layers.add('PROFILE_THRU_%.1fmm' % th, color=7)
    fig, ax = plt.subplots(figsize=(5, 9)); ink = '#1c2321'
    for g in getattr(prof, 'geoms', [prof]):
        for ring in [g.exterior] + list(g.interiors):
            msp.add_lwpolyline(list(ring.coords), close=True, dxfattribs={'layer': 'PROFILE_THRU_%.1fmm' % th})
            Q = np.array(ring.coords); ax.plot(Q[:, 0], Q[:, 1], color=ink, lw=0.9)
    for k, (g, d) in enumerate(CHASSIS_POCKETS()):
        g = g.intersection(prof)
        lay = 'POCKET%d_%.1fmm_DEEP' % (k + 1, d); doc.layers.add(lay, color=1 + k)
        for h in getattr(g, 'geoms', [g]):
            if h.is_empty or h.geom_type != 'Polygon': continue
            msp.add_lwpolyline(list(h.exterior.coords), close=True, dxfattribs={'layer': lay})
            Q = np.array(h.exterior.coords); ax.fill(Q[:, 0], Q[:, 1], color=['#c9a15a', '#56605c', '#9c3d1f'][k], alpha=0.35, lw=0)
            ax.text(*h.representative_point().coords[0], '%.1f deep' % d, fontsize=6, family='monospace', ha='center')
    doc.saveas(dxf_path)
    x0, y0, x1, y1 = prof.bounds
    ax.text(x0, y0 - 25, 'JURIS  THE SEAL  CHASSIS  |  one piece, %.1f mm (1-3/8 in) board  |  %.0f x %.0f mm  |  profile (mortise cut through) + 2 pockets from the top face' %
            (th, x1 - x0, y1 - y0), fontsize=5.5, family='monospace')
    ax.set_aspect('equal'); ax.axis('off'); fig.savefig(png_path, dpi=160, bbox_inches='tight'); plt.close(fig)

def draw_png(shell, bends, Lf, path):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from shapely.geometry import LineString
    fig, ax = plt.subplots(figsize=(6.5, 13)); ink = '#1c2321'
    for ring in [shell.exterior] + list(shell.interiors):
        Q = np.array(ring.coords); ax.plot(Q[:, 0], Q[:, 1], color=ink, lw=0.7)
    for i, (x0, y0, x1, y1, d) in enumerate(bends):
        seg = LineString([(x0, y0), (x1, y1)]).intersection(shell)
        for sg in getattr(seg, 'geoms', [seg]):
            if sg.is_empty or sg.geom_type != 'LineString': continue
            Q = np.array(sg.coords); ax.plot(Q[:, 0], Q[:, 1], color='#9c3d1f', lw=0.8, ls=(0, (6, 3)))
    ax.text(F + 20, -6, 'B1  90°', va='center', fontsize=6.5, family='monospace', color='#9c3d1f')
    ax.text(F + 20, -Lf + 6, 'B2  90°', va='center', fontsize=6.5, family='monospace', color='#9c3d1f')
    ax.text(F + 3, 420, 'B3 %.0f°' % S['wing_deg'], fontsize=6.5, family='monospace', color='#9c3d1f')
    ax.text(-F + 3, 420, 'B4 %.0f°' % S['wing_deg'], fontsize=6.5, family='monospace', color='#9c3d1f')
    ax.text(0, 140, 'TOP', fontsize=7, family='monospace', ha='center')
    ax.text(0, -Lf - 150, 'BACK', fontsize=7, family='monospace', ha='center')
    x0, y0, x1, y1 = shell.bounds
    ax.text(x0, y0 - 25, 'JURIS  THE SEAL rev 2  SHELL, FLAT  |  %s  |  %.0f x %.0f mm  |  4 bends, same way, outer face up' %
            (S['stock'], x1 - x0, y1 - y0), fontsize=6, family='monospace')
    ax.set_aspect('equal'); ax.axis('off'); fig.savefig(path, dpi=160, bbox_inches='tight'); plt.close(fig)

# ------------------------------------------------------------------ main
def plate_check():
    """bridge zone of the top as a beam spanning the free length, simply supported, point load at the bridge.
    Section: centre panel + two wings at the fold angle. Downforce is an estimate for .012 flats over a trapeze."""
    E = 69e3; Pn = 120.0; Lspan = S['free'][1] - S['free'][0]
    segs = [(-F, F, 0.0, 0.0)] + [(s * F, s * W / 2, 0.0, -(W / 2 - F) * TAN) for s in (1, -1)]
    A = 0; Az = 0; parts = []
    for x0, x1, z0, z1 in segs:
        Lg = math.hypot(x1 - x0, z1 - z0); a = Lg * t; zc = (z0 + z1) / 2
        A += a; Az += a * zc; parts.append((a, zc, Lg, z1 - z0))
    zn = Az / A
    I = sum(a * (zc - zn) ** 2 + t * Lg * (dz ** 2) / 12 for a, zc, Lg, dz in parts)
    I_flat = W * t ** 3 / 12
    d = Pn * Lspan ** 3 / (48 * E * I)
    return dict(span_mm=Lspan, downforce_N=Pn, I_mm4=round(I), I_flat_mm4=round(I_flat, 1), deflection_mm=round(d, 3),
                deflection_flat_mm=round(Pn * Lspan ** 3 / (48 * E * I_flat), 1))

def main():
    import trimesh
    parts = {}
    parts['shell'] = build_shell()
    parts['chassis'] = build_chassis()
    parts['pickup_bracket'] = build_bracket()
    parts['jack_nut'], parts['jack_barrel'] = build_jack()
    nk, posts = C.build_neck(); parts.update(nk)
    for nm, p in (('neck_pickup', CG.PU_NECK), ('bridge_pickup', CG.PU_BRIDGE)):
        ring, cover, poles = C.build_pickup(p); parts[nm + '_ring'] = ring; parts[nm] = cover; parts[nm + '_poles'] = poles
    br, wh, cp = C.build_bridge(); parts['bridge'] = fitted_bridge(br); parts['thumbwheels'] = wh; parts['compton'] = cp
    parts['switches'] = split_controls()
    parts['strings'] = C.build_strings(np.array([0.0, 105.0, 63.0]), posts)
    FD = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'juris-c75', 'files')
    tp = Sx.place_stl(os.path.join(FD, 'tailpiece', 'pierced', 'juris_c75_tailpiece_pierced.stl'))
    knob = os.path.join(FD, 'knobs', 'juris_knob.stl')
    kn = []
    for p, _ in C.KNOBS:
        k = trimesh.load(knob); side = 1 if p[0] > 0 else -1
        if abs(p[0]) > F:
            k.apply_transform(trimesh.transformations.rotation_matrix(math.radians(-S['wing_deg'] if side > 0 else S['wing_deg']), [0, 1, 0]))
        k.apply_translation([p[0], p[1], ztop(p[0])]); kn.append(k)
    extra = {'tailpiece': tp, 'knobs': trimesh.util.concatenate(kn)}

    MAT = dict(shell='aluminum', chassis='mahogany', pickup_bracket='aluminum', jack_nut='chrome', jack_barrel='chrome',
               faceplate='maple', neck='mahogany', fingerboard='ebony_brown', frets='nickel', nut='bone', tuners='nickel', badge='nickel',
               badge_fill='black_plastic', asset_tag='nickel', truss_engrave='black_plastic', truss_cover='rosewood', truss_screws='nickel',
               neck_pickup_ring='black_plastic', neck_pickup='chrome', neck_pickup_poles='chrome', bridge_pickup_ring='black_plastic',
               bridge_pickup='chrome', bridge_pickup_poles='chrome', bridge='rosewood', thumbwheels='brass', compton='brass',
               tailpiece='stainless', knobs='amber', switches='chrome', strings='steel')
    NECK = ('neck', 'faceplate', 'fingerboard', 'frets', 'nut', 'badge', 'badge_fill', 'asset_tag', 'truss_engrave', 'truss_cover', 'truss_screws')
    group = lambda k: ('Body' if k in ('shell', 'jack_nut', 'jack_barrel') else 'Inside' if k in ('chassis', 'pickup_bracket') else
                       'Neck' if k in NECK else 'Pickups' if 'pickup' in k else 'Strings' if k == 'strings' else 'Hardware')
    EXPLODE = dict(Body=(0, 0, 0), Inside=(0, 0, -70), Neck=(0, 60, 40), Pickups=(0, 0, 50), Hardware=(0, 0, 80), Strings=(0, 0, 110))
    COL = dict(aluminum=(168, 172, 176), spruce=(228, 205, 160), mahogany=(140, 70, 40), maple=(230, 205, 160), ebony_brown=(45, 35, 30),
               nickel=(200, 200, 195), bone=(235, 228, 210), black_plastic=(20, 20, 20), rosewood=(80, 40, 30), chrome=(215, 215, 220),
               brass=(200, 160, 80), stainless=(185, 188, 190), amber=(190, 110, 30), steel=(170, 170, 170))
    scene = trimesh.Scene(); meshes = {k: B.to_trimesh(m) for k, m in parts.items()}; meshes.update(extra)
    for k, tm in meshes.items():
        tm.visual.face_colors = list(COL[MAT[k]]) + [255]
        scene.add_geometry(tm, node_name=k, geom_name=k, metadata=dict(material=MAT[k], group=group(k), explode=EXPLODE[group(k)]))
    scene.export(os.path.join(OUT, 'juris_seal.glb'))
    json.dump(dict(meta={k: dict(material=MAT[k], group=group(k), explode=list(EXPLODE[group(k)])) for k in meshes}), open(os.path.join(OUT, 'meta.json'), 'w'))

    shell, bends, Lf = flat_pattern()
    write_dxf(shell, bends, os.path.join(OUT, 'juris_seal_flat.dxf'))
    draw_png(shell, bends, Lf, os.path.join(OUT, 'juris_seal_flat.png'))
    write_dxf(*bracket_flat(), os.path.join(OUT, 'juris_seal_pickup_bracket_flat.dxf'))
    write_chassis(os.path.join(OUT, 'juris_seal_chassis.dxf'), os.path.join(OUT, 'juris_seal_chassis.png'))
    rho = S['rho']
    g_shell = shell.area * t * rho['alu']
    g_wood = parts['chassis'].volume() * rho['mahogany']
    bflat, bbends = bracket_flat()
    g_shell += bflat.area * BRK['t'] * rho['alu']
    g_neck = parts['neck'].volume() * 560e-6 + parts['fingerboard'].volume() * 1150e-6
    g_hw = 6 * 33 + 300 + 95 + 150 + 165 - 95 + 20
    total = g_shell + g_wood + g_neck + g_hw
    x0, y0, x1, y1 = shell.bounds
    rep = dict(units='mm', model='The Seal rev 2',
               body=dict(width=W, length=round(L, 1), depth=round(S['depth'], 1), edge_depth=round(S['depth'] - (W / 2 - F) * TAN, 1),
                         wing_deg=S['wing_deg'], facet=round(2 * F, 1), gutters_x=list(GUTTERS_X), gutters_y=[round(v, 1) for v in GUTTERS_Y]),
               sheet=dict(stock=S['stock'], t=round(t, 3), bends=4, bend_angles=[90, 90, S['wing_deg'], S['wing_deg']],
                          flat_extent=[round(x1 - x0, 1), round(y1 - y0, 1)], flat_extent_in=[round((x1 - x0) / IN, 1), round((y1 - y0) / IN, 1)]),
               mass_g=dict(shell=round(g_shell), wood=round(g_wood), neck_and_board=round(g_neck), hardware=round(g_hw), total=round(total)),
               total_mass_lb=round(total / 453.6, 2), rev1_steel_lb=8.61,
               free_top=plate_check(),
               parts_to_make=dict(shell='one sheet, .063 5052, 4 bends', bracket='one small .063 5052 part, 2 bends', chassis='one CNC part from a 1-3/8 in board', neck='as the C-75'),
               chassis=dict(thickness=round((T - t) - (Z0 + t), 2), extent=[round(v, 1) for v in np.ptp(np.array(chassis_profile().bounds).reshape(2, 2), 0)],
                            pockets=[round(d, 2) for _, d in CHASSIS_POCKETS()], mass_g=round(g_wood)),
               checks=dict(port_in_bass_wing=bool(PORT.within(POLY.buffer(-8)) and PORT.bounds[2] < -F - 6),
                           ring_clear_of_top=bool(Sx.rrect_poly(RING[0], RING[1], 3.0, CG.PU_BRIDGE).within(HOLE_PU_B)),
                           bracket_clear_of_top=bool(not (parts['pickup_bracket'] ^ parts['shell']).volume() > 1e-6),
                           bridge_pickup_in_free_span=bool(S['free'][0] < CG.PU_BRIDGE[1] - RING[1] / 2 and CG.PU_BRIDGE[1] + RING[1] / 2 < S['free'][1]),
                           bridge_in_free_span=bool(S['free'][0] < CG.Y_SADDLE - 10 and CG.Y_SADDLE + 10 < S['free'][1])))
    json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)
    print(json.dumps(rep, indent=1))

if __name__ == '__main__':
    main()

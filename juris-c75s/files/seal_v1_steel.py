"""Juris "The Seal" — the insignia as a body, one sheet of steel folded at the tail (Dec 2026).

Shape: the Juris mark (insignia.BADGE_POLY: a square with 45 deg chamfers, chamfer leg = 0.3126 x width, gutters
through the facet ends), stretched along the neck axis to the C-75's 442 mm and 320 mm wide. The upper treble
diagonal is pushed in, parallel to itself, for the cutaway; the heel cheek drops straight from the neck facet.

Construction (after bent-sheet guitars): one sheet makes the top, a strap folded round the tail facet, and the back.
The other seven facets are open. Inside, the mark's nine-patch gutters are the frame: two spruce beams on the long
gutters, two spruce ribs on the cross gutters, so from the side the frame ends land on the corners. Between the beams
are a mahogany tail block (inside the fold, carrying the tailpiece), a spruce block under the bridge and bridge
pickup, and a mahogany heel block for the set neck and neck pickup. The wings are open-sided and hollow.
Neck, pickups, bridge, controls and tailpiece are the C-75's.

Run:  python seal.py  -> out_seal/  (juris_seal.glb, meta.json, report.json, juris_seal_flat.dxf, juris_seal_flat.png)"""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import steel as Sx
import manifold3d as m3
from shapely.geometry import Polygon, Point, box, LineString
from shapely.ops import unary_union
from shapely import affinity

B, C, CG = Sx.B, Sx.C, Sx.CG
T = CG.T
OUT = os.path.join(HERE, 'out_seal_v1'); os.makedirs(OUT, exist_ok=True)

S = dict(
    W=320.0, L=float(CG.Y_END),            # body width; length tail to neck facet (as the C-75)
    chamfer_ratio=8.44 / 27.0,             # from the mark
    cut_x=28.0, cut_y=392.0,               # cutaway: heel cheek at x = 28 down to here, then 45 deg to the side
    t=0.036 * 25.4, R=0.036 * 25.4, K=0.44, stock='.036 in (20 ga) 1008 cold-rolled steel',
    t_alt=0.048 * 25.4,                    # 18 ga, the thinnest steel SendCutSend will bend
    member=12.0,                           # beam and rib thickness
    cb_half=45.0, y_tail=45.0, y_heel=300.0,
    port_af=56.0, port_c=(-110.0, 220.0),
    jack=(135.0, 200.0),
    rho=dict(steel=7.85e-3, spruce=0.42e-3, mahogany=0.56e-3),
)
t, R, K = S['t'], S['R'], S['K']
W, L = S['W'], S['L']; c = S['chamfer_ratio'] * W; F = W / 2 - c        # chamfer leg; half facet (gutter offset)
Y0 = t + R
BA = math.pi / 2 * (R + K * t); LS = T - 2 * t - 2 * R

def outline():
    cx, cy = S['cut_x'], S['cut_y']; k = cx + cy                           # cutaway line x + y = k
    pts = [(-F, 0), (F, 0), (W / 2, c), (W / 2, k - W / 2), (cx, cy), (cx, L), (-F, L), (-W / 2, L - c), (-W / 2, c)]
    return Polygon(pts)

POLY = outline()
GUTTERS_X = (-F, F); GUTTERS_Y = (c, L - c)

PANES, PORT = Sx.port_panes(af=S['port_af'], web=3.2 * S['port_af'] / 50, c=S['port_c'])
TOP_HOLES = ([Sx.rrect_poly(74.0, 41.0, 3.0, p) for p in (CG.PU_NECK, CG.PU_BRIDGE)] +
             [Sx.circle(p, 9.6) for p, _ in C.KNOBS] + [Sx.circle(C.TOGGLE, 12.3), Sx.circle(C.TONE_SW, 12.3), Sx.circle(S['jack'], 9.6)] +
             [Polygon(CG.MORTISE).intersection(POLY.buffer(1))] + PANES)
def clip(Pg): return Pg.intersection(box(-500, Y0, 500, 1000))
TOP = clip(POLY).difference(unary_union(TOP_HOLES))
BACK = clip(POLY)

# ------------------------------------------------------------------ 3D
def bend(zc, up, xs):
    tube = m3.Manifold.cylinder(2 * xs, R + t, R + t, 64) - m3.Manifold.cylinder(2 * xs + 2, R, R, 64).translate([0, 0, -1])
    tube = tube.translate([0, 0, -xs]).rotate([0, 90, 0]).translate([0, Y0, zc])
    q = B.hull([(sx * xs, y, z) for sx in (-1, 1) for y in (Y0 - R - t - 1, Y0) for z in ((zc, zc + R + t + 1) if up else (zc - R - t - 1, zc))])
    return tube ^ q

def build_shell():
    top = Sx.pr(TOP, T - t, T); back = Sx.pr(BACK, 0.0, t)
    strap = B.hull([(sx * F, y, z) for sx in (-1, 1) for y in (0.0, t) for z in (t + R, T - t - R)])
    return top + back + strap + bend(T - t - R, True, F) + bend(t + R, False, F)

def build_wood():
    inner = POLY.buffer(-2.0, join_style=2)
    z0, z1 = t, T - t; m = S['member'] / 2
    beams = [box(x - m, Y0, x + m, L) for x in GUTTERS_X]
    ribs = [box(-W, y - m, W, y + m) for y in GUTTERS_Y]
    route = lambda p: Sx.pr(Sx.rrect_poly(74.0, 41.0, 3.0, p), T - CG.ROUTE_D, T + 1)
    spruce = Sx.pr(unary_union(beams + ribs + [box(-S['cb_half'], S['y_tail'], S['cb_half'], S['y_heel'])]).intersection(inner), z0, z1)
    tail = Sx.pr(box(-F + m, t, F - m, S['y_tail']).intersection(inner), z0, z1)
    heel = Sx.pr(box(-S['cb_half'], S['y_heel'], S['cb_half'], L).intersection(POLY), z0, z1)
    heel = heel - Sx.pr(Polygon(CG.MORTISE), CG.MORTISE_Z, T + 1)
    spruce = spruce - route(CG.PU_BRIDGE) - route(CG.PU_NECK) - Sx.pr(Polygon(CG.MORTISE), CG.MORTISE_Z, T + 1)
    heel = heel - route(CG.PU_NECK)
    spruce = spruce - heel - tail
    return spruce, tail, heel

def build_jack():
    x, y = S['jack']
    nut = m3.Manifold.cylinder(2.4, 7.33, 7.33, 6).translate([x, y, T])
    barrel = (m3.Manifold.cylinder(28.0, 4.7, 4.7, 32) - m3.Manifold.cylinder(30, 3.2, 3.2, 32).translate([0, 0, -1])).translate([x, y, T - 26])
    return nut, barrel

# ------------------------------------------------------------------ flat pattern
def flat_pattern():
    top = affinity.translate(TOP, 0, -Y0)
    Lf = 2 * BA + LS
    strap = box(-F, -Lf, F, 0)
    back = affinity.translate(affinity.scale(BACK, 1, -1, origin=(0, 0)), 0, Y0 - Lf)
    shell = unary_union([top, strap, back]).buffer(0)
    rel = []
    for b, d in ((0.0, 1), (-Lf, -1)):
        for sx in (-1, 1):
            x0, x1 = sx * F, sx * (F + max(t, 1.0))
            rel.append(box(min(x0, x1), min(b, b + d * (R + t)), max(x0, x1), max(b, b + d * (R + t))))
    shell = shell.difference(unary_union(rel))
    if shell.geom_type != 'Polygon': shell = max(shell.geoms, key=lambda g: g.area)
    return shell, [(-F, 0.0, F, 0.0), (-F, -Lf, F, -Lf)], Lf

def write_dxf(shell, bends, path):
    import ezdxf
    doc = ezdxf.new('R2010', setup=True); doc.units = ezdxf.units.MM; msp = doc.modelspace()
    doc.layers.add('CUT', color=7); doc.layers.add('BEND', color=1, linetype='DASHED')
    for ring in [shell.exterior] + list(shell.interiors):
        msp.add_lwpolyline(list(ring.coords), close=True, dxfattribs={'layer': 'CUT'})
    for x0, y0, x1, y1 in bends: msp.add_line((x0, y0), (x1, y1), dxfattribs={'layer': 'BEND'})
    doc.saveas(path)

def draw_png(shell, bends, Lf, path):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6.5, 13)); ink = '#1c2321'
    for ring in [shell.exterior] + list(shell.interiors):
        Q = np.array(ring.coords); ax.plot(Q[:, 0], Q[:, 1], color=ink, lw=0.7)
    for x0, y0, x1, y1 in bends: ax.plot([x0 - 15, x1 + 15], [y0, y1], color='#9c3d1f', lw=0.8, ls=(0, (6, 3)))
    ax.text(F + 20, 0, 'BEND 1  90°', va='center', fontsize=6.5, family='monospace', color='#9c3d1f')
    ax.text(F + 20, -Lf, 'BEND 2  90° (same way)', va='center', fontsize=6.5, family='monospace', color='#9c3d1f')
    ax.text(-40, 200, 'TOP', fontsize=7, family='monospace', ha='center')
    ax.text(-40, -Lf - 200, 'BACK', fontsize=7, family='monospace', ha='center')
    x0, y0, x1, y1 = shell.bounds
    ax.text(x0, y0 - 25, 'JURIS  THE SEAL  SHELL, FLAT  |  %s  |  %.0f x %.0f mm  |  outer face up' % (S['stock'], x1 - x0, y1 - y0),
            fontsize=6.5, family='monospace')
    ax.set_aspect('equal'); ax.axis('off'); fig.savefig(path, dpi=160, bbox_inches='tight'); plt.close(fig)

# ------------------------------------------------------------------ main
def main():
    import trimesh
    parts = {}
    parts['shell'] = build_shell()
    parts['spruce'], parts['tail_block'], parts['heel_block'] = build_wood()
    parts['jack_nut'], parts['jack_barrel'] = build_jack()
    nk, posts = C.build_neck(); parts.update(nk)
    for nm, p in (('neck_pickup', CG.PU_NECK), ('bridge_pickup', CG.PU_BRIDGE)):
        ring, cover, poles = C.build_pickup(p); parts[nm + '_ring'] = ring; parts[nm] = cover; parts[nm + '_poles'] = poles
    br, wh, cp = C.build_bridge(); parts['bridge'] = br; parts['thumbwheels'] = wh; parts['compton'] = cp
    parts['switches'] = C.build_controls()[1]
    parts['strings'] = C.build_strings(np.array([0.0, 105.0, 63.0]), posts)
    FD = os.path.join(os.path.dirname(os.path.dirname(HERE)), 'juris-c75', 'files')
    extra = {'tailpiece': Sx.place_stl(os.path.join(FD, 'tailpiece', 'pierced', 'juris_c75_tailpiece_pierced.stl')),
             'knobs': trimesh.util.concatenate([Sx.place_stl(os.path.join(FD, 'knobs', 'juris_knob.stl'), (p[0], p[1], T)) for p, _ in C.KNOBS])}
    MAT = dict(shell='steel_black', spruce='spruce', tail_block='mahogany', heel_block='mahogany', jack_nut='chrome', jack_barrel='chrome',
               faceplate='maple', neck='mahogany', fingerboard='ebony_brown', frets='nickel', nut='bone', tuners='nickel', badge='nickel',
               badge_fill='black_plastic', asset_tag='nickel', truss_engrave='black_plastic', truss_cover='rosewood', truss_screws='nickel',
               neck_pickup_ring='black_plastic', neck_pickup='chrome', neck_pickup_poles='chrome', bridge_pickup_ring='black_plastic',
               bridge_pickup='chrome', bridge_pickup_poles='chrome', bridge='rosewood', thumbwheels='brass', compton='brass',
               tailpiece='stainless', knobs='amber', switches='chrome', strings='steel')
    NECK = ('neck', 'faceplate', 'fingerboard', 'frets', 'nut', 'badge', 'badge_fill', 'asset_tag', 'truss_engrave', 'truss_cover', 'truss_screws')
    group = lambda k: ('Body' if k in ('shell', 'jack_nut', 'jack_barrel') else 'Inside' if k in ('spruce', 'tail_block', 'heel_block') else
                       'Neck' if k in NECK else 'Pickups' if 'pickup' in k else 'Strings' if k == 'strings' else 'Hardware')
    EXPLODE = dict(Body=(0, 0, 0), Inside=(0, 0, -70), Neck=(0, 60, 40), Pickups=(0, 0, 50), Hardware=(0, 0, 80), Strings=(0, 0, 110))
    COL = dict(steel_black=(40, 40, 42), spruce=(228, 205, 160), mahogany=(140, 70, 40), maple=(230, 205, 160), ebony_brown=(45, 35, 30),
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
    rho = S['rho']
    g_steel = shell.area * t * rho['steel']
    g_wood = parts['spruce'].volume() * rho['spruce'] + (parts['tail_block'].volume() + parts['heel_block'].volume()) * rho['mahogany']
    g_neck = parts['neck'].volume() * 560e-6 + parts['fingerboard'].volume() * 1150e-6
    g_hw = 6 * 33 + 300 + 95 + 150 + 165 - 95 + 20
    total = g_steel + g_wood + g_neck + g_hw
    x0, y0, x1, y1 = shell.bounds
    rep = dict(units='mm', model='The Seal', body=dict(width=W, length=L, chamfer=round(c, 1), facet=round(2 * F, 1), depth=T,
                                                       gutters_x=[round(v, 1) for v in GUTTERS_X], gutters_y=[round(v, 1) for v in GUTTERS_Y]),
               sheet=dict(stock=S['stock'], t=round(t, 3), bends=2, bend_length=round(2 * F, 1), strap_flat=round(Lf, 2),
                          flat_extent=[round(x1 - x0, 1), round(y1 - y0, 1)], flat_extent_in=[round((x1 - x0) / 25.4, 1), round((y1 - y0) / 25.4, 1)]),
               mass_g=dict(steel=round(g_steel), wood=round(g_wood), neck_and_board=round(g_neck), hardware=round(g_hw), total=round(total)),
               total_mass_lb=round(total / 453.6, 2),
               at_18ga=dict(steel_g=round(shell.area * S['t_alt'] * rho['steel']), total_lb=round((total - g_steel + shell.area * S['t_alt'] * rho['steel']) / 453.6, 2)),
               checks=dict(port_in_wing=bool(PORT.within(POLY.buffer(-8)) and PORT.bounds[2] < GUTTERS_X[0] - 6 and GUTTERS_Y[0] + 6 < PORT.bounds[1] and PORT.bounds[3] < GUTTERS_Y[1] - 6),
                           holes_in_top=all(POLY.buffer(-6).contains(h) for h in TOP_HOLES[:-1 - len(PANES)])))
    json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)
    print(json.dumps(rep, indent=1))

if __name__ == '__main__':
    main()

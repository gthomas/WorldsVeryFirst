"""Juris C-75S — folded steel study on the C-75 (Dec 2026).

Construction (borrowed from bent-sheet guitars, drawn as a Juris):
  * one sheet of mild steel makes the top, a strap folded round the square middle of the tail, and the back;
  * a mahogany core on Chuck's C-75 outline keeps the C-75's bevels and side band, which stay as wood; the steel
    covers only the flats, let in flush, so each skin reads as a plate set in a mahogany frame;
  * a spine 100 mm wide runs solid from the tail to the mortise (the neck, the pickups, the bridge and the tailpiece
    screws are all in it); the two wings are cut right through and closed by the skins, so the steel over them is
    what rings;
  * the wiring lives inside the fold: pots and switches mount straight through the top skin, and the treble wing is
    reached through a cover on the back with self-clinching nuts pressed into the back skin;
  * the insignia is cut through the top over the bass wing as a nine-pane port.
Everything else is the C-75 as modelled in c75.py (neck, headstock, TV Jones English mount pickups, bridge,
amber insignia knobs, toggles, Electrosocket) and the SendCutSend stainless plate tailpiece.

The fold can only run along a straight edge, and the only straight run of the C-75 tail is the 40 mm flat in the
middle, so the strap is 38 mm wide; the tailpiece leg sits over it.

Run:  python steel.py  -> out_s/  (juris_c75s.glb, meta.json, report.json, juris_c75s_shell_flat.dxf,
                                   juris_c75s_shell_flat.png)
Needs the sibling folders juris-c75/files and juris-c75a/files (build.py, chuck_geo.py, c75.py, ...)."""
import json, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [os.path.join(ROOT, 'juris-c75', 'files'), os.path.join(ROOT, 'juris-c75a', 'files')]
import manifold3d as m3
from shapely.geometry import Polygon, box, Point, MultiPolygon
from shapely.ops import unary_union
from shapely.geometry.polygon import orient
import build as B
import chuck_geo as CG

# c75.py traces its pickguard from a drawing that isn't in the repo when it is imported; the guard isn't used here,
# so hand it a stand-in contour for that one load.
_np_load = np.load
np.load = lambda p, *a, **k: (np.array([[0, 0], [720, 0], [720, 1080], [0, 1080]]) if str(p).endswith('contour.npy') else _np_load(p, *a, **k))
try:
    import c75 as C
finally:
    np.load = _np_load
# newer manifold3d builds refuse the read-only views insignia.py hands back from to_mesh(); give it owned copies
import insignia as _INS
_ins_man = _INS._man
_INS._man = lambda v, f: _ins_man(np.array(v, np.float32), np.array(f, np.uint32))

OUT = os.path.join(HERE, 'out_s'); os.makedirs(OUT, exist_ok=True)
T = CG.T                                   # 2" body, as the C-75
S = dict(
    t=1.214,          # .0478 in (18 ga) cold-rolled mild steel
    R=1.214,          # inside bend radius = 1 t
    K=0.44,           # K-factor for the bend allowance (confirm against the cut shop's tooling)
    strap_half=19.0,  # strap across the straight 40 mm of the tail (flat from x = -19.4 to +20.8)
    spine_half=50.0,  # spine, tail to mortise
    spine_wall=8.0,   # its two side walls run unbroken tail to mortise (they carry the string load; the skins can't)
    block_pad=8.0,    # wood left round the pickup routes and under the bridge; the spine is pocketed between
    land=2.0,         # wings are Chuck's chamber pulled in by this much -> at least 8.7 mm of glue land under the skins
    port_af=50.0, port_web=3.2, port_c=(-88.0, 150.0),   # insignia port over the lower bass wing: across flats, web, centre
    pu_open=(74.0, 41.0, 3.0),                           # steel opening under each pickup ring (ring is 86 x 46)
    pot_d=9.6, sw_d=12.3,                                # 3/8" pot bushings, 15/32" toggle bushings
    cover_in=10.0, cover_screws=6, pem='M3 self-clinching nut, 1.2 mm sheet',
    rho_steel=7.85e-3, rho_mahog=0.56e-3,               # g/mm3
)
t, R = S['t'], S['R']
XS = S['strap_half']
Y0 = t + R                                 # where the skins leave the bends (outer tail face at y = 0)
BA = math.pi / 2 * (R + S['K'] * t)        # bend allowance per 90 deg bend
LS = T - 2 * t - 2 * R                     # straight of the strap between the bends (inside)

# ---------------------------------------------------------------- 2D: skins and the holes through them
def octagon(af, c=(0, 0)):
    r = af / 2 / math.cos(math.pi / 8)
    return Polygon([(c[0] + r * math.cos(math.pi / 8 + k * math.pi / 4), c[1] + r * math.sin(math.pi / 8 + k * math.pi / 4)) for k in range(8)])

def port_panes(af=S['port_af'], web=S['port_web'], c=S['port_c']):
    """the insignia as nine windows: the octagon less two vertical and two horizontal webs (as the pierced tailpiece)"""
    o = octagon(af); side = af * math.tan(math.pi / 8)
    webs = unary_union([box(sx * side / 2 - web / 2, -99, sx * side / 2 + web / 2, 99) for sx in (-1, 1)] +
                       [box(-99, sy * side / 2 - web / 2, 99, sy * side / 2 + web / 2) for sy in (-1, 1)])
    ps = [g.buffer(-0.6, join_style=1).buffer(0.6, join_style=1) for g in o.difference(webs).geoms]
    from shapely import affinity
    return [affinity.translate(g, *c) for g in ps], affinity.translate(o, *c)

def rrect_poly(L, W, r, c):
    return box(c[0] - L / 2 + r, c[1] - W / 2 + r, c[0] + L / 2 - r, c[1] + W / 2 - r).buffer(r, resolution=12)

def circle(c, d): return Point(*c).buffer(d / 2, resolution=24)

def wings():
    ch = Polygon(CG.CHAMBER).buffer(-S['land'], join_style=1)
    w = ch.difference(box(-S['spine_half'], -1, S['spine_half'], 1000))
    return [g for g in getattr(w, 'geoms', [w]) if g.area > 100]

def spine_pockets():
    """through pockets in the spine between its solid blocks (tail block, bridge rib, pickup blocks, mortise block),
    inside the two side walls"""
    pad = S['block_pad']; hw = 20.5 + pad
    solid = [(-1, 45.0), (CG.Y_SADDLE - 22.0, CG.Y_SADDLE + 22.0), (CG.PU_BRIDGE[1] - hw, CG.PU_BRIDGE[1] + hw),
             (CG.PU_NECK[1] - hw, CG.PU_NECK[1] + hw), (CG.MORTISE[0][1] - pad, 1000)]
    solid.sort(); gaps = []; y = solid[0][1]
    for a, b in solid[1:]:
        if a > y + 10: gaps.append((y, a))
        y = max(y, b)
    x = S['spine_half'] - S['spine_wall']
    return [box(-x, a, x, b).buffer(-4, join_style=1).buffer(4, join_style=1) for a, b in gaps]

def clip_tail(F): return F.intersection(box(-500, Y0, 500, 1000))

PANES, PORT = port_panes()
TOP_HOLES = ([rrect_poly(S['pu_open'][0], S['pu_open'][1], S['pu_open'][2], c) for c in (CG.PU_NECK, CG.PU_BRIDGE)] +
             [Polygon(CG.MORTISE)] + [circle(p, S['pot_d']) for p, _ in C.KNOBS] +
             [circle(C.TOGGLE, S['sw_d']), circle(C.TONE_SW, S['sw_d'])] + PANES)
COVER = Polygon(CG.COVER).buffer(0)
COVER_OPEN = COVER.buffer(-S['cover_in'], join_style=1)
_ring = COVER.buffer(-S['cover_in'] / 2).exterior                # 5 mm from both edges (CLS-M3 wants 4.8 mm to an edge)
COVER_SCREWS = [np.array(_ring.interpolate(k / S['cover_screws'], normalized=True).coords[0]) for k in range(S['cover_screws'])]
TOP_SKIN = clip_tail(CG.TOP_FLAT).difference(unary_union(TOP_HOLES))
BACK_SKIN = clip_tail(CG.BACK_FLAT).difference(COVER_OPEN)
COVER_PLATE = COVER.difference(unary_union([circle(p, 3.4) for p in COVER_SCREWS]))
BACK_SKIN = BACK_SKIN.difference(unary_union([circle(p, 4.22) for p in COVER_SCREWS]))   # PEM mounting holes for M3 (CLS-M3: 4.22)

def checks():
    out = {}
    W = wings(); F = CG.TOP_FLAT
    out['spine_pockets_y'] = [[round(g.bounds[1], 1), round(g.bounds[3], 1)] for g in spine_pockets()]
    out['glue_land_min_mm'] = round(min(F.exterior.distance(w) for w in W), 2)
    bass = min(W, key=lambda g: g.centroid.x)
    out['port_inside_wing_margin_mm'] = round(bass.exterior.distance(PORT), 2) if PORT.within(bass) else -1
    out['port_inside_wing'] = bool(PORT.within(bass))
    out['cover_open_inside_wing'] = bool(COVER_OPEN.within(unary_union(W)))
    out['toggle_over_wing'] = bool(unary_union(W).contains(Point(*C.TOGGLE)))
    out['pots_over_wing'] = [bool(unary_union(W).contains(Point(*p))) for p, _ in C.KNOBS]
    out['tone_switch_over_wing'] = bool(unary_union(W).contains(Point(*C.TONE_SW)))
    tail = [p for p in CG.OUTL if p[1] < 0.05]
    out['tail_straight_x'] = [round(min(p[0] for p in tail), 2), round(max(p[0] for p in tail), 2)]
    return out

# ---------------------------------------------------------------- 3D
def pr(poly, z0, z1):
    """shapely polygon (with holes) -> prism"""
    polys = getattr(poly, 'geoms', [poly]); out = []
    for g in polys:
        g = orient(g, 1.0); m = B.prism(np.array(g.exterior.coords)[:-1], z0, z1)
        for r in g.interiors:
            rr = np.array(r.coords)[:-1]
            if not Polygon(rr).exterior.is_ccw: rr = rr[::-1]
            m = m - B.prism(rr, z0 - 1, z1 + 1)
        out.append(m)
    return B.union(out)

def bend(zc, up):
    """quarter tube of the fold about the line (y = Y0, z = zc), across the strap"""
    tube = m3.Manifold.cylinder(2 * XS, R + t, R + t, 64) - m3.Manifold.cylinder(2 * XS + 2, R, R, 64).translate([0, 0, -1])
    tube = tube.translate([0, 0, -XS]).rotate([0, 90, 0]).translate([0, Y0, zc])
    q = B.hull([(sx * XS, y, z) for sx in (-1, 1) for y in (Y0 - R - t - 1, Y0) for z in ((zc, zc + R + t + 1) if up else (zc - R - t - 1, zc))])
    return tube ^ q

def build_shell():
    top = pr(TOP_SKIN, T - t, T)
    back = pr(BACK_SKIN, 0.0, t)
    strap = B.hull([(sx * XS, y, z) for sx in (-1, 1) for y in (0.0, t) for z in (t + R, T - t - R)])
    folds = bend(T - t - R, True) + bend(t + R, False)
    return top + strap + folds + back

def build_core(shell):
    body = CG.blank(round_r=1.6)
    body = body - pr(clip_tail(CG.TOP_FLAT), T - t, T + 1) - pr(clip_tail(CG.BACK_FLAT), -1, t)   # skins let in flush
    body = body - B.hull([(sx * XS, y, z) for sx in (-1, 1) for y in (-1, t) for z in (t + R, T - t - R)])
    body = body - shell
    body = body - B.union([pr(w, t - 0.01, T - t + 0.01) for w in wings() + spine_pockets()])        # wings and spine pockets right through
    route = lambda c: pr(rrect_poly(S['pu_open'][0], S['pu_open'][1], S['pu_open'][2], c), T - CG.ROUTE_D, T + 1)
    body = body - route(CG.PU_NECK) - route(CG.PU_BRIDGE)
    body = body - pr(Polygon(CG.MORTISE), CG.MORTISE_Z, T + 1)
    body = body - C.build_jack()[1]
    return body

def build_cover():
    plate = pr(COVER_PLATE, -t, 0.0)
    heads = B.union([m3.Manifold.revolve(m3.CrossSection([[(0, 0), (2.75, 0), (2.75, 0.6), (2.0, 1.5), (0, 1.65)]]), 24)
                     .rotate([180, 0, 0]).translate([p[0], p[1], -t]) for p in COVER_SCREWS])
    return plate, heads

def place_stl(path, xyz=(0, 0, 0)):
    import trimesh
    m = trimesh.load(path); m.apply_translation(xyz); return m

# ---------------------------------------------------------------- flat pattern
def flat_pattern():
    """top skin as drawn (y' = y - Y0 >= 0), the strap below it, the back skin mirrored beyond the strap.
    Bend lines at y' = 0 and y' = -(2 BA + LS); both bends 90 deg the same way (the shell is a U)."""
    from shapely import affinity
    top = affinity.translate(TOP_SKIN, 0, -Y0)
    L = 2 * BA + LS
    strap = box(-XS, -L, XS, 0)
    back = affinity.translate(affinity.scale(BACK_SKIN, 1, -1, origin=(0, 0)), 0, Y0 - L)
    shell = unary_union([top, strap, back]).buffer(0)
    # bend reliefs: where each bend line meets the panel beyond the strap, a slot t wide and R + t deep into the panel
    rel = []
    for b, d in ((0.0, +1), (-L, -1)):
        for sx in (-1, 1):
            x0 = sx * XS; x1 = sx * (XS + max(t, 1.0))
            rel.append(box(min(x0, x1), min(b, b + d * (R + t)), max(x0, x1), max(b, b + d * (R + t))))
    shell = shell.difference(unary_union(rel))
    shell = shell if isinstance(shell, Polygon) else max(shell.geoms, key=lambda g: g.area)
    cover = affinity.translate(COVER_PLATE, 260 - COVER.centroid.x, -L / 2 - COVER.centroid.y)   # nested beside the shell
    return shell, cover, [(-XS, 0.0, XS, 0.0), (-XS, -L, XS, -L)], L

def write_dxf(shell, cover, bends):
    import ezdxf
    doc = ezdxf.new('R2010', setup=True); doc.units = ezdxf.units.MM; msp = doc.modelspace()
    doc.layers.add('CUT', color=7); doc.layers.add('BEND', color=1, linetype='DASHED'); doc.layers.add('NOTES', color=3)
    for g in (shell, cover):
        for ring in [g.exterior] + list(g.interiors):
            msp.add_lwpolyline(list(ring.coords), close=True, dxfattribs={'layer': 'CUT'})
    for x0, y0, x1, y1 in bends:
        msp.add_line((x0, y0), (x1, y1), dxfattribs={'layer': 'BEND'})
    return doc

def draw_png(shell, cover, bends, L, path):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8.5, 11)); ink = '#1c2321'
    for g in (shell, cover):
        for ring in [g.exterior] + list(g.interiors):
            P = np.array(ring.coords); ax.plot(P[:, 0], P[:, 1], color=ink, lw=0.8)
    for x0, y0, x1, y1 in bends:
        ax.plot([x0 - 12, x1 + 12], [y0, y1], color='#9c3d1f', lw=0.8, ls=(0, (6, 3)))
    ax.annotate('BEND 1  90°  R%.2f' % R, (XS + 14, 0), va='center', fontsize=7, family='monospace', color='#9c3d1f')
    ax.annotate('BEND 2  90°  R%.2f  (same direction)' % R, (XS + 14, -L), va='center', fontsize=7, family='monospace', color='#9c3d1f')
    ax.text(0, 150, 'TOP\n(outer face up)', fontsize=7, family='monospace', ha='center')
    ax.text(0, -L - 150, 'BACK', fontsize=7, family='monospace', ha='center')
    cx, cy = cover.centroid.coords[0]; ax.text(cx, cy, 'COVER', fontsize=6, family='monospace', ha='center', rotation=90)
    x0, y0, x1, y1 = shell.bounds
    ax.text(x0, y0 - 18, 'JURIS C-75S  SHELL, FLAT  |  %.3f in (%.2f mm) CR mild steel  |  %.0f x %.0f mm  |  K %.2f' %
            (t / 25.4, t, x1 - x0, y1 - y0, S['K']), fontsize=7, family='monospace')
    ax.set_aspect('equal'); ax.axis('off'); fig.savefig(path, dpi=150, bbox_inches='tight'); plt.close(fig)

# ---------------------------------------------------------------- main
def main():
    import trimesh
    parts = {}
    shell = build_shell(); parts['shell'] = shell
    parts['core'] = build_core(shell)
    parts['ctrl_cover'], parts['cover_screws'] = build_cover()
    nk, posts = C.build_neck(); parts.update(nk)
    for nm, c in (('neck_pickup', CG.PU_NECK), ('bridge_pickup', CG.PU_BRIDGE)):
        ring, cover, poles = C.build_pickup(c)
        parts[nm + '_ring'] = ring; parts[nm] = cover; parts[nm + '_poles'] = poles
    br, wh, cp = C.build_bridge(); parts['bridge'] = br; parts['thumbwheels'] = wh; parts['compton'] = cp
    parts['switches'] = C.build_controls()[1]
    parts['jack'] = C.build_jack()[0]
    anchor = np.array([0.0, 105.0, 63.0])        # string holes in the plate tailpiece's paddle
    parts['strings'] = C.build_strings(anchor, posts)

    F = os.path.join(ROOT, 'juris-c75', 'files')
    extra = {'tailpiece': place_stl(os.path.join(F, 'tailpiece', 'pierced', 'juris_c75_tailpiece_pierced.stl'))}
    knob = os.path.join(F, 'knobs', 'juris_knob.stl')
    extra['knobs'] = trimesh.util.concatenate([place_stl(knob, (p[0], p[1], T)) for p, _ in C.KNOBS])

    MAT = dict(shell='steel_black', core='mahogany_nat', ctrl_cover='steel_black', cover_screws='black_plastic', faceplate='maple',
               neck='mahogany', fingerboard='ebony_brown', frets='nickel', nut='bone', tuners='nickel', badge='nickel', badge_fill='black_plastic',
               asset_tag='nickel', truss_engrave='black_plastic', truss_cover='rosewood', truss_screws='nickel',
               neck_pickup_ring='black_plastic', neck_pickup='chrome', neck_pickup_poles='chrome', bridge_pickup_ring='black_plastic',
               bridge_pickup='chrome', bridge_pickup_poles='chrome', bridge='rosewood', thumbwheels='brass', compton='brass',
               tailpiece='stainless', knobs='amber', switches='chrome', jack='chrome', strings='steel')
    NECK = ('neck', 'faceplate', 'fingerboard', 'frets', 'nut', 'badge', 'badge_fill', 'asset_tag', 'truss_engrave', 'truss_cover', 'truss_screws')
    group = lambda k: ('Body' if k in ('shell', 'core', 'ctrl_cover', 'cover_screws') else 'Neck' if k in NECK else
                       'Pickups' if 'pickup' in k else 'Strings' if k == 'strings' else 'Hardware')
    EXPLODE = dict(Body=(0, 0, 0), Neck=(0, 60, 40), Pickups=(0, 0, 50), Hardware=(0, 0, 80), Strings=(0, 0, 110))
    COL = dict(steel_black=(38, 38, 40), mahogany_nat=(150, 78, 45), maple=(230, 205, 160), mahogany=(140, 70, 40), ebony_brown=(45, 35, 30),
               nickel=(200, 200, 195), bone=(235, 228, 210), black_plastic=(20, 20, 20), rosewood=(80, 40, 30), chrome=(215, 215, 220),
               brass=(200, 160, 80), stainless=(185, 188, 190), amber=(190, 110, 30), steel=(170, 170, 170))
    scene = trimesh.Scene(); ok = {}; meshes = {k: B.to_trimesh(m) for k, m in parts.items()}; meshes.update(extra)
    for k, tm in meshes.items():
        ok[k] = bool(tm.is_watertight)
        tm.visual.face_colors = list(COL[MAT[k]]) + [255]
        scene.add_geometry(tm, node_name=k, geom_name=k, metadata=dict(material=MAT[k], group=group(k), explode=EXPLODE[group(k)]))
    scene.export(os.path.join(OUT, 'juris_c75s.glb'))
    json.dump(dict(meta={k: dict(material=MAT[k], group=group(k), explode=list(EXPLODE[group(k)])) for k in meshes}),
              open(os.path.join(OUT, 'meta.json'), 'w'))

    # flat pattern
    shell2d, cover2d, bends, L = flat_pattern()
    write_dxf(shell2d, cover2d, bends).saveas(os.path.join(OUT, 'juris_c75s_shell_flat.dxf'))
    draw_png(shell2d, cover2d, bends, L, os.path.join(OUT, 'juris_c75s_shell_flat.png'))

    # mass: core and steel from the solids; neck, board and hardware as the C-75's report
    g_steel = (parts['shell'].volume() + parts['ctrl_cover'].volume()) * S['rho_steel']
    g_core = parts['core'].volume() * S['rho_mahog']
    g_neck = parts['neck'].volume() * 560e-6 + parts['fingerboard'].volume() * 1150e-6
    g_hw = 6 * 33 + 300 + 95 + 150 + 165 - 95          # tuners, pickups+bridge+pots (as c75.py), plate tailpiece in place of the trapeze
    total = g_steel + g_core + g_neck + g_hw
    x0, y0, x1, y1 = shell2d.bounds
    rep = dict(units='mm', model='C-75S', sheet=dict(material='cold-rolled mild steel', gauge='18 ga', t=t, inside_bend_R=R, K=S['K'],
                                                    bend_allowance=round(BA, 3), strap_width=2 * XS, strap_flat_length=round(L, 3),
                                                    flat_extent=[round(x1 - x0, 1), round(y1 - y0, 1)], flat_area_cm2=round(shell2d.area / 100, 1),
                                                    shell_g=round(parts['shell'].volume() * S['rho_steel'])),
               mass_g=dict(steel=round(g_steel), core=round(g_core), neck_and_board=round(g_neck), hardware=round(g_hw), total=round(total)),
               total_mass_lb=round(total / 453.6, 2), c75_total_mass_lb=6.55,
               bridge_height=float(C.BRIDGE_H), checks=checks(), watertight=ok)
    json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)
    print(json.dumps({k: rep[k] for k in ('sheet', 'mass_g', 'total_mass_lb', 'checks')}, indent=1))
    print('watertight', {k: v for k, v in ok.items() if not v})

if __name__ == '__main__':
    main()

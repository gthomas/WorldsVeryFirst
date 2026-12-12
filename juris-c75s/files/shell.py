"""Juris C-75S — all-steel shell (Dec 2026).

The body is one sheet of steel, cut flat and folded: the top tray (top flat, bevels and sides), the 56 mm tail flat
folding down and back into the back tray, and the back tray (back flat and bevels). Facet geometry and the unfold
are in shell_geo.py. Inside the shell:
  * a spruce centre block under the bridge and the bridge pickup;
  * a mahogany tail block behind the tail flat (tailpiece screws, strap button);
  * a mahogany heel block that takes the set neck's tenon and the neck pickup;
  * spruce linings behind every seam that isn't a bend.
The wings are hollow. Every seam is brazed with silicon bronze and dressed flush, so each facet edge that isn't a
bend shows as a thin bronze line.
Controls mount through the top skin; the treble wing is reached through a back cover, and the toggle through a
small octagonal cover on the back of the bass horn. The jack is a nut-mounted barrel through the treble lower side.

Run:  python shell.py  -> out_shell/  (juris_c75s_shell.glb, meta.json, report.json, juris_c75s_shell_flat.dxf,
                                       juris_c75s_shell_flat.png)"""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import shell_geo as G
import steel as Sx                      # helpers and the C-75 hardware (c75.py) as already wired for the C-75S
import manifold3d as m3
from shapely.geometry import Polygon, Point, box, LineString
from shapely.ops import unary_union, polylabel
from shapely import affinity

B, C, CG = Sx.B, Sx.C, G.CG
T = G.T; t = G.SHEET['t']; R = G.SHEET['R']; K = G.SHEET['K']
OUT = os.path.join(HERE, 'out_shell'); os.makedirs(OUT, exist_ok=True)

W = dict(spruce=0.42e-3, mahogany=0.56e-3)                 # g/mm3
CB_HALF = 45.0                                             # centre block half-width (8 mm walls beside the pickup openings)
Y_TAILBLOCK, Y_HEEL = 45.0, 300.0                          # tail block to here; heel block from here
LINING = 8.0                                               # lining width
MORT = (box(-28.6, 359.0, 29.5, 520.0), CG.MORTISE_Z, T + 5)   # heel notch: top and cheeks cut away above the mortise floor

# ---------------------------------------------------------------- faces, holes
F = G.faces()
P_IN = G.offset_vertices(G.P, np.full(G.N, t))
F_IN = G.faces(P_IN, G.WT, G.WB, z0=t, z1=T - t)
TF = Polygon(F['TF'][0][:, :2]); BF = Polygon(F['BF'][0][:, :2])

PANES, PORT = Sx.port_panes(af=50.0, web=3.2, c=(-88.0, 150.0))
TOP_HOLES = ([Sx.rrect_poly(74.0, 41.0, 3.0, c) for c in (CG.PU_NECK, CG.PU_BRIDGE)] +
             [Sx.circle(p, 9.6) for p, _ in C.KNOBS] + [Sx.circle(C.TOGGLE, 12.3), Sx.circle(C.TONE_SW, 12.3)] + PANES)

_allow = BF.buffer(-14).difference(box(-CB_HALF - 4, -9, CB_HALF + 4, 999)).difference(box(-999, -9, 999, Y_TAILBLOCK + 4))
COVER_T = Polygon(CG.COVER).intersection(_allow).buffer(-3, join_style=1).buffer(3, join_style=1)
_bass = _allow.intersection(box(-999, 330, 0, 999)); _bc = polylabel(_bass, 0.5)
COVER_B = Sx.octagon(2 * (_bass.exterior.distance(_bc) - 1.5) * math.cos(math.pi / 8), (_bc.x, _bc.y))
COVERS = [COVER_T, COVER_B]
COVER_IN = 10.0
def _screws(cv, n): r = cv.buffer(-COVER_IN / 2).exterior; return [np.array(r.interpolate(k / n, normalized=True).coords[0]) for k in range(n)]
SCREWS = _screws(COVER_T, 6) + _screws(COVER_B, 4)
BACK_HOLES = [cv.buffer(-COVER_IN, join_style=1) for cv in COVERS] + [Sx.circle(p, 4.22) for p in SCREWS]   # CLS-M3 mounting holes

# jack: middle of the treble lower side band
JE = G.EDGE.index('tTail-tLower')
_a, _b = G.P[JE], G.P[(JE + 1) % G.N]; _d = (_b - _a) / np.linalg.norm(_b - _a)
_u = (CG.JACK - _a) @ _d
JACK_C = np.r_[_a + _u * _d, (G.H_DROP + (T - G.H_DROP)) / 2]
JACK_N = np.r_[_d[1], -_d[0], 0.0]

PRISMS = [MORT] + [(h, T - 3, T + 5) for h in TOP_HOLES] + [(h, -5, 3) for h in BACK_HOLES]
HOLES3D = [('S%d' % JE, JACK_C, 9.6)]

# ---------------------------------------------------------------- 3D helpers
def polyhedron(Fd):
    verts = {}; V = []; tris = []
    def vid(p):
        k = G.key(p)
        if k not in verts: verts[k] = len(V); V.append(p)
        return verts[k]
    for k, (q, n) in Fd.items():
        e1 = q[1] - q[0]; e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
        q2 = np.c_[(q - q[0]) @ e1, (q - q[0]) @ e2]
        ids = [vid(p) for p in q]
        for tri in np.asarray(m3.triangulate([q2])):
            a, b, c = (ids[i] for i in tri)
            if np.cross(V[b] - V[a], V[c] - V[a]) @ n < 0: b, c = c, b
            tris.append((a, b, c))
    mesh = m3.Mesh(vert_properties=np.array(V, np.float32), tri_verts=np.array(tris, np.uint32))
    M = m3.Manifold(mesh); assert M.status() == m3.Error.NoError, M.status(); return M

def seg_bead(a, b, r=0.6):
    s = [m3.Manifold.cube([2 * r] * 3, True).translate(list(p)) for p in (a, b)]
    return m3.Manifold.batch_hull(s)

def quad_strip(p0, p1, inward, w):
    return Polygon([p0, p1, p1 + w * inward, p0 + w * inward])

# ---------------------------------------------------------------- build
def build():
    outer, inner = polyhedron(F), polyhedron(F_IN)
    shell = outer - inner
    cut = [Sx.pr(MORT[0], MORT[1], MORT[2])]
    cut += [Sx.pr(h, T - t - 1, T + 1) for h in TOP_HOLES] + [Sx.pr(h, -1, t + 1) for h in BACK_HOLES]
    jack = m3.Manifold.cylinder(6.0, 4.8, 4.8, 32, True)
    jack_dir = JACK_N
    def along(m, c, n, off=0.0):
        z = np.array([0, 0, 1.0]); ax = np.cross(z, n); ang = math.degrees(math.acos(np.clip(z @ n, -1, 1)))
        if np.linalg.norm(ax) > 1e-9:
            ax /= np.linalg.norm(ax); m = m.transform(_rot(ax, math.radians(ang)))
        return m.translate(list(c + off * n))
    cut.append(along(jack, JACK_C, jack_dir))
    shell = shell - B.union(cut)

    # wood
    I = inner
    blk = lambda x0, x1, y0, y1: I ^ Sx.pr(box(x0, y0, x1, y1), t - 1, T)
    route = lambda c: Sx.pr(Sx.rrect_poly(74.0, 41.0, 3.0, c), T - CG.ROUTE_D, T + 1)
    tail = blk(-80, 80, -5, Y_TAILBLOCK)
    centre = blk(-CB_HALF, CB_HALF, Y_TAILBLOCK, Y_HEEL) - route(CG.PU_BRIDGE)
    heel = blk(-CB_HALF, CB_HALF, Y_HEEL, 470) - route(CG.PU_NECK) - Sx.pr(Polygon(CG.MORTISE), CG.MORTISE_Z, T + 1)
    # linings behind the seams
    par = G.default_tree(F)
    lin = []
    for i in range(G.N):
        j = (i + 1) % G.N; inw = G._inward(i, P_IN)
        Si, BTi, BBi = 'S%d' % i, 'BT%d' % i, 'BB%d' % i
        if BBi in F and par[Si] != BBi and par[BBi] != Si:                      # side / back bevel seam at the outline
            lin.append(Sx.pr(quad_strip(P_IN[i], P_IN[j], inw, LINING), t, G.H_DROP + 9))
        if BBi not in F and Si != 'S%d' % G.TAIL_EDGE and par[Si] != 'BF':     # side / back flat seam (no back bevel)
            lin.append(Sx.pr(quad_strip(P_IN[i], P_IN[j], inw, LINING), t, t + 10))
        if BBi in F and par[BBi] not in ('BF',):                                 # back bevel hangs off the side: seam at the back flat crease
            IB = G.offset_vertices(G.P, G.WB)
            lin.append(Sx.pr(quad_strip(IB[i], IB[j], G._inward(i, G.P), LINING), t, t + 7))
        if BTi in F and par[BTi] != 'TF':                                        # top bevel off the back tray: seam at the top crease
            IT = G.offset_vertices(G.P, G.WT)
            lin.append(Sx.pr(quad_strip(IT[i], IT[j], G._inward(i, G.P), LINING), T - t - 7, T - t))
    linings = (I ^ B.union(lin)) - Sx.pr(MORT[0], MORT[1], MORT[2]) - B.union([Sx.pr(cv.buffer(-COVER_IN + 0.5), -1, T) for cv in COVERS])
    # brazed seams
    beads = []
    for a, b in seams(F, par):
        mid = (a + b) / 2
        if MORT[0].contains(Point(mid[0], mid[1])) and mid[2] > MORT[1]: continue
        beads.append(seg_bead(a, b))
    bronze = B.union(beads) - inner - B.union(cut)
    covers = B.union([Sx.pr(cv.difference(unary_union([Sx.circle(p, 3.4) for p in SCREWS])), -t, 0.0) for cv in COVERS])
    heads = B.union([m3.Manifold.revolve(m3.CrossSection([[(0, 0), (2.75, 0), (2.75, 0.6), (2.0, 1.5), (0, 1.65)]]), 24)
                     .rotate([180, 0, 0]).translate([p[0], p[1], -t]) for p in SCREWS])
    # nut-mounted jack: barrel inside, hex nut and washer outside
    nut = along(m3.Manifold.cylinder(2.4, 7.33, 7.33, 6), JACK_C, jack_dir, 0.0)
    barrel = along(m3.Manifold.cylinder(14.0, 4.7, 4.7, 32) - m3.Manifold.cylinder(16, 3.2, 3.2, 32).translate([0, 0, -1]), JACK_C, jack_dir, -10.0)
    return dict(shell=shell, bronze=bronze, tail_block=tail, centre_block=centre, heel_block=heel, linings=linings,
                covers=covers, cover_screws=heads, jack_nut=nut, jack_barrel=barrel)

def _rot(ax, a):
    x, y, z = ax; c, s = math.cos(a), math.sin(a); C1 = 1 - c
    Rm = np.array([[c + x * x * C1, x * y * C1 - z * s, x * z * C1 + y * s],
                   [y * x * C1 + z * s, c + y * y * C1, y * z * C1 - x * s],
                   [z * x * C1 - y * s, z * y * C1 + x * s, c + z * z * C1]])
    return np.c_[Rm, np.zeros(3)].tolist()

def seams(Fd, par):
    """3D segments where two faces meet without a bend between them"""
    owner = {}
    for k, (q, n) in Fd.items():
        for e in G.edges_of(q): owner.setdefault(frozenset(e), []).append(k)
    out = []
    for e, ks in owner.items():
        if len(ks) != 2: continue
        a, b = ks
        if par.get(a) == b or par.get(b) == a: continue
        p, q = (np.array(v) for v in e); out.append((p, q))
    return out

# ---------------------------------------------------------------- flat pattern
def flat_pattern():
    par = G.default_tree(F)
    flat, bends, maps = G.unfold(F, par)
    cut = G.cut_flat(F, flat, maps, PRISMS, HOLES3D)
    piece = unary_union([g.buffer(1e-3) for g in cut.values()]).buffer(-1e-3)
    # corner reliefs where a bend line ends on a seam
    seam_pts = {G.key(p) for s in seams(F, par) for p in s}
    rel = []; lines = []
    for k, p, a2, b2, theta in bends:
        A, Bv = G.shared_edge(F[p][0], F[k][0])
        mA, mB = G.to_flat(maps[p], A)[0], G.to_flat(maps[p], Bv)[0]
        E1 = (mB - mA) / np.linalg.norm(mB - mA); E2 = np.array([-E1[1], E1[0]])
        if (G.to_flat(maps[p], F[p][0].mean(0))[0] - mA) @ E2 > 0: E2 = -E2
        ossb = (R + t) * math.tan(theta / 2); ba = theta * (R + K * t)
        off = -ossb + ba / 2                                   # bend centreline from the parent's mould line
        cA, cB = mA + off * E2, mB + off * E2
        if MORT[0].contains(Point(*((A + Bv) / 2)[:2])) and (A + Bv)[2] / 2 > MORT[1]: continue
        lines.append((cA, cB, math.degrees(theta), k))
        for P3, P2 in ((A, cA), (Bv, cB)):
            if G.key(P3) in seam_pts: rel.append(Point(*P2).buffer(1.25, resolution=16))
    if rel: piece = piece.difference(unary_union(rel))
    if piece.geom_type != 'Polygon': piece = max(piece.geoms, key=lambda g: g.area)
    # clip bend lines to the material
    lines = [(a, b, d, k) for a, b, d, k in lines]
    covers = [affinity.translate(affinity.scale(cv.difference(unary_union([Sx.circle(p, 3.4) for p in SCREWS])), 1, -1, origin=(0, 0)), 0, 0) for cv in COVERS]
    return piece, lines, covers, flat

def place_covers(piece, covers):
    x1 = piece.bounds[2]; y = piece.bounds[1] + 40; out = []
    for cv in covers:
        cx0, cy0, cx1, cy1 = cv.bounds
        out.append(affinity.translate(cv, x1 + 20 - cx0, y - cy0)); y += cy1 - cy0 + 15
    return out

def write_dxf(piece, lines, covers, path):
    import ezdxf
    doc = ezdxf.new('R2010', setup=True); doc.units = ezdxf.units.MM; msp = doc.modelspace()
    doc.layers.add('CUT', color=7); doc.layers.add('BEND', color=1, linetype='DASHED'); doc.layers.add('NOTES', color=3)
    for g in [piece] + covers:
        for ring in [g.exterior] + list(g.interiors):
            msp.add_lwpolyline(list(ring.coords), close=True, dxfattribs={'layer': 'CUT'})
    for i, (a, b, d, k) in enumerate(lines):
        seg = LineString([a, b]).intersection(piece)
        for sgm in getattr(seg, 'geoms', [seg]):
            if sgm.is_empty or sgm.geom_type != 'LineString': continue
            msp.add_line(sgm.coords[0], sgm.coords[-1], dxfattribs={'layer': 'BEND'})
        m = (a + b) / 2
        msp.add_text('B%02d %.1f' % (i + 1, d), height=2.5, dxfattribs={'layer': 'NOTES', 'insert': (m[0], m[1])})
    doc.saveas(path)

def draw_png(piece, lines, covers, path, title, labels=()):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(8.5, 13)); ink = '#1c2321'
    for g in [piece] + covers:
        for ring in [g.exterior] + list(g.interiors):
            Q = np.array(ring.coords); ax.plot(Q[:, 0], Q[:, 1], color=ink, lw=0.6)
    for i, (a, b, d, k) in enumerate(lines):
        seg = LineString([a, b]).intersection(piece)
        for sgm in getattr(seg, 'geoms', [seg]):
            if sgm.is_empty or sgm.geom_type != 'LineString': continue
            Q = np.array(sgm.coords); ax.plot(Q[:, 0], Q[:, 1], color='#9c3d1f', lw=0.5, ls=(0, (4, 2)))
        m = (a + b) / 2; ax.text(m[0], m[1], '%.0f°' % d, fontsize=4, color='#9c3d1f', ha='center', va='center', family='monospace')
    x0, y0, x1, y1 = piece.bounds
    for txt, (lx, ly) in labels: ax.text(lx, ly, txt, ha='center', va='center', fontsize=7, family='monospace')
    ax.text(x0, y0 - 25, title, fontsize=6.5, family='monospace')
    ax.set_aspect('equal'); ax.axis('off'); fig.savefig(path, dpi=160, bbox_inches='tight'); plt.close(fig)

# ---------------------------------------------------------------- main
def main():
    import trimesh
    parts = build()
    nk, posts = C.build_neck(); parts.update(nk)
    for nm, c in (('neck_pickup', CG.PU_NECK), ('bridge_pickup', CG.PU_BRIDGE)):
        ring, cover, poles = C.build_pickup(c)
        parts[nm + '_ring'] = ring; parts[nm] = cover; parts[nm + '_poles'] = poles
    br, wh, cp = C.build_bridge(); parts['bridge'] = br; parts['thumbwheels'] = wh; parts['compton'] = cp
    parts['switches'] = C.build_controls()[1]
    parts['strings'] = C.build_strings(np.array([0.0, 105.0, 63.0]), posts)
    FD = os.path.join(G.ROOT, 'juris-c75', 'files')
    extra = {'tailpiece': Sx.place_stl(os.path.join(FD, 'tailpiece', 'pierced', 'juris_c75_tailpiece_pierced.stl')),
             'knobs': trimesh.util.concatenate([Sx.place_stl(os.path.join(FD, 'knobs', 'juris_knob.stl'), (p[0], p[1], T)) for p, _ in C.KNOBS])}

    MAT = dict(shell='steel_black', bronze='bronze', tail_block='mahogany', centre_block='spruce', heel_block='mahogany', linings='spruce',
               covers='steel_black', cover_screws='black_plastic', jack_nut='chrome', jack_barrel='chrome', faceplate='maple',
               neck='mahogany', fingerboard='ebony_brown', frets='nickel', nut='bone', tuners='nickel', badge='nickel', badge_fill='black_plastic',
               asset_tag='nickel', truss_engrave='black_plastic', truss_cover='rosewood', truss_screws='nickel',
               neck_pickup_ring='black_plastic', neck_pickup='chrome', neck_pickup_poles='chrome', bridge_pickup_ring='black_plastic',
               bridge_pickup='chrome', bridge_pickup_poles='chrome', bridge='rosewood', thumbwheels='brass', compton='brass',
               tailpiece='stainless', knobs='amber', switches='chrome', strings='steel')
    NECK = ('neck', 'faceplate', 'fingerboard', 'frets', 'nut', 'badge', 'badge_fill', 'asset_tag', 'truss_engrave', 'truss_cover', 'truss_screws')
    INSIDE = ('tail_block', 'centre_block', 'heel_block', 'linings')
    group = lambda k: ('Body' if k in ('shell', 'bronze', 'covers', 'cover_screws', 'jack_nut', 'jack_barrel') else 'Inside' if k in INSIDE else
                       'Neck' if k in NECK else 'Pickups' if 'pickup' in k else 'Strings' if k == 'strings' else 'Hardware')
    EXPLODE = dict(Body=(0, 0, 0), Inside=(0, 0, -70), Neck=(0, 60, 40), Pickups=(0, 0, 50), Hardware=(0, 0, 80), Strings=(0, 0, 110))
    COL = dict(steel_black=(40, 40, 42), bronze=(196, 150, 80), spruce=(228, 205, 160), mahogany=(140, 70, 40), maple=(230, 205, 160),
               ebony_brown=(45, 35, 30), nickel=(200, 200, 195), bone=(235, 228, 210), black_plastic=(20, 20, 20), rosewood=(80, 40, 30),
               chrome=(215, 215, 220), brass=(200, 160, 80), stainless=(185, 188, 190), amber=(190, 110, 30), steel=(170, 170, 170))
    scene = trimesh.Scene(); ok = {}
    meshes = {k: B.to_trimesh(m) for k, m in parts.items()}; meshes.update(extra)
    for k, tm in meshes.items():
        ok[k] = bool(tm.is_watertight); tm.visual.face_colors = list(COL[MAT[k]]) + [255]
        scene.add_geometry(tm, node_name=k, geom_name=k, metadata=dict(material=MAT[k], group=group(k), explode=EXPLODE[group(k)]))
    scene.export(os.path.join(OUT, 'juris_c75s_shell.glb'))
    json.dump(dict(meta={k: dict(material=MAT[k], group=group(k), explode=list(EXPLODE[group(k)])) for k in meshes}),
              open(os.path.join(OUT, 'meta.json'), 'w'))

    piece, lines, covers, flat = flat_pattern()
    covers = place_covers(piece, covers)
    x0, y0, x1, y1 = unary_union([piece] + covers).bounds
    title = 'JURIS C-75S  SHELL, FLAT  |  %s  |  %.0f x %.0f mm  |  %d bends, all the same way (outer face up)  |  R %.2f  K %.2f' % (
        G.SHEET['name'], x1 - x0, y1 - y0, len(lines), R, K)
    write_dxf(piece, lines, covers, os.path.join(OUT, 'juris_c75s_shell_flat.dxf'))
    lab = [('TOP', Polygon(flat['TF']).representative_point().coords[0]), ('BACK (outer face up)', Polygon(flat['BF']).centroid.coords[0])]
    lab[0] = ('TOP (outer face up)', (Polygon(flat['TF']).centroid.x, Polygon(flat['TF']).centroid.y + 60))
    draw_png(piece, lines, covers, os.path.join(OUT, 'juris_c75s_shell_flat.png'), title, lab)

    g_steel = (piece.area + sum(c.area for c in covers)) * t * G.SHEET['rho']
    g_wood = (parts['tail_block'].volume() + parts['heel_block'].volume()) * W['mahogany'] + \
             (parts['centre_block'].volume() + parts['linings'].volume()) * W['spruce']
    g_bronze = parts['bronze'].volume() * 8.5e-3 * 0.35       # the bead as modelled is fatter than a dressed braze line
    g_neck = parts['neck'].volume() * 560e-6 + parts['fingerboard'].volume() * 1150e-6
    g_hw = 6 * 33 + 300 + 95 + 150 + 165 - 95 + 20
    total = g_steel + g_wood + g_bronze + g_neck + g_hw
    seam_len = sum(np.linalg.norm(b - a) for a, b in seams(F, G.default_tree(F)))
    rep = dict(units='mm', model='C-75S (all-steel shell)',
               sheet=dict(stock=G.SHEET['name'], t=round(t, 3), inside_bend_R=round(R, 3), K=K, bends=len(lines),
                          bend_angles_deg=sorted(round(d, 1) for *_, d, _ in lines), flat_extent=[round(x1 - x0, 1), round(y1 - y0, 1)],
                          flat_extent_in=[round((x1 - x0) / 25.4, 1), round((y1 - y0) / 25.4, 1)], seam_length_mm=round(seam_len)),
               bevels=dict(top={e: w for e, w in zip(G.EDGE, G.WT) if w}, back={e: w for e, w in zip(G.EDGE, G.WB) if w}, drop=G.H_DROP),
               mass_g=dict(steel=round(g_steel), wood=round(g_wood), bronze=round(g_bronze), neck_and_board=round(g_neck), hardware=round(g_hw), total=round(total)),
               total_mass_lb=round(total / 453.6, 2), c75_total_mass_lb=6.55,
               covers=dict(treble_area_cm2=round(COVER_T.area / 100, 1), bass_octagon_af=round(2 * (COVER_B.exterior.distance(COVER_B.centroid)), 1)),
               conflicts=G.conflicts(G.cut_flat(F, *G.unfold(F, G.default_tree(F))[::2], PRISMS, HOLES3D), G.default_tree(F)),
               watertight=ok)
    json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)
    print(json.dumps({k: rep[k] for k in ('sheet', 'mass_g', 'total_mass_lb', 'covers', 'conflicts')}, indent=1))
    print('not watertight:', [k for k, v in ok.items() if not v])

if __name__ == '__main__':
    main()

"""Juris C-75S (all-steel shell) — facet geometry and flat pattern.

The shell is the C-75's design polygon (outline.sharp_outline: 16 straight edges, no fillets), so every face is a
plane and every bend is a straight brake line:
  top flat -> top bevel trapezoids -> side bands, all hanging off the top flat (two bends per bevelled edge);
  the 56 mm tail flat folds straight down and back into the back flat (the U);
  back flat -> back bevel trapezoids, which meet the side bands at the back crease (the seam line).
Bevel widths per edge are read off Chuck's C-75 (W_TOP / W_BACK); the drop is the C-75's 5/8".
The tail corners and the neck end have no bevel.

Coordinates as the C-75: mm, x+ treble, y+ toward the neck, y = 0 at the tail, z = 0 back, z = T top.
Faces are outer-mould-line planes. Flat pattern: outer face up, bend deduction applied at every bend."""
import math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(os.path.dirname(HERE))
for p in (os.path.join(ROOT, 'juris-c75', 'files'), os.path.join(ROOT, 'juris-c75a', 'files')):
    if p not in sys.path: sys.path.insert(0, p)
from shapely.geometry import Polygon, LineString, Point, box
from shapely.ops import unary_union
import outline as O
import chuck_geo as CG

IN = 25.4
T = CG.T
SHEET = dict(t=0.036 * IN, R=0.036 * IN, K=0.44, rho=7.85e-3, name='.036 in (20 ga) 1008 cold-rolled steel')
H_DROP = 15.875                                     # bevel drop, top and back (5/8"), as the C-75

NAMES, P = O.sharp_outline()
P = np.array(P, float)
P[NAMES.index('neckT'), 1] = P[NAMES.index('neckB'), 1] = CG.Y_END     # body end where Chuck's is
N = len(P)
EDGE = ['%s-%s' % (NAMES[i], NAMES[(i + 1) % N]) for i in range(N)]
# bevel width per edge (mm): Chuck's W_TOP / W_BACK at mid-edge; 0 = no bevel (tail corners, tail flat, neck end)
_WT = {'tTail-tLower': 17.3, 'tLower-tWaist': 20.4, 'tWaist-tUpper': 13.9, 'tUpper-tHorn': 16.8, 'tHorn-tCut': 19.7,
       'bCut-bHorn': 18.1, 'bHorn-bUpper': 18.6, 'bUpper-bWaist': 19.4, 'bWaist-bLower': 18.9, 'bLower-bTail': 37.1}
_WB = dict(_WT, **{'tHorn-tCut': 17.1, 'bCut-bHorn': 14.5})
WT = np.array([_WT.get(e, 0.0) for e in EDGE]); WB = np.array([_WB.get(e, 0.0) for e in EDGE])
TAIL_EDGE = EDGE.index('tailL-tailR')


def _inward(i, P):
    d = P[(i + 1) % len(P)] - P[i]; d = d / np.linalg.norm(d); return np.array([-d[1], d[0]])

def _isect(p, d, q, e):
    A = np.array([d, -e]).T; s = np.linalg.solve(A, q - p); return p + s[0] * d

def offset_vertices(P, W):
    """vertex k = intersection of edge k-1 and edge k, each moved inward by its own width"""
    n = len(P); out = []
    for k in range(n):
        i0, i1 = (k - 1) % n, k
        d0 = P[k] - P[i0]; d1 = P[(k + 1) % n] - P[k]
        out.append(_isect(P[i0] + W[i0] * _inward(i0, P), d0, P[k] + W[i1] * _inward(i1, P), d1))
    return np.array(out)

def faces(P=P, WT=WT, WB=WB, z0=0.0, z1=T, ht=H_DROP, hb=H_DROP):
    """planar faces of the body: dict name -> (list of 3D points, outward hint)"""
    n = len(P); IT = offset_vertices(P, WT); IB = offset_vertices(P, WB)
    F = {}
    F['TF'] = ([np.r_[p, z1] for p in IT], np.array([0, 0, 1.0]))
    F['BF'] = ([np.r_[p, z0] for p in IB], np.array([0, 0, -1.0]))
    for i in range(n):
        j = (i + 1) % n; nout = -_inward(i, P)
        if WT[i] > 0:
            F['BT%d' % i] = ([np.r_[IT[i], z1], np.r_[IT[j], z1], np.r_[P[j], z1 - ht], np.r_[P[i], z1 - ht]], np.r_[nout, 1.0])
        if WB[i] > 0:
            F['BB%d' % i] = ([np.r_[IB[i], z0], np.r_[IB[j], z0], np.r_[P[j], z0 + hb], np.r_[P[i], z0 + hb]], np.r_[nout, -1.0])
        top = ([np.r_[P[i], z1 - ht], np.r_[P[j], z1 - ht]] if WT[i] > 0 else
               ([np.r_[P[i], z1 - ht], np.r_[IT[i], z1]] if WT[i - 1] > 0 else [np.r_[P[i], z1]]) +
               ([np.r_[IT[j], z1], np.r_[P[j], z1 - ht]] if WT[j] > 0 else [np.r_[P[j], z1]]))
        bot = ([np.r_[P[i], z0 + hb], np.r_[P[j], z0 + hb]] if WB[i] > 0 else
               ([np.r_[P[i], z0 + hb], np.r_[IB[i], z0]] if WB[i - 1] > 0 else [np.r_[P[i], z0]]) +
               ([np.r_[IB[j], z0], np.r_[P[j], z0 + hb]] if WB[j] > 0 else [np.r_[P[j], z0]]))
        F['S%d' % i] = (top + bot[::-1], np.r_[nout, 0.0])
    # drop repeated points, orient each face so its normal points out
    out = {}
    for k, (pts, hint) in F.items():
        q = []
        for p in pts:
            if not q or np.linalg.norm(p - q[-1]) > 1e-6: q.append(p)
        if np.linalg.norm(q[0] - q[-1]) < 1e-6: q.pop()
        q = np.array(q)
        nrm = newell(q)
        if nrm @ hint < 0: q = q[::-1]; nrm = -nrm
        out[k] = (q, nrm / np.linalg.norm(nrm))
    return out

def newell(q):
    n = np.zeros(3)
    for a, b in zip(q, np.roll(q, -1, 0)):
        n += np.array([(a[1] - b[1]) * (a[2] + b[2]), (a[2] - b[2]) * (a[0] + b[0]), (a[0] - b[0]) * (a[1] + b[1])])
    return n

def key(p): return tuple(np.round(p, 5))

def edges_of(q): return [(key(a), key(b)) for a, b in zip(q, np.roll(q, -1, 0))]

def shared_edge(fa, fb):
    ea = {frozenset(e) for e in edges_of(fa)}
    for e in edges_of(fb):
        if frozenset(e) in ea: return np.array(e[0]), np.array(e[1])
    return None

# ------------------------------------------------------------------ unfold
def bend_deduction(theta, t=SHEET['t'], R=SHEET['R'], K=SHEET['K']):
    return 2 * (R + t) * math.tan(theta / 2) - theta * (R + K * t)

def default_tree(F):
    """parent of each face: bevels off the flats, sides off the top bevel (or the top flat where there is no
    bevel), the back flat off the tail strap"""
    par = {'TF': None}
    for k in F:
        if k.startswith('BT'): par[k] = 'TF'
        if k.startswith('BB'): par[k] = 'BF'
        if k.startswith('S'):
            i = int(k[1:]); par[k] = ('BT%d' % i) if ('BT%d' % i) in F else 'TF'
    par['BF'] = 'S%d' % TAIL_EDGE
    # neck end: the sides there hang off the back flat (above the mortise floor they are cut away for the heel)
    for e in ('tCut-neckT', 'neckT-neckB', 'neckB-bCut'): par['S%d' % EDGE.index(e)] = 'BF'
    # tCut and bCut are inside corners too: the heel cheeks take the back flat's edge there, so the cutaway and
    # horn sides carry their own back bevels
    for e in ('tHorn-tCut', 'bCut-bHorn'): i = EDGE.index(e); par['BB%d' % i] = 'S%d' % i
    # waists are inside corners: two flaps can't fold out of one corner, so the short upper-waist edge comes off
    # the back tray instead (back bevel -> side -> top bevel); its top crease is a seam
    for e, lng in (('tWaist-tUpper', 'tLower-tWaist'), ('bUpper-bWaist', 'bWaist-bLower')):
        i = EDGE.index(e); par['BB%d' % i] = 'BF'; par['S%d' % i] = 'BB%d' % i; par['BT%d' % i] = 'S%d' % i
        j = EDGE.index(lng); par['BB%d' % j] = 'S%d' % j      # and the long lower-waist edge carries its back bevel
    return par

def unfold(F, par):
    """2D outer-face-up image of every face; returns {face: Nx2}, bends [(face, parent, a2, b2, theta)]"""
    flat = {}; bends = []; maps = {}
    order = []; seen = set()
    def visit(k):
        if k in seen: return
        if par[k] is not None: visit(par[k])
        seen.add(k); order.append(k)
    for k in F: visit(k)
    for k in order:
        q, n = F[k]
        if par[k] is None:
            if abs(n[2]) > 0.99:                                    # a flat: plan view (mirror the back flat)
                A = np.zeros(3); e1 = np.array([1.0, 0, 0]); e2 = np.array([0, 1.0 if n[2] > 0 else -1.0, 0])
            else:                                                   # a loose side: its own (u, z)
                A = q[0]; e1 = q[1] - q[0]; e1 /= np.linalg.norm(e1); e2 = np.cross(n, e1)
            maps[k] = (A, np.zeros(2), e1, e2, np.array([1.0, 0]), np.array([0, 1.0]), 0.0)
            flat[k] = to_flat(maps[k], q)
            continue
        p = par[k]; A, Bv = shared_edge(F[p][0], q)
        ia = [i for i, v in enumerate(F[p][0]) if key(v) == key(A)][0]; ib = [i for i, v in enumerate(F[p][0]) if key(v) == key(Bv)][0]
        a2, b2 = flat[p][ia], flat[p][ib]
        e1 = (Bv - A) / np.linalg.norm(Bv - A); e2 = np.cross(n, e1)
        if (q.mean(0) - A) @ e2 < 0: e2 = -e2
        E1 = (b2 - a2) / np.linalg.norm(b2 - a2); E2 = np.array([-E1[1], E1[0]])
        if (flat[p].mean(0) - a2) @ E2 > 0: E2 = -E2
        theta = math.acos(np.clip(F[p][1] @ n, -1, 1))
        bd = bend_deduction(theta)
        maps[k] = (A, a2, e1, e2, E1, E2, bd)
        flat[k] = to_flat(maps[k], q)
        bends.append((k, p, a2, b2, theta))
        # orientation check: the map must be a rotation (outer face stays up)
        if np.cross(e1, e2) @ n * (E1[0] * E2[1] - E1[1] * E2[0]) < 0: raise ValueError('reflected unfold at ' + k)
    return flat, bends, maps

def to_flat(m, pts):
    A, a2, e1, e2, E1, E2, bd = m; pts = np.atleast_2d(pts)
    return a2 + np.outer((pts - A) @ e1, E1) + np.outer((pts - A) @ e2 - bd, E2)

# ------------------------------------------------------------------ cutters
def face_cut(q, n, prisms):
    """3D polygons (lists of points) where vertical prisms [(footprint Polygon, z0, z1)] cross this planar face"""
    out = []
    if abs(n[2]) > 1e-6:                                            # not vertical: work in plan, lift onto the plane
        fp = Polygon(q[:, :2]).buffer(0); c = q.mean(0)
        zf = lambda x, y: c[2] - (n[0] * (x - c[0]) + n[1] * (y - c[1])) / n[2]
        for foot, z0, z1 in prisms:
            g = fp.intersection(foot)
            for h in getattr(g, 'geoms', [g]):
                if h.is_empty or h.area < 1e-3 or h.geom_type != 'Polygon': continue
                zc = zf(*h.centroid.coords[0])
                if z0 - 1e-6 <= zc <= z1 + 1e-6:
                    out.append(np.array([[x, y, zf(x, y)] for x, y in h.exterior.coords[:-1]]))
    else:                                                           # vertical: (u, z) along the face
        e1 = np.r_[n[1], -n[0], 0.0]; e1 /= np.linalg.norm(e1); A = q[0]
        fu = Polygon(np.c_[(q - A) @ e1, q[:, 2]]).buffer(0)
        line = LineString([A[:2] - 2000 * e1[:2], A[:2] + 2000 * e1[:2]])
        for foot, z0, z1 in prisms:
            seg = line.intersection(foot)
            for sgm in getattr(seg, 'geoms', [seg]):
                if sgm.is_empty or sgm.geom_type != 'LineString': continue
                us = [(np.r_[c, 0] - A) @ e1 for c in sgm.coords]
                g = fu.intersection(box(min(us), z0, max(us), z1))
                for h in getattr(g, 'geoms', [g]):
                    if h.is_empty or h.area < 1e-3 or h.geom_type != 'Polygon': continue
                    out.append(np.array([A + u * e1 + np.array([0, 0, z - A[2]]) for u, z in h.exterior.coords[:-1]]))
    return out

def cut_flat(F, flat, maps, prisms, holes3d=()):
    """flat polygons per face with the prism cutters removed; holes3d: [(face, centre 3D, diameter)]"""
    res = {}
    for k, (q, n) in F.items():
        g = Polygon(flat[k]).buffer(0)
        cuts = [Polygon(to_flat(maps[k], c)).buffer(0) for c in face_cut(q, n, prisms)]
        cuts += [Point(*to_flat(maps[k], c)[0]).buffer(d / 2, resolution=24) for f, c, d in holes3d if f == k]
        if cuts: g = g.difference(unary_union(cuts).buffer(1e-4))
        res[k] = g
    return res

def conflicts(flat, par, tol=5.0):
    ks = list(flat); bad = []
    polys = {k: (v if hasattr(v, 'area') else Polygon(v).buffer(0)) for k, v in flat.items()}
    for a in range(len(ks)):
        for b in range(a + 1, len(ks)):
            ka, kb = ks[a], ks[b]
            if par.get(ka) == kb or par.get(kb) == ka: continue
            ar = polys[ka].intersection(polys[kb]).area
            if ar > tol: bad.append((ka, kb, round(ar, 1)))
    return bad

if __name__ == '__main__':
    F = faces()
    print('faces', len(F), {k: len(v[0]) for k, v in F.items()})
    print('top flat valid', Polygon(F['TF'][0][:, :2]).is_valid, 'back flat valid', Polygon(F['BF'][0][:, :2]).is_valid)
    par = default_tree(F)
    flat, bends, maps = unfold(F, par)
    MORT = (box(-28.0, 359.0, 29.5, 520.0), CG.MORTISE_Z, T + 5)
    cut = cut_flat(F, flat, maps, [MORT])
    print('conflicts', conflicts(cut, par))
    u = unary_union([Polygon(v).buffer(0) for v in flat.values()]); print('extent', np.round(np.ptp(np.array(u.bounds).reshape(2, 2), 0), 1), 'area', round(u.area))

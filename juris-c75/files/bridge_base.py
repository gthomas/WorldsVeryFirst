"""Juris C-75 bridge base: flat-bottom floating base for the Compton (or any thumbwheel top), CNC machined from 6061 aluminum
(Richlite also works: set MATERIAL below).

Starting point is the Gretsch flat-bottom base the C-75 carries (008-0636-200, as drawn in c75.build_bridge):
same footprint, same ramped end profile, standard 74 mm (2-29/32") stud spacing on M4 x 0.7 posts.

What changes: the two long sides carry the body's bevel. Chuck's body bevels fall 5/8" over about 21 mm
(37 deg to the top) and take 5/16 of the body's 2" thickness, leaving a square band below. The base gets the
same facet angle and the same share of its height, so the facet is widest over the middle and dies out down the
end ramps, the way the body bevels die out into the square tail.

Run: python bridge_base.py  ->  bridge_base/  (STEP for the shop, STL, dimensioned DXF, preview PNG)
Units mm. Origin: centre of the base, Z0 on the bottom face (the face that sits on the guitar). X along the
base (bass -, treble +), Y toward the neck."""
import math, os, json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


import sys
MATERIAL = sys.argv[1] if len(sys.argv) > 1 else '6061'   # '6061', 'richlite' or 'pa6cf' (FDM print, heat-set inserts)
FDM = MATERIAL == 'pa6cf'
MAT = {'6061': dict(name='6061-T6 ALUMINUM', density=2.70e-3, finish='BEAD BLAST (OR TUMBLE) TO MATCH THE STAINLESS TAILPIECE; IF ANODIZED, MASK OR CHASE THE THREADS'),
       'richlite': dict(name='RICHLITE (BLACK DIAMOND)', density=1.35e-3, finish='AS MACHINED, BUFF'),
       'pa6cf': dict(name='PA6-CF (CARBON FIBER NYLON 6), FDM', density=1.20e-3, finish='AS PRINTED, MATTE; LIGHT SAND ON THE BEVELS')}[MATERIAL]
P = dict(
    L=152.4,          # overall length (as in the C-75 model; measure your Gretsch base and change if it differs)
    W=15.5,           # width across the strings' direction (Gretsch: 15.5)
    H=12.0,           # height of the flat top over the middle (Gretsch: 12 at the highest point)
    H_end=3.0,        # height at the ends
    top_half=30.0,    # flat top runs |x| <= 30, then straight ramps down to the ends
    stud_spacing=74.0,  # centre to centre, Gretsch "standard" (2-29/32")
    tap_drill=3.3,    # M4 x 0.7 tap drill (machined)
    insert_hole=5.6,  # M4 heat-set insert hole (FDM); check your insert's datasheet
    insert_len=6.0,   # M4 heat-set insert length (FDM)
    floor=2.0,        # material left under the blind stud holes
    hole_chamfer=0.5,
    bevel_share=15.875 / 50.8,             # body: 5/8" bevel drop on a 2" body
    bevel_angle=math.degrees(math.atan2(15.875, 21.0)),   # body facet, deg from the top plane (Chuck's model ~21 mm run)
    relief_half=24.0,  # bottom relief between the feet: |x| <= 24 ...
    relief_d=0.4,      # ... this deep, so the base bears under the studs
)
OUT = os.path.join(HERE, 'bridge_base', 'fdm' if FDM else ''); os.makedirs(OUT, exist_ok=True)
P['bevel_drop'] = P['H'] * P['bevel_share']
P['bevel_run'] = P['bevel_drop'] / math.tan(math.radians(P['bevel_angle']))

def top_z(x):
    """height of the top at x (before the bevels)"""
    a = abs(x)
    if a <= P['top_half']: return P['H']
    return P['H'] - (P['H'] - P['H_end']) * (a - P['top_half']) / (P['L'] / 2 - P['top_half'])

STUDS = [(-P['stud_spacing'] / 2, 0.0), (P['stud_spacing'] / 2, 0.0)]
HOLE_D = P['insert_hole'] if FDM else P['tap_drill']
HOLE_DEPTH = P['insert_len'] + 1.0 if FDM else top_z(P['stud_spacing'] / 2) - P['floor']   # FDM: 1 mm extra for plastic the insert pushes down

# ---------------- solid (OpenCascade)
from OCP.gp import gp_Pnt, gp_Vec, gp_Ax2, gp_Dir
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakePolygon, BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCone
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.BRepCheck import BRepCheck_Analyzer

def prism(pts3, vec):
    poly = BRepBuilderAPI_MakePolygon()
    for p in pts3: poly.Add(gp_Pnt(*map(float, p)))
    poly.Close()
    return BRepPrimAPI_MakePrism(BRepBuilderAPI_MakeFace(poly.Wire()).Face(), gp_Vec(*map(float, vec))).Shape()

def cut(a, b):
    op = BRepAlgoAPI_Cut(a, b); op.Build(); return op.Shape()

def build():
    L, W, H = P['L'], P['W'], P['H']
    # side elevation (XZ) extruded across the width
    prof = [(-L / 2, 0), (L / 2, 0), (L / 2, P['H_end']), (P['top_half'], H), (-P['top_half'], H), (-L / 2, P['H_end'])]
    s = prism([(x, -W / 2, z) for x, z in prof], (0, W, 0))
    # side bevels: a wedge along the full length on each side; plane passes through (y = W/2 - run, z = H)
    run, drop = P['bevel_run'], P['bevel_drop']
    t = math.tan(math.radians(P['bevel_angle']))
    for sy in (-1, 1):
        y0 = sy * (W / 2 - run); z0 = H
        y1 = sy * (W / 2 + 2.0); z1 = H - (W / 2 + 2.0 - (W / 2 - run)) * t   # past the side face
        wedge = [(-L / 2 - 1, y0, z0), (-L / 2 - 1, y1, z1), (-L / 2 - 1, y1, H + 5), (-L / 2 - 1, y0, H + 5)]
        s = cut(s, prism(wedge, (L + 2, 0, 0)))
    # bottom relief between the feet
    if P['relief_d'] > 0:
        rh = P['relief_half']
        s = cut(s, BRepPrimAPI_MakeBox(gp_Pnt(-rh, -W / 2 - 1, -1), 2 * rh, W + 2, 1 + P['relief_d']).Shape())
    # blind M4 tap holes from the top, with a small countersink
    for x, y in STUDS:
        zt = top_z(x); d = HOLE_DEPTH
        hole = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x, y, zt - d), gp_Dir(0, 0, 1)), HOLE_D / 2, d + 1).Shape()
        s = cut(s, hole)
        c = P['hole_chamfer']; r0 = HOLE_D / 2
        cone = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x, y, zt - c), gp_Dir(0, 0, 1)), r0, r0 + c + 1.0, c + 1.0).Shape()
        s = cut(s, cone)
    return s

def main():
    s = build()
    assert BRepCheck_Analyzer(s).IsValid()
    w = STEPControl_Writer(); w.Transfer(s, STEPControl_AsIs); w.Write(os.path.join(OUT, 'juris_c75_bridge_base.step'))
    BRepMesh_IncrementalMesh(s, 0.05, False, 0.2, True)
    StlAPI_Writer().Write(s, os.path.join(OUT, 'juris_c75_bridge_base.stl'))
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g); vol = g.Mass()
    rep = dict(units='mm', params={k: round(v, 3) if isinstance(v, float) else v for k, v in P.items()},
               stud_holes=dict(x=[x for x, _ in STUDS], tap='M4 heat-set insert' if FDM else 'M4 x 0.7', drill=HOLE_D, depth=round(HOLE_DEPTH, 2),
                               top_height_at_stud=round(top_z(STUDS[1][0]), 2)),
               top_flat_width_mid=round(P['W'] - 2 * P['bevel_run'], 2),
               volume_mm3=round(vol), material=MAT['name'], mass_g=round(vol * MAT['density'], 1))
    json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)
    drawing(); preview()
    print(json.dumps(rep, indent=1))

# ---------------- dimensioned shop drawing (DXF)
def drawing():
    import ezdxf
    from ezdxf.enums import TextEntityAlignment
    L, W, H = P['L'], P['W'], P['H']; run = P['bevel_run']; t = math.tan(math.radians(P['bevel_angle']))
    doc = ezdxf.new('R2010', setup=True); doc.units = ezdxf.units.MM; m = doc.modelspace()
    for n, c in (('OUTLINE', 7), ('HIDDEN', 8), ('CENTER', 1), ('DIM', 5), ('TEXT', 7)): doc.layers.add(n, color=c)
    doc.layers.get('HIDDEN').dxf.linetype = 'DASHED'; doc.layers.get('CENTER').dxf.linetype = 'CENTER'
    def pl(pts, layer='OUTLINE', close=True): m.add_lwpolyline(pts, close=close, dxfattribs={'layer': layer})
    def txt(s, p, h=2.5): m.add_text(s, height=h, dxfattribs={'layer': 'TEXT'}).set_placement(p, align=TextEntityAlignment.MIDDLE_LEFT)
    def dim(p1, p2, base, angle=0):
        m.add_linear_dim(base=base, p1=p1, p2=p2, angle=angle, dimstyle='EZDXF', override={'dimtxt': 2.2, 'dimasz': 1.8, 'dimexo': 0.8, 'dimexe': 1.0, 'dimdec': 2, 'dimgap': 0.6, 'dimlfac': 1.0}, dxfattribs={'layer': 'DIM'}).render()
    # front elevation (XZ) at origin
    prof = [(-L / 2, 0), (L / 2, 0), (L / 2, P['H_end']), (P['top_half'], H), (-P['top_half'], H), (-L / 2, P['H_end'])]
    pl(prof)
    # bevel/flat edge line seen in elevation: where the bevel meets the side face, z = H - drop over the middle, rising along the ramps
    zb = H - P['bevel_drop']; xr = P['top_half'] + (H - zb) / ((H - P['H_end']) / (L / 2 - P['top_half']))
    pl([(-xr, zb), (xr, zb)], close=False)
    for x, _ in STUDS:
        zt = top_z(x)
        pl([(x - HOLE_D / 2, zt), (x - HOLE_D / 2, zt - HOLE_DEPTH), (x + HOLE_D / 2, zt - HOLE_DEPTH), (x + HOLE_D / 2, zt)], 'HIDDEN', False)
        m.add_line((x, -3), (x, H + 6), dxfattribs={'layer': 'CENTER'})
    pl([(-P['relief_half'], 0), (-P['relief_half'], P['relief_d']), (P['relief_half'], P['relief_d']), (P['relief_half'], 0)], 'HIDDEN', False)
    dim((-L / 2, 0), (L / 2, 0), (0, -10)); dim(STUDS[0], STUDS[1], (0, H + 10))
    dim((-P['top_half'], H), (P['top_half'], H), (0, H + 18))
    dim((L / 2, 0), (L / 2, H), (L / 2 + 10, 0), 90); dim((L / 2, 0), (L / 2, P['H_end']), (L / 2 + 4, 0), 90)
    txt('FRONT ELEVATION', (-L / 2, -22), 3.5)
    # plan (XY) above
    oy = 60
    pl([(-L / 2, oy - W / 2), (L / 2, oy - W / 2), (L / 2, oy + W / 2), (-L / 2, oy + W / 2)])
    for sy in (-1, 1):   # bevel/top-flat edge lines in plan: over the middle at W/2 - run, widening to nothing down the ramps
        yi = W / 2 - run
        pts = [(-xr, oy + sy * W / 2), (-P['top_half'], oy + sy * yi), (P['top_half'], oy + sy * yi), (xr, oy + sy * W / 2)]
        pl(pts, close=False)
    for x, _ in STUDS: m.add_circle((x, oy), HOLE_D / 2, dxfattribs={'layer': 'OUTLINE'}); m.add_circle((x, oy), HOLE_D / 2 + P['hole_chamfer'], dxfattribs={'layer': 'OUTLINE'})
    dim((-L / 2, oy - W / 2), (-L / 2, oy + W / 2), (-L / 2 - 8, oy), 90)
    dim((0, oy - W / 2 + run), (0, oy + W / 2 - run), (6, oy), 90)
    txt('PLAN (TOP)', (-L / 2, oy + W / 2 + 8), 3.5)
    # end section at x = 0 (YZ), to the right
    ox = L / 2 + 45
    sec = [(ox - W / 2, 0), (ox + W / 2, 0), (ox + W / 2, H - P['bevel_drop']), (ox + W / 2 - run, H), (ox - W / 2 + run, H), (ox - W / 2, H - P['bevel_drop'])]
    pl(sec); dim((ox - W / 2, 0), (ox + W / 2, 0), (ox, -8)); dim((ox - W / 2 + run, H), (ox + W / 2 - run, H), (ox, H + 8))
    dim((ox + W / 2, 0), (ox + W / 2, H - P['bevel_drop']), (ox + W / 2 + 8, 0), 90)
    txt('SECTION AT CENTRE', (ox - W / 2, -22), 3.5)
    notes = [f'JURIS C-75 BRIDGE BASE  -  MATERIAL: {MAT["name"]}' + ('' if FDM else ', FROM 1/2 IN (12.7) PLATE, BOTTOM FLAT'),
             f'FINISH: {MAT["finish"]}',
             f'SIDE BEVELS {P["bevel_angle"]:.1f} DEG TO TOP, {P["bevel_drop"]:.2f} DEEP OVER THE FLAT; THEY RUN OUT DOWN THE END RAMPS',
             (f'2X M4 HEAT-SET INSERT HOLES, {HOLE_D} x {HOLE_DEPTH:.1f} DEEP FROM TOP, {P["hole_chamfer"]} x 45 LEAD-IN; PRINT BOTTOM DOWN, 100% INFILL' if FDM else f'2X M4 x 0.7 TAPPED BLIND, {HOLE_D} DRILL x {HOLE_DEPTH:.1f} DEEP FROM TOP, {P["hole_chamfer"]} x 45 CSK; {P["floor"]:.1f} MIN FLOOR - DO NOT BREAK THROUGH'),
             f'BOTTOM RELIEF {P["relief_d"]} DEEP x {2 * P["relief_half"]:.0f} LONG, CENTRED; BOTTOM OTHERWISE FLAT',
             'UNITS MM. ORIGIN: CENTRE, Z0 ON BOTTOM FACE. BREAK SHARP EDGES 0.2 MAX (KEEP FACETS CRISP)']
    for i, n in enumerate(notes): txt(n, (-L / 2, -36 - i * 5), 2.5)
    doc.saveas(os.path.join(OUT, 'juris_c75_bridge_base.dxf'))

# ---------------- preview render (small numpy z-buffer, no GL needed)
def _render(tm, el, az, size=(900, 420), zoom=1.0, center=(0, 0, 6)):
    V = tm.vertices - np.array(center); F = tm.faces
    a, e = math.radians(az), math.radians(el)
    Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, math.cos(e), -math.sin(e)], [0, math.sin(e), math.cos(e)]])
    C = (Rx @ Rz @ V.T).T                    # camera frame: x right, y = depth, z up
    w, h = size; s = zoom * 0.92 * w / (np.ptp(C[:, 0]) + 1e-9)
    px = C[:, 0] * s + w / 2; py = h / 2 - C[:, 2] * s; d = C[:, 1]
    N = (Rx @ Rz @ tm.face_normals.T).T
    light = np.array([-0.35, -0.75, 0.55]); light /= np.linalg.norm(light)
    img = np.ones((h, w)); zb = np.full((h, w), np.inf)
    for f, n in zip(F, N):
        if n[1] > 0.02: continue             # back-facing (normal away from camera, camera looks +y)
        x, y, z = px[f], py[f], d[f]
        x0, x1 = int(max(0, np.floor(x.min()))), int(min(w - 1, np.ceil(x.max())))
        y0, y1 = int(max(0, np.floor(y.min()))), int(min(h - 1, np.ceil(y.max())))
        if x1 < x0 or y1 < y0: continue
        gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + .5, np.arange(y0, y1 + 1) + .5)
        den = (y[1] - y[2]) * (x[0] - x[2]) + (x[2] - x[1]) * (y[0] - y[2])
        if abs(den) < 1e-12: continue
        l0 = ((y[1] - y[2]) * (gx - x[2]) + (x[2] - x[1]) * (gy - y[2])) / den
        l1 = ((y[2] - y[0]) * (gx - x[2]) + (x[0] - x[2]) * (gy - y[2])) / den
        l2 = 1 - l0 - l1; m = (l0 >= -1e-6) & (l1 >= -1e-6) & (l2 >= -1e-6)
        zz = l0 * z[0] + l1 * z[1] + l2 * z[2]
        sub = zb[y0:y1 + 1, x0:x1 + 1]; upd = m & (zz < sub)
        sub[upd] = zz[upd]
        shade = 0.10 + 0.12 + 0.70 * max(0.0, float(n @ light))
        img[y0:y1 + 1, x0:x1 + 1][upd] = min(shade, 1.0)
    return img

def preview():
    import trimesh, matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    tm = trimesh.load(os.path.join(OUT, 'juris_c75_bridge_base.stl'))
    views = [('three-quarter', 24, -28, 1.0, (0, 0, 6)), ('front', 2, 0, 1.0, (0, 0, 6)), ('stud end, close', 30, -40, 2.4, (40, 0, 6))]
    fig, axs = plt.subplots(3, 1, figsize=(9, 9), dpi=150)
    for ax, (t, el, az, z, c) in zip(axs, views):
        ax.imshow(_render(tm, el, az, zoom=z, center=c), cmap='gray', vmin=0, vmax=1); ax.set_axis_off(); ax.set_title(t, fontsize=9)
    fig.suptitle(f'Juris C-75 bridge base: {MAT["name"].lower()}, body-matched side bevels, M4 studs at 74 mm', fontsize=10)
    plt.tight_layout(); plt.savefig(os.path.join(OUT, 'juris_c75_bridge_base.png'), facecolor='white'); plt.close(fig)

if __name__ == '__main__':
    main()

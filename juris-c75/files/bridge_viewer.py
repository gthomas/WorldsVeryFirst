"""Builds the Juris bridge viewer page: ../../juris-bridges/ (index.html + one GLB per design).

Assemblies are put together from the generated part files (run bridge_base.py, bridge_top.py, offset_bridge.py and
offset_plate.py first). Each GLB has named nodes the page uses for materials, the exploded view and the G-insert flip.
CAD frame: X across the strings, +Y toward the neck, Z up from the guitar top. GLB frame (three.js): Y up, neck toward -Z.

Run: python bridge_viewer.py"""
import os, json, math
import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
SITE = os.path.normpath(os.path.join(HERE, '..', '..', 'juris-bridges')); os.makedirs(SITE, exist_ok=True)
F = lambda *p: os.path.join(HERE, *p)
REL = '../juris-c75/files/'   # downloads, relative to the page
TOYUP = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], float)   # (x, y, z) -> (x, z, -y)

def load(path): return trimesh.load(F(path), force='mesh')
def T(x=0, y=0, z=0): m = np.eye(4); m[:3, 3] = [x, y, z]; return m
def cyl(r, h, z0, x=0, y=0, n=48):
    c = trimesh.creation.cylinder(radius=r, height=h, sections=n); c.apply_translation([x, y, z0 + h / 2]); return c
def tube(ro, ri, h, z0, x=0, y=0):
    c = trimesh.creation.annulus(r_min=ri, r_max=ro, height=h, sections=48); c.apply_translation([x, y, z0 + h / 2]); return c
def hexnut(x, y, z0, af=7.0, h=3.2):
    r = af / 2 / math.cos(math.radians(30)); poly = trimesh.creation.cylinder(radius=r, height=h, sections=6)
    poly.apply_translation([x, y, z0 + h / 2]); return poly
def strings(xs, zs, gauges, y0=-70, y1=70):
    out = []
    for x, z, g in zip(xs, zs, gauges):
        d = g * 25.4; s = trimesh.creation.cylinder(radius=d / 2, height=y1 - y0, sections=12)
        s.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0])); s.apply_translation([x, (y0 + y1) / 2, z + d / 2])
        out.append(s)
    return trimesh.util.concatenate(out)

def export(name, parts):
    """parts: list of (node_name, mesh, transform_in_cad_frame)"""
    sc = trimesh.Scene()
    for node, mesh, tf in parts:
        sc.add_geometry(mesh, node_name=node, geom_name=node, transform=TOYUP @ tf)
    sc.export(os.path.join(SITE, name + '.glb'))
    return os.path.getsize(os.path.join(SITE, name + '.glb'))

def rep(path): return json.load(open(F(path)))

# ---------- shared: Juris base with posts and wheels (bridge_base.py geometry)
Z0 = 15.34                       # bar bottom over the guitar top with the wheels at mid travel (bridge_top.py)
BASE = load('bridge_base/juris_c75_bridge_base.stl')
def base_parts(dy=0.0, post_top=27.0):
    p = [('base', BASE, T(0, dy, 0))]
    for sx in (-1, 1):
        p.append((f'post_{"b" if sx < 0 else "t"}', cyl(1.95, post_top - 2.0, 2.0, sx * 37, dy), T()))
        p.append((f'wheel_{"b" if sx < 0 else "t"}', cyl(10.0, 3.2, Z0 - 3.2, sx * 37, dy), T()))
    return p

designs = []

# ---------- JPI-B1: run 001, fixed bar, .012 preset, on the Juris base
r = rep('bridge_top/flats12p/brass-fixed/report.json')
xs = [v['x'] for v in r['strings'].values()]; zs = [Z0 + v['crown_z'] - v['notch_depth'] for v in r['strings'].values()]
gs = [v['gauge_in'] for v in r['strings'].values()]
sz = export('jpi_b1', base_parts() + [('bar', load('bridge_top/flats12p/brass-fixed/juris_c75_bridge_top.stl'), T(0, 0, Z0)),
                                      ('strings', strings(xs, zs, gs), T())])
designs.append(dict(key='b1', code='JPI-B1', name='Bridge, fixed bar', glb='jpi_b1.glb', size=sz, status='Run 001, as ordered: ten in brass, numbered 001 to 010. Two retained, eight for sale',
    mount='Fixed, non-rocking bar: flat bottom, straight 4.4 mm holes on thumbwheels over M4 posts at 74 mm (2.9 in); floating base or fixed posts', adjust='Position and angle of a floating base; ridges filed at setup',
    radius='12 in', spacing='52.4 mm (2-1/16 in) E to E', material='C360 brass, hand-aged', mass=r['mass_g'], strings_label=r['preset_label'],
    comp=[[k, v['comp_past_scale'], v['gauge_in'], v['notch_depth']] for k, v in r['strings'].items()], scale='24.75 in',
    files=[('Bridge top, STEP', 'bridge_top/flats12p/brass-fixed/juris_c75_bridge_top.step'), ('Bridge top, drawing (PDF)', 'bridge_top/flats12p/brass-fixed/juris_c75_bridge_top_drawing.pdf'),
           ('Base, STEP', 'bridge_base/juris_c75_bridge_base.step'), ('Base, drawing (PDF)', 'bridge_base/juris_c75_bridge_base_drawing.pdf')]))

# ---------- JPI-B2: adjustable: reversible G insert + eccentric sleeves (fixed bar), .011 preset
D2 = 'bridge_top/p11/brass-fixed-ginsert-eccentric/'
r = rep(D2 + 'report.json'); gi = r['g_insert']; ax, ay = gi['axis']
ins = load(D2 + 'juris_c75_bridge_top_g_insert.stl'); ins.apply_translation([-ax, -ay, 0])   # centred on its own axis
sl = load(D2 + 'juris_c75_bridge_top_ecc_sleeve.stl'); e = r['params']['ecc_e']
xs = [v['x'] for v in r['strings'].values()]; zs = [Z0 + v['crown_z'] - v['notch_depth'] for v in r['strings'].values()]
gs = [v['gauge_in'] for v in r['strings'].values()]
parts = base_parts(dy=-e, post_top=Z0 + 8.5 + 1.2 + 4.5) + [('bar', load(D2 + 'juris_c75_bridge_top.stl'), T(0, 0, Z0)),
         ('g_insert', ins, T(ax, ay, Z0)), ('strings', strings(xs, zs, gs), T())]
for sx in (-1, 1):
    k = 'b' if sx < 0 else 't'
    parts += [(f'sleeve_{k}', sl, T(sx * 37, 0, Z0)), (f'nut_{k}', hexnut(sx * 37, -e, Z0 + 8.5 + 1.2), T())]
sz = export('jpi_b2', parts)
designs.append(dict(key='b2', code='JPI-B2', name='Bridge, adjustable bar', glb='jpi_b2.glb', size=sz, status='Drawing issued',
    mount='Eccentric sleeves over M4 posts at 74 mm; also sits on a floating base', adjust='Eccentric sleeves: about 1 mm fore and aft at each end. Reversible G insert: wound or plain third',
    radius='12 in', spacing='52.4 mm (2-1/16 in) E to E', material='C360 brass', mass=r['mass_g'], strings_label=r['preset_label'],
    comp=[[k, v['comp_past_scale'], v['gauge_in'], v['notch_depth']] for k, v in r['strings'].items()], scale='24.75 in',
    gflip=dict(wound=gi['comp_wound'], plain=gi['comp_plain']),
    files=[('Bar, STEP', D2 + 'juris_c75_bridge_top.step'), ('G insert, STEP', D2 + 'juris_c75_bridge_top_g_insert.step'),
           ('Eccentric sleeve, STEP', D2 + 'juris_c75_bridge_top_ecc_sleeve.step'), ('Drawing (PDF)', D2 + 'juris_c75_bridge_top_drawing.pdf')]))

# ---------- JPI-B3: fixed bar with slotted post holes and opposed grub screws, .011 preset
D6 = 'bridge_top/p11/brass-fixed-slotted/'; r = rep(D6 + 'report.json'); sl = r['slotted']; pp = r['params']
xs = [v['x'] for v in r['strings'].values()]; zs = [Z0 + v['crown_z'] - v['notch_depth'] for v in r['strings'].values()]
gs = [v['gauge_in'] for v in r['strings'].values()]
parts = base_parts() + [('bar', load(D6 + 'juris_c75_bridge_top.stl'), T(0, 0, Z0)), ('strings', strings(xs, zs, gs), T())]
for sx in (-1, 1):
    k = 'b' if sx < 0 else 't'; ha = pp['pad_af'] / 2; L = pp['grub_len']
    for sy, nm in ((1, 'grubf'), (-1, 'grubr')):   # front (neck side) and rear grub screws, flush with the pad faces
        g = trimesh.creation.cylinder(radius=1.5, height=L, sections=16); g.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
        g.apply_translation([sx * 37, sy * (ha - L / 2), Z0 + pp['grub_z']]); parts.append((f'{nm}_{k}', g, T()))
sz = export('jpi_b3', parts)
designs.append(dict(key='b3', code='JPI-B3', name='Bridge, slotted bar', glb='jpi_b3.glb', size=sz, status='Drawing issued',
    mount='Fixed bar on thumbwheels over M4 posts at 74 mm (2.9 in): drops onto any tune-o-matic posts. Slotted post holes, four M3 grub screws',
    adjust=f"Either end moves {sl['travel_each_end']} mm fore or aft and locks: up to {sl['max_end_difference']} mm bass to treble ({sl['max_angle_deg']:.0f} deg). Opposed grub screws, 1.5 mm hex key, strings on",
    radius='12 in', spacing='52.4 mm (2-1/16 in) E to E', material='C360 brass', mass=r['mass_g'], strings_label=r['preset_label'],
    comp=[[k, v['comp_past_scale'], v['gauge_in'], v['notch_depth']] for k, v in r['strings'].items()], scale='24.75 in',
    files=[('Bar, STEP', D6 + 'juris_c75_bridge_top.step'), ('Drawing (PDF)', D6 + 'juris_c75_bridge_top_drawing.pdf'),
           ('Bar, .012 flats version, STEP', 'bridge_top/flats12p/brass-fixed-slotted/juris_c75_bridge_top.step')]))

# ---------- JPI-T1: Juris tune-o-matic, six brass saddles, on the Juris base
D5 = 'tom_bridge/p11/6061/'; r = rep(D5 + 'report.json'); pp = r['params']
xs = [v['x'] for v in r['strings'].values()]; zs = [Z0 + v['crown_z'] - v['notch_depth'] for v in r['strings'].values()]
gs = [v['gauge_in'] for v in r['strings'].values()]
parts = base_parts(post_top=Z0 + pp['body_h'] + 1.0) + [('body', load(D5 + 'juris_tom_body.stl'), T(0, 0, Z0)), ('strings', strings(xs, zs, gs), T())]
for n, x in zip(['e6', 'a', 'd', 'g', 'b', 'e1'], xs):
    parts.append((f'saddle_{n}', load(D5 + f'juris_tom_saddle_{n.upper() if n not in ("a", "d", "g", "b") else n.upper()}.stl'), T(0, 0, Z0)))
    sc = trimesh.creation.cylinder(radius=1.25, height=9, sections=12); sc.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    sc.apply_translation([x, -pp['body_w'] / 2 + 1.5, Z0 + pp['into_z']])
    hd = trimesh.creation.cylinder(radius=2.2, height=1.6, sections=16); hd.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    hd.apply_translation([x, -pp['body_w'] / 2 - 0.8, Z0 + pp['into_z']])
    parts.append((f'intonation_{n}', trimesh.util.concatenate([sc, hd]), T()))
sz = export('jpi_t1', parts)
designs.append(dict(key='t1', code='JPI-T1', name='Bridge, six saddles', glb='jpi_t1.glb', size=sz, status='Drawing issued',
    mount='M4 posts at 74 mm (2.9 in), thumbwheels; locked to the posts by set screws in the pad ends. Floating base or fixed posts',
    adjust=f"Six brass saddles, each about {r['travel_each_way']:.1f} mm either way ({r['strings']['E6']['range_past_scale'][0]} to {r['strings']['E6']['range_past_scale'][1]} mm past scale): any gauge, wound or plain G. Screws from the back; clamped from below",
    radius='12 in', spacing='52.4 mm (2-1/16 in) E to E', material='6061 body, C360 brass saddles', mass=r['mass_g']['total'], strings_label=r['preset_label'],
    comp=[[k, v['comp_past_scale'], v['gauge_in'], v['notch_depth']] for k, v in r['strings'].items()], scale='24.75 in',
    files=[('Body, STEP', D5 + 'juris_tom_body.step')] + [(f'Saddle, {lbl}, STEP', D5 + f'juris_tom_saddle_{k}.step') for k, lbl in
           (('E6', 'low E'), ('A', 'A'), ('D', 'D'), ('G', 'G'), ('B', 'B'), ('E1', 'high E'))] + [('Drawing (PDF)', D5 + 'juris_tom_drawing.pdf')]))

# ---------- thimbles for the offsets (American Vintage: about 8 mm inside, 19.5 mm deep, flush with the body)
def thimbles(sp):
    out = []
    for sx in (-1, 1):
        k = 'b' if sx < 0 else 't'
        out += [(f'thimble_{k}', trimesh.util.concatenate([tube(4.6, 4.0, 19.5, -19.5, sx * sp / 2), tube(6.0, 4.0, 0.5, -0.5, sx * sp / 2)]), T())]
    return out

# ---------- JPI-O1: one-piece offset bridge
D3 = 'offset_bridge/p11/brass/'; r = rep(D3 + 'report.json'); lift = 2.0
xs = [v['x'] for v in r['strings'].values()]; zs = [lift + v['crown_z'] - v['notch_depth'] for v in r['strings'].values()]
gs = [v['gauge_in'] for v in r['strings'].values()]
parts = thimbles(73.0) + [('bar', load(D3 + 'juris_offset_bridge.stl'), T(0, 0, lift)), ('strings', strings(xs, zs, gs), T())]
for sx in (-1, 1): parts.append((f'screw_{"b" if sx < 0 else "t"}', cyl(1.9, 7.5, lift - 13 - 4.5, sx * 36.5), T()))
sz = export('jpi_o1', parts)
designs.append(dict(key='o1', code='JPI-O1', name='Offset bridge, one piece', glb='jpi_o1.glb', size=sz, status='Drawing issued',
    mount='Integral legs at 73 mm (2-7/8 in) in American Vintage thimbles; rocks with the vibrato', adjust='Height by M4 set screws in the legs, from the top. Intonation by rocking position and filing',
    radius='9.5 in', spacing='52.5 mm E to E', material='C360 brass', mass=r['mass_g'], strings_label=r['preset_label'],
    comp=[[k, v['comp_past_scale'], v['gauge_in'], v['notch_depth']] for k, v in r['strings'].items()], scale='25.5 in',
    files=[('Bridge, STEP', D3 + 'juris_offset_bridge.step'), ('Drawing (PDF)', D3 + 'juris_offset_bridge_drawing.pdf')]))

# ---------- JPI-O2: adjustable offset bridge on a plate
D4 = 'offset_plate/p11-r9.5/brass/'; r = rep(D4 + 'report.json'); pp = r['params']
lift = 4.0; t = pp['t']; gap = pp['gap']; bar_y = -2.95
def crownz(x): return pp['crown_h'] - (pp['radius'] - math.sqrt(pp['radius'] ** 2 - x ** 2))
xs = [v['x'] for v in r['strings'].values()]; zs = [lift + gap + crownz(v['x']) - v['notch_depth'] for v in r['strings'].values()]
gs = [v['gauge_in'] for v in r['strings'].values()]
leg = load(D4 + 'juris_offset_plate_leg.stl')
parts = thimbles(pp['leg_spacing']) + [('plate', load(D4 + 'juris_offset_plate_plate.stl'), T(0, 0, lift)),
         ('bar', load(D4 + 'juris_offset_plate_bar.stl'), T(0, bar_y, lift + gap)), ('strings', strings(xs, zs, gs), T())]
for sx in (-1, 1):
    k = 'b' if sx < 0 else 't'; xl = sx * pp['leg_spacing'] / 2
    parts += [(f'leg_{k}', leg, T(xl, 0, lift - t - pp['leg_len'])), (f'screwhead_{k}', cyl(3.8, 2.2, lift, xl), T())]
    sc = trimesh.creation.cylinder(radius=1.5, height=16, sections=16)
    sc.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    sc.apply_translation([sx * pp['into_x'], pp['tab_y'] - t - 8 + 5, lift + gap + pp['into_z']])
    head = cyl(2.8, 2.0, 0, 0, 0); head.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    head.apply_translation([sx * pp['into_x'], pp['tab_y'] - t - 1.0, lift + gap + pp['into_z']])
    parts += [(f'intonation_{k}', trimesh.util.concatenate([sc, head]), T())]
sz = export('jpi_o2', parts)
designs.append(dict(key='o2', code='JPI-O2', name='Offset bridge, adjustable', glb='jpi_o2.glb', size=sz, status='Drawing issued',
    mount='Turned legs at 72.5 to 73.5 mm (slotted plate) in the thimbles; rocks with the vibrato', adjust='Intonation screws in the plate ears: about 3 mm fore and aft, either end. Height at the bar ends and the leg feet',
    radius='9.5 in (7.25 in drawn too)', spacing='52.5 mm E to E', material='C360 brass bar, 304 stainless plate', mass=r['mass_g']['total'], strings_label=r['preset_label'],
    comp=[[k, v['comp'], v['gauge_in'], v['notch_depth']] for k, v in r['strings'].items()], scale='25.5 in',
    files=[('Bar, STEP', D4 + 'juris_offset_plate_bar.step'), ('Plate, STEP', D4 + 'juris_offset_plate_plate.step'),
           ('Plate, flat pattern (DXF)', D4 + 'juris_offset_plate_plate_flat.dxf'), ('Leg, STEP', D4 + 'juris_offset_plate_leg.step'),
           ('Drawing (PDF)', D4 + 'juris_offset_plate_drawing.pdf')]))

# ---------- JPI-O3: clamped offset bridge (bar clamped flat to a flat plate)
D7 = 'offset_clamp/p11-r9.5/brass/'; r = rep(D7 + 'report.json'); pp = r['params']
lift = 4.0 + pp['t']   # plate top over the guitar top
def crownz7(x): return pp['crown_h'] - (pp['radius'] - math.sqrt(pp['radius'] ** 2 - x ** 2))
xs = [v['x'] for v in r['strings'].values()]; zs = [lift + crownz7(v['x']) - v['notch_depth'] for v in r['strings'].values()]
gs = [v['gauge_in'] for v in r['strings'].values()]
up = r['height_range'] / 2; shoulder = lift + up - pp['stud_len']
leg7 = load(D7 + 'juris_offset_clamp_leg.stl')
parts = thimbles(pp['leg_spacing']) + [('plate', load(D7 + 'juris_offset_clamp_plate.stl'), T(0, 0, lift)),
         ('bar', load(D7 + 'juris_offset_clamp_bar.stl'), T(0, r['bar_y'], lift)), ('strings', strings(xs, zs, gs), T())]
for sx in (-1, 1):
    k = 'b' if sx < 0 else 't'; cx = sx * pp['clamp_x']; zb = lift + pp['bar_body']
    parts.append((f'leg_{k}', leg7, T(sx * pp['leg_spacing'] / 2, 0, shoulder)))
    parts.append((f'screwhead_{k}', trimesh.util.concatenate([cyl(2.85, 1.65, zb + 0.5, cx, r['bar_y']), tube(3.5, 1.6, 0.5, zb, cx, r['bar_y']),
                                                               cyl(1.5, 12, zb - 11.5, cx, r['bar_y'], 16)]), T()))
sz = export('jpi_o3', parts)
designs.append(dict(key='o3', code='JPI-O3', name='Offset bridge, clamped', glb='jpi_o3.glb', size=sz, status='Drawing issued',
    mount=f"Threaded legs at {pp['leg_spacing']:.0f} mm (2-7/8 in) in American Vintage thimbles; rocks with the vibrato. Bar clamped flat to a flat .120 in stainless plate",
    adjust=f"Intonation: loosen two clamp screws, slide or angle the bar ({r['travel_each_end']:.0f} mm either way at each end, up to {r['max_angle_deg']} deg), tighten. Height: 2 mm hex through the bar, {r['height_range']:.1f} mm per side, strings on",
    radius='9.5 in', spacing='52.5 mm E to E', material='C360 brass bar, 304 stainless plate', mass=r['mass_g']['total'], strings_label=r['preset_label'],
    comp=[[k, v['comp'], v['gauge_in'], v['notch_depth']] for k, v in r['strings'].items()], scale='25.5 in',
    files=[('Bar, STEP', D7 + 'juris_offset_clamp_bar.step'), ('Plate, STEP', D7 + 'juris_offset_clamp_plate.step'),
           ('Plate, cut file (DXF)', D7 + 'juris_offset_clamp_plate.dxf'), ('Leg, STEP', D7 + 'juris_offset_clamp_leg.step'),
           ('Drawing (PDF)', D7 + 'juris_offset_clamp_drawing.pdf')]))

for d in designs:
    d['files'] = [(a, REL + b) for a, b in d['files']]
html = open(F('bridge_viewer_template.html')).read().replace('/*DESIGNS*/[]', json.dumps(designs))
open(os.path.join(SITE, 'index.html'), 'w').write(html)
print({d['code']: f"{d['size'] / 1024:.0f} KB" for d in designs})

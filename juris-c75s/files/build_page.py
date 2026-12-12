"""Build juris-c75s/index.html (The Seal) from the C-75R viewer page: same drafting-table layout and three.js viewer,
with The Seal's model, numbers, checks and shell finishes. Run after seal.py."""
import base64, json, os, re
HERE = os.path.dirname(os.path.abspath(__file__)); PAGE = os.path.dirname(HERE); ROOT = os.path.dirname(PAGE)
src = open(os.path.join(ROOT, 'juris-c75r', 'index.html')).read()
OUTD = os.path.join(HERE, 'out_seal')
rep = json.load(open(os.path.join(OUTD, 'report.json')))
meta = json.load(open(os.path.join(OUTD, 'meta.json')))
glb = base64.b64encode(open(os.path.join(OUTD, 'juris_seal.glb'), 'rb').read()).decode()

def sub(old, new, s, count=1):
    assert old in s, old[:80]
    return s.replace(old, new, count)

s = src
s = sub('<title>Juris C-75R</title>', '<title>Juris The Seal</title>', s)
s = sub('<h1>Juris C-75R</h1>', '<h1>Juris The Seal</h1>', s)
s = sub('<p>FACETED ARCHTOP · MAPLE CORE · 24" SCALE</p>', '<p>FOLDED ALUMINUM · OPEN SIDES · 24.75" SCALE</p>', s)
# camera buttons
s = re.sub(r'<div class="views" role="group" aria-label="Camera">.*?</div>',
           '<div class="views" role="group" aria-label="Camera">'
           '<button class="chip" data-view="persp">3/4</button><button class="chip" data-view="front">Top</button>'
           '<button class="chip" data-view="side">Side</button><button class="chip" data-view="back">Back</button>'
           '<button class="chip" data-view="inside">Inside</button><button class="chip" data-view="tail">Tail</button>'
           '<button class="chip" data-view="heel">Heel</button></div>', s, count=1, flags=re.S)
# model switch
s = re.sub(r'(<div class="toggles" role="navigation" aria-label="Switch model">)(.*?)(</div>)',
           lambda m: m.group(1) + m.group(2).replace(' aria-current="page" aria-pressed="true"', ' aria-pressed="false"') +
           '<a class="chip" href="../juris-c75s/" aria-current="page" aria-pressed="true" style="text-decoration:none">The Seal</a>' + m.group(3),
           s, count=1, flags=re.S)
# finish + pickup blocks -> shell finish
s = re.sub(r'<div class="blk">\s*<div class="lbl">Finish: top, back &amp; headstock</div>.*?</div>\s*</div>\s*<div class="blk">\s*<div class="lbl">Pickup</div>.*?</div>\s*</div>',
           '<div class="blk">\n      <div class="lbl">Shell finish</div>\n      <div class="toggles" role="group" aria-label="Shell finish">'
           '<button class="chip" data-finish="blasted">Bead-blasted</button><button class="chip" data-finish="brushed">Brushed</button>'
           '<button class="chip" data-finish="black">Black anodized</button><button class="chip" data-finish="white">Aged computer white</button>'
           '</div>\n    </div>', s, count=1, flags=re.S)
s = sub('<button class="chip" id="xray" aria-pressed="false">Ghost top</button>', '<button class="chip" id="xray" aria-pressed="false">Ghost shell</button>', s)
# construction notes + files
notes = (
 '<p class="note">The Juris mark as a body. The insignia\'s octagon (a square with 45&deg; corners, chamfer 0.31 of the width) '
 'stretched to the C-75\'s length: 320&nbsp;mm wide, 442&nbsp;mm long. The upper treble diagonal is pushed in, parallel to itself, '
 'for the cutaway, and the heel cheek drops straight from the neck facet.</p>'
 '<p class="note">One sheet of .063&nbsp;in 5052 aluminum, cut flat and folded four times: the top, a strap around the tail facet, and the back. '
 'The top also folds down 6&deg; along the mark\'s two long gutters, a faceted arch: a flat centre panel for the bridge, pickups and '
 'tailpiece, and two sloping wings for the controls and the port. The other seven facets are left open.</p>'
 '<p class="note">Inside is one part: a chassis cut from a single 1-3/8&nbsp;in board of mahogany, a ladder of tail block, two beams '
 'under the gutter folds and a heel block. It is a flat profile with two shallow pockets, so it comes off a CNC in one setup. '
 'The mortise is cut through and the tenon lands on the back skin. Over the bridge the beams are pocketed 3&nbsp;mm clear of the top, '
 'so a floating bridge drives it. The bridge pickup hangs on a small bent aluminum bracket screwed to the beams\' inner faces, '
 'in an oversize opening, so it never touches the moving top. Neck, pickups, bridge, controls and the stainless tailpiece are the C-75\'s. '
 'Parts to make: the shell, the bracket, the chassis, the neck.</p>')
s = re.sub(r'(<div class="lbl">Construction</div>\s*).*?(\s*</div>\s*<div class="blk">\s*<div class="lbl">Files</div>)',
           lambda m: m.group(1) + notes + m.group(2), s, count=1, flags=re.S)
s = re.sub(r'(<div class="lbl">Files</div>\s*<ul[^>]*>).*?(</ul>)',
           lambda m: m.group(1) + ''.join('<li><a href="files/out_seal/%s">%s</a></li>' % (f, f) for f in
                                         ('juris_seal.glb', 'juris_seal_flat.dxf', 'juris_seal_pickup_bracket_flat.dxf', 'juris_seal_chassis.dxf', 'juris_seal_chassis.png', 'report.json')) +
           '<li><a href="files/seal.py">seal.py</a></li>' + m.group(2), s, count=1, flags=re.S)

# data
s = re.sub(r'const REPORT = \{.*?\};\n', lambda m: 'const REPORT = ' + json.dumps(rep) + ';\n', s, count=1, flags=re.S)
s = re.sub(r'const META = \{.*?\};\n', lambda m: 'const META = ' + json.dumps(meta) + ';\n', s, count=1, flags=re.S)
s = re.sub(r"const GLB_B64 = '[^']*';", lambda m: "const GLB_B64 = '" + glb + "';", s, count=1)

# spec + checks
spec_js = r'''function renderSpec(){
  const r = REPORT, b = r.body, sh = r.sheet, ft = r.free_top;
  const rows = [
    ['Scale length', fmt(628.65, 2)],
    ['Body width', fmt(b.width, 2)],
    ['Body length', fmt(b.length, 2)],
    ['Depth, centre', fmt(b.depth, 2)],
    ['Depth, edge', fmt(b.edge_depth, 2)],
    ['Wing fold', b.wing_deg.toFixed(0) + '°'],
    ['Tail facet', fmt(b.facet, 2)],
    ['Shell', sh.stock.replace(' 5052-H32 aluminum', ' 5052 Al')],
    ['Flat pattern', unit === 'in' ? sh.flat_extent_in[0] + ' × ' + sh.flat_extent_in[1] + '"' : Math.round(sh.flat_extent[0]) + ' × ' + Math.round(sh.flat_extent[1]) + ' mm'],
    ['Bends', sh.bends + ' (' + sh.bend_angles.join('°, ') + '°)'],
    ['Est. weight', r.total_mass_lb.toFixed(1) + ' lb'],
  ];
  document.getElementById('spec').innerHTML = rows.map(([k,v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');
  const c = r.checks;
  const checks = [
    ['ok', 'One sheet, four bends', `Top, tail strap and back are one flat part, ${unit==='in' ? sh.flat_extent_in.join(' × ') + '"' : sh.flat_extent.map(Math.round).join(' × ') + ' mm'}. Two 90° bends at the tail and two ${b.wing_deg}° folds along the gutters, all the same way. Confirm the bend radius and K-factor for .063 5052 in SendCutSend's calculator; only the strap length depends on them.`],
    [ft.deflection_mm < 0.2 ? 'ok' : 'warn', 'The free top holds the bridge', `Over the ${fmt(ft.span_mm, 2)} free span the faceted top bends about ${fmt(ft.deflection_mm)} under an assumed ${ft.downforce_N} N of bridge downforce (simple-beam estimate). Flat, the same sheet would sag about ${fmt(ft.deflection_flat_mm)}: the gutter folds make it about ${Math.round(ft.I_mm4 / ft.I_flat_mm4)}× stiffer.`],
    [c.bridge_in_free_span ? 'ok' : 'warn', 'Floating bridge on a live top', 'No centre block: between the tail rib and the heel block the beams stand 2 mm clear of the top, so the trapeze tailpiece\'s downforce through the bridge drives the plate. The rosewood base\'s feet are fitted to the wing facets, as an archtop base is fitted to its arch.'],
    [c.ring_clear_of_top ? 'ok' : 'warn', 'Bridge pickup off the plate', 'It hangs on a bent .063 aluminum bracket (two 90° bends, cut with the shell) screwed to the chassis beams, in an opening 2 mm bigger than its ring all round, so the moving top doesn\'t move it. The neck pickup sits in the heel block.'],
    [c.port_in_bass_wing ? 'ok' : 'warn', 'Insignia port', 'The mark, cut through the bass wing between the ribs, as the soundport.'],
    ['ok', 'One wooden part', `The chassis is a single ladder from a ${fmt(r.chassis.thickness, 3)} board, ${fmt(r.chassis.extent[0], 2)} × ${fmt(r.chassis.extent[1], 2)}: profile cut (mortise through), plus a ${fmt(r.chassis.pockets[0])} relief over the bridge zone and the neck pickup route.`],
    ['warn', 'Open sides', 'The wings are open-sided, so the pots, switches and their wiring show from the side; run the leads in channels along the beams. A live top feeds back sooner at volume, as archtops do.'],
  ];
  document.getElementById('checks').innerHTML = checks.map(([s,t,d]) => `<li><span class="dot ${s}"></span><span><b>${t}.</b> ${d}</span></li>`).join('');
}'''
s = re.sub(r'function renderSpec\(\)\{.*?\n\}\nrenderSpec\(\);', lambda m: spec_js + '\nrenderSpec();', s, count=1, flags=re.S)

# materials, groups, flat shading, edges
s = sub("  rosewood:    {map:'rosewood'", "  aluminum:    {color:0xb9bcbf, roughness:.5, metalness:1, envMapIntensity:.9},\n  stainless:   {color:0xc4c6c8, roughness:.3, metalness:1},\n  rosewood:    {map:'rosewood'", s)
s = re.sub(r"const FLAT = new Set\(\[", "const FLAT = new Set(['shell','spruce','tail_block','heel_block',", s, count=1)
s = re.sub(r"const EDGE_ANGLE = \{[^}]*\};", "const EDGE_ANGLE = {shell:3, bridge:20, tailpiece:20};", s, count=1)
s = re.sub(r"const GROUP_ORDER = \[[^\]]*\];", "const GROUP_ORDER = ['Body','Inside','Neck','Pickups','Hardware','Strings'];", s, count=1)
s = re.sub(r"const GROUP_SW = \{[^}]*\};", "const GROUP_SW = {Body:'#b9bcbf',Inside:'#c8a564',Neck:'#8c4a2b',Pickups:'#c9c9c9',Hardware:'#8e9092',Strings:'#a9abad'};", s, count=1)
s = sub("const PICKUP_SETS = {goldfoil: ['pickup', 'pickup_grille', 'pickup_foil', 'pickup_poles', 'pickup_riser']};", "const PICKUP_SETS = {};", s)
s = sub("const m = parts.top?.mat; if (!m) return;", "const m = parts.shell?.mat; if (!m) return;", s)
s = sub("buildPartToggles(); applyTheme(); setFinish(finish); setPickup('goldfoil');", "buildPartToggles(); applyTheme(); setFinish(finish);", s)

# shell finishes replace the top/headstock finishes
s = re.sub(r"const FINISHES = \{.*?\n\};\n// the back follows.*?\n\};\nlet finish = 'rambler';.*?document\.querySelectorAll\('\[data-finish\]'\)\.forEach\(b => b\.addEventListener\('click', \(\) => setFinish\(b\.dataset\.finish\)\)\);",
           lambda m: r'''const FINISHES = {
  blasted: {color:0xb9bcbf, roughness:.55, metalness:1, envMapIntensity:.9},
  brushed: {color:0xc9ccce, roughness:.28, metalness:1, envMapIntensity:1.0},
  black:   {color:0x1c1d1f, roughness:.42, metalness:.55, clearcoat:.2, clearcoatRoughness:.4, envMapIntensity:.6},
  white:   {color:0xddd2ae, roughness:.55, clearcoat:.25, clearcoatRoughness:.45, envMapIntensity:.4},
};
let finish = 'blasted';
try { const f = localStorage.getItem('juris-finish-seal'); if (f && FINISHES[f]) finish = f; } catch (e) {}
function setFinish(kind){
  finish = kind;
  document.querySelectorAll('[data-finish]').forEach(b => b.setAttribute('aria-pressed', b.dataset.finish === kind));
  const p = parts.shell;
  if (p) {
    const mat = new THREE.MeshPhysicalMaterial({...FINISHES[kind], side:THREE.DoubleSide, clippingPlanes:[clip], flatShading:true});
    p.mesh.material.dispose(); p.mesh.material = mat; p.mat = mat; p.mesh.castShadow = p.mesh.receiveShadow = true;
  }
  applyGhost();
  try { localStorage.setItem('juris-finish-seal', kind); } catch (e) {}
}
document.querySelectorAll('[data-finish]').forEach(b => b.addEventListener('click', () => setFinish(b.dataset.finish)));''', s, count=1, flags=re.S)
# views
s = re.sub(r"const VIEWS = \{.*?\n\};", lambda m: '''const VIEWS = {
  persp: {pos:[-420, 860, 1050], tgt:[450, 10, 0]},
  front: {pos:[480, 1650, 90], tgt:[480, 0, 0]},
  side:  {pos:[230, 30, 1250], tgt:[230, 30, 0]},
  back:  {pos:[480, -1650, 90], tgt:[480, 0, 0]},
  inside:{pos:[-80, 700, 520], tgt:[260, 0, 0]},
  tail:  {pos:[-430, 160, 230], tgt:[40, 30, 0]},
  heel:  {pos:[560, -150, 150], tgt:[440, 20, 0]},
};''', s, count=1, flags=re.S)

assert 'rambler' not in s.split('const FINISHES')[1][:2000]
open(os.path.join(PAGE, 'index.html'), 'w').write(s)
print('wrote', os.path.join(PAGE, 'index.html'), len(s))

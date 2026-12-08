"""One-page drawing for the octagonal knob and toggle tip (knobs.py). Writes knobs/juris_knob_and_tip.pdf."""
import math, json, matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MP, Rectangle, Circle
import os
import knobs as K
INK, ACC, GR = '#1d1c1a', '#b4532a', '#8a8780'
rep = json.load(open(os.path.join(K.OUT, 'report.json')))
def octo(af): return [(x, y) for x, y, _ in K.oct_pts(af, 0)]
def top(ax, P, ox):
    af, side = P['af'], P['af'] * K.T225
    ax.add_patch(MP([(x + ox, y) for x, y in octo(af)], closed=True, fc='#e4e2dd', ec=INK, lw=1))
    ax.add_patch(MP([(x + ox, y) for x, y in octo(af - 2 * P['ch_top'])], closed=True, fc='none', ec=GR, lw=.6))
    for c in (-side / 2, side / 2):
        ax.add_patch(Rectangle((ox + c - P['gw'] / 2, -af / 2), P['gw'], af, fc=INK, ec='none'))
        ax.add_patch(Rectangle((ox - af / 2, c - P['gw'] / 2), af, P['gw'], fc=INK, ec='none'))
    ax.add_patch(MP([(x + ox, y) for x, y in octo(af)], closed=True, fc='none', ec=INK, lw=1))
    if P['idx_w']: ax.add_patch(Rectangle((ox - P['idx_w'] / 2, af / 2 - P['idx_d']), P['idx_w'], P['idx_d'], fc=ACC, ec='none'))
def front(ax, P, ox, oy):
    af, h, ct, cb = P['af'], P['h'], P['ch_top'], P['ch_bot']; w = af / 2; side = af * K.T225
    pts = [(-w + cb, 0), (w - cb, 0), (w, cb), (w, h - ct), (w - ct, h), (-w + ct, h), (-w, h - ct), (-w, cb)]
    ax.add_patch(MP([(x + ox, y + oy) for x, y in pts], closed=True, fc='#e4e2dd', ec=INK, lw=1))
    for x in (-side / 2, side / 2): ax.plot([ox + x, ox + x], [oy, oy + h], color=GR, lw=.6)      # flat edges seen front-on
    ax.add_patch(Rectangle((ox - P['bore_d'] / 2, oy), P['bore_d'], P['bore_l'], fc='none', ec=ACC, lw=.8, ls='--'))
    if P['idx_w']: ax.add_patch(Rectangle((ox - P['idx_w'] / 2, oy + h - P['idx_l']), P['idx_w'], P['idx_l'], fc=INK, ec='none'))
    if P['ss_d']: ax.add_patch(Circle((ox, oy + P['ss_z']), P['ss_d'] / 2, fc='none', ec=ACC, lw=.8, ls='--'))
def dim(ax, a, b, txt, off=(0, 0), rot=0):
    ax.annotate('', a, b, arrowprops=dict(arrowstyle='<->', color=ACC, lw=.7))
    ax.text((a[0] + b[0]) / 2 + off[0], (a[1] + b[1]) / 2 + off[1], txt, color=ACC, fontsize=7, ha='center', va='center', rotation=rot, family='monospace')
fig = plt.figure(figsize=(11, 8.5)); ax = fig.add_axes([0.04, 0.30, 0.92, 0.62]); ax.set_aspect('equal'); ax.axis('off')
Kn, Tp = K.KNOB, K.TIP
top(ax, Kn, 0); front(ax, Kn, 32, -Kn['h'] / 2); top(ax, Tp, 62); front(ax, Tp, 80, -Tp['h'] / 2)
dim(ax, (-Kn['af'] / 2, -13), (Kn['af'] / 2, -13), f"{Kn['af']:.2f} A/F (3/4 in)", (0, -1.6))
dim(ax, (32 + 12, -Kn['h'] / 2), (32 + 12, Kn['h'] / 2), f"{Kn['h']:.1f}", (2.2, 0), 90)
dim(ax, (62 - Tp['af'] / 2, -8), (62 + Tp['af'] / 2, -8), f"{Tp['af']:.1f} A/F", (0, -1.6))
dim(ax, (80 + 6.5, -Tp['h'] / 2), (80 + 6.5, Tp['h'] / 2), f"{Tp['h']:.1f}", (2.2, 0), 90)
for x, t in ((0, 'KNOB · top'), (32, 'KNOB · front'), (62, 'TIP · top'), (80, 'TIP · front')): ax.text(x, 13.5, t, ha='center', fontsize=8, color=INK, family='monospace')
ax.set_xlim(-14, 92); ax.set_ylim(-18, 16)
fig.text(0.04, 0.95, 'JURIS PROFESSIONAL INSTRUMENTS', fontsize=13, weight='bold', color=INK)
fig.text(0.04, 0.925, 'OCTAGONAL SET-SCREW KNOB  ·  MATCHING TOGGLE TIP  ·  drawn from the insignia', fontsize=9, color=ACC, family='monospace')
notes = [
 f"KNOB  {Kn['af']} A/F x {Kn['h']} tall. Bore {Kn['bore_d']} (1/4 in) x {Kn['bore_l']:.0f} deep, for solid-shaft pots.",
 f"      Set screw hole: 4-40 UNC-2B, radial through the back flat into the bore, {Kn['ss_z']:.0f} above the base (#43 drill, 2.26).",
 f"      Top: gutters {Kn['gw']} wide x {Kn['gd']} deep on the vertex lines (ends exit at the 8 corners); {Kn['ch_top']} x 45 chamfer = the border.",
 f"      Index: {Kn['idx_w']} x {Kn['idx_d']} groove, {Kn['idx_l']:.0f} long, down the centre of the front flat. Base chamfer {Kn['ch_bot']}.",
 f"      Mass: {rep['knob']['brass_g']} g brass, {rep['knob']['stainless_g']} g stainless, {rep['knob']['alu_g']} g aluminium.",
 f"TIP   {Tp['af']} A/F x {Tp['h']} tall. 8-32 UNC-2B blind: #29 drill (3.45) {Tp['bore_l']:.0f} deep, full thread 7 deep. US Switchcraft lever.",
 f"      Top: gutters {Tp['gw']} x {Tp['gd']} on the vertex lines; {Tp['ch_top']} chamfer. Align a flat square to the body, fix with Loctite 222.",
 f"      Mass: {rep['tip']['brass_g']} g brass, {rep['tip']['stainless_g']} g stainless.",
 "MATERIAL  C360 brass (nickel or raw) or 303 stainless, bead-blast/tumbled to match the tailpiece. Break all edges 0.1.",
 "TOLERANCE ±0.1 unless noted; bore +0.03/-0. Gutter depth is cosmetic. Files: juris_knob.step, juris_tip.step (mm).",
 "THREADS   Tapped holes are modelled at tap-drill size; threads are called out here, not in the STEP. If plated, chase threads after."]
for i, n in enumerate(notes): fig.text(0.04, 0.25 - i * 0.022, n, fontsize=8, family='monospace', color=INK)
fig.savefig(os.path.join(K.OUT, 'juris_knob_and_tip.pdf'))

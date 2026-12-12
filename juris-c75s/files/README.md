# Juris C-75S — steel studies

## Study B: all-steel shell (`shell.py`, `shell_geo.py` → `out_shell/`)

The whole body is one sheet of .036 in (20 ga) cold-rolled steel, cut flat and folded on the C-75's design polygon (`outline.sharp_outline`). That polygon has 16 straight edges, so every face is a plane and every fold is a straight brake line.

**How the sheet folds**

- **Top tray:** the top flat, the top bevels and the side bands. Each bevelled edge has two bends.
- **Tail:** the 56 mm tail flat folds straight down and back into the back flat.
- **Back tray:** the back flat and the back bevels.
- **Inside corners:** the waists, the cutaway corner and the horn corner can't fold two flaps out of one corner. There the short edge's flaps come off the other tray instead.

**Dimensions**

- **Bevels:** widths per edge are read off Chuck's C-75. The drop is 5/8". The tail corners and the neck end have no bevel.
- **Sheet size:** the flat is 20.3 x 39.4 in, including the two covers.
- **Bends:** 37 bends, all folding the same way with the outer face up. Inside radius is 1 t and K = 0.44.

**Seams**

- Every edge that isn't a bend is a seam, 2.45 m in all.
- Seams are brazed with silicon bronze and dressed flush, so they show as thin bronze lines.

**Inside the shell**

- **Spruce centre block:** under the bridge and the bridge pickup.
- **Mahogany tail block:** takes the tailpiece screws.
- **Mahogany heel block:** takes the set neck's tenon and the neck pickup. Above the mortise floor, the top and the heel cheeks are cut away for the heel.
- **Spruce linings:** behind every seam.
- **The wings are hollow.**

**Controls and access**

- **Controls:** these mount through the top skin.
- **Treble wing:** reached through a back cover.
- **Toggle:** reached through a 38 mm octagonal cover on the back of the bass horn.
- **Covers:** both use M3 screws into CLS-M3 self-clinching nuts, which need 4.22 mm holes.
- **Jack:** a nut-mounted barrel through the treble lower side band.

**Files**

- `juris_c75s_shell_flat.dxf`: layer `CUT` has the shell and the covers. Layer `BEND` has the bend centrelines. Layer `NOTES` has the bend numbers and angles.
- `report.json`: bend angles, extents, mass breakdown and an overlap check of the flat pattern.

**Not drawn yet**

- Screw holes for the pickup rings and the bridge-base location
- Wire channels through the blocks
- Bend-sequence notes

## Study A: steel skins on a wood core (`steel.py` → `out_s/`)

- One 18 ga sheet makes the top, a strap over the tail and the back.
- The skins are let into a mahogany C-75 core, and the bevels and sides stay wood.

## The Seal, rev 2 (`seal.py` → `out_seal/`)

- **Shape:** the Juris mark's octagon, stretched to the C-75's 442 mm length and 320 mm wide. The upper treble diagonal is pushed in, parallel to itself, for the cutaway.
- **Shell:** one sheet of .063 in 5052-H32 aluminum makes the top, a strap folded around the 120 mm tail facet, and the back. The top also folds down 6° along the two long gutters. That gives a faceted arch: a flat centre panel for the bridge, pickups and tailpiece, and two sloping wings.
  - 4 bends, all folding the same way.
  - The flat is 12.6 x 36.1 in.
  - The other seven facets are open.
- **Depth:** 1.5 in, measured below the C-75's top surface, so all the C-75 hardware fits unchanged. The edges are 27.6 mm deep.
- **Chassis:** one CNC part from a 1-3/8 in mahogany board: tail block, two beams under the gutter folds and a heel block. It is a profile cut (mortise through) plus two pockets: a 3 mm relief so the beams stand clear of the top over the bridge zone, and the neck pickup route. See juris_seal_chassis.dxf; the layer names give the depths.
- **Free top:** from y = 112 to 296 the beams stand 3 mm clear of the top, so the bridge drives a top held only at its ends. Taken as a simple beam with an assumed 120 N bridge downforce, the faceted top deflects about 0.04 mm. A flat top would deflect about 2.1 mm.
- **Bridge pickup:** sits on a .063 5052 U-bracket (two bends, juris_seal_pickup_bracket_flat.dxf) screwed to the beams, in a 90 x 50 opening, so the ring floats clear of the top. The ribs are gone; the wings hang off their folds.
- **Bridge base:** its feet are fitted to the wing facets.
- **Mass:** about 5.8 lb.
- **To confirm:** the bend radius and K-factor in SendCutSend's calculator for .063 5052.

## The Seal, rev 1 (`seal_v1_steel.py` → `out_seal_v1/`)

- .036 in steel, 2 in deep, flat top, with a spruce centre block under the bridge.
- About 8.6 lb.

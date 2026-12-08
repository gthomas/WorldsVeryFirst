JURIS C-75 PLATE TAILPIECE  -  304 stainless, .125 in (3.18 mm), two bends

plain/    The part as ordered and fitted (Dec 2026).
          juris_c75_tailpiece_plain.step     bent part, mm, 56 x 121.5 x 37, 165 g
          juris_c75_tailpiece_plain_CUT.dxf  flat cut file, mm 1:1: outline + 4 leg holes + 6 string holes
pierced/  Variant with the insignia cut through the paddle (nine windows, 3.2 mm webs); cut file, reference/JURIS
          mark DXF, drawing, STEP, STL.

Bending, DXF face up = top face of the paddle:
  Bend 1: 90 deg at 23.2 mm from the narrow end, DOWN (away from the face)  -> the leg on the tail face
  Bend 2:  8 deg at 69.0 mm from the narrow end, UP (toward the face)       -> the string paddle
  Inside radius: standard tooling (designed around 3.2 mm).
Leg holes 3.6 mm (#4 clearance), plain (as received): #4 x 3/4 in stainless pan heads; or countersink for flat heads.
Ground: a 1/8 in hole centred on the tail face, about 5/8 in below the top, between the screw holes, reaches the
chamber at about 1-3/8 in.

The plain STEP is rebuilt from the pierced part with its windows filled (plain_from_pierced.py); outline, bends and
holes are the same. tailpiece_plate_pierced.py generated the pierced files; it imports the plain-plate generator,
which isn't in this repo.

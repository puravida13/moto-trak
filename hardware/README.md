# Hardware - reed switch arm/disarm parts

3D-printable parts for the magnetic reed switch that replaced the PN532 NFC reader
in V7.65+. Designed around an **RC-33 style recessed door contact** (switch and
magnet as a pair). Printed in **ASA**.

| File | Part |
|---|---|
| `rc33_magnet_keyfob.scad` / `.stl` | Keychain capsule for the **magnet** half |
| `rc33_reed_housing.scad` | Housing for the **switch** half (parametric source for both parts below) |
| `rc33_reed_housing_body.stl` | Housing body |
| `rc33_reed_housing_lid.stl` | Housing lid |

The `.stl` files are sized for an RC-33 pair with both halves about 10 x 18 mm
(the magnet pocket is 19 mm deep). Note: some listings give the magnet as 14 mm
long - on the parts actually used here it was ~18-19 mm, and a 14 mm pocket left
it sticking out ~5 mm. **Measure your parts with calipers** and set the dimensions at
the top of the `.scad` files before printing if yours differ, then export new STLs
from OpenSCAD (F6, then Export as STL).

## Magnet key fob

- Round capsule, 16 mm dia x 35 mm, with a 5 mm key ring hole through the rounded top.
- The magnet press-fits into a pocket in the bottom face and sits **flush** with it,
  so the exposed magnet face is the end you hold against the switch housing.
- Pocket is magnet diameter + 0.25 mm (`fit_clear`) for a press fit plus glue
  (CA or epoxy), 19 mm deep so an 18 mm magnet presses in flush - put the glue in
  first, then press the magnet until its face is level with the bottom.
  `flange_d` / `flange_h` add a counterbore if your magnet has a lip.
- **UV-curing glue** only cures where light reaches it: glue deep in the pocket
  behind the magnet stays liquid. Either use CA/epoxy in the pocket, or (as on the
  original) shorten the pocket (`magnet_len`) so the magnet stands a few mm proud
  and run UV glue around the exposed seam.
- Print upright, magnet face on the bed, no supports.

## Reed switch housing

- The switch lies flat with its sensing end against a thin (1.2 mm) **touch wall** at
  one end - hold the fob against that end. The 4 mm cable exits the opposite end
  through a supported strain-relief boss.
- Flat base flange with a zip-tie slot at each corner (sized for 3.6 mm ties).
- Two cradle ribs hold the switch on its axis; ~20 mm behind it for the lead-to-cable
  splice.
- The lid has a locating lip and is meant to be **glued and sealed** (ASA cement or
  epoxy), with silicone around the cable exit.
- Print the body upright (flange on the bed) and the lid flat (lip up), no supports.

Test the switch through the touch wall with the fob before sealing the lid: GPIO33
should read LOW with the fob held against it. Wiring and firmware behaviour are in the
main [README](../README.md#why-the-nfc-reader-was-replaced).

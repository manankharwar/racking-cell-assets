# racking-cell-assets

Sheet-metal part models (USD) for a simulated anodizing racking cell (Isaac Sim via Viam).

| Part | What it is | Size (mm) |
|---|---|---|
| `u50`, `u70` | U-channel, two 40 mm walls, a 12 mm hanging hole at each end of each wall | 50 x 40, 70 x 50 |
| `l50`, `l70` | L-bracket, one 40 mm wall with hanging holes, 10 mm mounting hole in the base | 50 x 36, 70 x 42 |
| `hat60` | Hat channel: U-channel with outward bottom flanges and a slot in the base | 60 x 60 |
| `notch62` | Bracket with a corner notch and an off-centre hole in the base | 62 x 44 |
| `tab68` | Bracket whose wall overhangs the base on one side | 68 x 34 |
| `slot64` | U-channel with a long slot through the base | 64 x 46 |

Each part comes in two files:
- `<part>.usda`: rigid body with mass and box colliders (3 mm aluminium), used when the part is loose or hanging.
- `<part>_visual.usda`: same shape with no physics, used while the gripper carries it.

`gen_parts.py` regenerates all of them.

## `parts/v5_2/`

Models added for the V5.2 sim (the V5.1 parts are unchanged and still load from `parts/v5_1/`):
- `body_CHK-4H.usda`: a plain test block with four reference holes, used by the start-of-shift check.
- `body_HSNG-4F.usda`, `done_HSNG-4F.usda`, `cap_HSNG-4F_*.usda`: a generic housing used to demo teaching a new part.

# racking-cell-assets

Sheet-metal part models (USD) for a simulated anodizing racking cell (Isaac Sim via Viam).

| Part | What it is | Size (mm) |
|---|---|---|
| `u50`, `u70` | U-channel, two 40 mm walls, a 12 mm hanging hole at each end of each wall | 50 x 40, 70 x 50 |
| `l50`, `l70` | L-bracket, one 40 mm wall with hanging holes, 10 mm mounting hole in the base | 50 x 36, 70 x 42 |

Each part comes in two files:
- `<part>.usda`: rigid body with mass and box colliders (3 mm aluminium), used when the part is loose or hanging.
- `<part>_visual.usda`: same shape with no physics, used while the gripper carries it.

`gen_parts.py` regenerates all of them.

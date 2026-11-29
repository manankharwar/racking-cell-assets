"""Generate scene/factory_v3.usda: the job-shop anodiser the v3 plug station sits in (visual only, no colliders).

Loaded as its own Viam prop next to plug_station_v3.usda (which holds the station, operator zone, spare-insert
cart and jig bench). Replaces the generic Isaac warehouse: own building shell + its own lights.

Flow, the way a small job anodiser actually moves work:
  GOODS IN (customer totes, west roller door) -> COUNT + CHECK (job board, traveller) -> FIXTURE INSERT library
  -> PLUG STATION (robot; operator loads inserts, refills plug feeders from PLUG STORES) -> JIGGING (operator
  racks plugged parts) -> rack trolleys down the aisle -> LINE LOAD -> tank line under the hoist
  (degrease ... anodize ... PULL DYE-OUT PLUGS ... dye ... seal) -> drying -> UNRACK + DE-PLUG + INSPECT
  -> PACK + DISPATCH (north roller door). Used plugs go to WASH + REUSE.

Isaac world frame, metres, Z up. Robot base at the origin.
"""
import math, os, re

HERE = os.path.dirname(os.path.abspath(__file__))
exec(open(os.path.join(HERE, "_v3_helpers.py")).read())      # W writer (w), MATS, rack, tote, pallet, sign, floor_line ...

MATS.update({
    "Concrete":  ((0.50, 0.50, 0.48), 0.0, 0.92, None),
    "Joint":     ((0.30, 0.30, 0.29), 0.0, 0.95, None),
    "Epoxy":     ((0.33, 0.42, 0.38), 0.0, 0.35, None),
    "Block":     ((0.70, 0.70, 0.67), 0.0, 0.95, None),
    "Clad":      ((0.80, 0.81, 0.80), 0.3, 0.55, None),
    "Roof":      ((0.62, 0.63, 0.63), 0.4, 0.5, None),
    "FrameBlue": ((0.13, 0.24, 0.42), 0.3, 0.5, None),
    "Shutter":   ((0.58, 0.60, 0.62), 0.6, 0.45, None),
    "Glass":     ((0.18, 0.26, 0.30), 0.1, 0.05, None),
    "Lamp":      ((0.95, 0.95, 0.92), 0.0, 0.3, (6.0, 6.0, 5.6)),
    "FireRed":   ((0.75, 0.06, 0.05), 0.2, 0.4, None),
    "SafeGreen": ((0.05, 0.55, 0.20), 0.0, 0.5, None),
    "IBC":       ((0.90, 0.90, 0.86), 0.0, 0.4, None),
    "Fixture":   ((0.16, 0.25, 0.36), 0.3, 0.5, None),
    "HoleDark":  ((0.015, 0.015, 0.015), 0.0, 0.9, None),
    "RedSil":    ((0.85, 0.07, 0.05), 0.0, 0.6, None),
    "BlueSil":   ((0.08, 0.28, 0.90), 0.0, 0.6, None),
    "GreenSil":  ((0.10, 0.60, 0.20), 0.0, 0.6, None),
    "YelSil":    ((0.95, 0.80, 0.10), 0.0, 0.6, None),
    "WhiteSil":  ((0.92, 0.92, 0.90), 0.0, 0.6, None),
    "Whiteboard":((0.96, 0.96, 0.95), 0.0, 0.2, None),
    "Ink":       ((0.05, 0.10, 0.35), 0.0, 0.6, None),
})

X0, X1, Y0, Y1 = -7.5, 7.9, -7.0, 9.2        # building interior
EAVE, RIDGE = 5.5, 6.6
YM = (Y0 + Y1) / 2

def bx(x0, y0, z0, x1, y1, z1, mat, q=None):
    w.box(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (abs(x1 - x0), abs(y1 - y0), abs(z1 - z0)), mat, q=q)

def legs(cx, cy, sx, sy, h, mat="Galv", t=0.04):
    for dx in (-1, 1):
        for dy in (-1, 1):
            w.box((cx + dx * (sx / 2 - t / 2), cy + dy * (sy / 2 - t / 2), h / 2), (t, t, h), mat)

def zone(x0, y0, x1, y1, mat="FloorYel", wd=0.06):
    for a, b in (((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))):
        floor_line(a, b, wd, mat)

# ================================================================== 1. building shell
w.open("Building")
bx(X0 - 0.4, Y0 - 0.4, -0.30, X1 + 0.4, Y1 + 0.4, 0.0, "Concrete")                    # slab
for x in range(-6, 8, 4):                                                                # saw-cut joints
    floor_line((x + 0.5, Y0), (x + 0.5, Y1), 0.012, "Joint")
for y in range(-5, 9, 4):
    floor_line((X0, y + 0.0), (X1, y + 0.0), 0.012, "Joint")

def wall(xa, ya, xb, yb, gaps=()):
    """Blockwork to 2.4 m, cladding above to the eaves; gaps = [(u0, u1, top_z)] openings along the wall."""
    along_x = abs(xb - xa) > abs(yb - ya)
    L = abs(xb - xa) if along_x else abs(yb - ya)
    cuts = sorted(gaps)
    segs, u = [], 0.0
    for g0, g1, gz in cuts:
        segs.append((u, g0, 0.0)); segs.append((g0, g1, gz)); u = g1
    segs.append((u, L, 0.0))
    for u0, u1, zlo in segs:
        if u1 - u0 < 1e-6: continue
        def P(uu): return (xa + uu, ya) if along_x else (xa, ya + uu)
        (ax, ay), (cx, cy) = P(u0), P(u1)
        t = 0.2
        if along_x:
            if zlo < 2.4: bx(ax, ay - t / 2, max(zlo, 0), cx, ay + t / 2, 2.4, "Block")
            bx(ax, ay - t / 2, max(2.4, zlo), cx, ay + t / 2, EAVE, "Clad")
        else:
            if zlo < 2.4: bx(ax - t / 2, ay, max(zlo, 0), ax + t / 2, cy, 2.4, "Block")
            bx(ax - t / 2, ay, max(2.4, zlo), ax + t / 2, cy, EAVE, "Clad")
    # sheeting rails inside
    for z in (3.3, 4.4):
        if along_x: bx(xa, ya - 0.12, z, xb, ya + 0.12 * 0 + 0.0, z + 0.08, "Galv") if False else w.box(((xa + xb) / 2, ya + (0.12 if ya < 0 else -0.12), z), (L, 0.05, 0.08), "Galv")
        else: w.box((xa + (0.12 if xa < 0 else -0.12), (ya + yb) / 2, z), (0.05, L, 0.08), "Galv")

# west wall: goods-in roller door y 2.0..5.6 ; east wall: personnel door ; north wall: dispatch roller door x 2.6..5.8
wall(X0, Y0, X0, Y1, gaps=[(2.0 - Y0, 5.6 - Y0, 4.0)])
wall(X1, Y0, X1, Y1, gaps=[(1.0 - Y0, 2.0 - Y0, 2.2)])
wall(X0, Y0, X1, Y0)
wall(X0, Y1, X1, Y1, gaps=[(2.6 - X0, 5.8 - X0, 4.0)])
# gable infill above the eaves (east/west), as stepped cladding
for x in (X0, X1):
    for i in range(10):
        f = i / 10
        h = (RIDGE - EAVE) * (1 - abs((Y0 + (Y1 - Y0) * (i + 0.5) / 10) - YM) / (YM - Y0))
        w.box((x, Y0 + (Y1 - Y0) * (i + 0.5) / 10, EAVE + h / 2), (0.2, (Y1 - Y0) / 10, max(h, 0.01)), "Clad")
# roller shutters (closed, slatted)
def shutter(c, along, width, top):
    for k in range(int(top / 0.1)):
        z = 0.05 + k * 0.1
        if along == "y": w.box((c[0], c[1], z), (0.06, width, 0.085), "Shutter")
        else: w.box((c[0], c[1], z), (width, 0.06, 0.085), "Shutter")
    if along == "y": w.box((c[0] + 0.15 * (1 if c[0] < 0 else -1), c[1], top + 0.25), (0.35, width + 0.3, 0.5), "Galv")
    else: w.box((c[0], c[1] - 0.15, top + 0.25), (width + 0.3, 0.35, 0.5), "Galv")
shutter((X0 + 0.05, 3.8), "y", 3.6, 4.0)
shutter((4.2, Y1 - 0.05), "x", 3.2, 4.0)
bx(X1 - 0.02, 1.0, 0.0, X1 + 0.02, 2.0, 2.2, "FrameBlue")                                # personnel door
w.box((X1 - 0.05, 1.85, 1.0), (0.04, 0.12, 0.03), "Galv")
# yellow bollards at the doors
for y in (1.8, 5.8):
    w.cyl((X0 + 0.35, y, 0.55), 0.08, 1.1, "Yellow")
for x in (2.4, 6.0):
    w.cyl((x, Y1 - 0.35, 0.55), 0.08, 1.1, "Yellow")

# portal frames (span along y), purlins, roof with roof-light strips
slope = math.atan2(RIDGE - EAVE, YM - Y0)
for x in (-5.5, -1.5, 2.5, 6.5):
    for y in (Y0 + 0.15, Y1 - 0.15):
        w.box((x, y, EAVE / 2), (0.30, 0.22, EAVE), "FrameBlue")
        w.box((x, y, 0.01), (0.5, 0.45, 0.02), "Steel")
    for sgn, y0_ in ((1, Y0), (-1, Y1)):
        L = math.hypot(YM - y0_, RIDGE - EAVE)
        w.box((x, (y0_ + YM) / 2, (EAVE + RIDGE) / 2 - 0.2), (0.22, L, 0.45), "FrameBlue", q=qx(sgn * -slope) if sgn > 0 else qx(slope))
    w.cyl((x + 0.16, Y0 + 2.2, 1.1), 0.09, 0.5, "FireRed")                               # extinguisher on each south column
for i in range(9):                                                                       # purlins
    f = (i + 0.5) / 9
    for y0_ in (Y0, Y1):
        y = y0_ + (YM - y0_) * f
        z = EAVE + (RIDGE - EAVE) * f + 0.05
        w.box(((X0 + X1) / 2, y, z), (X1 - X0, 0.06, 0.18), "Galv")
for y0_, sg in ((Y0, 1), (Y1, -1)):                                                      # roof sheets, gaps = roof lights
    n = 9
    for i in range(n):
        if i in (2, 5): continue
        f0, f1 = i / n, (i + 1) / n
        ya, yb = y0_ + (YM - y0_) * f0, y0_ + (YM - y0_) * f1
        za, zb = EAVE + (RIDGE - EAVE) * f0 + 0.16, EAVE + (RIDGE - EAVE) * f1 + 0.16
        L = math.hypot(yb - ya, zb - za)
        w.box(((X0 + X1) / 2, (ya + yb) / 2, (za + zb) / 2), (X1 - X0 + 0.6, L + 0.02, 0.04), "Roof",
              q=qx(-slope) if sg > 0 else qx(slope))

# high-bay light fittings (the actual lights are UsdLux, appended at the end)
LIGHTS = [(x, y) for x in (-5.5, -1.5, 2.5, 6.5) for y in (-5.0, -1.2, 3.0, 7.0)]
LIGHTS = [(x + 2.0 if x < 7 else x, y) for x, y in LIGHTS]
for x, y in LIGHTS:
    w.box((x, y, 4.88), (0.55, 0.55, 0.08), "CabDark")
    w.box((x, y, 4.835), (0.50, 0.50, 0.01), "Lamp")
    w.cyl((x, y, (4.92 + 5.6) / 2), 0.008, 0.68, "Steel")
# cable tray along the building
w.box((0.0, Y0 + 0.6, 4.2), (X1 - X0 - 1.0, 0.3, 0.06), "Galv")
w.close()

# ================================================================== 2. support spaces
w.open("Support")
# office + QA room, south-west corner (glazed)
OX0, OX1, OY0, OY1 = X0, -4.3, Y0, -4.0
for (a, b) in (((OX1, OY0), (OX1, OY1)), ((OX0, OY1), (OX1, OY1))):
    along_x = abs(b[0] - a[0]) > 1e-6
    L = abs(b[0] - a[0]) if along_x else abs(b[1] - a[1])
    c = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
    s = (L, 0.12) if along_x else (0.12, L)
    w.box((c[0], c[1], 0.5), (*s, 1.0), "Block")
    w.box((c[0], c[1], 1.75), (s[0] * (0.98 if along_x else 1), s[1] * (1 if along_x else 0.98), 1.5) if False else (*((L * 0.98, 0.03) if along_x else (0.03, L * 0.98)), 1.5), "Glass")
    w.box((c[0], c[1], 2.6), (*s, 0.2), "Clad")
w.box(((OX0 + OX1) / 2, (OY0 + OY1) / 2, 2.72), (OX1 - OX0, OY1 - OY0, 0.05), "Clad")
w.box((OX1 - 0.02, -4.6, 1.0), (0.06, 0.9, 2.0), "FrameBlue")                            # door
w.box((-5.6, -5.4, 0.74), (1.6, 0.75, 0.04), "Wood"); legs(-5.6, -5.4, 1.6, 0.75, 0.72)
w.box((-5.6, -5.15, 1.0), (0.55, 0.03, 0.34), "CabDark"); w.box((-5.6, -5.17, 1.0), (0.5, 0.005, 0.29), "Screen")
w.box((-6.9, -6.3, 0.9), (0.5, 0.6, 1.8), "Cabinet")                                    # QA cabinet
sign(["OFFICE + QA"], (OX1 + 0.08, -5.4, 2.35), yaw=math.pi, pix=0.014)
# compressor + air dryer
w.box((-6.7, -2.6, 0.55), (1.0, 0.7, 1.1), "FrameBlue"); w.cyl((-6.7, -1.7, 0.6), 0.3, 1.2, "Steel")
sign(["AIR"], (-6.15, -2.6, 1.35), yaw=math.pi, pix=0.012)
# electrical distribution board on the south wall
w.box((-2.0, Y0 + 0.2, 1.4), (1.2, 0.25, 1.6), "Cabinet"); w.box((-2.0, Y0 + 0.33, 1.8), (0.3, 0.005, 0.15), "FireRed")
sign(["MAIN BOARD"], (-2.0, Y0 + 0.34, 2.45), yaw=-math.pi / 2, pix=0.010)
# PPE station + SDS board by the line
PX = 3.6
w.box((PX, Y0 + 0.13, 1.4), (1.6, 0.04, 1.0), "Wood")
for i in range(4):
    w.box((PX - 0.6 + 0.4 * i, Y0 + 0.2, 1.25), (0.32, 0.03, 0.7), "Yellow" if i % 2 == 0 else "Rubber")   # aprons
for i in range(3):
    w.box((PX - 0.4 + 0.4 * i, Y0 + 0.22, 1.78), (0.22, 0.02, 0.18), "Glass")                            # face shields
sign(["ACID PPE", "APRON GLOVES SHIELD"], (PX, Y0 + 0.17, 2.25), yaw=-math.pi / 2, pix=0.010, board="SafeGreen")
sign(["SDS"], (PX + 1.3, Y0 + 0.17, 1.5), yaw=-math.pi / 2, pix=0.016)
# emergency shower + eyewash at both ends of the line
for ex, ey in ((1.95, -6.25), (1.95, 6.0)):
    w.cyl((ex, ey, 1.15), 0.03, 2.3, "SafeGreen")
    w.cyl((ex, ey + 0.25, 2.25), 0.15, 0.06, "SafeGreen")
    w.box((ex, ey + 0.12, 2.28), (0.04, 0.25, 0.04), "SafeGreen")
    w.cyl((ex, ey + 0.2, 1.0), 0.12, 0.05, "SafeGreen")
    sign(["EYEWASH", "SHOWER"], (ex - 0.1, ey, 2.6), yaw=0.0, pix=0.009, board="SafeGreen")
# chemical store: IBCs in a bund tray
bx(5.3, -6.7, 0.0, 7.5, -5.0, 0.12, "Yellow")
for ix, lbl in ((5.9, ["SULFURIC", "ACID"]), (6.95, ["CAUSTIC", "SODA"])):
    bx(ix - 0.5, -6.4, 0.12, ix + 0.5, -5.3, 1.25, "IBC")
    for k in range(5):
        w.box((ix, -5.28, 0.25 + 0.22 * k), (1.02, 0.02, 0.02), "Galv")
    sign(lbl, (ix, -5.26, 0.8), yaw=-math.pi / 2, pix=0.012, board="Label", ink="FloorBlk")
sign(["CHEMICAL STORE"], (6.4, -6.95, 2.1), yaw=-math.pi / 2, pix=0.012, board="Yellow", ink="FloorBlk")
w.close()

# ================================================================== 3. front of the flow: goods in -> count -> inserts -> plug stores
w.open("FrontOfFlow")
# goods in (west roller door): customer pallets with totes and cartons, each tote with a paper traveller
zone(-7.1, 1.9, -4.3, 5.7)
pallet(-5.9, 2.8); pallet(-5.9, 4.5, 0.0)
for i, (dx, dy) in enumerate([(-0.3, -0.25), (0.3, -0.25), (-0.3, 0.25), (0.3, 0.25)]):
    tote(-5.9 + dx, 2.8 + dy, 0.145, "ToteBlue", fill=(i < 3))
    w.box((-5.9 + dx - 0.301, 2.8 + dy, 0.30), (0.004, 0.12, 0.08), "Label")
for dx in (-0.3, 0.3):
    for dy in (-0.25, 0.25):
        w.box((-5.9 + dx, 4.5 + dy, 0.40), (0.56, 0.46, 0.52), "Card")
        w.box((-5.9 + dx - 0.281, 4.5 + dy, 0.45), (0.003, 0.18, 0.10), "Label")
w.open("jack", (-4.9, 3.6, 0), qz(2.6), "Yellow")
for s_ in (1, -1): w.box((0.5, s_ * 0.17, 0.05), (1.1, 0.16, 0.05))
w.box((-0.1, 0, 0.25), (0.25, 0.5, 0.4)); w.box((-0.3, 0, 0.75), (0.04, 0.04, 1.0), "Steel", q=qy(-0.35))
w.close()
sign(["GOODS IN", "CUSTOMER PARTS"], (X0 + 0.13, 6.4, 2.2), yaw=math.pi, pix=0.016)
# count + check bench with job board
CBX, CBY = -3.5, 4.7
w.box((CBX, CBY, 0.88), (1.8, 0.75, 0.04), "Wood"); legs(CBX, CBY, 1.8, 0.75, 0.86)
w.box((CBX - 0.55, CBY + 0.1, 0.93), (0.35, 0.30, 0.06), "Cabinet")                     # counting scale
w.box((CBX - 0.55, CBY - 0.08, 0.98), (0.12, 0.01, 0.06), "Screen")
w.box((CBX + 0.15, CBY + 0.22, 1.1), (0.5, 0.03, 0.32), "CabDark"); w.box((CBX + 0.15, CBY + 0.20, 1.1), (0.46, 0.005, 0.28), "Screen")
w.box((CBX + 0.6, CBY + 0.15, 0.96), (0.2, 0.25, 0.12), "Cabinet")                      # label printer
tote(CBX - 0.2, CBY - 0.05, 0.90, "ToteGrey")
# job board (whiteboard on a stand) facing the floor
JBX, JBY = -2.0, 5.6
for dx in (-0.85, 0.85):
    w.box((JBX + dx, JBY, 1.0), (0.04, 0.04, 2.0), "Galv")
w.box((JBX, JBY, 1.45), (1.8, 0.03, 1.0), "Whiteboard")
sign(["JOBS TODAY", "4471 FLNG-90  X300  BLACK", "4472 BRKT-120 X120 CLEAR", "4475 MANI-80   X40 RED",
      "4476 NEW PART - QUOTE"], (JBX, JBY - 0.03, 1.45), yaw=-math.pi / 2, pix=0.0075, board="Whiteboard", ink="Ink")
sign(["COUNT + CHECK"], (CBX, CBY + 0.42, 1.95), yaw=-math.pi / 2, pix=0.013)
w.box((CBX, CBY + 0.42, 1.55), (0.03, 0.03, 0.8), "Galv")
# fixture insert library: one insert per part family, operator swaps them in
def insert_plate(c, slots=4):
    w.box(c, (0.56, 0.36, 0.03), "Fixture")
    for i in range(slots):
        dx, dy = (-0.14 if i % 2 == 0 else 0.14), (-0.08 if i < 2 else 0.08)
        w.box((c[0] + dx, c[1] + dy, c[2] + 0.016), (0.16, 0.10, 0.003), "HoleDark")
IX, IY = -3.0, -0.9
for z in (0.3, 0.75, 1.2, 1.65):
    w.box((IX, IY, z), (0.6, 1.25, 0.03), "Galv")
    for j, dy in enumerate((-0.32, 0.32)):
        insert_plate((IX, IY + dy, z + 0.03))
legs(IX, IY, 0.6, 1.25, 1.9, "FrameBlue", 0.05)
for k, lbl in enumerate(["BRKT", "FLNG", "MANI", "NEW"]):
    sign([lbl], (IX + 0.32, IY, 0.42 + 0.45 * k), yaw=0.0, pix=0.007, board="Label", ink="FloorBlk")
sign(["FIXTURE INSERTS", "ONE PER PART FAMILY"], (IX + 0.33, IY, 2.15), yaw=0.0, pix=0.010)
# plug stores: bins of plugs and caps by size and colour, bags on top, wash + reuse bin
SX, SY = -3.0, -2.75
for z in (0.3, 0.75, 1.2, 1.65):
    w.box((SX, SY, z), (0.6, 1.25, 0.03), "Galv")
legs(SX, SY, 0.6, 1.25, 1.9, "FrameBlue", 0.05)
mats = ["RedSil", "BlueSil", "GreenSil", "YelSil", "WhiteSil"]
for r, z in enumerate((0.3, 0.75, 1.2)):
    for j in range(4):
        y = SY - 0.45 + 0.3 * j
        m = mats[(r * 4 + j) % 5]
        bx(SX - 0.2, y - 0.12, z + 0.015, SX + 0.2, y + 0.12, z + 0.17, "ToteBlue")
        for t in range(5):
            w.cyl((SX - 0.12 + 0.06 * t, y + (0.04 if t % 2 else -0.04), z + 0.17), 0.012, 0.012, m)
        w.box((SX + 0.205, y, z + 0.09), (0.004, 0.14, 0.05), "Label")
for j in range(5):
    w.box((SX, SY - 0.48 + 0.24 * j, 1.72), (0.4, 0.18, 0.08), "Card")
sign(["PLUGS + CAPS", "REFILL FEEDERS HERE"], (SX + 0.33, SY, 2.15), yaw=0.0, pix=0.010)
w.cyl((-2.2, -3.75, 0.3), 0.22, 0.6, "ToteGrey")                                         # wash + reuse bin
sign(["WASH + REUSE"], (-2.2, -3.75, 0.75), yaw=0.0, pix=0.007, board="Label", ink="FloorBlk")
w.close()

# ================================================================== 4. after the station: jigging -> rack trolleys -> line load
def floor_trolley(x, y, filled=True, k=0, rows=(0, 1, 2), yaw=0.0):
    """Rack trolley: castor base, two uprights, top bar; titanium rack hung from it."""
    q = qz(yaw)
    w.open("rack_trolley", (x, y, 0), q, "Steel")
    w.box((0, 0, 0.16), (0.55, 1.35, 0.05))
    for dy in (-0.62, 0.62):
        w.box((0, dy, 1.0), (0.05, 0.05, 1.7))
        w.box((0, dy, 0.16), (0.6, 0.06, 0.05))
        for dx in (-0.26, 0.26):
            w.cyl((dx, dy, 0.06), 0.06, 0.04, "Rubber", axis="X")
    w.box((0, 0, 1.86), (0.06, 1.35, 0.06))
    w.close()
    return rack((x, y, 1.15), yaw=yaw, filled_rows=rows if filled else (), hanger_to=1.84 - 1.15, start=k)

w.open("Jigging")
kk = floor_trolley(1.6, 0.1, True, 0, rows=(0,))                                         # being loaded at the jig bench
w.close()
w.open("RackAisle")
for x in (1.2, 2.0):
    floor_line((x, -5.7), (x, -0.65), 0.07, "FloorYel")
for y in (-1.0, -2.4, -3.8, -5.2):
    chevron(1.6, y + 0.35, -math.pi / 2)
for y in (-1.7, -3.05):
    kk = floor_trolley(1.6, y, True, kk)
sign(["RACKS TO LINE"], (1.25, -0.75, 2.3), yaw=0.0, pix=0.012)
w.close()

# ================================================================== 5. the line and everything after it (same line as the v1 shop)
src = open(os.path.join(HERE, "gen_factory.py")).read()
a = src.index("# ---- 5. flight-bar load station")
fb = src.index("# ---- signage: 5x7 block font")
b = src.index("# ---- 11. incoming")
chunk = src[a:fb] + src[src.index("# ---- 6. anodize tank line"):b]
chunk = chunk.replace('sign(["UNRACK", "+ INSPECT"]', 'sign(["UNRACK", "DE-PLUG", "INSPECT"]')
YB, k = -5.1, kk
exec(chunk)
# bund kerb + epoxy floor around the tanks
bx(2.2, -6.3, 0.0, 5.05, 5.95, 0.004, "Epoxy")
for (p, q_) in (((2.2, -6.3), (5.05, -6.3)), ((5.05, -6.3), (5.05, 5.95)), ((5.05, 5.95), (2.2, 5.95)), ((2.2, 5.95), (2.2, -6.3))):
    c = ((p[0] + q_[0]) / 2, (p[1] + q_[1]) / 2)
    L = math.hypot(q_[0] - p[0], q_[1] - p[1])
    w.box((c[0], c[1], 0.06), (L if abs(q_[0] - p[0]) > 0 else 0.12, 0.12 if abs(q_[0] - p[0]) > 0 else L, 0.12), "Yellow")
w.box((1.95, -5.1, 0.06), (0.5, 0.9, 0.12), "Steel", q=qy(0.0))                           # ramp over the kerb at line load
# pull the dye-out plugs before the dye tanks (recipe marks them)
w.open("PullBeforeDye")
PBX, PBY = 1.95, 3.6
w.box((PBX, PBY, 0.88), (0.5, 0.6, 0.03), "BlackAnod"); legs(PBX, PBY, 0.5, 0.6, 0.87, "Alu")
bx(PBX - 0.18, PBY - 0.22, 0.895, PBX + 0.18, PBY + 0.02, 0.95, "ToteGrey")
for t in range(9):
    w.cyl((PBX - 0.13 + 0.033 * t, PBY - 0.1 + (0.05 if t % 2 else -0.05), 0.95), 0.0065, 0.008, "RedSil")
w.box((PBX + 0.05, PBY + 0.16, 0.92), (0.24, 0.17, 0.006), "Label")                     # traveller sheet
sign(["PULL MARKED PLUGS", "BEFORE DYE"], (PBX + 0.25, PBY, 1.55), yaw=0.0, pix=0.010)
w.box((PBX + 0.25, PBY, 1.2), (0.03, 0.03, 0.5), "Galv")
w.close()
# used plugs from de-plugging go back to wash + reuse
tote(1.85, 7.65, 0.0, "ToteGrey", fill=False)
for t in range(10):
    w.cyl((1.7 + 0.03 * t, 7.65 + (0.05 if t % 2 else -0.05), 0.03), 0.0065, 0.008, "RedSil" if t % 3 else "BlueSil")
sign(["USED PLUGS", "TO WASH"], (1.5, 7.65, 0.6), yaw=0.0, pix=0.007, board="Label", ink="FloorBlk")

# ================================================================== 6. flow arrows on the floor
w.open("FlowArrows")
for x in (-4.0, -3.2):
    chevron(x, 2.4, 0.0)
for y in (1.6, 0.9):
    chevron(-2.2, y, -math.pi / 2)
for x in (0.95, 1.05):
    pass
sign(["SITE: SMALL JOB-SHOP ANODISER", "TYPE II + III  |  HIGH MIX  LOW VOLUME"], (-6.9, -0.5, 3.4), yaw=math.pi, pix=0.014)
w.close()

# ================================================================== 7. lights (UsdLux)
w.line('def DomeLight "SkyFill"')
w.line("{")
w.line("    float inputs:intensity = 300")
w.line("    float intensity = 300")
w.line("}")
for i, (x, y) in enumerate(LIGHTS):
    w.line(f'def RectLight "HighBay_{i}"')
    w.line("{")
    for nm, v in (("intensity", 30000), ("width", 0.5), ("height", 0.5)):
        w.line(f"    float inputs:{nm} = {v}")
        w.line(f"    float {nm} = {v}")
    w.line("    float inputs:colorTemperature = 4800")
    w.line("    bool inputs:enableColorTemperature = 1")
    w.line(f"    double3 xformOp:translate = ({x}, {y}, 4.82)")
    w.line('    uniform token[] xformOpOrder = ["xformOp:translate"]')
    w.line("}")
# the station's ring light under the vision camera (keeps the top image the same whatever the shop lighting)
w.line('def DiskLight "StationRingLight"')
w.line("{")
for nm, v in (("intensity", 25000), ("radius", 0.08)):
    w.line(f"    float inputs:{nm} = {v}")
    w.line(f"    float {nm} = {v}")
w.line("    double3 xformOp:translate = (-0.04, 0.44, 1.69)")
w.line('    uniform token[] xformOpOrder = ["xformOp:translate"]')
w.line("}")

out = os.path.join(HERE, "factory_v3.usda")
open(out, "w").write(w.text())
print(out, os.path.getsize(out) // 1024, "KB,", w.n, "prims")

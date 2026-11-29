"""Generate the v3 plugging station assets (visual only, no colliders).

Writes:
  scene/plug_station_v3.usda   the station and its surroundings
  parts/v3/<PART>.usda         the three test parts (plate + dark hole discs)
  parts/v3/plug_S.usda, plug_L.usda   silicone plugs (origin = bottom of the cap)

v3 idea: a standard rolling station that sits beside the jigging bench, not in the line.
Same box at every shop; only the fixture insert and the part recipes change. One operator
works beside it (loads the next fixture insert, refills plugs, jigs finished parts).
Isaac world frame, metres, Z up. Robot base at the origin on a 0.75 m pedestal.
"""
import json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
exec(open(os.path.join(HERE, "_v3_helpers.py")).read())      # W writer, MATS, qz, floor_line, tote, rack, sign ...

MATS.update({
    "PartAlu":   ((0.86, 0.87, 0.89), 0.45, 0.42, None),
    "HoleDark":  ((0.015, 0.015, 0.015), 0.0, 0.9, None),
    "RedSil":    ((0.85, 0.07, 0.05), 0.0, 0.6, None),
    "BlueSil":   ((0.08, 0.28, 0.90), 0.0, 0.6, None),
    "Fixture":   ((0.16, 0.25, 0.36), 0.3, 0.5, None),
    "RingLight": ((0.9, 0.9, 0.9), 0.0, 0.3, (2.0, 2.0, 2.0)),
    "RejectRed": ((0.70, 0.08, 0.06), 0.0, 0.5, None),
})
R = json.load(open(os.path.join(HERE, "..", "parts", "v3", "recipes.json")))
OUT_PARTS = os.path.join(HERE, "..", "parts", "v3")
TOP = 0.75                                  # table top

def ring(cx, cy, r, mat, dashed=False, n=48, wdt=0.05):
    for i in range(n):
        if dashed and i % 2: continue
        a0, a1 = 2 * math.pi * i / n, 2 * math.pi * (i + 1) / n
        floor_line((cx + r * math.cos(a0), cy + r * math.sin(a0)), (cx + r * math.cos(a1), cy + r * math.sin(a1)), wdt, mat)

# ------------------------------------------------------------------ part and plug geometry
def draw_part(pn, at=(0, 0, 0), yaw=0.0, plugged=False):
    p = R["parts"][pn]
    sx, sy, sz = p["size"]
    w.open("part_" + pn.replace("-", "_"), at, qz(yaw) if yaw else None)
    if p["shape"] == "box":
        w.box((0, 0, sz / 2), (sx, sy, sz), "PartAlu")
    else:
        w.cyl((0, 0, sz / 2), sx / 2, sz, "PartAlu")
    for h in p["holes"]:
        w.cyl((h["x"], h["y"], sz + 0.0003), h["d"] / 2, 0.0006, "HoleDark")
        if plugged:
            draw_plug(h["plug"], (h["x"], h["y"], sz + 0.0002))
    w.close()

def draw_plug(size, at=(0, 0, 0)):
    g = R["plugs"][size]
    mat = "RedSil" if g["color"] == "red" else "BlueSil"
    w.open("plug_" + size, at)
    w.cyl((0, 0, g["cap_h"] / 2), g["cap_r"], g["cap_h"], mat)
    w.cyl((0, 0, -g["shank_h"] / 2), g["shank_r"], g["shank_h"], mat)
    w.cyl((0, 0, g["cap_h"] + 0.003), g["cap_r"] * 0.45, 0.006, mat)          # pull tab the gripper holds
    w.close()

def write(path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    open(path, "w").write(w.text())

# standalone part / plug files (used as Viam props the script moves)
for pn in R["parts"]:
    w = W(); draw_part(pn); write(os.path.join(OUT_PARTS, pn + ".usda"))
for s in R["plugs"]:
    w = W(); draw_plug(s); write(os.path.join(OUT_PARTS, f"plug_{s}.usda"))

# ================================================================== STATION SCENE
w = W()
X0, X1, Y0, Y1 = -0.46, 0.64, -0.34, 0.80          # rolling base footprint

# ---- 1. rolling base: cabinet, table top, casters, docking plate ------------------------
w.open("PlugStation")
w.box(((X0 + X1) / 2, (Y0 + Y1) / 2, 0.44), (X1 - X0 - 0.04, Y1 - Y0 - 0.04, 0.56), "Cabinet")
w.box(((X0 + X1) / 2, (Y0 + Y1) / 2, TOP - 0.015), (X1 - X0, Y1 - Y0, 0.03), "CabDark")
for y in (Y0 + 0.02, Y1 - 0.02):
    w.box(((X0 + X1) / 2, y, 0.15), (X1 - X0, 0.04, 0.04), "Steel")
for x in (X0 + 0.02, X1 - 0.02):
    w.box((x, (Y0 + Y1) / 2, 0.15), (0.04, Y1 - Y0, 0.04), "Steel")
for x in (X0 + 0.06, X1 - 0.06):
    for y in (Y0 + 0.06, Y1 - 0.06):
        w.box((x, y, 0.11), (0.06, 0.06, 0.03), "Steel")
        w.cyl((x, y, 0.055), 0.05, 0.035, "Rubber", axis="Y")
        w.box((x + 0.07, y, 0.04), (0.04, 0.04, 0.08), "Galv")          # levelling foot
# drawer fronts on the operator side (controller, PC, plug stock)
for i, x in enumerate((-0.30, 0.05, 0.40)):
    w.box((x, Y1 - 0.015, 0.50), (0.30, 0.01, 0.20), "Cabinet")
    w.box((x, Y1 - 0.005, 0.57), (0.12, 0.012, 0.015), "Galv")
# floor docking plate at the back: the station rolls in and locks here
w.box(((X0 + X1) / 2, Y0 - 0.10, 0.004), (0.50, 0.14, 0.008), "Steel")
w.box(((X0 + X1) / 2, Y0 - 0.04, 0.03), (0.10, 0.04, 0.05), "Yellow")

# ---- 2. fixture insert (swaps per part family) -----------------------------------------
FZ = R["fixture"]["top_z"]
w.box((-0.04, 0.47, (TOP + FZ) / 2), (0.56, 0.36, FZ - TOP), "Fixture")
for x in (-0.31, 0.23):
    for y in (0.30, 0.64):
        w.cyl((x, y, FZ + 0.004), 0.006, 0.008, "Galv")                   # locating pins
w.box((-0.04, 0.47 + 0.19, FZ - 0.005), (0.10, 0.02, 0.02), "Galv")     # handle
for s in R["fixture"]["slots"]:
    sx, sy, _ = R["parts"][s["part"]]["size"]
    x, y = s["xy"]
    rim = 0.012
    for dx, dy, lx, ly in ((0, sy / 2 + rim, sx + 2 * rim, 0.004), (0, -sy / 2 - rim, sx + 2 * rim, 0.004),
                           (sx / 2 + rim, 0, 0.004, sy + 2 * rim), (-sx / 2 - rim, 0, 0.004, sy + 2 * rim)):
        w.box((x + dx, y + dy, FZ + 0.002), (lx, ly, 0.004), "Galv")   # pocket rim

# ---- 3. camera mast with ring light, stack light ---------------------------------------
MX, MY = -0.43, 0.47
w.box((MX, MY, (TOP + 1.80) / 2), (0.05, 0.05, 1.80 - TOP), "Steel")
w.box(((MX - 0.04) / 2, 0.45, 1.78), (abs(MX) + 0.08, 0.04, 0.04), "Steel")
w.box((-0.04, 0.44, 1.735), (0.07, 0.09, 0.05), "CabDark")             # camera
for i in range(16):
    a = 2 * math.pi * i / 16
    w.box((-0.04 + 0.075 * math.cos(a), 0.44 + 0.075 * math.sin(a), 1.705), (0.03, 0.03, 0.008), "RingLight", q=qz(a))
for k, m in enumerate(("LightRed", "LightAmb", "LightGrn")):
    w.cyl((MX, MY, 1.84 + 0.05 * k), 0.03, 0.045, m)

# ---- 4. plug feeders: small (red) and large (blue), each ends in a pick nest --------------
NESTS = {"S": (0.33, 0.25), "L": (0.33, 0.10)}
BOWLS = {"S": (0.53, 0.38), "L": (0.53, 0.02)}
for s in ("S", "L"):
    bx, by = BOWLS[s]
    nx, ny = NESTS[s]
    w.cyl((bx, by, TOP + 0.06), 0.035, 0.12, "Steel")                       # drive base
    w.cyl((bx, by, TOP + 0.15), 0.095, 0.07, "Galv")                        # bowl
    w.cyl((bx, by, TOP + 0.186), 0.088, 0.003, "Steel")
    mat = "RedSil" if s == "S" else "BlueSil"
    for i in range(22):                                                  # loose plugs in the bowl
        a, r = 2.4 * i, 0.02 + 0.06 * ((i * 37) % 11) / 11
        w.cyl((bx + r * math.cos(a), by + r * math.sin(a), TOP + 0.19 + 0.004 * (i % 3)), R["plugs"][s]["cap_r"], 0.006, mat)
    # track from bowl rim down to the nest
    L = math.hypot(nx - bx, ny - by)
    yaw = math.atan2(ny - by, nx - bx)
    w.box(((bx + nx) / 2, (by + ny) / 2, TOP + 0.10), (L, 0.025, 0.012), "Galv", q=qz(yaw))
    w.box((nx, ny, (TOP + 0.80) / 2), (0.05, 0.05, 0.80 - TOP), "Steel")      # nest block, top at z 0.80
    w.box((nx, ny, 0.80 - 0.002), (0.05, 0.05, 0.004), "Yellow")
    w.cyl((nx, ny, 0.80 + 0.0005), R["plugs"][s]["shank_r"] + 0.001, 0.001, "HoleDark")

# ---- 5. reject chute and bin -------------------------------------------------------------
RJ = (0.30, -0.14)
w.box((RJ[0], RJ[1], TOP + 0.004), (0.14, 0.12, 0.008), "RejectRed")
for dx, dy, lx, ly in ((0, 0.06, 0.14, 0.006), (0, -0.06, 0.14, 0.006), (0.07, 0, 0.006, 0.12), (-0.07, 0, 0.006, 0.12)):
    w.box((RJ[0] + dx, RJ[1] + dy, TOP + 0.04), (lx, ly, 0.08), "RejectRed")

# ---- 6. operator side: HMI, e-stop, scanners, 4G modem -----------------------------------
w.box((0.74, 0.70, 0.95), (0.04, 0.04, 0.45), "Steel")                 # HMI on a post at the front-right corner
w.box((0.74, 0.72, 1.20), (0.30, 0.03, 0.20), "CabDark", q=qz(-0.5))
w.box((0.746, 0.733, 1.20), (0.27, 0.004, 0.17), "Screen", q=qz(-0.5))
w.box((0.50, Y1 + 0.02, TOP - 0.03), (0.08, 0.04, 0.06), "Yellow")     # e-stop housing
w.cyl((0.50, Y1 + 0.045, TOP - 0.03), 0.022, 0.025, "LightRed", axis="Y")
for x in (X0 + 0.05, X1 - 0.05):
    w.box((x, Y1 + 0.03, 0.22), (0.08, 0.06, 0.08), "Yellow")           # floor-level area scanners
    w.box((x, Y1 + 0.061, 0.22), (0.06, 0.004, 0.02), "CabDark")
w.box((X0 - 0.03, -0.20, 0.62), (0.03, 0.14, 0.10), "CabDark")         # 4G/5G modem
for dy in (-0.04, 0.04):
    w.box((X0 - 0.03, -0.20 + dy, 0.74), (0.012, 0.012, 0.14), "Rubber")
w.close()

# ---- 7. floor: operator zone in front (robot slows / pauses), station outline -------------
w.open("Floor")
for p0, p1 in [((X0 - 0.15, Y0 - 0.20), (X1 + 0.15, Y0 - 0.20)), ((X1 + 0.15, Y0 - 0.20), (X1 + 0.15, Y1 + 0.10)),
               ((X1 + 0.15, Y1 + 0.10), (X0 - 0.15, Y1 + 0.10)), ((X0 - 0.15, Y1 + 0.10), (X0 - 0.15, Y0 - 0.20))]:
    floor_line(p0, p1, 0.04, "FloorBlk")
for p0, p1 in [((X0 - 0.15, Y1 + 0.85), (X1 + 0.15, Y1 + 0.85)), ((X1 + 0.15, Y1 + 0.85), (X1 + 0.15, Y1 + 0.12)),
               ((X0 - 0.15, Y1 + 0.85), (X0 - 0.15, Y1 + 0.12))]:
    floor_line(p0, p1, 0.06, "FloorYel")
for i in range(8):
    x = X0 - 0.1 + i * 0.15
    floor_line((x, Y1 + 0.16), (x + 0.10, Y1 + 0.26), 0.03, "FloorYel")
w.close()

# ---- 8. the other half of "one robot, one man": spare insert cart + jigging -------------
w.open("OperatorWork")
CX, CY = -1.25, 0.20
w.box((CX, CY, 0.80), (0.62, 0.42, 0.03), "Steel")                     # cart top
w.box((CX, CY, 0.30), (0.62, 0.42, 0.03), "Steel")
for dx in (-0.29, 0.29):
    for dy in (-0.19, 0.19):
        w.box((CX + dx, CY + dy, 0.45), (0.03, 0.03, 0.70), "Galv")
        w.cyl((CX + dx, CY + dy, 0.05), 0.045, 0.03, "Rubber", axis="Y")
w.box((CX, CY, 0.825), (0.56, 0.36, 0.02), "Fixture")                   # next insert, already loaded
for s in R["fixture"]["slots"]:
    x, y = s["xy"]
    draw_part(s["part"], (CX + (x + 0.04), CY + (y - 0.47), 0.835))
tote(CX, CY, 0.315, "ToteBlue", fill=False)
# jig rack where plugged parts go next (operator jigs them)
JX, JY = 1.35, 1.05
w.box((JX, JY, 0.45), (0.9, 0.5, 0.9), "Cabinet")
w.box((JX, JY, 0.915), (0.95, 0.55, 0.03), "Wood")
for dx in (-0.35, 0.35):
    w.box((JX + dx, JY + 0.18, 1.35), (0.04, 0.04, 0.85), "Ti")
w.box((JX, JY + 0.18, 1.76), (0.74, 0.04, 0.03), "Ti")
for k in range(6):
    x = JX - 0.28 + 0.112 * k
    w.box((x, JY + 0.18, 1.55), (0.006, 0.006, 0.40), "Ti")                # jig splines
for k, pn in enumerate(["BRKT-120", "FLNG-90", "MANI-80", "BRKT-120"]):
    draw_part(pn, (JX - 0.30 + 0.2 * k, JY - 0.12, 0.93), 0.3 * k, plugged=True)   # plugged parts waiting to jig
w.close()

# ---- 9. signs --------------------------------------------------------------------------
sign(["PLUG STATION V3"], (-0.04, Y0 - 0.02, 1.55), yaw=-math.pi / 2, pix=0.014)
sign(["NEXT INSERT"], (CX - 0.33, CY, 0.95), yaw=0.0, pix=0.008)
sign(["TO JIGGING"], (JX, JY - 0.30, 1.20), yaw=-math.pi / 2, pix=0.010)
sign(["OPERATOR ZONE", "ROBOT SLOWS"], (X1 + 0.45, Y1 + 0.50, 0.40), yaw=-math.pi / 2, pix=0.008)

write(os.path.join(HERE, "plug_station_v3.usda"))
print("wrote scene + parts:", sorted(os.listdir(OUT_PARTS)))
json.dump({"nests": NESTS, "reject": RJ, "fixture_top": FZ, "table_top": TOP}, open(os.path.join(OUT_PARTS, "station_points.json"), "w"), indent=1)

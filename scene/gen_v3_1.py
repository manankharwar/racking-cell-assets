"""Generate the v3.1 plugging station assets (visual only, no colliders). v3 files are left untouched.

What changed from v3:
  * ONE flexible feeder for every plug size replaces the two bowl feeders. A hopper drops a loose pile of mixed
    plugs on a vibrating plate; a 3D camera above it finds a plug that is upright, the right size and free to grip.
    No pickable plug -> the plate shakes (re-spreads the pile). Pile low -> the hopper drops more.
  * An 8-slot insert tower at the left end. A lift brings one fixture insert up and a shuttle slides it to the work
    position under the camera; when it is plugged it goes back to its slot and the next one comes out.
    The operator loads / unloads the whole tower in one visit instead of swapping an insert every few minutes.

Writes:
  scene/plug_station_v3_1.usda
  parts/v3_1/  recipes.json (same recipes as v3), parts + plugs, insert_plate / insert_loaded / insert_plugged,
               station_points.json
Isaac world frame, metres, Z up. Robot base at the origin on a 0.75 m pedestal.
"""
import json, math, os, shutil

HERE = os.path.dirname(os.path.abspath(__file__))
exec(open(os.path.join(HERE, "_v3_helpers.py")).read())      # W writer, MATS, qz, floor_line, tote, sign ...

MATS.update({
    "PartAlu":   ((0.86, 0.87, 0.89), 0.45, 0.42, None),
    "HoleDark":  ((0.015, 0.015, 0.015), 0.0, 0.9, None),
    "RedSil":    ((0.85, 0.07, 0.05), 0.0, 0.6, None),
    "BlueSil":   ((0.08, 0.28, 0.90), 0.0, 0.6, None),
    "Fixture":   ((0.16, 0.25, 0.36), 0.3, 0.5, None),
    "RingLight": ((0.9, 0.9, 0.9), 0.0, 0.3, (2.0, 2.0, 2.0)),
    "RejectRed": ((0.70, 0.08, 0.06), 0.0, 0.5, None),
    "FeedPlate": ((0.93, 0.94, 0.95), 0.0, 0.35, (0.35, 0.36, 0.38)),
    "Hopper":    ((0.55, 0.57, 0.60), 0.6, 0.4, None),
})
SRC = os.path.join(HERE, "..", "parts", "v3")
OUT_PARTS = os.path.join(HERE, "..", "parts", "v3_1")
os.makedirs(OUT_PARTS, exist_ok=True)
shutil.copy(os.path.join(SRC, "recipes.json"), os.path.join(OUT_PARTS, "recipes.json"))
R = json.load(open(os.path.join(OUT_PARTS, "recipes.json")))
TOP = 0.75
FZ = R["fixture"]["top_z"]                     # 0.78: top of an insert at the work position
WORK = (-0.04, 0.47)                           # insert centre at the work position
SLOTS = R["fixture"]["slots"]

# ------------------------------------------------------------------ geometry helpers (same as v3)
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

def draw_insert(contents=None):
    """Fixture insert, origin = centre of its bottom face. contents: None | 'loaded' | 'plugged'."""
    h = FZ - TOP
    w.box((0, 0, h / 2), (0.56, 0.36, h), "Fixture")
    for x in (-0.27, 0.27):
        for y in (-0.17, 0.17):
            w.cyl((x, y, h + 0.004), 0.006, 0.008, "Galv")              # locating pins
    w.box((-0.30, 0.0, h - 0.008), (0.03, 0.12, 0.015), "Galv")          # pull handle (tower side)
    for s in SLOTS:
        sx, sy, _ = R["parts"][s["part"]]["size"]
        x, y = s["xy"][0] - WORK[0], s["xy"][1] - WORK[1]
        rim = 0.012
        for dx, dy, lx, ly in ((0, sy / 2 + rim, sx + 2 * rim, 0.004), (0, -sy / 2 - rim, sx + 2 * rim, 0.004),
                               (sx / 2 + rim, 0, 0.004, sy + 2 * rim), (-sx / 2 - rim, 0, 0.004, sy + 2 * rim)):
            w.box((x + dx, y + dy, h + 0.002), (lx, ly, 0.004), "Galv")
        if contents:
            draw_part(s["part"], (x, y, h), plugged=(contents == "plugged"))

def write(path):
    open(path, "w").write(w.text())

# standalone props
for pn in R["parts"]:
    w = W(); draw_part(pn); write(os.path.join(OUT_PARTS, pn + ".usda"))
for s in R["plugs"]:
    w = W(); draw_plug(s); write(os.path.join(OUT_PARTS, f"plug_{s}.usda"))
for nm, c in (("insert_plate", None), ("insert_loaded", "loaded"), ("insert_plugged", "plugged")):
    w = W(); w.open("insert"); draw_insert(c); w.close(); write(os.path.join(OUT_PARTS, nm + ".usda"))

# ================================================================== STATION SCENE
w = W()
X0, X1, Y0, Y1 = -0.46, 0.64, -0.34, 0.80

# ---- 1. rolling base ------------------------------------------------------------------
w.open("PlugStation31")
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
        w.box((x + 0.07, y, 0.04), (0.04, 0.04, 0.08), "Galv")
for x in (-0.30, 0.05, 0.40):
    w.box((x, Y1 - 0.015, 0.50), (0.30, 0.01, 0.20), "Cabinet")
    w.box((x, Y1 - 0.005, 0.57), (0.12, 0.012, 0.015), "Galv")
w.box(((X0 + X1) / 2, Y0 - 0.10, 0.004), (0.50, 0.14, 0.008), "Steel")
w.box(((X0 + X1) / 2, Y0 - 0.04, 0.03), (0.10, 0.04, 0.05), "Yellow")

# ---- 2. work position: shuttle rails + locating block (the insert itself is a prop now) --------
for dy in (-0.16, 0.16):
    w.box(((-1.10 + WORK[0] + 0.28) / 2, WORK[1] + dy, TOP + 0.003), (WORK[0] + 0.28 + 1.10, 0.02, 0.006), "Galv")
w.box((WORK[0] + 0.30, WORK[1], TOP + 0.012), (0.02, 0.30, 0.024), "Yellow")             # end stop

# ---- 3. camera mast moved to the back-left corner (the tower took the left end) -----------
MX, MY = -0.43, 0.06
w.box((MX, MY, (TOP + 1.80) / 2), (0.05, 0.05, 1.80 - TOP), "Steel")
w.box((MX, (MY + 0.44) / 2, 1.78), (0.04, 0.44 - MY + 0.04, 0.04), "Steel")
w.box(((MX - 0.04) / 2, 0.44, 1.78), (abs(MX - (-0.04)) + 0.04, 0.04, 0.04), "Steel")
w.box((-0.04, 0.44, 1.735), (0.07, 0.09, 0.05), "CabDark")
for i in range(16):
    a = 2 * math.pi * i / 16
    w.box((-0.04 + 0.075 * math.cos(a), 0.44 + 0.075 * math.sin(a), 1.705), (0.03, 0.03, 0.008), "RingLight", q=qz(a))
for k, m in enumerate(("LightRed", "LightAmb", "LightGrn")):
    w.cyl((MX, MY, 1.84 + 0.05 * k), 0.03, 0.045, m)

# ---- 4. flexible feeder (all plug sizes) + bulk hopper + 3D camera ----------------------
FC = (0.45, 0.17)                       # plate centre
FW, FL = 0.22, 0.28                     # plate size x, y
PZ = 0.80                               # plate surface
w.box((FC[0], FC[1], (TOP + PZ - 0.01) / 2), (FW + 0.04, FL + 0.04, PZ - 0.01 - TOP), "Steel")   # drive unit
w.box((FC[0], FC[1], PZ - 0.005), (FW, FL, 0.01), "FeedPlate")                                    # backlit plate
for dx, dy, lx, ly in ((0, FL / 2 + 0.005, FW + 0.02, 0.01), (0, -FL / 2 - 0.005, FW + 0.02, 0.01),
                       (FW / 2 + 0.005, 0, 0.01, FL), (-FW / 2 - 0.005, 0, 0.01, FL)):
    w.box((FC[0] + dx, FC[1] + dy, PZ + 0.008), (lx, ly, 0.016), "Galv")                         # rim
HOP = (0.60, 0.17)
w.box((HOP[0], HOP[1], 1.10), (0.14, 0.14, 0.16), "Hopper")                                         # hopper bin
w.box((HOP[0], HOP[1], 1.00), (0.08, 0.08, 0.05), "Hopper")
w.box((HOP[0] - 0.02, HOP[1], 0.985), (0.05, 0.05, 0.05), "Galv")                                  # drop chute
for (px, py) in ((HOP[0] + 0.03, HOP[1] + 0.06), (HOP[0] + 0.03, HOP[1] - 0.06)):
    w.box((px, py, (TOP + 1.02) / 2), (0.025, 0.025, 1.02 - TOP), "Steel")
for i in range(14):                                                                                 # plugs visible in the hopper
    a, r = 2.3 * i, 0.012 + 0.04 * ((i * 37) % 11) / 11
    w.cyl((HOP[0] + r * math.cos(a), HOP[1] + r * math.sin(a), 1.185 + 0.004 * (i % 2)), 0.007, 0.006,
          "RedSil" if i % 4 else "BlueSil")
CAMP = (FC[0], FC[1], 1.32)
w.box((0.62, 0.02, (TOP + 1.36) / 2), (0.03, 0.03, 1.36 - TOP), "Steel")                          # 3D camera post
w.box(((0.62 + FC[0]) / 2, 0.02, 1.36), (0.62 - FC[0] + 0.03, 0.03, 0.03), "Steel")
w.box((FC[0], (0.02 + FC[1]) / 2, 1.36), (0.03, FC[1] - 0.02 + 0.03, 0.03), "Steel")
w.box((CAMP[0], CAMP[1], CAMP[2] + 0.02), (0.12, 0.04, 0.035), "CabDark")                         # stereo/3D camera
for dx in (-0.04, 0.04):
    w.cyl((CAMP[0] + dx, CAMP[1], CAMP[2]), 0.008, 0.004, "Screen")

# ---- 5. reject bin --------------------------------------------------------------------------
RJ = (0.30, -0.14)
w.box((RJ[0], RJ[1], TOP + 0.004), (0.14, 0.12, 0.008), "RejectRed")
for dx, dy, lx, ly in ((0, 0.06, 0.14, 0.006), (0, -0.06, 0.14, 0.006), (0.07, 0, 0.006, 0.12), (-0.07, 0, 0.006, 0.12)):
    w.box((RJ[0] + dx, RJ[1] + dy, TOP + 0.04), (lx, ly, 0.08), "RejectRed")

# ---- 6. operator side: HMI, e-stop, scanners, 4G modem ----------------------------------
w.box((0.74, 0.70, 0.95), (0.04, 0.04, 0.45), "Steel")
w.box((0.74, 0.72, 1.20), (0.30, 0.03, 0.20), "CabDark", q=qz(-0.5))
w.box((0.746, 0.733, 1.20), (0.27, 0.004, 0.17), "Screen", q=qz(-0.5))
w.box((0.50, Y1 + 0.02, TOP - 0.03), (0.08, 0.04, 0.06), "Yellow")
w.cyl((0.50, Y1 + 0.045, TOP - 0.03), 0.022, 0.025, "LightRed", axis="Y")
for x in (X0 + 0.05, X1 - 0.05):
    w.box((x, Y1 + 0.03, 0.22), (0.08, 0.06, 0.08), "Yellow")
    w.box((x, Y1 + 0.061, 0.22), (0.06, 0.004, 0.02), "CabDark")
w.box((X1 + 0.03, -0.20, 0.62), (0.03, 0.14, 0.10), "CabDark")                       # 4G modem (moved right)
for dy in (-0.04, 0.04):
    w.box((X1 + 0.03, -0.20 + dy, 0.74), (0.012, 0.012, 0.14), "Rubber")
w.close()

# ---- 7. insert tower: 8 slots, lift at the front, shuttle onto the table ------------------
TX = -0.78                               # tower centre x (insert centre when in a slot)
SLOT_Z = [round(0.18 + 0.065 * k, 3) for k in range(8)]    # insert bottom z in each slot (k=0 lowest)
w.open("InsertTower")
for dx in (-0.31, 0.31):
    for dy in (-0.20, 0.20):
        w.box((TX + dx, WORK[1] + dy, 0.40), (0.04, 0.04, 0.80), "FrameBlue" if "FrameBlue" in MATS else "Steel")
for z in SLOT_Z:
    for dy in (-0.185, 0.185):
        w.box((TX, WORK[1] + dy, z - 0.004), (0.60, 0.02, 0.008), "Galv")              # slot guides
w.box((TX, WORK[1], 0.12), (0.66, 0.44, 0.03), "Steel")
w.box((TX, WORK[1] - 0.22, 0.45), (0.66, 0.01, 0.70), "Cabinet")                       # back panel
w.box((TX - 0.33, WORK[1], 0.45), (0.01, 0.44, 0.70), "Cabinet")                       # side panel
for x in (TX - 0.27, TX + 0.27):
    for y in (WORK[1] - 0.17, WORK[1] + 0.17):
        w.cyl((x, y, 0.06), 0.045, 0.03, "Rubber", axis="Y")
w.box((TX + 0.28, WORK[1] + 0.215, 0.79), (0.03, 0.03, 0.10), "LightGrn")             # "tower ready" lamp
w.close()
sign(["INSERT TOWER", "8 SLOTS"], (TX - 0.345, WORK[1], 0.95), yaw=math.pi, pix=0.008)
sign(["PLUG STATION V3.1"], (0.10, Y0 - 0.02, 1.55), yaw=-math.pi / 2, pix=0.013)
sign(["FLEX FEEDER", "ALL PLUG SIZES"], (HOP[0] + 0.075, HOP[1], 1.28), yaw=0.0, pix=0.006)

# ---- 8. floor: station outline + operator zone ---------------------------------------
w.open("Floor")
for p0, p1 in [((-1.15, Y0 - 0.20), (X1 + 0.15, Y0 - 0.20)), ((X1 + 0.15, Y0 - 0.20), (X1 + 0.15, Y1 + 0.10)),
               ((X1 + 0.15, Y1 + 0.10), (-1.15, Y1 + 0.10)), ((-1.15, Y1 + 0.10), (-1.15, Y0 - 0.20))]:
    floor_line(p0, p1, 0.04, "FloorBlk")
for p0, p1 in [((-1.15, Y1 + 0.85), (X1 + 0.15, Y1 + 0.85)), ((X1 + 0.15, Y1 + 0.85), (X1 + 0.15, Y1 + 0.12)),
               ((-1.15, Y1 + 0.85), (-1.15, Y1 + 0.12))]:
    floor_line(p0, p1, 0.06, "FloorYel")
for i in range(12):
    x = -1.1 + i * 0.15
    floor_line((x, Y1 + 0.16), (x + 0.10, Y1 + 0.26), 0.03, "FloorYel")
w.close()

# ---- 9. operator work: cart with the next tower load + jig bench ----------------------------
w.open("OperatorWork")
CX, CY = -1.70, 0.40
w.box((CX, CY, 0.80), (0.62, 0.42, 0.03), "Steel")
w.box((CX, CY, 0.30), (0.62, 0.42, 0.03), "Steel")
for dx in (-0.29, 0.29):
    for dy in (-0.19, 0.19):
        w.box((CX + dx, CY + dy, 0.45), (0.03, 0.03, 0.70), "Galv")
        w.cyl((CX + dx, CY + dy, 0.05), 0.045, 0.03, "Rubber", axis="Y")
for k in range(3):                                                                    # loaded inserts, stacked
    w.open("cart_insert", (CX, CY, 0.815 + 0.065 * k)); draw_insert("loaded" if k == 2 else None); w.close()
tote(CX, CY, 0.315, "ToteBlue", fill=False)
JX, JY = 1.35, 1.05
w.box((JX, JY, 0.45), (0.9, 0.5, 0.9), "Cabinet")
w.box((JX, JY, 0.915), (0.95, 0.55, 0.03), "Wood")
for dx in (-0.35, 0.35):
    w.box((JX + dx, JY + 0.18, 1.35), (0.04, 0.04, 0.85), "Ti")
w.box((JX, JY + 0.18, 1.76), (0.74, 0.04, 0.03), "Ti")
for k in range(6):
    w.box((JX - 0.28 + 0.112 * k, JY + 0.18, 1.55), (0.006, 0.006, 0.40), "Ti")
for k, pn in enumerate(["BRKT-120", "FLNG-90", "MANI-80", "BRKT-120"]):
    draw_part(pn, (JX - 0.30 + 0.2 * k, JY - 0.12, 0.93), 0.3 * k, plugged=True)
w.close()
sign(["NEXT TOWER LOAD"], (CX - 0.33, CY, 0.95), yaw=0.0, pix=0.007)
sign(["TO JIGGING"], (JX, JY - 0.30, 1.20), yaw=-math.pi / 2, pix=0.010)
sign(["OPERATOR ZONE", "ROBOT SLOWS"], (X1 + 0.45, Y1 + 0.50, 0.40), yaw=-math.pi / 2, pix=0.008)

# ---- 10. lights that belong to the station: feeder backlight + 3D camera illuminator --------
w.line('def DiskLight "FeederLight"')
w.line("{")
for nm, v in (("intensity", 18000), ("radius", 0.06)):
    w.line(f"    float inputs:{nm} = {v}")
    w.line(f"    float {nm} = {v}")
w.line(f"    double3 xformOp:translate = ({CAMP[0]}, {CAMP[1]}, {CAMP[2] - 0.03})")
w.line('    uniform token[] xformOpOrder = ["xformOp:translate"]')
w.line("}")

write(os.path.join(HERE, "plug_station_v3_1.usda"))
pts = {"plate_centre": FC, "plate_size": [FW, FL], "plate_z": PZ, "hopper": HOP, "feeder_cam": CAMP,
       "reject": RJ, "work": WORK, "tower_x": TX, "slot_z": SLOT_Z, "fixture_top": FZ, "table_top": TOP}
json.dump(pts, open(os.path.join(OUT_PARTS, "station_points.json"), "w"), indent=1)
print("wrote", sorted(os.listdir(OUT_PARTS)))

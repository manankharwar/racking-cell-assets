"""Generate the v4 plugging station assets (visual only, no colliders). v1-v3.1 files are left untouched.

What changed from v3.1 (the "product" version of the plug station):
  * Three fixture insert TYPES (A, B, C), each with its own nest layout and a printed job tag: a strip of
    6 squares on the plate (5 data bits + even parity). The station reads the tag and looks the insert up in a
    recipe library instead of assuming one fixed layout.
  * A fourth part, HSNG-70 (pump housing), that is NOT in the starting library. The station has to teach it
    (measure outline + holes, propose a recipe, remote assist approves) the first time it sees it.
  * A green reuse tote for plugs pulled before the black dye stage (selective pull).
  * The tower holds a mixed load: A, B, C, A, B, C, A, B (top first).

Writes:
  scene/plug_station_v4.usda
  parts/v4/  truth.json (every part as built, used to draw the USD and to score teaching)
             library_seed.json (what the station knows on day one: no HSNG-70)
             parts + plugs, insert_{A,B,C}[_loaded|_plugged].usda, station_points.json
Isaac world frame, metres, Z up. Robot base at the origin on a 0.75 m pedestal.
"""
import copy, json, math, os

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
    "ReuseGrn":  ((0.10, 0.50, 0.22), 0.0, 0.5, None),
    "FeedPlate": ((0.93, 0.94, 0.95), 0.0, 0.35, (0.35, 0.36, 0.38)),
    "Hopper":    ((0.55, 0.57, 0.60), 0.6, 0.4, None),
    "TagWhite":  ((0.96, 0.96, 0.95), 0.0, 0.55, None),
    "TagBlack":  ((0.012, 0.012, 0.012), 0.0, 0.85, None),
})
SRC = os.path.join(HERE, "..", "parts", "v3_1")
OUT_PARTS = os.path.join(HERE, "..", "parts", "v4")
os.makedirs(OUT_PARTS, exist_ok=True)

# ------------------------------------------------------------------ parts, inserts, library
R = json.load(open(os.path.join(SRC, "recipes.json")))
TRUTH = {"_note": "v4 ground truth: every part as built (the station never reads this; it is used to draw the "
                  "USD and to score how well the station taught a new part). Units m, part frame origin = centre of "
                  "the bottom face, z up.",
         "plugs": copy.deepcopy(R["plugs"]), "parts": copy.deepcopy(R["parts"])}
TRUTH["parts"]["HSNG-70"] = {
    "label": "pump housing", "shape": "box", "size": [0.07, 0.07, 0.035],
    "holes": [{"x": 0.022, "y": 0.022, "d": 0.008, "plug": "S"},
              {"x": -0.022, "y": 0.022, "d": 0.008, "plug": "S"},
              {"x": 0.022, "y": -0.022, "d": 0.008, "plug": "S"},
              {"x": -0.018, "y": -0.018, "d": 0.014, "plug": "L"}]}
TOP = 0.75
FZ = R["fixture"]["top_z"]                     # 0.78: top of an insert at the work position
WORK = (-0.04, 0.47)                           # insert centre at the work position
NEST_XY = [s["xy"] for s in R["fixture"]["slots"]]           # the same 4 nest positions on every insert type

TAG_X = 0.245                                  # tag strip centre, insert-local x (the end away from the tower)
TAG_Y = [round(-0.075 + 0.03 * k, 3) for k in range(6)]     # bit k centre, insert-local y
TAG_SQ = 0.018


def tag_bits(code):
    """5 data bits (LSB first) + even parity bit."""
    bits = [(code >> k) & 1 for k in range(5)]
    return bits + [sum(bits) % 2]


INSERTS = {
    "A": {"code": 5,  "label": "INS-A  bracket / flange / manifold",
          "nests": ["BRKT-120", "FLNG-90", "MANI-80", "BRKT-120"]},
    "B": {"code": 12, "label": "INS-B  4x pump housing",
          "nests": ["HSNG-70", "HSNG-70", "HSNG-70", "HSNG-70"]},
    "C": {"code": 19, "label": "INS-C  mixed",
          "nests": ["HSNG-70", "BRKT-120", "FLNG-90", "MANI-80"]},
}
TOWER = ["A", "B", "C", "A", "B", "C", "A", "B"]          # TOWER[0] is the TOP slot (run first)

lib = {"_note": "v4 recipe library as shipped on day one (the 'atlas'). Keyed by part number; inserts keyed by tag "
                "code. A station that teaches a new part writes it here and every station on the fleet gets it.",
       "plugs": copy.deepcopy(R["plugs"]),
       "parts": {pn: copy.deepcopy(p) for pn, p in R["parts"].items()},
       "inserts": {}}
for k, ins in INSERTS.items():
    lib["inserts"][str(ins["code"])] = {"type": k, "label": ins["label"],
                                         "nests": [{"part": pn, "xy": NEST_XY[i], "yaw_deg": 0} for i, pn in enumerate(ins["nests"])]}
    TRUTH.setdefault("inserts", {})[k] = {"code": ins["code"], "nests": ins["nests"], "bits": tag_bits(ins["code"])}
for pn in lib["parts"]:
    lib["parts"][pn]["source"] = "shipped"
json.dump(TRUTH, open(os.path.join(OUT_PARTS, "truth.json"), "w"), indent=1)
json.dump(lib, open(os.path.join(OUT_PARTS, "library_seed.json"), "w"), indent=1)


# ------------------------------------------------------------------ geometry helpers
def draw_part(pn, at=(0, 0, 0), yaw=0.0, plugged=False):
    p = TRUTH["parts"][pn]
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
    g = TRUTH["plugs"][size]
    mat = "RedSil" if g["color"] == "red" else "BlueSil"
    w.open("plug_" + size, at)
    w.cyl((0, 0, g["cap_h"] / 2), g["cap_r"], g["cap_h"], mat)
    w.cyl((0, 0, -g["shank_h"] / 2), g["shank_r"], g["shank_h"], mat)
    w.cyl((0, 0, g["cap_h"] + 0.003), g["cap_r"] * 0.45, 0.006, mat)          # pull tab the gripper holds
    w.close()


def draw_insert(kind, contents=None):
    """Fixture insert of one type, origin = centre of its bottom face. contents: None | 'loaded' | 'plugged'."""
    h = FZ - TOP
    ins = INSERTS[kind]
    w.box((0, 0, h / 2), (0.56, 0.36, h), "Fixture")
    for x in (-0.27, 0.27):
        for y in (-0.17, 0.17):
            w.cyl((x, y, h + 0.004), 0.006, 0.008, "Galv")              # locating pins
    w.box((-0.30, 0.0, h - 0.008), (0.03, 0.12, 0.015), "Galv")          # pull handle (tower side)
    # job tag: white strip + black squares for 1-bits
    w.box((TAG_X, 0.0, h + 0.0006), (0.030, 0.205, 0.0012), "TagWhite")
    for b, y in zip(tag_bits(ins["code"]), TAG_Y):
        if b:
            w.box((TAG_X, y, h + 0.0015), (TAG_SQ, TAG_SQ, 0.0012), "TagBlack")
    for i, pn in enumerate(ins["nests"]):
        sx, sy, _ = TRUTH["parts"][pn]["size"]
        x, y = NEST_XY[i][0] - WORK[0], NEST_XY[i][1] - WORK[1]
        rim = 0.012
        for dx, dy, lx, ly in ((0, sy / 2 + rim, sx + 2 * rim, 0.004), (0, -sy / 2 - rim, sx + 2 * rim, 0.004),
                               (sx / 2 + rim, 0, 0.004, sy + 2 * rim), (-sx / 2 - rim, 0, 0.004, sy + 2 * rim)):
            w.box((x + dx, y + dy, h + 0.002), (lx, ly, 0.004), "Galv")
        if contents:
            draw_part(pn, (x, y, h), plugged=(contents == "plugged"))


def write(path):
    open(path, "w").write(w.text())


# standalone props
for pn in TRUTH["parts"]:
    w = W(); draw_part(pn); write(os.path.join(OUT_PARTS, pn + ".usda"))
for s in TRUTH["plugs"]:
    w = W(); draw_plug(s); write(os.path.join(OUT_PARTS, f"plug_{s}.usda"))
for kind in INSERTS:
    for suffix, c in (("", None), ("_loaded", "loaded"), ("_plugged", "plugged")):
        w = W(); w.open("insert"); draw_insert(kind, c); w.close()
        write(os.path.join(OUT_PARTS, f"insert_{kind}{suffix}.usda"))

# ================================================================== STATION SCENE
w = W()
X0, X1, Y0, Y1 = -0.46, 0.64, -0.34, 0.80

# ---- 1. rolling base ------------------------------------------------------------------
w.open("PlugStation4")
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

# ---- 2. work position: shuttle rails + locating block --------------------------------------
for dy in (-0.16, 0.16):
    w.box(((-1.10 + WORK[0] + 0.28) / 2, WORK[1] + dy, TOP + 0.003), (WORK[0] + 0.28 + 1.10, 0.02, 0.006), "Galv")
w.box((WORK[0] + 0.30, WORK[1], TOP + 0.012), (0.02, 0.30, 0.024), "Yellow")             # end stop

# ---- 3. camera mast (back-left), 2D + depth camera with ring light -------------------------
MX, MY = -0.43, 0.06
w.box((MX, MY, (TOP + 1.80) / 2), (0.05, 0.05, 1.80 - TOP), "Steel")
w.box((MX, (MY + 0.44) / 2, 1.78), (0.04, 0.44 - MY + 0.04, 0.04), "Steel")
w.box(((MX - 0.04) / 2, 0.44, 1.78), (abs(MX - (-0.04)) + 0.04, 0.04, 0.04), "Steel")
w.box((-0.04, 0.44, 1.735), (0.11, 0.09, 0.05), "CabDark")                                  # RGB-D head
for dx in (-0.035, 0.035):
    w.cyl((-0.04 + dx, 0.44, 1.708), 0.009, 0.004, "Screen")
for i in range(16):
    a = 2 * math.pi * i / 16
    w.box((-0.04 + 0.085 * math.cos(a), 0.44 + 0.085 * math.sin(a), 1.705), (0.03, 0.03, 0.008), "RingLight", q=qz(a))
for k, m in enumerate(("LightRed", "LightAmb", "LightGrn")):
    w.cyl((MX, MY, 1.84 + 0.05 * k), 0.03, 0.045, m)

# ---- 4. flexible feeder (all plug sizes) + bulk hopper + 3D camera ----------------------
FC = (0.45, 0.17)
FW, FL = 0.22, 0.28
PZ = 0.80
w.box((FC[0], FC[1], (TOP + PZ - 0.01) / 2), (FW + 0.04, FL + 0.04, PZ - 0.01 - TOP), "Steel")
w.box((FC[0], FC[1], PZ - 0.005), (FW, FL, 0.01), "FeedPlate")
for dx, dy, lx, ly in ((0, FL / 2 + 0.005, FW + 0.02, 0.01), (0, -FL / 2 - 0.005, FW + 0.02, 0.01),
                       (FW / 2 + 0.005, 0, 0.01, FL), (-FW / 2 - 0.005, 0, 0.01, FL)):
    w.box((FC[0] + dx, FC[1] + dy, PZ + 0.008), (lx, ly, 0.016), "Galv")
HOP = (0.60, 0.17)
w.box((HOP[0], HOP[1], 1.10), (0.14, 0.14, 0.16), "Hopper")
w.box((HOP[0], HOP[1], 1.00), (0.08, 0.08, 0.05), "Hopper")
w.box((HOP[0] - 0.02, HOP[1], 0.985), (0.05, 0.05, 0.05), "Galv")
for (px, py) in ((HOP[0] + 0.03, HOP[1] + 0.06), (HOP[0] + 0.03, HOP[1] - 0.06)):
    w.box((px, py, (TOP + 1.02) / 2), (0.025, 0.025, 1.02 - TOP), "Steel")
for i in range(14):
    a, r = 2.3 * i, 0.012 + 0.04 * ((i * 37) % 11) / 11
    w.cyl((HOP[0] + r * math.cos(a), HOP[1] + r * math.sin(a), 1.185 + 0.004 * (i % 2)), 0.007, 0.006,
          "RedSil" if i % 4 else "BlueSil")
CAMP = (FC[0], FC[1], 1.32)
w.box((0.62, 0.02, (TOP + 1.36) / 2), (0.03, 0.03, 1.36 - TOP), "Steel")
w.box(((0.62 + FC[0]) / 2, 0.02, 1.36), (0.62 - FC[0] + 0.03, 0.03, 0.03), "Steel")
w.box((FC[0], (0.02 + FC[1]) / 2, 1.36), (0.03, FC[1] - 0.02 + 0.03, 0.03), "Steel")
w.box((CAMP[0], CAMP[1], CAMP[2] + 0.02), (0.12, 0.04, 0.035), "CabDark")
for dx in (-0.04, 0.04):
    w.cyl((CAMP[0] + dx, CAMP[1], CAMP[2]), 0.008, 0.004, "Screen")

# ---- 5. reject bin (red) + reuse tote (green, plugs pulled before dye) ------------------------
RJ = (0.30, -0.14)
w.box((RJ[0], RJ[1], TOP + 0.004), (0.14, 0.12, 0.008), "RejectRed")
for dx, dy, lx, ly in ((0, 0.06, 0.14, 0.006), (0, -0.06, 0.14, 0.006), (0.07, 0, 0.006, 0.12), (-0.07, 0, 0.006, 0.12)):
    w.box((RJ[0] + dx, RJ[1] + dy, TOP + 0.04), (lx, ly, 0.08), "RejectRed")
RU = (0.48, -0.17)
w.box((RU[0], RU[1], TOP + 0.004), (0.12, 0.10, 0.008), "ReuseGrn")
for dx, dy, lx, ly in ((0, 0.05, 0.12, 0.006), (0, -0.05, 0.12, 0.006), (0.06, 0, 0.006, 0.10), (-0.06, 0, 0.006, 0.10)):
    w.box((RU[0] + dx, RU[1] + dy, TOP + 0.035), (lx, ly, 0.07), "ReuseGrn")

# ---- 6. operator side: HMI, e-stop, scanners, 4G modem ----------------------------------
w.box((0.74, 0.70, 0.95), (0.04, 0.04, 0.45), "Steel")
w.box((0.74, 0.72, 1.20), (0.30, 0.03, 0.20), "CabDark", q=qz(-0.5))
w.box((0.746, 0.733, 1.20), (0.27, 0.004, 0.17), "Screen", q=qz(-0.5))
w.box((0.50, Y1 + 0.02, TOP - 0.03), (0.08, 0.04, 0.06), "Yellow")
w.cyl((0.50, Y1 + 0.045, TOP - 0.03), 0.022, 0.025, "LightRed", axis="Y")
for x in (X0 + 0.05, X1 - 0.05):
    w.box((x, Y1 + 0.03, 0.22), (0.08, 0.06, 0.08), "Yellow")
    w.box((x, Y1 + 0.061, 0.22), (0.06, 0.004, 0.02), "CabDark")
w.box((X1 + 0.03, -0.20, 0.62), (0.03, 0.14, 0.10), "CabDark")                       # 4G modem
for dy in (-0.04, 0.04):
    w.box((X1 + 0.03, -0.20 + dy, 0.74), (0.012, 0.012, 0.14), "Rubber")
w.close()

# ---- 7. insert tower: 8 slots, lift at the front, shuttle onto the table ------------------
TX = -0.78
SLOT_Z = [round(0.18 + 0.065 * k, 3) for k in range(8)]
w.open("InsertTower")
for dx in (-0.31, 0.31):
    for dy in (-0.20, 0.20):
        w.box((TX + dx, WORK[1] + dy, 0.40), (0.04, 0.04, 0.80), "Steel")
for z in SLOT_Z:
    for dy in (-0.185, 0.185):
        w.box((TX, WORK[1] + dy, z - 0.004), (0.60, 0.02, 0.008), "Galv")
w.box((TX, WORK[1], 0.12), (0.66, 0.44, 0.03), "Steel")
w.box((TX, WORK[1] - 0.22, 0.45), (0.66, 0.01, 0.70), "Cabinet")
w.box((TX - 0.33, WORK[1], 0.45), (0.01, 0.44, 0.70), "Cabinet")
for x in (TX - 0.27, TX + 0.27):
    for y in (WORK[1] - 0.17, WORK[1] + 0.17):
        w.cyl((x, y, 0.06), 0.045, 0.03, "Rubber", axis="Y")
w.box((TX + 0.28, WORK[1] + 0.215, 0.79), (0.03, 0.03, 0.10), "LightGrn")
w.close()
sign(["INSERT TOWER", "MIXED LOAD A/B/C"], (TX - 0.345, WORK[1], 0.95), yaw=math.pi, pix=0.007)
sign(["PLUG STATION V4"], (0.10, Y0 - 0.02, 1.55), yaw=-math.pi / 2, pix=0.013)
sign(["FLEX FEEDER", "ALL PLUG SIZES"], (HOP[0] + 0.075, HOP[1], 1.28), yaw=0.0, pix=0.006)
sign(["REJECT"], (RJ[0], RJ[1] - 0.065, 0.86), yaw=-math.pi / 2, pix=0.005, board="RejectRed")
sign(["REUSE"], (RU[0], RU[1] - 0.055, 0.85), yaw=-math.pi / 2, pix=0.005, board="ReuseGrn")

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

# ---- 9. operator work: cart with the next mixed tower load + jig bench ------------------------
w.open("OperatorWork")
CX, CY = -1.70, 0.40
w.box((CX, CY, 0.80), (0.62, 0.42, 0.03), "Steel")
w.box((CX, CY, 0.30), (0.62, 0.42, 0.03), "Steel")
for dx in (-0.29, 0.29):
    for dy in (-0.19, 0.19):
        w.box((CX + dx, CY + dy, 0.45), (0.03, 0.03, 0.70), "Galv")
        w.cyl((CX + dx, CY + dy, 0.05), 0.045, 0.03, "Rubber", axis="Y")
for k, kind in enumerate(("C", "B", "A")):
    w.open(f"cart_insert_{kind}", (CX, CY, 0.815 + 0.065 * k)); draw_insert(kind, "loaded" if k == 2 else None); w.close()
tote(CX, CY, 0.315, "ToteBlue", fill=False)
JX, JY = 1.35, 1.05
w.box((JX, JY, 0.45), (0.9, 0.5, 0.9), "Cabinet")
w.box((JX, JY, 0.915), (0.95, 0.55, 0.03), "Wood")
for dx in (-0.35, 0.35):
    w.box((JX + dx, JY + 0.18, 1.35), (0.04, 0.04, 0.85), "Ti")
w.box((JX, JY + 0.18, 1.76), (0.74, 0.04, 0.03), "Ti")
for k in range(6):
    w.box((JX - 0.28 + 0.112 * k, JY + 0.18, 1.55), (0.006, 0.006, 0.40), "Ti")
for k, pn in enumerate(["BRKT-120", "HSNG-70", "MANI-80", "FLNG-90"]):
    draw_part(pn, (JX - 0.30 + 0.2 * k, JY - 0.12, 0.93), 0.3 * k, plugged=True)
w.close()
sign(["NEXT TOWER LOAD"], (CX - 0.33, CY, 0.95), yaw=0.0, pix=0.007)
sign(["TO JIGGING"], (JX, JY - 0.30, 1.20), yaw=-math.pi / 2, pix=0.010)
sign(["OPERATOR ZONE", "ROBOT SLOWS"], (X1 + 0.45, Y1 + 0.50, 0.40), yaw=-math.pi / 2, pix=0.008)

# ---- 10. station lights: feeder backlight + 3D camera illuminator -----------------------------
w.line('def DiskLight "FeederLight"')
w.line("{")
for nm, v in (("intensity", 18000), ("radius", 0.06)):
    w.line(f"    float inputs:{nm} = {v}")
    w.line(f"    float {nm} = {v}")
w.line(f"    double3 xformOp:translate = ({CAMP[0]}, {CAMP[1]}, {CAMP[2] - 0.03})")
w.line('    uniform token[] xformOpOrder = ["xformOp:translate"]')
w.line("}")

write(os.path.join(HERE, "plug_station_v4.usda"))
pts = {"plate_centre": FC, "plate_size": [FW, FL], "plate_z": PZ, "hopper": HOP, "feeder_cam": CAMP,
       "reject": RJ, "reuse": RU, "work": WORK, "tower_x": TX, "slot_z": SLOT_Z, "fixture_top": FZ, "table_top": TOP,
       "nest_xy": NEST_XY, "tag": {"x": TAG_X, "y": TAG_Y, "square": TAG_SQ}, "tower": TOWER}
json.dump(pts, open(os.path.join(OUT_PARTS, "station_points.json"), "w"), indent=1)
print("wrote", sorted(os.listdir(OUT_PARTS)))

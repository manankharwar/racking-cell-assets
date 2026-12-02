"""Generate the V5.1 part-to-tool plugging cell (visual only, no colliders). V1-V5 files are left untouched.

V5.1 (doc 50): real plug geometry (plain tapered Essentra plugs, colour-coded by size), four heads XS/S/M/L on tall
slim posts, the up camera inside the head bank, a foam cradle on the reorient column, pocketed (foam) station pads,
a palm stop plate for the gripper, a HAND tray for holes a person plugs, perimeter guard panels, and a new part
BRKT-4F. Caps are drawn as the plug end sticking out of each hole by the length the plug geometry gives.

V5 turns the station around: the robot holds the PART and brings each hole down onto fixed insertion heads, so it
can reach holes on every face. Parts arrive on an infeed belt loaded from outside the guard, any way up.

Writes
  scene/plug_cell_v5_1.usda                 the cell: table, infeed belt + guard tunnel, top camera mast, 4 insertion
                                            heads (XS/S/M/L) on tall slim float posts with bowl feeders, up-looking
                                            registration camera inside the head bank (ring light + air ring), flip
                                            station with foam pads, foam cradle, outbound foam tray, HOLD tote, HAND
                                            tray, plug reject bin, guard panels + light curtain, HMI, signs, floor marks
  parts/v5_1/library_v5_1.json, cell_v5_1.json   CAD library + layout (from v5_1_data.py)
  parts/v5_1/body_<PN>.usda                 bare part (dark discs on every hole, chamfer rings)
  parts/v5_1/cap_<PN>_<face>_<mask>.usda    the plug ends of one face for every subset of its robot holes (bit b =
                                            the b-th hole in canonical order), so the render always shows exactly the
                                            plugs that are in, whatever order they went in or came out
  parts/v5_1/done_<PN>.usda                 part with every robot hole plugged
  parts/v5_1/plug_{XS,S,M,L,XL}.usda        one plain tapered plug, origin at the collet top, tip up (as in a nozzle)
  parts/v5_1/st_jaw.usda                    one station jaw (foam pad), moves in/out along world Y
  parts/v5_1/palm_plate.usda                palm stop plate, tool frame
Isaac world frame, metres, Z up. Robot base at the origin on the table (top z = 0.75).
"""
import json, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
exec(open(os.path.join(HERE, "_v3_helpers.py")).read())      # W writer, MATS, qz/qx/qy, sign, floor_line, tote ...
sys.path.insert(0, HERE)
import v5_1_data as D

MATS.update({
    "PartAlu":   ((0.86, 0.87, 0.89), 0.45, 0.42, None),
    "SpotFace":  ((0.62, 0.63, 0.66), 0.55, 0.35, None),
    "HoleDark":  ((0.015, 0.015, 0.015), 0.0, 0.9, None),
    "RedSil":    ((0.85, 0.07, 0.05), 0.0, 0.6, None),
    "GreenSil":  ((0.08, 0.62, 0.18), 0.0, 0.6, None),
    "BlueSil":   ((0.08, 0.28, 0.90), 0.0, 0.6, None),
    "BeltBlk":   ((0.035, 0.036, 0.04), 0.0, 0.85, None),
    "Foam":      ((0.14, 0.16, 0.20), 0.0, 0.95, None),
    "HoldAmber": ((0.95, 0.55, 0.05), 0.0, 0.5, None),
    "RejectRed": ((0.70, 0.08, 0.06), 0.0, 0.5, None),
    "RingLight": ((0.9, 0.9, 0.9), 0.0, 0.3, (2.0, 2.0, 2.0)),
    "HeadBody":  ((0.80, 0.81, 0.79), 0.15, 0.45, None),
    "Bowl":      ((0.70, 0.72, 0.75), 0.8, 0.30, None),
    "Paper":     ((0.95, 0.95, 0.92), 0.0, 0.7, None),
    "Poly":      ((0.55, 0.62, 0.68), 0.1, 0.2, None),
    "CurtainRx": ((0.10, 0.10, 0.11), 0.2, 0.5, None),
    "FrameBlue": ((0.13, 0.24, 0.42), 0.3, 0.5, None),
    "YelSil":    ((0.95, 0.80, 0.05), 0.0, 0.6, None),
    "MagSil":    ((0.80, 0.08, 0.70), 0.0, 0.6, None),
    "HandTeal":  ((0.05, 0.55, 0.60), 0.0, 0.5, None),
    "Plate":     ((0.35, 0.37, 0.40), 0.6, 0.4, None),
})
PLUG_MAT = {"yellow": "YelSil", "red": "RedSil", "green": "GreenSil", "blue": "BlueSil", "magenta": "MagSil"}
OUT_PARTS = os.path.join(HERE, "..", "parts", "v5_1")
os.makedirs(OUT_PARTS, exist_ok=True)
D.write(OUT_PARTS)
C, PL, PARTS = D.CELL, D.PLUGS, D.PARTS
TOP = C["table_top"]

E3 = [(1, 0, 0), (0, 1, 0), (0, 0, 1)]
FN = {"+X": (1, 0, 0), "-X": (-1, 0, 0), "+Y": (0, 1, 0), "-Y": (0, -1, 0), "+Z": (0, 0, 1), "-Z": (0, 0, -1)}
FU = {"+X": (0, 1, 0), "-X": (0, -1, 0), "+Y": (-1, 0, 0), "-Y": (1, 0, 0), "+Z": (1, 0, 0), "-Z": (1, 0, 0)}
FV = {"+X": (0, 0, 1), "-X": (0, 0, 1), "+Y": (0, 0, 1), "-Y": (0, 0, 1), "+Z": (0, 1, 0), "-Z": (0, -1, 0)}


def hole_xyz(spec, h, out=0.0):
    f = h["face"]; ax = "XYZ".index(f[1])
    half = spec["size"][ax] / 2
    n, u, v = FN[f], FU[f], FV[f]
    return tuple(n[i] * (half + out) + u[i] * h["u"] + v[i] * h["v"] for i in range(3))


def chosen(h):
    return D.plug_choice(h)


def face_holes(spec, face):
    """canonical order inside a face (same as v5_1_core.Part.face_holes): robot holes only, plug XS..XL then u, v"""
    hs = [h for h in spec["holes"] if h["face"] == face and chosen(h)[0] is not None]
    return sorted(hs, key=lambda h: (D.ORDER.index(chosen(h)[0]), round(h["u"], 4), round(h["v"], 4)))


def draw_body(pn):
    sp = PARTS[pn]
    w.box((0, 0, 0), tuple(sp["size"]), "PartAlu")
    for h in sp["holes"]:
        if h.get("bore_wall"):
            continue                                        # inside a bore: not visible on the face
        axis = h["face"][1]
        ring = (h["chamfer_d"] / 2) if h.get("chamfer_d") else h["d"] / 2 + 0.0004
        w.cyl(hole_xyz(sp, h, 0.00012), ring, 0.00024, "SpotFace", axis=axis)      # entry chamfer (or thin edge)
        w.cyl(hole_xyz(sp, h, 0.00030), h["d"] / 2, 0.0004, "HoleDark", axis=axis)


def draw_cap(sp, h):
    """The plug end sticking out of the hole: a taper from the hole diameter at the face to top_d at its end,
    drawn as 3 stacked cylinders; its end disc is what the up camera sees."""
    k, protrude = chosen(h)
    g = PL[k]
    mat = PLUG_MAT[g["color"]]
    axis = h["face"][1]
    for i in range(3):
        f0, f1 = i / 3, (i + 1) / 3
        r = (h["d"] + (g["top_d"] - h["d"]) * (f0 + f1) / 2) / 2
        w.cyl(hole_xyz(sp, h, protrude * (f0 + f1) / 2), r, protrude / 3 + 0.0001, mat, axis=axis)


def draw_plug(size):
    """One plain tapered plug standing big end down, origin at the collet top (seat_z): pocket below, tip up."""
    g = PL[size]
    mat = PLUG_MAT[g["color"]]
    n = 5
    z0, z1 = -g["pocket"], g["H"] - g["pocket"]
    for i in range(n):
        f0, f1 = i / n, (i + 1) / n
        r = (g["top_d"] + (g["tip_d"] - g["top_d"]) * (f0 + f1) / 2) / 2
        w.cyl((0, 0, z0 + (z1 - z0) * (f0 + f1) / 2), r, (z1 - z0) / n + 0.0001, mat)


def write(path):
    open(path, "w").write(w.text())


# ------------------------------------------------------------------ part props
for pn, sp in PARTS.items():
    w = W(); w.open("body_" + pn.replace("-", "_")); draw_body(pn); w.close()
    write(os.path.join(OUT_PARTS, f"body_{pn}.usda"))
    w = W(); w.open("done_" + pn.replace("-", "_")); draw_body(pn)
    for h in sp["holes"]:
        if chosen(h)[0] is not None:
            draw_cap(sp, h)
    w.close(); write(os.path.join(OUT_PARTS, f"done_{pn}.usda"))
    for face in ["+X", "-X", "+Y", "-Y", "+Z", "-Z"]:
        hs = face_holes(sp, face)
        for mask in range(1, 2 ** len(hs)):                       # every subset: any order, pops, skipped holes
            w = W(); w.open(f"caps_{pn.replace('-', '_')}_{face[0] == '+' and 'p' or 'm'}{face[1]}_{mask}")
            for b, h in enumerate(hs):
                if mask >> b & 1:
                    draw_cap(sp, h)
            w.close()
            write(os.path.join(OUT_PARTS, f"cap_{pn}_{face.replace('+', 'p').replace('-', 'm')}_{mask}.usda"))
for s in PL:
    w = W(); w.open("plug_" + s); draw_plug(s); w.close(); write(os.path.join(OUT_PARTS, f"plug_{s}.usda"))
w = W(); w.open("st_jaw", (0, 0, 0), None, "Rubber")
w.box((0, 0.004, 0), (0.024, 0.008, 0.022), "Foam")                                     # pocketed foam pad face
w.cyl((0, -0.004, 0), 0.011, 0.008, "Rubber", axis="Y")                                 # pad backing
w.cyl((0, -0.020, 0), 0.008, 0.030, "Galv", axis="Y")                                   # rod (sign of Y handled by prop yaw)
w.close(); write(os.path.join(OUT_PARTS, "st_jaw.usda"))
PP = C["palm_plate"]
w = W(); w.open("palm_plate", (0, 0, 0), None, "Plate")                                 # palm stop plate (tool frame)
w.box((0, 0, 0), tuple(PP), "Plate")
for dx in (-0.011, 0.011):
    w.cyl((dx, 0, -0.0025), 0.002, 0.003, "Galv")                                       # screws
w.close(); write(os.path.join(OUT_PARTS, "palm_plate.usda"))

# ================================================================== CELL SCENE
w = W()
X0, X1, Y0, Y1 = C["table"]
w.open("PlugCell51")
# ---- 1. rolling base + table top ---------------------------------------------------------------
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
for x in (-0.30, 0.05, 0.40):
    w.box((x, Y0 + 0.015, 0.50), (0.30, 0.01, 0.20), "Cabinet")
    w.box((x, Y0 + 0.005, 0.57), (0.12, 0.012, 0.015), "Galv")
w.box((X1 + 0.03, 0.30, 0.62), (0.03, 0.14, 0.10), "CabDark")                       # 4G modem
for dy in (-0.04, 0.04):
    w.box((X1 + 0.03, 0.30 + dy, 0.74), (0.012, 0.012, 0.14), "Rubber")

# ---- 2. infeed belt (loaded from outside the guard) + guard tunnel ------------------------------
B = C["belt"]; BX0, BX1 = B["x"]; BY0, BY1 = B["y"]; BZ = B["z"]; BXC = (BX0 + BX1) / 2
w.box((BXC, (BY0 + BY1) / 2, (TOP + BZ - 0.006) / 2 if False else BZ - 0.020), (BX1 - BX0 + 0.05, BY1 - BY0, 0.030), "Steel")
w.box((BXC, (BY0 + BY1) / 2, BZ - 0.0025), (BX1 - BX0, BY1 - BY0 - 0.03, 0.005), "BeltBlk")
for yy in (BY0 + 0.012, BY1 - 0.012):
    w.cyl((BXC, yy, BZ - 0.016), 0.016, BX1 - BX0 + 0.01, "Galv", axis="X")
for xx in (BX0 - 0.018, BX1 + 0.018):
    w.box((xx, (BY0 + BY1) / 2, BZ - 0.006), (0.010, BY1 - BY0, 0.036), "Galv")      # low side guides (6 mm above belt)
for yy in (Y1 + 0.20, BY1 - 0.04):                                                    # legs under the cantilever
    for xx in (BX0, BX1):
        w.box((xx, yy, (BZ - 0.035) / 2), (0.04, 0.04, BZ - 0.035), "Steel")
w.box((BX1 + 0.06, BY1 - 0.06, BZ - 0.06), (0.09, 0.12, 0.09), "FrameBlue")          # belt drive
w.cyl((BX1 + 0.06, BY1 - 0.06, BZ - 0.06), 0.03, 0.10, "Steel", axis="X")
TY = 0.725                                                                              # guard line
w.box((BXC, TY, BZ + 0.115), (BX1 - BX0 + 0.08, 0.05, 0.010), "Galv")                  # tunnel roof (110 mm gap)
for xx in (BX0 - 0.035, BX1 + 0.035):
    w.box((xx, TY, BZ + 0.06), (0.010, 0.05, 0.12), "Galv")
for xx in (X0 + 0.02, X1 - 0.02):                                                      # light curtain posts
    w.box((xx, TY, (TOP + 1.55) / 2), (0.035, 0.035, 1.55 - TOP), "Yellow")
    w.box((xx + (0.019 if xx < 0 else -0.019), TY, (TOP + 1.50) / 2), (0.004, 0.02, 1.45 - TOP), "CurtainRx")
w.box(((X0 + X1) / 2, TY, 1.56), (X1 - X0, 0.03, 0.03), "Yellow")
for k, m in enumerate(("LightRed", "LightAmb", "LightGrn")):                            # load-zone stack light
    w.cyl((BX0 - 0.10, 1.02, BZ + 0.20 + 0.05 * k), 0.025, 0.045, m)
w.box((BX0 - 0.10, 1.02, (BZ + 0.19) / 2), (0.02, 0.02, BZ + 0.19), "Steel")
w.box((BX1 + 0.09, 0.95, BZ + 0.02), (0.08, 0.06, 0.04), "Yellow")                     # advance button
w.cyl((BX1 + 0.09, 0.95, BZ + 0.045), 0.018, 0.012, "LightGrn")

# ---- 3. top camera mast with ring light (same camera pose as V4) -------------------------------
MX, MY = C["mast"]
CP_ = C["top_cam"]["pos"]
w.box((MX, MY, (TOP + 1.80) / 2), (0.05, 0.05, 1.80 - TOP), "Steel")
w.box((MX, (MY + CP_[1]) / 2, 1.78), (0.04, CP_[1] - MY + 0.04, 0.04), "Steel")
w.box(((MX + CP_[0]) / 2, CP_[1], 1.78), (abs(MX - CP_[0]) + 0.04, 0.04, 0.04), "Steel")
w.box((CP_[0], CP_[1], 1.735), (0.11, 0.09, 0.05), "CabDark")
for dx in (-0.035, 0.035):
    w.cyl((CP_[0] + dx, CP_[1], 1.708), 0.009, 0.004, "Screen")
for i in range(16):
    a = 2 * math.pi * i / 16
    w.box((CP_[0] + 0.085 * math.cos(a), CP_[1] + 0.085 * math.sin(a), 1.705), (0.03, 0.03, 0.008), "RingLight", q=qz(a))
for k, m in enumerate(("LightRed", "LightAmb", "LightGrn")):
    w.cyl((MX, MY, 1.84 + 0.05 * k), 0.03, 0.045, m)

# ---- 4. insertion heads XS / S / M / L on tall slim posts + bowl feeders --------------------------
SZ, HT, HH = C["seat_z"], C["housing_top"], C["housing_half"]
FY, FT = C["feeder_y"], C["feeder_top"]
hx_all = [xy[0] for xy in C["heads"].values()]
w.box(((min(hx_all) + max(hx_all)) / 2, C["heads"]["S"][1], TOP + 0.01), (max(hx_all) - min(hx_all) + 0.14, 0.12, 0.02), "Steel")
for k, (hx, hy) in C["heads"].items():
    g = PL[k]; mat = PLUG_MAT[g["color"]]; NR = C["nozzle_r"][k]
    w.box((hx, hy, (TOP + HT) / 2), (2 * HH, 2 * HH, HT - TOP), "HeadBody")             # housing (load cell + guide inside)
    w.box((hx, hy - HH - 0.002, HT - 0.03), (0.05, 0.004, 0.035), "Screen")             # head status display
    w.cyl((hx, hy, HT + 0.004), 0.020, 0.008, "Galv")                                   # load-cell cap
    w.cyl((hx, hy, (HT + SZ - 0.0005) / 2 + 0.002), NR, SZ - 0.0005 - HT - 0.004, "Steel")   # tall slim float post
    w.cyl((hx, hy, HT + 0.012), NR + 0.004, 0.010, "Rubber")                            # lateral float (compliance)
    w.cyl((hx, hy, SZ - 0.0007), g["cap_r"] + 0.0006, 0.0006, "HoleDark")              # collet pocket
    for s_ in (-1, 1):                                                                  # collet fingers
        w.box((hx + s_ * (NR + 0.003), hy, SZ - 0.006), (0.005, 0.010, 0.012), "Galv")
    w.cyl((hx + NR + 0.010, hy, HT - 0.02), 0.006, 0.05, "CabDark")                    # collet cylinder
    w.box((hx - NR - 0.006, hy + 0.004, SZ - 0.004), (0.004, 0.004, 0.004), "Screen")  # fibre presence sensor
    w.box((hx + 0.026, hy + 0.026, HT + 0.010), (0.010, 0.010, 0.020), "LightGrn")      # head OK light
    # bowl feeder behind the head + linear track to the escapement
    w.box((hx, FY, (TOP + FT - 0.07) / 2), (0.15, 0.17, FT - 0.07 - TOP), "Steel")
    w.cyl((hx, FY, FT - 0.035), 0.075, 0.07, "Bowl")
    w.cyl((hx, FY, FT - 0.040), 0.068, 0.062, "CabDark")
    for i in range(10):
        a, r = 2.1 * i, 0.012 + 0.05 * ((i * 37) % 11) / 11
        w.cyl((hx + r * math.cos(a), FY + r * math.sin(a), FT - 0.072 + 0.004 * (i % 2) + 0.02), g["cap_r"], g["H"] * 0.5, mat,
              axis="X" if i % 2 else "Y")
    trk_len = (FY + 0.075) - (hy - HH)
    w.box((hx, (FY + 0.075 + hy - HH) / 2, (FT + HT - 0.02) / 2), (0.016, abs(trk_len), 0.010), "Galv",
          q=qx(math.atan2((FT - HT + 0.02), abs(trk_len))))
    w.box((hx, hy - HH - 0.012, HT - 0.035), (0.03, 0.025, 0.05), "CabDark")            # escapement + blow-feed block
for xx in (0.0, 0.42):                                                                   # sign posts behind the feeders
    w.box((xx, -0.655, (TOP + 1.05) / 2), (0.02, 0.02, 1.05 - TOP), "Steel")
sign(["XS #10-24 M4   S 1/4-20 M5 M6", "M 5/16 M8   L 3/8 M10"], (0.21, -0.648, 1.10), yaw=math.pi / 2, pix=0.006)
RB = C["plug_reject"]
w.box((RB[0], RB[1], TOP + 0.004), (0.12, 0.10, 0.008), "RejectRed")
for dx, dy, lx, ly in ((0, 0.05, 0.12, 0.006), (0, -0.05, 0.12, 0.006), (0.06, 0, 0.006, 0.10), (-0.06, 0, 0.006, 0.10)):
    w.box((RB[0] + dx, RB[1] + dy, TOP + 0.035), (lx, ly, 0.07), "RejectRed")
w.box(((max(hx_all) + RB[0]) / 2 + 0.01, (C["heads"]["L"][1] + RB[1]) / 2, HT - 0.06), (0.10, 0.018, 0.018), "Galv",
      q=qz(math.atan2(RB[1] - C["heads"]["L"][1], RB[0] - max(hx_all))))

# ---- 5. up-looking registration camera + ring light + air ring ---------------------------------
UX, UY, UZ = C["up_cam"]
w.box((UX, UY, (TOP + UZ - 0.012) / 2), (0.06, 0.06, UZ - 0.012 - TOP), "CabDark")
w.cyl((UX, UY, UZ - 0.006), 0.018, 0.012, "Screen")
for i in range(16):
    a = 2 * math.pi * i / 16
    w.box((UX + 0.034 * math.cos(a), UY + 0.034 * math.sin(a), UZ - 0.002), (0.012, 0.012, 0.006), "RingLight", q=qz(a))
for i in range(20):                                                                     # air ring (blow-off)
    a = 2 * math.pi * i / 20
    w.box((UX + 0.048 * math.cos(a), UY + 0.048 * math.sin(a), UZ + 0.006), (0.010, 0.006, 0.010), "Galv", q=qz(a))
w.box((UX + 0.06, UY, UZ - 0.03), (0.05, 0.02, 0.02), "Galv")
sign(["UP CAMERA"], (UX, UY - 0.06, TOP + 0.05), yaw=-math.pi / 2, pix=0.004)

# ---- 6. regrasp / flip station -----------------------------------------------------------------
SX, SY = C["station"]; JZ = C["jaw_z"]
w.box((SX, SY, (TOP + JZ - 0.075) / 2), (0.12, 0.22, JZ - 0.075 - TOP), "Steel")
for s_ in (-1, 1):
    yy = SY + s_ * 0.090
    w.box((SX, yy, (JZ - 0.075 + JZ + 0.03) / 2), (0.06, 0.024, 0.105), "Galv")
    w.cyl((SX, SY + s_ * 0.078, JZ), 0.016, 0.026, "CabDark", axis="Y")                 # jaw cylinder
w.box((SX, SY - 0.120, JZ), (0.07, 0.040, 0.07), "FrameBlue")                           # 180 deg rotary actuator
w.cyl((SX, SY - 0.101, JZ), 0.025, 0.006, "Galv", axis="Y")
w.box((SX + 0.045, SY - 0.120, JZ - 0.05), (0.02, 0.03, 0.03), "Yellow")                # valve
sign(["FLIP / REGRASP"], (SX - 0.062, SY, JZ - 0.11), yaw=math.pi, pix=0.004)

# ---- 7. foam cradle on the reorient column (a part can be set down on a face that has plugs in it) ----
RX, RY = C["reorient_pad"]; RZ_, RH = C["reorient_z"], C["reorient_half"]
FD = D.RULES["foam_depth"]
w.box((RX, RY, (TOP + RZ_ - FD) / 2), (2 * RH, 2 * RH, RZ_ - FD - TOP), "Galv")
w.box((RX, RY, RZ_ - FD / 2), (2 * RH, 2 * RH, FD), "Foam")                               # plugs sink in here
for s_ in (-1, 1):                                                                          # cradle cheeks
    w.box((RX + s_ * (RH + 0.004), RY, RZ_ - FD / 2), (0.008, 2 * RH, FD + 0.008), "Galv")
sign(["FOAM CRADLE"], (RX, RY - RH - 0.012, RZ_ - 0.03), yaw=-math.pi / 2, pix=0.0032)

# ---- 8. outbound foam tray, HOLD tote ---------------------------------------------------------
OT = C["out_tray"]
w.box(((OT["x"][0] + OT["x"][1]) / 2, (OT["y"][0] + OT["y"][1]) / 2, TOP + 0.005), (OT["x"][1] - OT["x"][0], OT["y"][1] - OT["y"][0], 0.01), "Steel")
w.box(((OT["x"][0] + OT["x"][1]) / 2, (OT["y"][0] + OT["y"][1]) / 2, (TOP + 0.01 + OT["z"]) / 2), (OT["x"][1] - OT["x"][0] - 0.01, OT["y"][1] - OT["y"][0] - 0.01, OT["z"] - TOP - 0.01), "Foam")
for xx in (0.4075, 0.5125):
    w.box((xx, (OT["y"][0] + OT["y"][1]) / 2, OT["z"] + 0.0004), (0.003, OT["y"][1] - OT["y"][0] - 0.02, 0.0008), "Label")
for yy in (0.16, 0.26, 0.36):
    w.box(((OT["x"][0] + OT["x"][1]) / 2, yy, OT["z"] + 0.0004), (OT["x"][1] - OT["x"][0] - 0.02, 0.003, 0.0008), "Label")
for s_ in (-1, 1):
    w.box((OT["x"][1] + 0.01, (OT["y"][0] + OT["y"][1]) / 2 + s_ * 0.08, OT["z"] - 0.01), (0.02, 0.06, 0.02), "Galv")   # handles
sign(["DONE - TO JIGGING"], (OT["x"][1] + 0.005, (OT["y"][0] + OT["y"][1]) / 2, OT["z"] + 0.05), yaw=0.0, pix=0.0045)
HX, HY = C["hold_tote"]
w.box((HX, HY, TOP + 0.004), (0.18, 0.16, 0.008), "HoldAmber")
for dx, dy, lx, ly in ((0, 0.08, 0.18, 0.006), (0, -0.08, 0.18, 0.006), (0.09, 0, 0.006, 0.16), (-0.09, 0, 0.006, 0.16)):
    w.box((HX + dx, HY + dy, TOP + 0.04), (lx, ly, 0.08), "HoldAmber")
sign(["HOLD"], (HX + 0.093, HY, TOP + 0.10), yaw=0.0, pix=0.006, board="HoldAmber", ink="FloorBlk")

# ---- 9. operator side: HMI, scanner, job traveller, e-stop -------------------------------------
w.box((X1 + 0.08, 0.66, 0.95), (0.04, 0.04, 0.45), "Steel")
w.box((X1 + 0.08, 0.68, 1.20), (0.30, 0.03, 0.20), "CabDark", q=qz(-0.5))
w.box((X1 + 0.086, 0.693, 1.20), (0.27, 0.004, 0.17), "Screen", q=qz(-0.5))
w.box((X1 + 0.02, 0.88, BZ + 0.02), (0.05, 0.08, 0.04), "CabDark")                       # scanner cradle
w.box((X1 + 0.02, 0.88, BZ + 0.06), (0.03, 0.03, 0.07), "Yellow", q=qx(0.3))
w.box((BX1 + 0.20, 1.05, BZ + 0.0005), (0.21, 0.297, 0.001), "Paper")                    # job traveller
w.box((BX1 + 0.20, 0.96, BZ + 0.0012), (0.12, 0.03, 0.0005), "FloorBlk")                 # its barcode
w.box((0.50, Y1 + 0.02, TOP - 0.03), (0.08, 0.04, 0.06), "Yellow")
w.cyl((0.50, Y1 + 0.045, TOP - 0.03), 0.022, 0.025, "LightRed", axis="Y")
w.close()

sign(["PLUG CELL V5.1", "PART-TO-TOOL"], (0.09, TY - 0.01, 1.70), yaw=-math.pi / 2, pix=0.010)
sign(["LOAD ANY WAY UP", "PARTS NOT TOUCHING"], (BXC, BY1 + 0.005, BZ + 0.20), yaw=0.0 + math.pi, pix=0.006)

# ---- 8b. HAND tray: parts with a hole a person must plug (bore wall / too shallow / no head) + ticket -----
HTR = C["hand_tray"]
hcx, hcy = (HTR["x"][0] + HTR["x"][1]) / 2, (HTR["y"][0] + HTR["y"][1]) / 2
w.open("HandTray")
w.box((hcx, hcy, TOP + 0.005), (HTR["x"][1] - HTR["x"][0], HTR["y"][1] - HTR["y"][0], 0.01), "HandTeal")
w.box((hcx, hcy, (TOP + 0.01 + HTR["z"]) / 2), (HTR["x"][1] - HTR["x"][0] - 0.01, HTR["y"][1] - HTR["y"][0] - 0.01,
                                                HTR["z"] - TOP - 0.01), "Foam")
for dx, dy, lx, ly in ((0, 0.1, 0.2, 0.006), (0, -0.1, 0.2, 0.006), (0.1, 0, 0.006, 0.2), (-0.1, 0, 0.006, 0.2)):
    w.box((hcx + dx, hcy + dy, TOP + 0.03), (lx, ly, 0.05), "HandTeal")
w.box((HTR["x"][0] + 0.03, hcy, TOP + 0.10), (0.004, 0.12, 0.08), "Paper")                 # ticket printer slot
w.close()
sign(["HAND FINISH", "PERSON PLUGS"], (HTR["x"][0] - 0.004, hcy, TOP + 0.13), yaw=math.pi, pix=0.0042,
     board="HandTeal", ink="Label")

# ---- 8c. perimeter guard panels (back and sides); the operator side has the light curtain ---------
for (x0, y0, x1, y1) in ((X0 - 0.2, Y0 - 0.2, X1 + 0.2, Y0 - 0.2), (X0 - 0.2, Y0 - 0.2, X0 - 0.2, TY - 0.02),
                         (X1 + 0.2, Y0 - 0.2, X1 + 0.2, TY - 0.02)):
    fence_panel(x0, y0, x1, y1, h=1.20, z0=0.12)
for (x, y) in ((X0 - 0.2, Y0 - 0.2), (X1 + 0.2, Y0 - 0.2), (X0 - 0.2, TY - 0.02), (X1 + 0.2, TY - 0.02)):
    post(x, y, h=1.36)

# ---- 10. floor: cell outline + operator zone ---------------------------------------------------
w.open("Floor")
for p0, p1 in [((X0 - 0.2, Y0 - 0.2), (X1 + 0.2, Y0 - 0.2)), ((X1 + 0.2, Y0 - 0.2), (X1 + 0.2, TY)),
               ((X1 + 0.2, TY), (X0 - 0.2, TY)), ((X0 - 0.2, TY), (X0 - 0.2, Y0 - 0.2))]:
    floor_line(p0, p1, 0.04, "FloorBlk")
for p0, p1 in [((X0 - 0.2, BY1 + 0.55), (X1 + 0.2, BY1 + 0.55)), ((X1 + 0.2, BY1 + 0.55), (X1 + 0.2, TY + 0.02)),
               ((X0 - 0.2, BY1 + 0.55), (X0 - 0.2, TY + 0.02))]:
    floor_line(p0, p1, 0.06, "FloorYel")
w.close()

# ---- 11. lights: over the infeed (down), at the up camera (up), over the heads (down) ----------
def disk_light(name, pos, intensity, radius, up=False):
    w.line(f'def DiskLight "{name}"')
    w.line("{")
    for nm, v in (("intensity", intensity), ("radius", radius)):
        w.line(f"    float inputs:{nm} = {v}")
        w.line(f"    float {nm} = {v}")
    w.line(f"    double3 xformOp:translate = ({pos[0]}, {pos[1]}, {pos[2]})")
    if up:
        w.line("    quatf xformOp:orient = (0, 1, 0, 0)")
        w.line('    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]')
    else:
        w.line('    uniform token[] xformOpOrder = ["xformOp:translate"]')
    w.line("}")


disk_light("InfeedLight", (BXC, 0.47, 1.55), 16000, 0.10)
disk_light("UpCamLight", (UX, UY, UZ + 0.004), 9000, 0.03, up=True)
disk_light("HeadLight", (0.30, -0.36, 1.45), 9000, 0.08)
disk_light("StationLight", (SX, SY, 1.45), 6000, 0.06)

write(os.path.join(HERE, "plug_cell_v5_1.usda"))
print("wrote plug_cell_v5_1.usda and", len(os.listdir(OUT_PARTS)), "files in parts/v5_1")

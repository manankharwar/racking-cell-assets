"""V5.1 part-to-tool plugging cell: the data every other V5.1 file reads (no USD here, no keys). V5 is untouched.

What changed from V5 (doc 50, Dec 2 2026):
  * Plugs sit in the DRILLED (minor) diameter of a tapped hole, not its nominal size. Every hole now carries its thread,
    drilled diameter, entry chamfer and blind depth. V5 labelled holes by nominal size (M6 = 6 mm), which put every
    plug class one thread size off.
  * Plug heads use the geometry of real Essentra EPDM/silicone tapered masking plugs (plain taper, no flange):
        XS  STP006020D  1.6-5.1 mm x 19.1 mm   Essentra lists it for #10-24 / M4
        S   STP012025   3.2-6.3 mm x 19.1 mm   1/4-20 / M6 (and 12-24)
        M   STP018034   4.7-8.7 mm x 25.4 mm   5/16-18 / M8
        L   STP025037D  6.4-9.5 mm x 19.1 mm   3/8-16 / M10 (taper from Essentra; listing checked Dec 2)
        XL  STP031050C  7.9-12.7 mm            M12, OPTIONAL head (off by default; height assumed)
    The sim draws them colour-coded by size (yellow / red / green / blue / magenta), as colour-coded silicone plugs
    are sold; black EPDM would need a size-based check instead of a colour check (bench item).
  * Lead-in (how far off-centre the hole may be and still catch the plug tip) and insertion depth now come from that
    geometry. Plugs with the hole mid-range go deep (11-15 mm), so blind holes get a depth check.
  * Four heads (XS, S, M, L) instead of V5's three; the up camera stands inside the head bank.
  * New part BRKT-4F: a hardcoat sensor bracket with blind #10-24 and 1/4-20 holes (what shops described), one of
    them too shallow for any plug with enough lead-in, so it goes to a person.

Units: metres, newtons. Isaac world frame, Z up. Robot base at the origin, table top z = 0.75.
Part frame: origin at the centre of the part's bounding box, axes along its edges.
Face frames (u, v, outward normal n), all right-handed (n = u x v):
  +X: u=+Y v=+Z   -X: u=-Y v=+Z   +Y: u=-X v=+Z   -Y: u=+X v=+Z   +Z: u=+X v=+Y   -Z: u=+X v=-Y
A hole is (face, u, v) measured from the face centre.
"""
import json, os

# ------------------------------------------------------------------------------------------------ threads
# drilled = tap-drill / minor diameter the plug seals on; major = thread major diameter (the entry chamfer goes to
# about major + 0.5 mm when the drawing calls for one).
THREADS = {
    "#10-24":   {"drilled": 0.00380, "major": 0.00483},
    "M5x0.8":   {"drilled": 0.00420, "major": 0.00500},
    "1/4-20":   {"drilled": 0.00510, "major": 0.00635},
    "M6x1":     {"drilled": 0.00500, "major": 0.00600},
    "5/16-18":  {"drilled": 0.00660, "major": 0.00794},
    "M8x1.25":  {"drilled": 0.00680, "major": 0.00800},
    "3/8-16":   {"drilled": 0.00840, "major": 0.00953},
    "M10x1.5":  {"drilled": 0.00850, "major": 0.01000},
    "M12x1.75": {"drilled": 0.01020, "major": 0.01200},
}

# ------------------------------------------------------------------------------------------------ plug heads
# Geometry: Essentra catalogue (tip_d = minimum taper diameter, top_d = maximum, H = overall height).
# Forces and delta_n (push past first contact to reach F_seat) are ENGINEERING ASSUMPTIONS until the bench
# (load cell + test block) measures them.
ORDER = ["XS", "S", "M", "L", "XL"]
PLUGS = {
    "XS": {"sku": "Essentra STP006020D", "serves": "#10-24, M4", "tip_d": 0.0016, "top_d": 0.0051, "H": 0.0191,
           "color": "yellow", "F_seat": 10.0, "F_ret": 8.0, "F_tug": 4.0, "delta_n": 0.0015, "enabled": True},
    "S":  {"sku": "Essentra STP012025", "serves": "1/4-20, M6, M5", "tip_d": 0.0032, "top_d": 0.0063, "H": 0.0191,
           "color": "red", "F_seat": 14.0, "F_ret": 11.0, "F_tug": 5.5, "delta_n": 0.0015, "enabled": True},
    "M":  {"sku": "Essentra STP018034-10C", "serves": "5/16-18, M8", "tip_d": 0.0047, "top_d": 0.0087, "H": 0.0254,
           "color": "green", "F_seat": 18.0, "F_ret": 14.5, "F_tug": 7.0, "delta_n": 0.0015, "enabled": True},
    "L":  {"sku": "Essentra STP025037D", "serves": "3/8-16, M10", "tip_d": 0.0064, "top_d": 0.0095, "H": 0.0191,
           "color": "blue", "F_seat": 22.0, "F_ret": 17.5, "F_tug": 8.5, "delta_n": 0.0015, "enabled": True},
    "XL": {"sku": "Essentra STP031050C (height assumed)", "serves": "M12", "tip_d": 0.0079, "top_d": 0.0127,
           "H": 0.0254, "color": "magenta", "F_seat": 28.0, "F_ret": 22.0, "F_tug": 11.0, "delta_n": 0.0015,
           "enabled": False},
}
for _k, _p in PLUGS.items():
    _p["cap_r"] = _p["top_d"] / 2            # the visible plug end
    _p["pocket"] = 0.003                     # depth of the big end held in the nozzle collet

# plug choice rules (doc 50): hole sideways error 1 sigma = 0.24 mm (doc 37 budget)
RULES = {
    "sigma": 0.00024,
    "leadin_normal": 0.00073,     # >= 3 sigma: normal push
    "leadin_min": 0.00045,        # 1.9-3 sigma: FINE mode (a close look centred on the hole + spiral search armed)
    "chamfer_eta": 0.6,           # share of an entry chamfer a soft tip really slides down (float head)
    "depth_margin": 0.0010,       # blind hole: plug tip must stop this far above the bottom
    "min_protrude": 0.0045,       # plug must stick out this much: 3 mm in the collet + 1.5 mm clear of it
    "spiral_reach": 0.0010,       # spiral search radius at the head after an EARLY_SPIKE
    "foam_depth": 0.015,          # flip cradle / outbound tray foam: caps up to this long sink in
}


def H(hid, face, u, v, thread, depth=None, mask=True, chamfer=True, note="", bore_wall=False, d=None):
    """depth: blind drill depth (m, full diameter) or None for a through hole. d: visible diameter for unthreaded
    features (bores, pilots); threaded holes take the drilled diameter."""
    t = THREADS.get(thread)
    dd = d if d is not None else (t["drilled"] if t else 0.006)
    ch = (t["major"] + 0.0005) if (t and chamfer) else None
    return {"id": hid, "face": face, "u": u, "v": v, "thread": thread, "d": dd, "chamfer_d": ch, "depth": depth,
            "mask": mask, "note": note, "bore_wall": bore_wall}


# ------------------------------------------------------------------------------------------------ parts
# Made-up but realistic multi-face aluminium parts (6061-T6, anodize, threads masked). V5's three parts keep their
# shape and hole positions; their callouts are re-stated as real threads with drill depths.
PARTS = {
    "MANI-6F": {
        "label": "hydraulic manifold block, ports on all 6 faces", "size": [0.068, 0.056, 0.048], "mass": 0.47,
        "finish": "Type II clear", "holes": [
            H("Z1", "+Z", -0.017, 0.010, "3/8-16", 0.018),
            H("Z2", "+Z", 0.017, 0.010, "3/8-16", 0.018),
            H("Z3", "+Z", 0.000, -0.015, "M8x1.25", 0.018),
            H("Z4", "+Z", -0.024, -0.017, "vent", None, mask=False, d=0.005, note="drawing: anodize through, leave open"),
            H("z1", "-Z", 0.000, 0.000, "M10x1.5", 0.020),
            H("z2", "-Z", -0.024, 0.017, "1/4-20", 0.016),
            H("z3", "-Z", 0.024, -0.017, "1/4-20", 0.016),
            H("X1", "+X", 0.000, 0.012, "M10x1.5", 0.020),
            H("x1", "-X", 0.000, 0.012, "M10x1.5", 0.020),
            H("Y1", "+Y", -0.019, 0.000, "M6x1", 0.016),
            H("Y2", "+Y", 0.019, 0.000, "M6x1", 0.016),
            H("y1", "-Y", -0.019, 0.000, "M6x1", 0.016),
            H("y2", "-Y", 0.019, 0.000, "M6x1", 0.016),
        ]},
    "BLOK-5F": {
        "label": "sensor block: central sensor bore (anodized) with a cross-drilled #10-24 vent in its wall",
        "size": [0.064, 0.052, 0.044], "mass": 0.38, "finish": "Type II black", "holes": [
            H("z1", "-Z", 0.000, 0.000, "sensor bore", None, mask=False, d=0.016, note="anodize inside, leave open"),
            H("zb", "-Z", 0.000, 0.000, "#10-24", 0.010, note="cross hole in the bore wall", bore_wall=True),
            H("z2", "-Z", -0.022, 0.016, "1/4-20", 0.016),
            H("z3", "-Z", 0.022, -0.016, "1/4-20", 0.016),
            H("X1", "+X", 0.000, -0.012, "M8x1.25", 0.018),
            H("x1", "-X", 0.000, -0.012, "M8x1.25", 0.018),
            H("Y1", "+Y", 0.000, 0.000, "M10x1.5", 0.020),
            H("Y2", "+Y", 0.020, 0.008, "#10-24", 0.016),
            H("y1", "-Y", 0.000, 0.000, "M10x1.5", 0.020),
        ]},
    "VALV-3F": {
        "label": "valve body, ports on 3 faces", "size": [0.050, 0.044, 0.040], "mass": 0.22, "finish": "Type II clear",
        "holes": [
            H("z1", "-Z", -0.012, 0.000, "3/8-16", 0.018),
            H("z2", "-Z", 0.012, 0.000, "3/8-16", 0.018),
            H("X1", "+X", 0.000, 0.000, "5/16-18", 0.018),
            H("x1", "-X", 0.000, 0.004, "5/16-18", 0.018),
            H("x2", "-X", 0.012, -0.010, "pilot", None, mask=False, d=0.004, note="leave open"),
        ]},
    "BRKT-4F": {
        "label": "sensor bracket, hardcoat: blind #10-24 and 1/4-20 holes", "size": [0.062, 0.040, 0.024], "mass": 0.16,
        "finish": "Type III hardcoat", "holes": [
            H("B1", "+Z", -0.022, 0.010, "#10-24", 0.016),
            H("B2", "+Z", 0.022, 0.010, "#10-24", 0.016),
            H("B3", "+Z", -0.022, -0.010, "#10-24", 0.016),
            H("B4", "+Z", 0.022, -0.010, "#10-24", 0.009, note="short blind hole: the XS plug would bottom out"),
            H("B5", "+Z", 0.000, 0.000, "#10-24", 0.009, chamfer=False,
              note="short blind hole, no chamfer: no plug fits with enough lead-in"),
            H("Y1", "+Y", -0.018, 0.000, "1/4-20", 0.016),
            H("Y2", "+Y", 0.018, 0.000, "1/4-20", 0.016),
            H("z1", "-Z", 0.012, 0.000, "M6x1", 0.016),
            H("x1", "-X", 0.000, 0.000, "1/4-20", 0.012, mask=False, note="datum pin hole, leave open"),
        ]},
}

# ------------------------------------------------------------------------------------------------ plug choice
# Same rule as v5_1_core.choose_plug (kept here so the scene generator can draw the right plug in every hole without
# the controller code). The build checks both give the same answer.
def plug_geom(pg, hole_d):
    tip, top, Hh = pg["tip_d"], pg["top_d"], pg["H"]
    if not (tip < hole_d < top):
        return None
    z_c = (hole_d - tip) / (top - tip) * Hh
    return {"z_c": z_c, "tip_depth": z_c + pg["delta_n"], "protrude": Hh - z_c - pg["delta_n"]}


def plug_choice(h, plugs=PLUGS, rules=RULES):
    """-> (plug class or None, protrude m)"""
    if not h["mask"] or h.get("bore_wall"):
        return None, 0.0
    best = None
    for k in ORDER:
        pg = plugs[k]
        g = plug_geom(pg, h["d"])
        if g is None or not pg.get("enabled", True) or g["protrude"] < rules["min_protrude"]:
            continue
        if h.get("depth") is not None and g["tip_depth"] + rules["depth_margin"] > h["depth"]:
            continue
        li = (h["d"] - pg["tip_d"]) / 2 + (rules["chamfer_eta"] * max(0.0, h["chamfer_d"] - h["d"]) / 2
                                           if h.get("chamfer_d") else 0.0)
        if li < rules["leadin_min"]:
            continue
        if best is None or li > best[0]:
            best = (li, k, g["protrude"])
    return (best[1], best[2]) if best else (None, 0.0)


# ------------------------------------------------------------------------------------------------ cell layout
TOP = 0.75
CELL = {
    "table_top": TOP,
    "table": [-0.52, 0.70, -0.66, 0.80],                       # x0 x1 y0 y1
    "belt": {"x": [-0.24, 0.16], "y": [0.28, 1.18], "z": 0.780,
             "pick_y": [0.30, 0.66], "load_y": [0.76, 1.12], "index": 0.46},
    "markers": {"red": [-0.35, 0.26], "green": [0.27, 0.26], "yellow": [0.27, 0.68], "magenta": [-0.35, 0.68]},
    "marker_z": 0.7805,
    "top_cam": {"pos": [-0.04, 0.44, 1.70], "target": [-0.04, 0.47, 0.78], "fov": 48, "w": 1280, "h": 720},
    # four insertion heads: tall slim posts (doc 42). The plug stands big end down in a collet pocket; the nozzle
    # post is ~11-15 mm across and rises 60 mm above its housing, with nothing else near it at that height.
    "heads": {"XS": [-0.06, -0.36], "S": [0.12, -0.36], "M": [0.30, -0.36], "L": [0.48, -0.36]},
    "nozzle_r": {"XS": 0.0055, "S": 0.0060, "M": 0.0068, "L": 0.0075, "XL": 0.0085},
    "seat_z": 0.950, "housing_top": 0.890, "housing_half": 0.035,
    "feeder_y": -0.57, "feeder_top": 0.860,
    # up-looking registration camera INSIDE the head bank (V5 what-if run: -9 % cycle time), air ring around the lens
    "up_cam": [0.21, -0.24, 0.790], "up_wd": 0.180, "up_fov": 34, "up_w": 1280, "up_h": 960,
    # regrasp / flip station (jaws along world Y, 180 deg rotary about Y)
    "station": [-0.26, -0.22], "jaw_z": 0.950, "jaw_open_half": 0.062,
    # foam-lined cradle on the reorient column: a part can be set down on a face that already has plugs in it
    "reorient_pad": [-0.26, 0.10], "reorient_z": 0.840, "reorient_half": 0.030,
    "out_tray": {"x": [0.30, 0.62], "y": [0.06, 0.46], "z": 0.780,
                 "slots": [[x, y] for y in (0.11, 0.21, 0.31, 0.41) for x in (0.355, 0.46, 0.565)]},
    "hold_tote": [0.60, -0.08], "plug_reject": [0.62, -0.50],
    # parts with holes a person must plug (bore wall, too shallow, no head for the size) go here with a ticket
    "hand_tray": {"x": [-0.50, -0.30], "y": [0.30, 0.50], "z": 0.780},
    "mast": [-0.43, 0.06],
    "palm_plate": [0.030, 0.030, 0.003],
}


def write(out_dir):
    os.makedirs(out_dir, exist_ok=True)
    lib = {"_note": "V5.1 CAD library. Each hole: face (+X..-Z), u/v on that face from its centre (m), thread, drilled "
                    "diameter d, entry chamfer diameter (None = sharp edge), blind depth (None = through), mask "
                    "(True = plug it, False = drawing says leave open), bore_wall (True = inside a bore: a person "
                    "plugs it). Plug geometry from the Essentra catalogue; forces are assumptions until the bench "
                    "measures them.",
           "plugs": PLUGS, "order": ORDER, "rules": RULES, "threads": THREADS, "parts": PARTS}
    json.dump(lib, open(os.path.join(out_dir, "library_v5_1.json"), "w"), indent=1)
    json.dump(CELL, open(os.path.join(out_dir, "cell_v5_1.json"), "w"), indent=1)


if __name__ == "__main__":
    write(os.path.join(os.path.dirname(os.path.abspath(__file__)), "data"))
    print("ok")

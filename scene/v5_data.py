"""V5 part-to-tool plugging cell: the data every other V5 file reads (no USD here, no keys).

Writes parts/v5/library_v5.json (the "CAD library": parts, holes, plug classes) and parts/v5/cell_v5.json (layout).
Units: metres, newtons. Isaac world frame, Z up. Robot base at the origin, table top z = 0.75.

Part frame: origin at the centre of the part's bounding box, axes along its edges.
Face frames (u, v, outward normal n), all right-handed (n = u x v):
  +X: u=+Y v=+Z   -X: u=-Y v=+Z   +Y: u=-X v=+Z   -Y: u=+X v=+Z   +Z: u=+X v=+Y   -Z: u=+X v=-Y
A hole is (face, u, v) measured from the face centre.
"""
import json, os

# ------------------------------------------------------------------------------------------------ plug classes
# Geometry is what the USD draws. Forces are ENGINEERING ASSUMPTIONS for flanged tapered silicone plugs; the bench
# test (instrumented arbor press) replaces every number in this block before anything is quoted to a shop.
PLUGS = {
    "S": {"label": "flanged tapered silicone plug, M6-M8 / 6-8.5 mm holes", "hole_d": [0.0060, 0.0085],
          "shank_r": 0.0042, "shank_h": 0.012, "cap_r": 0.0065, "cap_h": 0.004, "color": "red",
          "F_ins": 15.0, "F_ret": 12.0, "F_tug": 6.0, "capture": 0.0009, "free_entry": 0.004},
    "M": {"label": "flanged tapered silicone plug, M10-M12 / 8.5-12 mm holes", "hole_d": [0.0085, 0.0120],
          "shank_r": 0.0057, "shank_h": 0.013, "cap_r": 0.0085, "cap_h": 0.0045, "color": "green",
          "F_ins": 22.0, "F_ret": 18.0, "F_tug": 8.0, "capture": 0.0012, "free_entry": 0.0045},
    "L": {"label": "flanged tapered silicone plug, G1/4-M16 / 12-16 mm holes", "hole_d": [0.0120, 0.0160],
          "shank_r": 0.0072, "shank_h": 0.014, "cap_r": 0.0105, "cap_h": 0.005, "color": "blue",
          "F_ins": 30.0, "F_ret": 25.0, "F_tug": 10.0, "capture": 0.0015, "free_entry": 0.005},
}


def H(hid, face, u, v, d, thread, plug, mask=True, note=""):
    return {"id": hid, "face": face, "u": u, "v": v, "d": d, "thread": thread, "plug": plug, "mask": mask, "note": note}


# ------------------------------------------------------------------------------------------------ parts
# Three made-up but realistic multi-face aluminium parts (6061-T6, Type II clear anodize, threads masked).
PARTS = {
    "MANI-6F": {
        "label": "hydraulic manifold block, ports on all 6 faces", "size": [0.068, 0.056, 0.048], "mass": 0.47,
        "holes": [
            H("Z1", "+Z", -0.017, 0.010, 0.011, "M12x1.5", "M"),
            H("Z2", "+Z", 0.017, 0.010, 0.011, "M12x1.5", "M"),
            H("Z3", "+Z", 0.000, -0.015, 0.008, "M8x1.25", "S"),
            H("Z4", "+Z", -0.024, -0.017, 0.008, "drain/vent", "S", mask=False,
              note="drawing: anodize through, leave open"),
            H("z1", "-Z", 0.000, 0.000, 0.014, "G1/4", "L"),
            H("z2", "-Z", -0.024, 0.017, 0.008, "M6x1", "S"),
            H("z3", "-Z", 0.024, -0.017, 0.008, "M6x1", "S"),
            H("X1", "+X", 0.000, 0.012, 0.011, "M10x1", "M"),
            H("x1", "-X", 0.000, 0.012, 0.011, "M10x1", "M"),
            H("Y1", "+Y", -0.019, 0.000, 0.008, "M8x1.25", "S"),
            H("Y2", "+Y", 0.019, 0.000, 0.008, "M8x1.25", "S"),
            H("y1", "-Y", -0.019, 0.000, 0.008, "M8x1.25", "S"),
            H("y2", "-Y", 0.019, 0.000, 0.008, "M8x1.25", "S"),
        ]},
    "BLOK-5F": {
        "label": "sensor block, clean top datum face", "size": [0.064, 0.052, 0.044], "mass": 0.38,
        "holes": [
            H("z1", "-Z", 0.000, 0.000, 0.014, "M16x1.5", "L"),
            H("z2", "-Z", -0.022, 0.016, 0.008, "M6x1", "S"),
            H("z3", "-Z", 0.022, -0.016, 0.008, "M6x1", "S"),
            H("X1", "+X", 0.000, -0.012, 0.008, "M8x1.25", "S"),
            H("x1", "-X", 0.000, -0.012, 0.008, "M8x1.25", "S"),
            H("Y1", "+Y", 0.000, 0.000, 0.011, "M12x1.5", "M"),
            H("Y2", "+Y", 0.020, 0.008, 0.008, "M6x1", "S"),
            H("y1", "-Y", 0.000, 0.000, 0.011, "M12x1.5", "M"),
        ]},
    "VALV-3F": {
        "label": "valve body, ports on 3 faces", "size": [0.050, 0.044, 0.040], "mass": 0.22,
        "holes": [
            H("z1", "-Z", -0.012, 0.000, 0.011, "M10x1", "M"),
            H("z2", "-Z", 0.012, 0.000, 0.011, "M10x1", "M"),
            H("X1", "+X", 0.000, 0.000, 0.008, "M8x1.25", "S"),
            H("x1", "-X", 0.000, 0.004, 0.008, "M8x1.25", "S"),
            H("x2", "-X", 0.012, -0.010, 0.006, "pilot", "S", mask=False, note="leave open"),
        ]},
}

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
    # insertion heads: nozzle axis vertical, plug held cap-down, flange face at seat_z; heads stand proud of
    # everything around them so a held part (and the gripper beside it) can come down onto any nozzle
    "heads": {"S": [0.12, -0.36], "M": [0.30, -0.36], "L": [0.48, -0.36]},
    "seat_z": 0.950, "housing_top": 0.890, "housing_half": 0.035, "nozzle_r": 0.012,
    "feeder_y": -0.57, "feeder_top": 0.860,
    # up-looking registration camera (SMT style) with an air ring around the lens (blow-off on the way in)
    "up_cam": [-0.06, -0.30, 0.820], "up_wd": 0.150, "up_fov": 40, "up_w": 1280, "up_h": 960,
    # regrasp / flip station: two jaws along world Y, pad centres on the line x=st[0], z=jaw_z; 180 deg rotary about Y
    "station": [-0.26, -0.22], "jaw_z": 0.950, "jaw_open_half": 0.062,
    # reorient pad: a narrow raised column, so a gripper lying sideways can set a part down on it
    "reorient_pad": [-0.26, 0.10], "reorient_z": 0.840, "reorient_half": 0.030,
    "out_tray": {"x": [0.30, 0.62], "y": [0.06, 0.46], "z": 0.780,
                 "slots": [[x, y] for y in (0.11, 0.21, 0.31, 0.41) for x in (0.355, 0.46, 0.565)]},
    "hold_tote": [0.60, -0.08], "plug_reject": [0.62, -0.50],
    "mast": [-0.43, 0.06],
}


def write(out_dir):
    os.makedirs(out_dir, exist_ok=True)
    lib = {"_note": "V5 CAD library. Each hole: face (+X..-Z), u/v on that face from its centre (m), visible diameter d, "
                    "thread callout, plug class, mask (True = plug it, False = drawing says leave open). Plug forces are "
                    "assumptions until the bench test measures them.",
           "plugs": PLUGS, "parts": PARTS}
    json.dump(lib, open(os.path.join(out_dir, "library_v5.json"), "w"), indent=1)
    json.dump(CELL, open(os.path.join(out_dir, "cell_v5.json"), "w"), indent=1)


if __name__ == "__main__":
    write(os.path.join(os.path.dirname(os.path.abspath(__file__)), "data"))
    print("ok")

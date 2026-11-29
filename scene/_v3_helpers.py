"""Generate racking_station_v2.usda: the same anodizing shop with the v2 drop-in racking station
(rolling robot bench + 4-rack carousel, scanner fields instead of a fence, no overhead rail).

Isaac world frame, metres, Z up. Robot base at the origin on a 0.75 m pedestal; the active rack row
(physics bar + 12 hooks, defined in the Viam config) is at x = 0.53, z = 0.90.
Nothing in this file has colliders: it never interferes with the arm or the physics parts.

Shop flow shown left to right:
  incoming skids + tote flow rack -> fenced robot racking cell -> overhead rack rail with a buffer of
  empty racks (in) and full racks (out) -> flight-bar load station -> anodize tank line under a gantry
  hoist -> unrack / QC / outbound.
"""
import json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
PARTS = json.load(open(os.path.join(HERE, "..", "parts", "parts.json")))
HUNG = json.load(open(os.path.join(HERE, "hung_poses.json")))

RACK_X, HOOK_Z = 0.53, 0.90
HOOK_Y = [round(0.4125 - 0.075 * k, 4) for k in range(12)]
HOOK_LEN, TILT = 0.07, math.radians(10)
ROW_DZ = 0.26           # rack rows: 0.90 (robot load height), 0.64, 0.38
RAIL_Z = 2.42           # underside of the overhead rack rail
FILL = ["u50", "l70", "hat60", "notch62", "tab68", "slot64", "u70", "l50"]

# ---------------------------------------------------------------- math
def qmul(a, b):
    w1, x1, y1, z1 = a; w2, x2, y2, z2 = b
    return (w1*w2 - x1*x2 - y1*y2 - z1*z2, w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2, w1*z2 + x1*y2 - y1*x2 + z1*w2)
def qz(a): return (math.cos(a/2), 0, 0, math.sin(a/2))
def qy(a): return (math.cos(a/2), 0, math.sin(a/2), 0)
def qx(a): return (math.cos(a/2), math.sin(a/2), 0, 0)
def rot(q, v):
    w, x, y, z = q
    p = qmul(qmul(q, (0, *v)), (w, -x, -y, -z))
    return p[1:]

# ---------------------------------------------------------------- materials
MATS = {
 # name: (diffuse, metallic, roughness, emissive)
 "Ti":        ((0.56, 0.58, 0.61), 0.9, 0.32, None),
 "Alu":       ((0.80, 0.82, 0.85), 0.6, 0.35, None),
 "Steel":     ((0.16, 0.17, 0.18), 0.6, 0.45, None),
 "Galv":      ((0.50, 0.52, 0.55), 0.75, 0.42, None),
 "Yellow":    ((0.95, 0.72, 0.04), 0.15, 0.45, None),
 "FenceBlk":  ((0.05, 0.05, 0.06), 0.3, 0.55, None),
 "PPGrey":    ((0.58, 0.60, 0.62), 0.0, 0.62, None),
 "Duct":      ((0.45, 0.47, 0.50), 0.6, 0.5, None),
 "PPBlue":    ((0.20, 0.36, 0.55), 0.0, 0.5, None),
 "PVCDark":   ((0.17, 0.18, 0.21), 0.0, 0.45, None),
 "Copper":    ((0.86, 0.47, 0.27), 1.0, 0.28, None),
 "Cabinet":   ((0.78, 0.79, 0.77), 0.1, 0.45, None),
 "CabDark":   ((0.20, 0.21, 0.23), 0.2, 0.5, None),
 "Wood":      ((0.62, 0.47, 0.30), 0.0, 0.85, None),
 "Card":      ((0.63, 0.49, 0.33), 0.0, 0.9, None),
 "ToteBlue":  ((0.08, 0.27, 0.58), 0.0, 0.55, None),
 "ToteGrey":  ((0.38, 0.40, 0.43), 0.0, 0.55, None),
 "FloorYel":  ((0.96, 0.78, 0.08), 0.0, 0.6, None),
 "FloorBlk":  ((0.03, 0.03, 0.03), 0.0, 0.6, None),
 "FloorGrn":  ((0.10, 0.55, 0.25), 0.0, 0.6, None),
 "Grating":   ((0.30, 0.31, 0.33), 0.7, 0.5, None),
 "Rubber":    ((0.04, 0.04, 0.04), 0.0, 0.8, None),
 "LightGrn":  ((0.10, 0.90, 0.25), 0.0, 0.3, (0.1, 2.5, 0.4)),
 "LightAmb":  ((0.45, 0.28, 0.02), 0.0, 0.3, None),
 "LightRed":  ((0.38, 0.03, 0.03), 0.0, 0.3, None),
 "Screen":    ((0.05, 0.12, 0.22), 0.0, 0.2, (0.25, 0.55, 0.9)),
 "Curtain":   ((0.95, 0.75, 0.05), 0.1, 0.4, None),
 "LiqRinse":  ((0.22, 0.42, 0.50), 0.0, 0.02, None),
 "LiqClean":  ((0.45, 0.48, 0.28), 0.0, 0.04, None),
 "LiqEtch":   ((0.50, 0.52, 0.50), 0.0, 0.06, None),
 "LiqDeox":   ((0.70, 0.58, 0.32), 0.0, 0.05, None),
 "LiqAnod":   ((0.10, 0.22, 0.25), 0.0, 0.03, None),
 "LiqDye":    ((0.02, 0.02, 0.03), 0.0, 0.04, None),
 "LiqSeal":   ((0.30, 0.45, 0.52), 0.0, 0.02, None),
 "BlackAnod": ((0.04, 0.04, 0.05), 0.5, 0.3, None),
 "Label":     ((0.92, 0.92, 0.90), 0.0, 0.6, None),
 "LiqWarm":   ((0.28, 0.46, 0.52), 0.0, 0.02, None),
 "LiqBronze": ((0.20, 0.15, 0.07), 0.0, 0.03, None),
 "LiqBlue":   ((0.04, 0.12, 0.45), 0.0, 0.03, None),
 "BlueAnod":  ((0.06, 0.22, 0.62), 0.5, 0.3, None),
}

# ---------------------------------------------------------------- USDA writer
class W:
    def __init__(self):
        self.L, self.ind, self.n = [], 1, 0
    def _id(self, s): self.n += 1; return f"{s}_{self.n}"
    def line(self, s): self.L.append("    " * self.ind + s)
    def open(self, name, t=(0, 0, 0), q=None, mat=None):
        api = ' (\n' + "    " * self.ind + '    prepend apiSchemas = ["MaterialBindingAPI"]\n' + "    " * self.ind + ')' if mat else ""
        self.line(f'def Xform "{self._id(name)}"{api}')
        self.line("{"); self.ind += 1
        ops = ['"xformOp:translate"']
        self.line(f"double3 xformOp:translate = ({t[0]:.5f}, {t[1]:.5f}, {t[2]:.5f})")
        if q:
            self.line(f"quatf xformOp:orient = ({q[0]:.6f}, {q[1]:.6f}, {q[2]:.6f}, {q[3]:.6f})"); ops.append('"xformOp:orient"')
        self.line(f"uniform token[] xformOpOrder = [{', '.join(ops)}]")
        if mat: self.line(f"rel material:binding = </Factory/Looks/{mat}>")
    def close(self):
        self.ind -= 1; self.line("}")
    def _geom(self, kind, name, c, q, mat, extra, scale=None):
        api = ' (prepend apiSchemas = ["MaterialBindingAPI"])' if mat else ""
        self.line(f'def {kind} "{self._id(name)}"{api}')
        self.line("{"); self.ind += 1
        for e in extra: self.line(e)
        ops = ['"xformOp:translate"']
        self.line(f"double3 xformOp:translate = ({c[0]:.5f}, {c[1]:.5f}, {c[2]:.5f})")
        if q:
            self.line(f"quatf xformOp:orient = ({q[0]:.6f}, {q[1]:.6f}, {q[2]:.6f}, {q[3]:.6f})"); ops.append('"xformOp:orient"')
        if scale:
            self.line(f"float3 xformOp:scale = ({scale[0]:.5f}, {scale[1]:.5f}, {scale[2]:.5f})"); ops.append('"xformOp:scale"')
        self.line(f"uniform token[] xformOpOrder = [{', '.join(ops)}]")
        if mat:
            col = MATS[mat][0]
            self.line(f"color3f[] primvars:displayColor = [({col[0]}, {col[1]}, {col[2]})]")
            self.line(f"rel material:binding = </Factory/Looks/{mat}>")
        self.ind -= 1; self.line("}")
    def box(self, c, s, mat=None, q=None, name="b"):
        self._geom("Cube", name, c, q, mat, ["double size = 1"], s)
    def cyl(self, c, r, h, mat=None, axis="Z", q=None, name="c"):
        self._geom("Cylinder", name, c, q, mat, [f"double radius = {r}", f"double height = {h}", f'uniform token axis = "{axis}"'])
    def text(self):
        hdr = ['#usda 1.0', '(', '    defaultPrim = "Factory"', '    metersPerUnit = 1', '    upAxis = "Z"', ')', '',
               'def Xform "Factory"', '{']
        looks = ['    def Scope "Looks"', '    {']
        for m, (d, met, rough, em) in MATS.items():
            looks += [f'        def Material "{m}"', '        {',
                      f'            token outputs:surface.connect = </Factory/Looks/{m}/S.outputs:surface>',
                      '            def Shader "S"', '            {', '                uniform token info:id = "UsdPreviewSurface"',
                      f'                color3f inputs:diffuseColor = ({d[0]}, {d[1]}, {d[2]})',
                      f'                float inputs:metallic = {met}', f'                float inputs:roughness = {rough}']
            if em: looks.append(f'                color3f inputs:emissiveColor = ({em[0]}, {em[1]}, {em[2]})')
            looks += ['                token outputs:surface', '            }', '        }']
        looks += ['    }']
        return "\n".join(hdr + looks + self.L + ['}', ''])

w = W()

# ---------------------------------------------------------------- reusable pieces
def bar(p0, p1, t, mat):
    """Axis-aligned square bar between two points (they differ along exactly one axis)."""
    c = [(a + b) / 2 for a, b in zip(p0, p1)]
    s = [abs(a - b) if abs(a - b) > 1e-9 else t for a, b in zip(p0, p1)]
    w.box(c, s, mat)

def part(ptype, pos, q, mat="Alu"):
    w.open("part_" + ptype, pos, q, mat)
    for cx, cy, cz, sx, sy, sz in PARTS[ptype]["boxes"]:
        w.box((cx, cy, cz), (sx, sy, sz))
    w.close()

def hook_row(z, with_bar=True):
    """One rack row in rack-local coords (rack origin = top-row bar centre)."""
    if with_bar:
        w.box((0, 0, z), (0.03, 0.92, 0.02))
    qh = qy(TILT)
    for y in HOOK_Y:
        cx = -0.015 - HOOK_LEN / 2 * math.cos(TILT)
        w.box((cx, y, z + HOOK_LEN / 2 * math.sin(TILT)), (HOOK_LEN, 0.008, 0.008), q=qh)

def rack(origin, yaw=0.0, filled_rows=(), skip_top_bar=False, hanger_to=None, start=0, parts_mat="Alu"):
    """Titanium anodizing rack. Rows at local z 0, -0.26, -0.52; hooks point to local -x.
    filled_rows: rows (0..2) to hang parts on, using the measured physics hanging poses."""
    q = qz(yaw)
    w.open("rack", origin, q, "Ti")
    for r in range(3):
        if not (r == 0 and skip_top_bar):
            hook_row(-r * ROW_DZ)
        for sgn in (1, -1):
            w.box((0, sgn * 0.52, -r * ROW_DZ), (0.022, 0.12, 0.016))      # row bar -> side rod
    for sgn in (1, -1):
        w.box((0, sgn * 0.58, -0.04), (0.024, 0.024, 1.18))                 # side rods
        w.box((0, sgn * 0.30, 0.47), (0.02, 0.02, 0.18), q=qx(sgn * 0.95))   # top braces
    w.box((0, 0, -0.63), (0.026, 1.18, 0.026))                               # bottom bar
    w.box((0, 0, 0.55), (0.03, 1.18, 0.03))                                  # top bar
    if hanger_to is not None:                                                # hanger rod up to trolley / flight bar
        w.box((0, 0, (0.55 + hanger_to) / 2), (0.022, 0.022, hanger_to - 0.55))
        w.box((0, 0, hanger_to), (0.07, 0.03, 0.02))
    w.close()
    k = start
    for r in filled_rows:
        for y in HOOK_Y:
            t = FILL[k % len(FILL)]; k += 1
            h = HUNG[t]
            rel = (h["pos"][0] - RACK_X, h["pos"][1] - h["hook_y"], h["pos"][2] - HOOK_Z)
            local = (rel[0], y + rel[1], rel[2] - r * ROW_DZ)
            wp = rot(q, local)
            part(t, (origin[0] + wp[0], origin[1] + wp[1], origin[2] + wp[2]), qmul(q, tuple(h["q"])), parts_mat)
    return k

def trolley(x, y, along="y"):
    """Rail trolley at the rail underside with a hanger hook."""
    w.open("trolley", (x, y, RAIL_Z), None, "Steel")
    s = (0.10, 0.16, 0.07) if along == "y" else (0.16, 0.10, 0.07)
    w.box((0, 0, 0.03), s)
    for d in (-0.05, 0.05):
        off = (0, d, 0.075) if along == "y" else (d, 0, 0.075)
        w.cyl(off, 0.03, 0.05, None, "X" if along == "y" else "Y")
    w.box((0, 0, -0.03), (0.02, 0.02, 0.06))
    w.close()

def fence_panel(x0, y0, x1, y1, h=2.0, z0=0.1):
    """Black mesh guard panel between floor points (x0,y0) and (x1,y1); one axis-aligned run."""
    L = math.hypot(x1 - x0, y1 - y0)
    along_x = abs(x1 - x0) > abs(y1 - y0)
    def P(u, z):  # u along the panel from p0
        return (x0 + (u if along_x else 0) * (1 if x1 > x0 else -1), y0 + (0 if along_x else u) * (1 if y1 > y0 else -1), z)
    w.open("fence", (0, 0, 0), None, "FenceBlk")
    t = 0.025
    for z in (z0, z0 + h):
        c = P(L / 2, z); w.box(c, (L, t, t) if along_x else (t, L, t))
    n = max(2, int(L / 0.1))
    for i in range(1, n):
        c = P(L * i / n, z0 + h / 2); w.box(c, (0.004, 0.004, h))
    m = int(h / 0.1)
    for j in range(1, m):
        c = P(L / 2, z0 + h * j / m); w.box(c, (L, 0.004, 0.004) if along_x else (0.004, L, 0.004))
    w.close()

def post(x, y, h=2.15, mat="Yellow"):
    w.box((x, y, h / 2), (0.06, 0.06, h), mat)
    w.box((x, y, 0.005), (0.14, 0.14, 0.01), mat)

def floor_line(p0, p1, wdt=0.08, mat="FloorYel"):
    c = ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2, 0.0015)
    L = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    w.box(c, (L, wdt, 0.003), mat, q=qz(math.atan2(p1[1] - p0[1], p1[0] - p0[0])))

def hatch(x0, y0, x1, y1):
    """Black/yellow hazard hatching on the floor."""
    w.box(((x0 + x1) / 2, (y0 + y1) / 2, 0.001), (x1 - x0, y1 - y0, 0.002), "FloorBlk")
    w.open("hatch", (0, 0, 0), qz(0), "FloorYel")
    step, k = 0.16, 0
    span = (x1 - x0) + (y1 - y0)
    while k * step < span:
        u = k * step
        # stripe at 45 deg clipped to the rectangle (approximate with short segments)
        pts = []
        for s in [i * 0.02 for i in range(int(span / 0.02) + 1)]:
            x, y = x0 + u - s, y0 + s
            if x0 <= x <= x1 and y0 <= y <= y1: pts.append((x, y))
        if len(pts) > 1:
            (ax, ay), (bx, by) = pts[0], pts[-1]
            L = math.hypot(bx - ax, by - ay)
            w.box(((ax + bx) / 2, (ay + by) / 2, 0.0025), (L, 0.06, 0.002), q=qz(math.atan2(by - ay, bx - ax)))
        k += 1
    w.close()

def chevron(x, y, yaw):
    w.open("arrow", (x, y, 0.003), qz(yaw), "FloorYel")
    for s in (1, -1):
        w.box((0, s * 0.09, 0), (0.30, 0.07, 0.003), q=qz(s * math.radians(35)))
    w.close()

def tote(x, y, z, mat="ToteBlue", fill=True, yaw=0.0):
    w.open("tote", (x, y, z), qz(yaw), mat)
    L, Wd, H = 0.60, 0.40, 0.22
    w.box((0, 0, 0.01), (L, Wd, 0.02))
    for s in (1, -1):
        w.box((0, s * (Wd / 2 - 0.01), H / 2), (L, 0.02, H))
        w.box((s * (L / 2 - 0.01), 0, H / 2), (0.02, Wd, H))
    w.close()
    if fill:   # a layer of raw parts visible in the tote
        k = 0
        for i in range(4):
            for j in range(3):
                t = FILL[(i * 3 + j + int(abs(x) * 7)) % 8]
                lx, ly = -0.21 + i * 0.14, -0.12 + j * 0.12
                gx, gy = lx * math.cos(yaw) - ly * math.sin(yaw), lx * math.sin(yaw) + ly * math.cos(yaw)
                part(t, (x + gx, y + gy, z + 0.02), qz(0.6 * i + 1.1 * j))

def pallet(x, y, yaw=0.0):
    w.open("pallet", (x, y, 0), qz(yaw), "Wood")
    for dy in (-0.5, 0, 0.5):
        w.box((0, dy, 0.05), (1.2, 0.1, 0.1))
    for dx in [-0.55 + 0.1375 * i for i in range(9)]:
        w.box((dx, 0, 0.13), (0.1, 1.0, 0.025))
    w.close()

# ---- signage: 5x7 block font built from small boxes (readable in renders, no textures needed) ----
FONT = {
 "A": ["01110","10001","10001","11111","10001","10001","10001"], "B": ["11110","10001","10001","11110","10001","10001","11110"],
 "C": ["01110","10001","10000","10000","10000","10001","01110"], "D": ["11110","10001","10001","10001","10001","10001","11110"],
 "E": ["11111","10000","10000","11110","10000","10000","11111"], "F": ["11111","10000","10000","11110","10000","10000","10000"],
 "G": ["01110","10001","10000","10111","10001","10001","01111"], "H": ["10001","10001","10001","11111","10001","10001","10001"],
 "I": ["01110","00100","00100","00100","00100","00100","01110"], "J": ["00111","00010","00010","00010","00010","10010","01100"],
 "K": ["10001","10010","10100","11000","10100","10010","10001"], "L": ["10000","10000","10000","10000","10000","10000","11111"],
 "M": ["10001","11011","10101","10101","10001","10001","10001"], "N": ["10001","10001","11001","10101","10011","10001","10001"],
 "O": ["01110","10001","10001","10001","10001","10001","01110"], "P": ["11110","10001","10001","11110","10000","10000","10000"],
 "Q": ["01110","10001","10001","10001","10101","10010","01101"], "R": ["11110","10001","10001","11110","10100","10010","10001"],
 "S": ["01111","10000","10000","01110","00001","00001","11110"], "T": ["11111","00100","00100","00100","00100","00100","00100"],
 "U": ["10001","10001","10001","10001","10001","10001","01110"], "V": ["10001","10001","10001","10001","10001","01010","00100"],
 "W": ["10001","10001","10001","10101","10101","10101","01010"], "X": ["10001","10001","01010","00100","01010","10001","10001"],
 "Y": ["10001","10001","01010","00100","00100","00100","00100"], "Z": ["11111","00001","00010","00100","01000","10000","11111"],
 "0": ["01110","10001","10011","10101","11001","10001","01110"], "1": ["00100","01100","00100","00100","00100","00100","01110"],
 "2": ["01110","10001","00001","00010","00100","01000","11111"], "3": ["11111","00010","00100","00010","00001","10001","01110"],
 "4": ["00010","00110","01010","10010","11111","00010","00010"], "5": ["11111","10000","11110","00001","00001","10001","01110"],
 "6": ["00110","01000","10000","11110","10001","10001","01110"], "7": ["11111","00001","00010","00100","01000","01000","01000"],
 "8": ["01110","10001","10001","01110","10001","10001","01110"], "9": ["01110","10001","10001","01111","00001","00010","01100"],
 "-": ["00000","00000","00000","11111","00000","00000","00000"], "/": ["00001","00001","00010","00100","01000","10000","10000"],
 "+": ["00000","00100","00100","11111","00100","00100","00000"], ".": ["00000","00000","00000","00000","00000","01100","01100"],
 " ": ["00000"] * 7,
}

def sign(lines, c, yaw=0.0, pix=0.011, board="CabDark", ink="Label"):
    """Sign board whose readable face points along local -x (yaw rotates it about z)."""
    nch = max(len(t) for t in lines)
    W, H = nch * 6 * pix - pix, len(lines) * 9 * pix - 2 * pix
    w.open("sign", c, qz(yaw), board)
    w.box((0, 0, 0), (0.012, W + 4 * pix, H + 4 * pix))
    w.open("ink", (0, 0, 0), None, ink)
    for li, t in enumerate(lines):
        off = (nch - len(t)) * 6 * pix / 2                       # centre each line
        for ci, ch in enumerate(t.upper()):
            g = FONT.get(ch, FONT[" "])
            for r, row in enumerate(g):
                col = 0
                while col < 5:
                    if row[col] == "1":
                        e = col
                        while e < 5 and row[e] == "1": e += 1
                        y = W / 2 - off - (ci * 6 + (col + e) / 2) * pix
                        z = H / 2 - (li * 9 + r + 0.5) * pix
                        w.box((-0.008, y, z), (0.004, (e - col) * pix, pix))
                        col = e
                    else:
                        col += 1
    w.close()
    w.close()

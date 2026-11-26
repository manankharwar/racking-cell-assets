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

# ================================================================= SCENE
# ================= v2: DROP-IN RACKING STATION (no fence, no rail, no line hookup) =================
# Two bolt-together modules on casters: (1) robot bench with tote drawer + camera mast, (2) 4-rack carousel.
# The robot, tray, markers and the active hook row are unchanged physics props from the Viam config.
CX, CY, CD = RACK_X + 0.65, 0.0, 0.65         # carousel centre and rack offset from it
HUB_Z = 2.0

def caster(x, y):
    w.box((x, y, 0.11), (0.06, 0.06, 0.03), "Steel")
    w.cyl((x, y, 0.055), 0.05, 0.035, "Rubber", axis="Y")
    w.box((x + 0.07, y, 0.04), (0.04, 0.04, 0.08), "Galv")             # levelling foot (down = parked)

# ---- 1. robot bench module ---------------------------------------------------
w.open("RobotBench")
BX0, BX1, BY0, BY1 = -0.66, 0.42, -0.36, 0.80
for y in (BY0, BY1): w.box(((BX0 + BX1) / 2, y, 0.15), (BX1 - BX0, 0.06, 0.06), "Steel")
for x in (BX0, BX1): w.box((x, (BY0 + BY1) / 2, 0.15), (0.06, BY1 - BY0, 0.06), "Steel")
w.box((0, 0.0, 0.15), (0.06, BY1 - BY0, 0.06), "Steel")
w.box((0, 0, 0.19), (0.46, 0.46, 0.02), "Steel")                         # robot mounting plate on the base
for x in (BX0, BX1):
    for y in (BY0, BY1): caster(x, y)
# parts table: extrusion frame, anodised top; tote drawer under the top
w.open("table", (-0.04, 0.47, 0), None, "Alu")
for sx in (-1, 1):
    for sy in (-1, 1):
        w.box((sx * 0.33, sy * 0.23, 0.45), (0.045, 0.045, 0.58))
for z in (0.20, 0.72):
    for sy in (-1, 1): w.box((0, sy * 0.23, z), (0.705, 0.045, 0.045))
    for sx in (-1, 1): w.box((sx * 0.33, 0, z), (0.045, 0.505, 0.045))
w.box((0, 0, 0.745), (0.74, 0.54, 0.012), "BlackAnod")
w.close()
w.box((-0.36, 0.47, 0.665), (0.02, 0.46, 0.09), "ToteBlue")              # drawer front (below the top)
w.box((-0.385, 0.47, 0.665), (0.03, 0.18, 0.025), "Galv")                # drawer handle
for y in (0.27, 0.67): w.box((-0.04, y, 0.62), (0.66, 0.02, 0.02), "Galv")   # drawer slides
# controller + PC in the bench, below the drawer
w.box((-0.04, 0.47, 0.42), (0.56, 0.36, 0.40), "Cabinet")
w.box((-0.33, 0.47, 0.42), (0.004, 0.2, 0.14), "CabDark")
w.box((-0.325, 0.40, 0.50), (0.002, 0.04, 0.02), "LightGrn")
# camera mast + boom; camera head sits just above the sim's vision camera (out of its view)
w.box((-0.62, 0.47, 1.62), (0.06, 0.06, 2.96), "Galv")
w.box((-0.33, 0.47, 3.13), (0.62, 0.05, 0.05), "Galv")
w.box((-0.04, 0.47, 3.12), (0.14, 0.10, 0.07), "CabDark")
w.box((-0.04, 0.47, 3.155), (0.30, 0.30, 0.01), "Screen")                # ring light
# operator screen on a swing arm + e-stop, stack light
w.box((-0.62, -0.10, 1.10), (0.05, 0.05, 1.9), "Galv")
w.box((-0.70, -0.10, 1.30), (0.05, 0.36, 0.26), "CabDark", q=qy(math.radians(-15)))
w.box((-0.73, -0.10, 1.31), (0.01, 0.31, 0.21), "Screen", q=qy(math.radians(-15)))
w.box((-0.70, 0.13, 1.08), (0.06, 0.06, 0.06), "LightRed")
for i, m in enumerate(("LightGrn", "LightAmb", "LightRed")):
    w.cyl((-0.62, -0.10, 2.10 + 0.075 * i), 0.035, 0.07, m)
# safety laser scanners at two corners of the base (floor-level fields drawn in Floor)
for x, y in ((BX0 - 0.02, BY0 - 0.02), (BX1 + 0.02, BY1 + 0.02)):
    w.box((x, y, 0.28), (0.12, 0.12, 0.15), "Yellow")
    w.cyl((x, y, 0.30), 0.045, 0.06, "FloorBlk")
w.close()

# ---- 2. rack carousel module (4 rack positions on a turning hub) ----------------
w.open("Carousel")
w.cyl((CX, CY, 0.03), 0.42, 0.06, "Steel")                                # base disc
for ang in (0, math.pi / 2, math.pi, 3 * math.pi / 2):                     # base outriggers + casters
    ex, ey = CX + 0.55 * math.cos(ang + math.pi / 4), CY + 0.55 * math.sin(ang + math.pi / 4)
    w.box(((CX + ex) / 2, (CY + ey) / 2, 0.15), (0.6, 0.06, 0.06), "Steel", q=qz(ang + math.pi / 4))
    caster(ex, ey)
w.box((CX, CY, 0.32), (0.34, 0.30, 0.32), "Yellow")                       # indexing drive
w.cyl((CX, CY, 0.32 + (HUB_Z - 0.32) / 2), 0.07, HUB_Z - 0.32, "Galv")    # column
w.cyl((CX, CY, HUB_Z), 0.16, 0.12, "Yellow")                               # hub
for ang in (math.pi, math.pi / 2, 0, -math.pi / 2):                        # arms to the 4 rack hangers
    w.box((CX + CD / 2 * math.cos(ang), CY + CD / 2 * math.sin(ang), HUB_Z), (CD, 0.07, 0.07), "Yellow", q=qz(ang))
# coupling plate: the two modules bolt together at a fixed spacing (the calibration)
w.box(((BX1 + CX - 0.42) / 2, 0.0, 0.15), (CX - 0.42 - BX1 + 0.02, 0.30, 0.03), "Yellow")
# racks: loading position (top row = physics hooks), two full, one empty
rack((CX - CD, CY, HOOK_Z), skip_top_bar=True, hanger_to=HUB_Z - HOOK_Z - 0.04)
k = rack((CX, CY + CD, HOOK_Z), yaw=-math.pi / 2, filled_rows=(0, 1, 2), hanger_to=HUB_Z - HOOK_Z - 0.04, start=0)
k = rack((CX + CD, CY, HOOK_Z), yaw=math.pi, filled_rows=(0, 1, 2), hanger_to=HUB_Z - HOOK_Z - 0.04, start=k)
rack((CX, CY - CD, HOOK_Z), yaw=math.pi / 2, hanger_to=HUB_Z - HOOK_Z - 0.04)
w.close()

# ---- 3. rack cart: an operator wheels full racks to the line ------------------
w.open("RackCart")
RCX, RCY = 2.05, -2.0
for dy in (-0.75, 0.75):
    w.box((RCX, RCY + dy, 1.05), (0.06, 0.06, 1.9), "Yellow")
    w.box((RCX, RCY + dy, 0.12), (0.7, 0.06, 0.06), "Yellow")
    for dx in (-0.32, 0.32): caster(RCX + dx, RCY + dy)
w.box((RCX, RCY, 1.98), (0.08, 1.56, 0.06), "Yellow")
w.box((RCX - 0.4, RCY + 0.75, 1.0), (0.04, 0.04, 0.5), "Steel", q=qx(0.4))   # push handle
k = rack((RCX - 0.12, RCY, HOOK_Z), filled_rows=(0, 1, 2), hanger_to=1.98 - HOOK_Z - 0.03, start=k)
k = rack((RCX + 0.12, RCY, HOOK_Z), yaw=math.pi, filled_rows=(0, 1, 2), hanger_to=1.98 - HOOK_Z - 0.03, start=k)
w.close()

# ---- 4. floor markings: scanner fields instead of a fence ---------------------
w.open("Floor")
def ring(cx, cy, r, mat, dashed=False, n=48, wdt=0.06):
    for i in range(n):
        if dashed and i % 2: continue
        a0, a1 = 2 * math.pi * i / n, 2 * math.pi * (i + 1) / n
        floor_line((cx + r * math.cos(a0), cy + r * math.sin(a0)), (cx + r * math.cos(a1), cy + r * math.sin(a1)), wdt, mat)
ring(0.0, 0.2, 1.05, "LightRed", dashed=False)      # protective field: arm stops
ring(0.0, 0.2, 1.65, "FloorYel", dashed=True)       # warning field: arm slows
# station footprint
for p0, p1 in [((-0.9, -0.75), (2.45, -0.75)), ((2.45, -0.75), (2.45, 1.05)), ((2.45, 1.05), (-0.9, 1.05)), ((-0.9, 1.05), (-0.9, -0.75))]:
    floor_line(p0, p1, 0.05, "FloorBlk")
# cart route to the line load station
for y in (-2.9, -3.5, -4.1):
    chevron(RCX, y, -math.pi / 2)
for x in (2.35,):
    chevron(x, -5.1, 0)
for x in (-1.9, -3.1):
    floor_line((x, -6.4), (x, 6.4), 0.1)
w.box((-2.5, 0, 0.0008), (1.1, 12.8, 0.0016), "FloorGrn")
for p0, p1 in [((2.2, -6.3), (2.2, 8.2)), ((2.2, 8.2), (6.3, 8.2)), ((6.3, 8.2), (6.3, -6.3)), ((6.3, -6.3), (2.2, -6.3))]:
    floor_line(p0, p1, 0.1)
w.close()

# ---- 5. flight-bar load station at the line (racks arrive by cart) -------------------
YB = -5.1
w.open("LoadStation")
FBZ = 1.95
for x in (2.75, 4.45):
    for d in (-0.35, 0.35):
        w.box((x, YB + d, FBZ / 2), (0.08, 0.08, FBZ), "Yellow")
    w.box((x, YB, FBZ - 0.03), (0.10, 0.80, 0.06), "Yellow")
    w.box((x, YB, FBZ + 0.03), (0.10, 0.12, 0.06), "Copper")
w.box((3.6, YB, FBZ + 0.05), (1.95, 0.06, 0.10), "Copper")
w.box((3.6, YB, FBZ + 0.05), (1.6, 0.065, 0.06), "Galv")
k = rack((3.6, YB, FBZ - 0.70), yaw=math.pi / 2, filled_rows=(0, 1), hanger_to=0.70 - 0.02, start=k)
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

# ---- 6. anodize tank line: the shop's process sequence --------------------
TX0, TX1, TTOP = 2.95, 4.35, 1.15
#        key          sign lines                              L     liquid       shell
TANKS = [("degrease",  ["DEGREASE"],                           0.8, "LiqClean", "PPBlue"),
         ("cold1",     ["COLD", "RINSE"],                      0.5, "LiqRinse", "PPGrey"),
         ("caustic",   ["CAUSTIC", "SODA ETCH"],               0.8, "LiqEtch",  "PPBlue"),
         ("cold2",     ["COLD", "RINSE"],                      0.5, "LiqRinse", "PPGrey"),
         ("warm",      ["WARM", "RINSE"],                      0.5, "LiqWarm",  "PPGrey"),
         ("deox",      ["DEOXIDISER"],                         0.8, "LiqDeox",  "PPBlue"),
         ("cold3",     ["COLD", "RINSE"],                      0.5, "LiqRinse", "PPGrey"),
         ("anodize",   ["ANODIZE", "SULFURIC ACID"],           1.3, "LiqAnod",  "PVCDark"),
         ("cold4",     ["COLD", "RINSE"],                      0.5, "LiqRinse", "PPGrey"),
         ("ecolour",   ["ELECTRO-", "LYTIC", "COLOUR"],        0.8, "LiqBronze", "PVCDark"),
         ("dye1",      ["DYE BATH", "STAGE 1"],                0.7, "LiqBlue",  "PPBlue"),
         ("dye2",      ["DYE BATH", "STAGE 2"],                0.7, "LiqDye",   "PPBlue"),
         ("seal",      ["SEALANT"],                            0.8, "LiqSeal",  "PPBlue")]
w.open("TankLine")
y = -4.35
TANK_Y = {}
for step, (key, label, L, liq, shell) in enumerate(TANKS, 1):
    y0, y1 = y, y + L
    yc = (y0 + y1) / 2
    TANK_Y[key] = yc
    wt = 0.04
    w.open("tank_" + key, (0, 0, 0), None, shell)
    w.box(((TX0 + TX1) / 2, y0 + wt / 2, TTOP / 2), (TX1 - TX0, wt, TTOP))
    w.box(((TX0 + TX1) / 2, y1 - wt / 2, TTOP / 2), (TX1 - TX0, wt, TTOP))
    w.box((TX0 + wt / 2, yc, TTOP / 2), (wt, L, TTOP))
    w.box((TX1 - wt / 2, yc, TTOP / 2), (wt, L, TTOP))
    for x in (TX0 - 0.02, TX1 + 0.02):                                  # rim flanges
        w.box((x, yc, TTOP - 0.03), (0.08, L, 0.06))
    for zz in (0.25, 0.65):                                             # stiffening ribs
        w.box((TX0 - 0.015, yc, zz), (0.03, L, 0.05))
    w.close()
    w.box(((TX0 + TX1) / 2, yc, TTOP - 0.12), (TX1 - TX0 - 0.08, L - 0.08, 0.02), liq)
    powered = key in ("anodize", "ecolour")
    for x in (TX0 - 0.03, TX1 + 0.03):                                  # flight-bar saddles
        w.box((x, yc, TTOP + 0.12), (0.09, 0.14, 0.24), "Copper" if powered else "Label")
    w.box((TX1 + 0.12, yc, TTOP + 0.05), (0.16, L - 0.06, 0.20), "Duct")   # lip exhaust
    w.box((TX1 + 0.04, yc, TTOP + 0.05), (0.01, L - 0.12, 0.05), "FloorBlk")
    w.cyl((TX1 + 0.12, yc, (TTOP + 0.15 + 2.5) / 2), 0.055, 2.5 - TTOP - 0.15, "Duct")
    # process sign above the back rim, step number on the front
    sign(label, (TX1 + 0.05, yc, 1.78), pix=0.011)
    sign([f"{step:02d}"], (TX0 - 0.035, yc, 0.86), pix=0.016, board="Label", ink="FloorBlk")
    if powered:          # bus bars + cooling coil
        for x in (TX0 + 0.08, TX1 - 0.08):
            w.box((x, yc, TTOP + 0.02), (0.05, L - 0.06, 0.012), "Copper")
        w.cyl((TX1 - 0.25, y0 + 0.15, TTOP - 0.2), 0.03, 0.5, "Galv")
    if key.startswith("cold") or key == "warm":   # spray / overflow pipe
        w.cyl((TX0 + 0.05, yc, TTOP + 0.06), 0.015, L - 0.1, "PPGrey", axis="Y")
    if key in ("warm", "seal", "degrease"):       # heater + temperature controller
        w.box((TX1 - 0.12, y0 + 0.12, TTOP - 0.25), (0.05, 0.05, 0.5), "Galv")
        w.box((TX0 - 0.06, y1 - 0.12, 1.05), (0.06, 0.12, 0.16), "CabDark")
        w.box((TX0 - 0.091, y1 - 0.12, 1.08), (0.002, 0.08, 0.05), "Screen")
    y = y1 + 0.05
LINE_END = y
# front operator platform with grating + handrail
w.box((2.6, (-4.35 + LINE_END) / 2, 0.15), (0.6, LINE_END + 4.35, 0.3), "Grating")
for yy in [-4.3 + 1.0 * i for i in range(int((LINE_END + 4.3) / 1.0) + 1)]:
    w.box((2.32, yy, 0.75), (0.04, 0.04, 0.9), "Yellow")
w.box((2.32, (-4.35 + LINE_END) / 2, 1.2), (0.05, LINE_END + 4.35, 0.05), "Yellow")
w.box((2.32, (-4.35 + LINE_END) / 2, 0.75), (0.04, LINE_END + 4.35, 0.04), "Yellow")
# exhaust header and riser
w.box((TX1 + 0.12, (-4.35 + LINE_END) / 2, 2.6), (0.32, LINE_END + 4.35, 0.26), "Duct")
w.cyl((TX1 + 0.12, LINE_END + 0.35, 3.9), 0.22, 2.6, "Duct")
w.box((TX1 + 0.12, LINE_END + 0.2, 2.6), (0.32, 0.5, 0.26), "Duct")
w.close()

# ---- 7. gantry hoist lifting a load out of the anodize tank ------------------
w.open("Hoist")
HZ = 3.35
for x in (TX0 - 0.35, TX1 + 0.55):
    w.box((x, (-4.6 + LINE_END + 0.3) / 2, HZ), (0.14, LINE_END + 4.9, 0.22), "Yellow")
    for yy in (-4.6, (LINE_END - 4.6) / 2, LINE_END + 0.3):
        w.box((x, yy, HZ / 2), (0.16, 0.16, HZ), "Yellow")
yb = TANK_Y["anodize"]
w.box(((TX0 + TX1) / 2 + 0.1, yb, HZ + 0.2), (TX1 - TX0 + 1.05, 0.22, 0.22), "Yellow")   # bridge
w.box(((TX0 + TX1) / 2, yb, HZ - 0.02), (0.7, 0.5, 0.35), "Yellow")                        # carriage + hoist
w.box(((TX0 + TX1) / 2, yb, HZ - 0.2), (0.3, 0.28, 0.08), "CabDark")
LFT = 2.05
for dx in (-0.6, 0.6):
    w.cyl(((TX0 + TX1) / 2 + dx, yb, (HZ - 0.2 + LFT) / 2), 0.008, HZ - 0.2 - LFT, "Steel")
    w.box(((TX0 + TX1) / 2 + dx, yb, LFT + 0.08), (0.06, 0.08, 0.1), "Yellow")
w.box(((TX0 + TX1) / 2, yb, LFT), (1.95, 0.06, 0.10), "Copper")
k = rack(((TX0 + TX1) / 2, yb, LFT - 0.70), yaw=math.pi / 2, filled_rows=(0, 1, 2), hanger_to=0.68, start=k,
         parts_mat="Alu")
w.close()

# loads sitting in tanks: flight bar on the saddles, rack submerged
w.open("LoadsInTanks")
for nm in ("degrease", "ecolour", "dye1"):
    yc = TANK_Y[nm]
    w.box(((TX0 + TX1) / 2, yc, TTOP + 0.30), (1.95, 0.06, 0.10), "Copper")
    rack(((TX0 + TX1) / 2, yc, TTOP + 0.30 - 0.65), yaw=math.pi / 2, hanger_to=0.63)
w.close()

# ---- 8. coating thickness check station (after the post-anodize rinse) -------
w.open("ThicknessCheck")
qy_ = TANK_Y["cold4"]
w.box((1.95, qy_, 0.88), (0.5, 0.6, 0.03), "BlackAnod")
for sx in (-1, 1):
    for sy in (-1, 1): w.box((1.95 + sx * 0.22, qy_ + sy * 0.27, 0.43), (0.04, 0.04, 0.86), "Alu")
w.box((1.95, qy_ + 0.12, 0.94), (0.14, 0.09, 0.07), "Cabinet")                 # eddy-current gauge
w.box((1.88, qy_ + 0.12, 0.955), (0.002, 0.06, 0.035), "Screen")
w.cyl((1.95, qy_ - 0.06, 0.92), 0.008, 0.08, "CabDark")                        # probe
part("u70", (1.97, qy_ - 0.14, 0.895), qz(0.4))
sign(["COATING", "THICKNESS", "CHECK"], (2.18, qy_, 1.42), pix=0.012)
w.box((2.20, qy_, 1.12), (0.03, 0.03, 0.5), "Galv")
w.close()

# ---- 9. drying rack, unrack + inspect, pack + dispatch ------------------------
w.open("Finishing")
dy_ = LINE_END + 1.0
FB = 1.95
for x in (2.75, 4.45):
    for d in (-0.35, 0.35):
        w.box((x, dy_ + d, FB / 2), (0.08, 0.08, FB), "Yellow")
    w.box((x, dy_, FB - 0.03), (0.10, 0.80, 0.06), "Yellow")
w.box((3.6, dy_, FB + 0.05), (1.95, 0.06, 0.10), "Copper")
k = rack((3.6, dy_, FB - 0.70), yaw=math.pi / 2, filled_rows=(0, 1, 2), hanger_to=0.68, start=k, parts_mat="BlueAnod")
w.box((3.6, dy_, 0.01), (1.6, 0.5, 0.02), "FloorBlk")                          # drip tray
sign(["DRYING RACK"], (2.68, dy_, 2.25), pix=0.013)
w.box((2.75, dy_, 2.08), (0.03, 0.03, 0.2), "Yellow")
# unrack + inspect bench
ox, oy = 2.45, LINE_END + 2.15
w.box((ox, oy, 0.86), (1.4, 0.7, 0.04), "BlackAnod")
for sx in (-1, 1):
    for sy in (-1, 1): w.box((ox + sx * 0.65, oy + sy * 0.3, 0.42), (0.05, 0.05, 0.84), "Alu")
w.box((ox, oy + 0.33, 1.3), (1.4, 0.04, 0.85), "Galv")
w.cyl((ox, oy + 0.15, 1.75), 0.02, 1.2, "Screen", axis="X")                   # task light
for i in range(8):
    part(FILL[i % 8], (ox - 0.5 + 0.14 * i, oy - 0.12, 0.88), qz(0.3 * i), "BlueAnod")
w.box((ox + 0.45, oy + 0.12, 0.92), (0.14, 0.09, 0.07), "Cabinet")
sign(["UNRACK", "+ INSPECT"], (ox - 0.75, oy, 1.55), pix=0.012)
# packing + dispatch pallet with labelled cartons
px, py = 4.6, LINE_END + 1.95
pallet(px, py, math.pi / 2)
for dx in (-0.25, 0.25):
    for dy in (-0.3, 0.3):
        w.box((px + dx, py + dy, 0.33), (0.46, 0.56, 0.38), "Card")
        w.box((px + dx - 0.231, py + dy, 0.40), (0.002, 0.2, 0.12), "Label")
w.box((px - 1.05, py, 0.43), (0.6, 0.9, 0.04), "Wood")                         # pack table
for sx in (-1, 1):
    for sy in (-1, 1): w.box((px - 1.05 + sx * 0.27, py + sy * 0.42, 0.21), (0.04, 0.04, 0.42), "Alu")
w.box((px - 1.05, py + 0.1, 0.55), (0.4, 0.3, 0.2), "Card")
sign(["PACK +", "DISPATCH"], (px - 0.55, py + 0.65, 1.6), yaw=math.pi / 2, pix=0.012)
w.box((px - 0.55, py + 0.67, 0.75), (0.04, 0.04, 1.5), "Galv")
w.close()

# ---- 10. utilities: rectifiers, bus runs, chiller, line control ---------------
w.open("Utilities")
for yy in (TANK_Y["anodize"], TANK_Y["ecolour"]):
    w.box((5.45, yy, 0.85), (0.7, 0.8, 1.7), "Cabinet")
    w.box((5.45 - 0.351, yy, 1.35), (0.005, 0.3, 0.2), "Screen")
    w.box((5.45 - 0.351, yy - 0.25, 1.0), (0.005, 0.12, 0.12), "CabDark")
    for dz in (0.0, 0.08):
        w.box(((TX1 + 5.10) / 2, yy + 0.25, 1.85 + dz), (5.10 - TX1, 0.06, 0.012), "Copper")
    w.box((5.07, yy + 0.25, 1.53), (0.06, 0.06, 0.66), "Copper")
sign(["RECTIFIER"], (5.09, TANK_Y["anodize"], 1.9), pix=0.011)
sign(["COLOUR PSU"], (5.09, TANK_Y["ecolour"], 1.9), pix=0.011)
w.box((5.6, -3.4, 0.9), (1.1, 1.6, 1.8), "Cabinet")                     # chiller
for dy in (-0.4, 0.4):
    w.cyl((5.6, -3.4 + dy, 1.85), 0.3, 0.1, "CabDark")
sign(["CHILLER"], (5.04, -3.4, 1.4), pix=0.012)
for yy in (-2.2, -1.9):
    w.cyl((4.95, yy, 0.4), 0.04, 1.2, "PVCDark", axis="X")
w.cyl((5.7, 4.0, 1.0), 0.45, 2.0, "PPGrey")                              # DI water tank
w.box((2.5, -5.9, 0.9), (0.5, 0.3, 1.8), "Cabinet")                       # line PLC + HMI
w.box((2.5 - 0.251, -5.9, 1.4), (0.005, 0.24, 0.18), "Screen")
w.close()

# ---- 11. incoming: skids of machined parts, tote flow rack to the cell ---------
w.open("Incoming")
pallet(-4.2, 2.4)
for i, (dx, dy) in enumerate([(-0.3, -0.25), (0.3, -0.25), (-0.3, 0.25), (0.3, 0.25)]):
    tote(-4.2 + dx, 2.4 + dy, 0.145, "ToteBlue", fill=(i < 2))
for dx, dy in [(-0.3, -0.25), (0.3, -0.25)]:
    tote(-4.2 + dx, 2.4 + dy, 0.375, "ToteBlue", fill=True)
pallet(-4.2, 3.8)
for dx in (-0.3, 0.3):
    for dy in (-0.25, 0.25):
        w.box((-4.2 + dx, 3.8 + dy, 0.40), (0.56, 0.46, 0.52), "Card")
w.box((-3.45, 3.1, 0.9), (0.04, 0.04, 1.8), "Galv")
sign(["RECEIVING", "RAW PARTS"], (-3.43, 3.1, 1.75), yaw=math.pi, pix=0.014)
w.open("flowrack", (-0.25, 1.75, 0), None, "Alu")
for sx in (-1, 1):
    for sy in (-1, 1):
        w.box((sx * 0.33, sy * 0.45, 0.55), (0.04, 0.04, 1.1))
for z, tilt in ((0.62, 0.08), (1.0, 0.08)):
    w.box((0, 0, z), (0.70, 0.96, 0.03), "Grating", q=qx(tilt))
w.close()
tote(-0.45, 1.55, 0.66, "ToteGrey", yaw=math.pi / 2)
tote(-0.05, 1.55, 0.66, "ToteGrey", yaw=math.pi / 2, fill=False)
tote(-0.25, 1.95, 1.06, "ToteBlue", yaw=math.pi / 2)
w.open("jack", (-4.2, 1.1, 0), qz(0.2), "Yellow")
for s_ in (1, -1): w.box((0.5, s_ * 0.17, 0.05), (1.1, 0.16, 0.05))
w.box((-0.1, 0, 0.25), (0.25, 0.5, 0.4))
w.box((-0.3, 0, 0.75), (0.04, 0.04, 1.0), "Steel", q=qy(-0.35))
w.close()
w.close()

# ---- 12. station signage ------------------------------------------------------
w.open("Signs")
sign(["DROP-IN", "RACKING STATION"], (-0.66, 0.47, 2.55), pix=0.014, board="Yellow", ink="FloorBlk")
sign(["RACK CAROUSEL"], (CX - 0.18, CY, 2.32), pix=0.012)
sign(["FULL RACKS", "TO LINE"], (RCX - 0.06, RCY, 2.25), pix=0.012)
sign(["LINE LOAD STATION"], (2.68, YB, 2.25), pix=0.012)
w.box((2.75, YB, 2.08), (0.03, 0.03, 0.2), "Yellow")
w.close()

out = os.path.join(HERE, "racking_station_v2.usda")
open(out, "w").write(w.text())
print(out, os.path.getsize(out) // 1024, "KB,", w.n, "prims")

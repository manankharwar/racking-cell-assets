"""Generate the USD models for the station demo (parts/v6d).

Run: python3 gen_v6d.py   (needs usd-core)

Files:
  vise_part.usda   machine vise with an aluminium manifold block clamped in it (visual only)
                   origin = bench top under the part centre; part top face at z = +0.075 m
  tool_disp.usda   dispensing head: adapter plate, UV-blocking syringe, UV LED ring, tip, needle
  tool_probe.usda  touch probe: adapter plate, probe body, stylus, ruby ball
                   tools: rigid body, origin = top of adapter plate, tool points down (-z)
  bead_NN.usda     12 arcs of maskant bead around the bore (visual only), origin = bore centre
  spot_L/R.usda    maskant dots on the two contact pads, origin = bore centre
"""
import math
import os

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

OUT = os.path.dirname(os.path.abspath(__file__))

# part geometry (m), part-local frame: origin at centre of top face
PART = (0.100, 0.070, 0.040)
BORE_R = 0.014
RING_R = 0.0195          # bead centreline radius on the sealing face
RING_W = 0.0058
RING_H = 0.0017
HOLES = [(sx * 0.038, sy * 0.025) for sx in (-1, 1) for sy in (-1, 1)]
SPOTS = {"L": (-0.036, 0.0), "R": (0.036, 0.0)}
SPOT_R = 0.0068
N_ARC = 12


def stage(name):
    st = Usd.Stage.CreateNew(os.path.join(OUT, name))
    st.SetMetadata("metersPerUnit", 1.0)
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(st, "/Root")
    st.SetDefaultPrim(root.GetPrim())
    UsdGeom.Scope.Define(st, "/Root/Looks")
    return st, root


def mat(st, name, color, metallic=0.0, rough=0.5, emissive=None, clearcoat=None):
    m = UsdShade.Material.Define(st, f"/Root/Looks/{name}")
    s = UsdShade.Shader.Define(st, f"/Root/Looks/{name}/S")
    s.CreateIdAttr("UsdPreviewSurface")
    s.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    s.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    s.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    if emissive:
        s.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive))
    if clearcoat is not None:
        s.CreateInput("clearcoat", Sdf.ValueTypeNames.Float).Set(clearcoat)
        s.CreateInput("clearcoatRoughness", Sdf.ValueTypeNames.Float).Set(0.05)
    m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(), "surface")
    return m


def bind(prim, m):
    UsdShade.MaterialBindingAPI.Apply(prim.GetPrim()).Bind(m)


def box(st, path, center, size, m):
    c = UsdGeom.Cube.Define(st, path)
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(*center))
    x.AddScaleOp().Set(Gf.Vec3f(*size))
    bind(c, m)
    return c


def mesh(st, path, pts, faces, m):
    """pts: list of (x,y,z); faces: list of index tuples. Smooth vertex normals computed here."""
    n = [Gf.Vec3f(0, 0, 0) for _ in pts]
    P = [Gf.Vec3f(*p) for p in pts]
    for f in faces:
        a, b, c = P[f[0]], P[f[1]], P[f[2]]
        fn = Gf.Cross(b - a, c - a)
        for i in f:
            n[i] += fn
    n = [v.GetNormalized() if v.GetLength() > 0 else Gf.Vec3f(0, 0, 1) for v in n]
    g = UsdGeom.Mesh.Define(st, path)
    g.CreatePointsAttr(Vt.Vec3fArray(P))
    g.CreateFaceVertexCountsAttr([len(f) for f in faces])
    g.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
    g.CreateNormalsAttr(Vt.Vec3fArray(n))
    g.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    g.CreateSubdivisionSchemeAttr("none")
    g.CreateDoubleSidedAttr(True)
    bind(g, m)
    return g


def cyl(st, path, center, r, h, m, axis="Z", n=64):
    """closed cylinder as a smooth mesh (UsdGeom.Cylinder renders with few sides)."""
    def place(u, v, w):  # u,v radial, w along axis
        if axis == "Z":
            return (center[0] + u, center[1] + v, center[2] + w)
        if axis == "Y":
            return (center[0] + u, center[1] + w, center[2] + v)
        return (center[0] + w, center[1] + u, center[2] + v)
    pts, faces = [], []
    for k in range(n):
        a = 2 * math.pi * k / n
        pts.append(place(r * math.cos(a), r * math.sin(a), -h / 2))
        pts.append(place(r * math.cos(a), r * math.sin(a), h / 2))
    for k in range(n):
        k2 = (k + 1) % n
        faces.append((2 * k, 2 * k2, 2 * k2 + 1, 2 * k + 1))
    for w, flip in ((h / 2, False), (-h / 2, True)):
        c = len(pts)
        pts.append(place(0, 0, w))
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append(place(r * math.cos(a), r * math.sin(a), w))
        for k in range(n):
            f = (c, c + 1 + k, c + 1 + (k + 1) % n)
            faces.append(f[::-1] if flip else f)
    if axis == "Y":  # place() mirrors for Y; flip winding so normals point out
        faces = [f[::-1] for f in faces]
    return mesh(st, path, pts, faces, m)


def sphere(st, path, center, r, m):
    s = UsdGeom.Sphere.Define(st, path)
    s.CreateRadiusAttr(r)
    UsdGeom.Xformable(s).AddTranslateOp().Set(Gf.Vec3d(*center))
    bind(s, m)
    return s


def bead_profile(nu=9):
    # cross-section across the bead: u in [-1,1] -> (offset, height), rounded top
    out = []
    for i in range(nu):
        u = -1 + 2 * i / (nu - 1)
        out.append((u * RING_W / 2, RING_H * (1 - u * u) ** 0.6 + 0.0002))
    return out


def arc_mesh(a0, a1, n=12):
    prof = bead_profile()
    pts, faces = [], []
    for j in range(n + 1):
        a = a0 + (a1 - a0) * j / n
        ca, sa = math.cos(a), math.sin(a)
        for off, h in prof:
            r = RING_R + off
            pts.append((r * ca, r * sa, h))
    m = len(prof)
    for j in range(n):
        for i in range(m - 1):
            p = j * m + i
            faces.append((p, p + 1, p + m + 1, p + m))
    # rounded end caps: fan from the cap centre
    for j, flip in ((0, True), (n, False)):
        a = a0 + (a1 - a0) * j / n
        c = len(pts)
        pts.append((RING_R * math.cos(a), RING_R * math.sin(a), 0.0004))
        for i in range(m - 1):
            f = (c, j * m + i, j * m + i + 1)
            faces.append(f[::-1] if flip else f)
    return pts, faces


def dome_mesh(cx, cy, R, H, nr=8, na=28):
    pts, faces = [(cx, cy, H + 0.0002)], []
    for i in range(1, nr + 1):
        r = R * i / nr
        z = H * (1 - (r / R) ** 2) ** 0.55 + 0.0002
        for k in range(na):
            a = 2 * math.pi * k / na
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a), z))
    for k in range(na):
        faces.append((0, 1 + k, 1 + (k + 1) % na))
    for i in range(nr - 1):
        b0, b1 = 1 + i * na, 1 + (i + 1) * na
        for k in range(na):
            k2 = (k + 1) % na
            faces.append((b0 + k, b1 + k, b1 + k2, b0 + k2))
    return pts, faces


MASKANT = dict(color=(0.04, 0.30, 0.86), metallic=0.0, rough=0.12, clearcoat=1.0)


def build_vise_part():
    st, root = stage("vise_part.usda")
    paint = mat(st, "VisePaint", (0.13, 0.19, 0.28), 0.2, 0.45)
    steel = mat(st, "Steel", (0.55, 0.56, 0.58), 0.9, 0.28)
    dark = mat(st, "DarkSteel", (0.08, 0.08, 0.09), 0.6, 0.4)
    alu = mat(st, "Alu", (0.78, 0.79, 0.81), 0.8, 0.34)
    alu_face = mat(st, "AluFace", (0.82, 0.83, 0.85), 0.85, 0.22)
    hole = mat(st, "Hole", (0.015, 0.015, 0.017), 0.3, 0.6)
    chamf = mat(st, "Chamfer", (0.62, 0.63, 0.66), 0.95, 0.18)
    # vise
    box(st, "/Root/Vise/Base", (0, 0.02, 0.0175), (0.20, 0.17, 0.035), paint)
    box(st, "/Root/Vise/LugL", (-0.115, 0.02, 0.006), (0.03, 0.12, 0.012), paint)
    box(st, "/Root/Vise/LugR", (0.115, 0.02, 0.006), (0.03, 0.12, 0.012), paint)
    box(st, "/Root/Vise/FixedJawBody", (0, -0.055, 0.05), (0.15, 0.022, 0.03), paint)
    box(st, "/Root/Vise/FixedJawPlate", (0, -0.0395, 0.05), (0.13, 0.009, 0.028), steel)
    box(st, "/Root/Vise/MoveJawBody", (0, 0.055, 0.05), (0.15, 0.022, 0.03), paint)
    box(st, "/Root/Vise/MoveJawPlate", (0, 0.0395, 0.05), (0.13, 0.009, 0.028), steel)
    box(st, "/Root/Vise/Carriage", (0, 0.085, 0.045), (0.07, 0.04, 0.02), paint)
    cyl(st, "/Root/Vise/Screw", (0, 0.13, 0.05), 0.007, 0.07, steel, "Y")
    cyl(st, "/Root/Vise/ScrewHub", (0, 0.168, 0.05), 0.011, 0.012, dark, "Y")
    cyl(st, "/Root/Vise/Handle", (0, 0.168, 0.05), 0.0045, 0.13, steel, "X")
    sphere(st, "/Root/Vise/KnobL", (-0.065, 0.168, 0.05), 0.008, dark)
    sphere(st, "/Root/Vise/KnobR", (0.065, 0.168, 0.05), 0.008, dark)
    # part: manifold block, top face at z = 0.075
    zt = 0.035 + PART[2]
    box(st, "/Root/Part/Body", (0, 0, 0.035 + PART[2] / 2), PART, alu)
    e = 0.0002
    cyl(st, "/Root/Part/SealFace", (0, 0, zt + e / 2), RING_R + RING_W / 2 + 0.001, e, alu_face)
    cyl(st, "/Root/Part/BoreChamfer", (0, 0, zt + 1.5 * e), BORE_R + 0.0012, e, chamf)
    cyl(st, "/Root/Part/Bore", (0, 0, zt + 2.5 * e), BORE_R, e, hole)
    for i, (x, y) in enumerate(HOLES):
        cyl(st, f"/Root/Part/TapCh{i}", (x, y, zt + e / 2), 0.0034, e, chamf)
        cyl(st, f"/Root/Part/Tap{i}", (x, y, zt + 1.5 * e), 0.0025, e, hole)
    for k, (x, y) in SPOTS.items():
        cyl(st, f"/Root/Part/Pad{k}", (x, y, zt + e / 2), SPOT_R + 0.0008, e, alu_face)
    # two side ports on the -y face and one on +x
    for i, x in enumerate((-0.028, 0.028)):
        cyl(st, f"/Root/Part/PortCh{i}", (x, -PART[1] / 2 - e / 2, 0.055 + 0.002), 0.0062, e, chamf, "Y")
        cyl(st, f"/Root/Part/Port{i}", (x, -PART[1] / 2 - 1.5 * e, 0.055 + 0.002), 0.005, e, hole, "Y")
    cyl(st, "/Root/Part/PortX", (PART[0] / 2 + e, 0, 0.057), 0.0055, e * 2, hole, "X")
    st.GetRootLayer().Save()


def build_tool(kind):
    st, root = stage(f"tool_{kind}.usda")
    prim = root.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(0.25)
    anod = mat(st, "Anod", (0.09, 0.09, 0.10), 0.5, 0.35)
    steel = mat(st, "Steel", (0.70, 0.71, 0.73), 0.95, 0.2)
    box(st, "/Root/Adapter", (0, 0, -0.005), (0.05, 0.05, 0.01), anod)
    cyl(st, "/Root/Pin", (0.018, 0.018, -0.0005), 0.003, 0.001, steel)
    if kind == "disp":
        amber = mat(st, "Amber", (0.30, 0.12, 0.02), 0.0, 0.18)
        black = mat(st, "Black", (0.03, 0.03, 0.035), 0.2, 0.5)
        uv = mat(st, "UV", (0.35, 0.15, 0.9), 0.0, 0.3, emissive=(0.55, 0.18, 1.0))
        tip = mat(st, "TipHub", (0.10, 0.55, 0.25), 0.0, 0.35)
        box(st, "/Root/Clamp", (0, 0, -0.018), (0.036, 0.036, 0.016), anod)
        cyl(st, "/Root/Barrel", (0, 0, -0.0525), 0.012, 0.085, amber)
        cyl(st, "/Root/AirCap", (0, 0, -0.0125), 0.0135, 0.005, black)
        cyl(st, "/Root/LedHousing", (0, 0, -0.098), 0.017, 0.007, black)
        # UV LED ring: emissive annulus made of 8 small pads
        for k in range(8):
            a = 2 * math.pi * k / 8
            cyl(st, f"/Root/Led{k}", (0.0115 * math.cos(a), 0.0115 * math.sin(a), -0.1018), 0.0026, 0.0008, uv)
        cyl(st, "/Root/Hub", (0, 0, -0.106), 0.0042, 0.010, tip)
        cyl(st, "/Root/Needle", (0, 0, -0.1195), 0.0007, 0.017, steel)
        coll = (0.05, 0.05, 0.095)
    else:
        ruby = mat(st, "Ruby", (0.75, 0.02, 0.05), 0.0, 0.08, emissive=(0.25, 0.0, 0.02))
        led = mat(st, "Led", (0.1, 0.5, 1.0), 0.0, 0.3, emissive=(0.1, 0.55, 1.0))
        cer = mat(st, "Ceramic", (0.88, 0.88, 0.86), 0.0, 0.3)
        cyl(st, "/Root/Body", (0, 0, -0.0425), 0.0105, 0.065, steel)
        cyl(st, "/Root/LedBand", (0, 0, -0.03), 0.0107, 0.004, led)
        cyl(st, "/Root/Module", (0, 0, -0.08), 0.0045, 0.010, anod)
        cyl(st, "/Root/Stylus", (0, 0, -0.1035), 0.0013, 0.037, cer)
        sphere(st, "/Root/Ball", (0, 0, -0.124), 0.0025, ruby)
        coll = (0.05, 0.05, 0.075)
    c = UsdGeom.Cube.Define(st, "/Root/Collider")
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(0, 0, -coll[2] / 2))
    x.AddScaleOp().Set(Gf.Vec3f(*coll))
    c.CreateVisibilityAttr("invisible")
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    st.GetRootLayer().Save()
    return coll


def build_beads():
    names = []
    span = 2 * math.pi / N_ARC
    a_start = math.pi  # start at -x side, go counter-clockwise seen from above
    for k in range(N_ARC):
        st, root = stage(f"bead_{k:02d}.usda")
        m = mat(st, "Maskant", MASKANT["color"], MASKANT["metallic"], MASKANT["rough"], clearcoat=1.0)
        a0 = a_start + k * span - 0.03
        a1 = a_start + (k + 1) * span + 0.03
        p, f = arc_mesh(a0, a1)
        mesh(st, "/Root/Bead", p, f, m)
        st.GetRootLayer().Save()
        names.append(f"bead_{k:02d}")
    for key, (x, y) in SPOTS.items():
        st, root = stage(f"spot_{key}.usda")
        m = mat(st, "Maskant", MASKANT["color"], MASKANT["metallic"], MASKANT["rough"], clearcoat=1.0)
        p, f = dome_mesh(x, y, SPOT_R, 0.0018)
        mesh(st, "/Root/Dot", p, f, m)
        st.GetRootLayer().Save()
        names.append(f"spot_{key}")
    return names


if __name__ == "__main__":
    build_vise_part()
    print("disp collider", build_tool("disp"))
    print("probe collider", build_tool("probe"))
    print(build_beads())

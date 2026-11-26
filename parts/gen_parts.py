"""Generate sheet-metal part USDs (physics + visual twins) and parts.json (geometry for the cell script).
Units metres, Z up. Part origin: centre of the footprint bounding box, z=0 at the bottom of the base.
Every part has at least one 40 mm 'grip wall' along x with a 12 mm hanging hole near the top at each end."""
import json
T, HW, HOLE, HOLE_TOP, END = 0.003, 0.040, 0.012, 0.006, 0.011

def wall(xc, L, yc):
    """Wall along x (centre xc, length L) at y=yc with a hanging hole at each end."""
    c = L/2 - END
    z0, z1 = HW - HOLE_TOP - HOLE, HW - HOLE_TOP
    b = [((xc, yc, z0/2), (L, T, z0)), ((xc, yc, (z1+HW)/2), (L, T, HW-z1))]
    zm, hm = (z0+z1)/2, z1-z0
    for a, e in [(-L/2, -c-HOLE/2), (-c+HOLE/2, c-HOLE/2), (c+HOLE/2, L/2)]:
        b.append(((xc+(a+e)/2, yc, zm), (e-a, T, hm)))
    return b

def plate(x0, x1, y0, y1, holes=()):
    """Flat plate at z in [0,T] over [x0,x1]x[y0,y1] with rectangular holes (cx, cy, sx, sy), cut as strips."""
    xs = sorted({x0, x1} | {h[0]-h[2]/2 for h in holes} | {h[0]+h[2]/2 for h in holes})
    ys = sorted({y0, y1} | {h[1]-h[3]/2 for h in holes} | {h[1]+h[3]/2 for h in holes})
    def inside_hole(x, y):
        return any(abs(x-h[0]) < h[2]/2 and abs(y-h[1]) < h[3]/2 for h in holes)
    out = []
    for i in range(len(xs)-1):                                   # merge cells column by column
        ya = None
        for j in range(len(ys)-1):
            cx, cy = (xs[i]+xs[i+1])/2, (ys[j]+ys[j+1])/2
            solid = x0 <= cx <= x1 and y0 <= cy <= y1 and not inside_hole(cx, cy)
            if solid and ya is None: ya = ys[j]
            if (not solid or j == len(ys)-2) and ya is not None:
                yb = ys[j+1] if solid else ys[j]
                out.append((((xs[i]+xs[i+1])/2, (ya+yb)/2, T/2), (xs[i+1]-xs[i], yb-ya, T)))
                ya = None
    return out

P = {}
def add(name, label, boxes, walls):
    P[name] = dict(label=label, boxes=boxes, walls=walls)

# U-channels: two grip walls, base between
for L, W in ((0.050, 0.040), (0.070, 0.050)):
    yw = W/2 - T/2
    add(f"u{int(L*1000)}", "U-channel", plate(-L/2, L/2, -W/2, W/2) + wall(0, L, yw) + wall(0, L, -yw),
        [dict(yw=yw, xc=0, len=L, body=-1), dict(yw=-yw, xc=0, len=L, body=1)])
# L-brackets: wall on +y edge, mounting hole in the base
for L, D in ((0.050, 0.036), (0.070, 0.042)):
    yw = D/2 - T/2
    add(f"l{int(L*1000)}", "L-bracket", plate(-L/2, L/2, -D/2, D/2, [(0, -D/2+0.012, 0.010, 0.010)]) + wall(0, L, yw),
        [dict(yw=yw, xc=0, len=L, body=-1)])
# Hat channel: U with outward bottom flanges, slot in the middle of the base
L, Wi, F = 0.060, 0.032, 0.011
yw = Wi/2 + T/2
add("hat60", "hat channel",
    plate(-L/2, L/2, -Wi/2-T-F, Wi/2+T+F, [(0, 0, 0.022, 0.008)]) + wall(0, L, yw) + wall(0, L, -yw),
    [dict(yw=yw, xc=0, len=L, body=-1), dict(yw=-yw, xc=0, len=L, body=1)])
# Notched L: L-bracket whose base has a corner notch and an off-centre hole (asymmetric)
L, D = 0.062, 0.044
yw = D/2 - T/2
add("notch62", "notched bracket",
    [b for b in plate(-L/2, L/2, -D/2, D/2, [(-L/2+0.011, -D/2+0.008, 0.022, 0.016), (0.015, -0.004, 0.009, 0.009)])]
    + wall(0, L, yw), [dict(yw=yw, xc=0, len=L, body=-1)])
# Tab bracket: wall overhangs the base on one side
Lw, Lb, D = 0.068, 0.044, 0.034
xc_b = -(Lw-Lb)/2
yw = D/2 - T/2
add("tab68", "overhang tab", plate(xc_b-Lb/2, xc_b+Lb/2, -D/2, D/2, [(xc_b, -D/2+0.011, 0.010, 0.010)]) + wall(0, Lw, yw),
    [dict(yw=yw, xc=0, len=Lw, body=-1)])
# Slotted U: wide shallow-based U with a long slot through the base
L, W = 0.064, 0.046
yw = W/2 - T/2
add("slot64", "slotted channel", plate(-L/2, L/2, -W/2, W/2, [(0, 0, 0.034, 0.008)]) + wall(0, L, yw) + wall(0, L, -yw),
    [dict(yw=yw, xc=0, len=L, body=-1), dict(yw=-yw, xc=0, len=L, body=1)])

def usda(boxes, physics, mass):
    api = ' (\n    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysxRigidBodyAPI"]\n)' if physics else ""
    L = ['#usda 1.0', '(', '    defaultPrim = "Part"', '    metersPerUnit = 1', '    upAxis = "Z"', ')', '', f'def Xform "Part"{api}', '{']
    if physics:
        L += [f'    float physics:mass = {mass:.4f}', '    float physxRigidBody:sleepThreshold = 0.00005',
              '    int physxRigidBody:solverPositionIterationCount = 16', '    float physxRigidBody:maxDepenetrationVelocity = 0.5']
    for i, ((x, y, z), (sx, sy, sz)) in enumerate(boxes):
        sch = '["PhysicsCollisionAPI", "PhysxCollisionAPI", "MaterialBindingAPI"]' if physics else '["MaterialBindingAPI"]'
        L += [f'    def Cube "b{i}" (', f'        prepend apiSchemas = {sch}', '    )', '    {', '        double size = 1',
              f'        double3 xformOp:translate = ({x:.5f}, {y:.5f}, {z:.5f})',
              f'        float3 xformOp:scale = ({sx:.5f}, {sy:.5f}, {sz:.5f})',
              '        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]',
              '        color3f[] primvars:displayColor = [(0.78, 0.8, 0.83)]', '        rel material:binding = </Part/Looks/Alu>']
        if physics:
            L += ['        rel material:binding:physics = </Part/Looks/Grip>',
                  '        float physxCollision:contactOffset = 0.0015', '        float physxCollision:restOffset = 0']
        L += ['    }']
    L += ['    def Scope "Looks"', '    {', '        def Material "Alu"', '        {',
          '            token outputs:surface.connect = </Part/Looks/Alu/Shader.outputs:surface>',
          '            def Shader "Shader"', '            {', '                uniform token info:id = "UsdPreviewSurface"',
          '                color3f inputs:diffuseColor = (0.80, 0.82, 0.85)', '                float inputs:metallic = 0.6',
          '                float inputs:roughness = 0.35', '                token outputs:surface', '            }', '        }']
    if physics:
        L += ['        def Material "Grip" (', '            prepend apiSchemas = ["PhysicsMaterialAPI"]', '        )', '        {',
              '            float physics:staticFriction = 0.6', '            float physics:dynamicFriction = 0.5',
              '            float physics:restitution = 0', '        }']
    L += ['    }', '}', '']
    return "\n".join(L)

meta = {}
for name, p in P.items():
    vol = sum(sx*sy*sz for _, (sx, sy, sz) in p["boxes"])
    mass = vol * 2700
    open(f"{name}.usda", "w").write(usda(p["boxes"], True, mass))
    open(f"{name}_visual.usda", "w").write(usda(p["boxes"], False, mass))
    meta[name] = dict(label=p["label"], mass=round(mass, 4),
                      boxes=[[round(v, 5) for v in c + s] for c, s in p["boxes"]],
                      walls=[{k: round(v, 5) if isinstance(v, float) else v for k, v in w.items()} for w in p["walls"]])
json.dump(meta, open("parts.json", "w"))
print({k: (v["label"], v["mass"], len(v["boxes"])) for k, v in meta.items()})

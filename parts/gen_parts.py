"""Generate sheet-metal part USDs: physics (rigid body) and visual-only twins.
Units metres, Z up. Part origin: centre of the footprint, z=0 at the bottom of the base."""
import json
T = 0.003            # sheet thickness
HW = 0.040           # wall height
HOLE = 0.012         # square hanging hole
HOLE_TOP = 0.006     # hole top edge below wall top
END = 0.011          # hole centre distance from wall end -> c = L/2 - END

def wall_boxes(L, yc):
    """Wall along x, centred at y=yc, with a hanging hole near the top at each end."""
    c = L/2 - END
    z0, z1 = HW - HOLE_TOP - HOLE, HW - HOLE_TOP
    b = [((0, yc, z0/2), (L, T, z0)),                                   # below the holes
         ((0, yc, (z1+HW)/2), (L, T, HW-z1))]                           # above the holes
    zm, hm = (z0+z1)/2, z1-z0
    xs = [(-L/2, -c-HOLE/2), (-c+HOLE/2, c-HOLE/2), (c+HOLE/2, L/2)]      # between/around holes
    for a, e in xs:
        b.append((((a+e)/2, yc, zm), (e-a, T, hm)))
    return b

def base_boxes(L, W, hole=None):
    """Base plate L x W at z in [0,T]; optional square hole (cx, cy, s)."""
    if hole is None:
        return [((0, 0, T/2), (L, W, T))]
    cx, cy, s = hole
    b = []
    b.append(((0, (cy+s/2 + W/2)/2, T/2), (L, W/2-(cy+s/2), T)))        # +y side of hole
    b.append(((0, (cy-s/2 - W/2)/2, T/2), (L, (cy-s/2)+W/2, T)))        # -y side
    b.append((((-L/2 + cx-s/2)/2, cy, T/2), ((cx-s/2)+L/2, s, T)))     # -x
    b.append((((cx+s/2 + L/2)/2, cy, T/2), (L/2-(cx+s/2), s, T)))      # +x
    return b

def u_channel(L, W):         # W = outer width; walls on both long edges
    yw = W/2 - T/2
    return base_boxes(L, W) + wall_boxes(L, yw) + wall_boxes(L, -yw)

def l_bracket(L, D):         # wall on +y edge, mounting hole in the base toward -y
    yw = D/2 - T/2
    return base_boxes(L, D, hole=(0, -D/2 + 0.012, 0.010)) + wall_boxes(L, yw)

PARTS = {
    "u50": dict(kind="U", L=0.050, W=0.040, boxes=u_channel(0.050, 0.040)),
    "u70": dict(kind="U", L=0.070, W=0.050, boxes=u_channel(0.070, 0.050)),
    "l50": dict(kind="L", L=0.050, W=0.036, boxes=l_bracket(0.050, 0.036)),
    "l70": dict(kind="L", L=0.070, W=0.042, boxes=l_bracket(0.070, 0.042)),
}

def usda(name, boxes, physics, mass):
    root_api = ' (\n    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysxRigidBodyAPI"]\n)' if physics else ""
    lines = ['#usda 1.0', '(', '    defaultPrim = "Part"', '    metersPerUnit = 1', '    upAxis = "Z"', ')', '',
             f'def Xform "Part"{root_api}', '{']
    if physics:
        lines += [f'    float physics:mass = {mass:.4f}',
                  '    float physxRigidBody:sleepThreshold = 0.00005',
                  '    int physxRigidBody:solverPositionIterationCount = 16',
                  '    float physxRigidBody:maxDepenetrationVelocity = 0.5']
    for i, ((x, y, z), (sx, sy, sz)) in enumerate(boxes):
        api = ' (\n        prepend apiSchemas = ["PhysicsCollisionAPI", "PhysxCollisionAPI", "MaterialBindingAPI"]\n    )' if physics \
              else ' (\n        prepend apiSchemas = ["MaterialBindingAPI"]\n    )'
        lines += [f'    def Cube "b{i}"{api}', '    {', '        double size = 1',
                  f'        double3 xformOp:translate = ({x:.5f}, {y:.5f}, {z:.5f})',
                  f'        float3 xformOp:scale = ({sx:.5f}, {sy:.5f}, {sz:.5f})',
                  '        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]',
                  '        color3f[] primvars:displayColor = [(0.78, 0.8, 0.83)]',
                  '        rel material:binding = </Part/Looks/Alu>']
        if physics:
            lines += ['        rel material:binding:physics = </Part/Looks/Grip>',
                      '        float physxCollision:contactOffset = 0.0015',
                      '        float physxCollision:restOffset = 0']
        lines += ['    }']
    lines += ['    def Scope "Looks"', '    {',
              '        def Material "Alu"', '        {',
              '            token outputs:surface.connect = </Part/Looks/Alu/Shader.outputs:surface>',
              '            def Shader "Shader"', '            {',
              '                uniform token info:id = "UsdPreviewSurface"',
              '                color3f inputs:diffuseColor = (0.80, 0.82, 0.85)',
              '                float inputs:metallic = 0.6',
              '                float inputs:roughness = 0.35',
              '                token outputs:surface', '            }', '        }']
    if physics:
        lines += ['        def Material "Grip" (', '            prepend apiSchemas = ["PhysicsMaterialAPI"]', '        )', '        {',
                  '            float physics:staticFriction = 0.6', '            float physics:dynamicFriction = 0.5',
                  '            float physics:restitution = 0', '        }']
    lines += ['    }', '}', '']
    return "\n".join(lines)

meta = {}
for name, p in PARTS.items():
    vol = sum(sx*sy*sz for _, (sx, sy, sz) in p["boxes"])
    mass = vol * 2700
    open(f"{name}.usda", "w").write(usda(name, p["boxes"], True, mass))
    open(f"{name}_visual.usda", "w").write(usda(name, p["boxes"], False, mass))
    meta[name] = dict(kind=p["kind"], L=p["L"], W=p["W"], mass=round(mass, 4), boxes=len(p["boxes"]))
json.dump(meta, open("parts.json", "w"), indent=1)
print(json.dumps(meta, indent=1))

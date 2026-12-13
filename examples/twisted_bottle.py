"""Freeform twisted 4-lobed NURBS bottle: multi-section cubic loft + boolean neck & hollow bore."""
import math
import rhinoscriptsyntax as rs

rings = []
for z, r, twist_deg, lobe in [
    (0.0, 22.0, 0.0, 0.22),
    (22.0, 26.0, 18.0, 0.18),
    (52.0, 17.0, 38.0, 0.12),
    (74.0, 10.5, 55.0, 0.04),
]:
    pts = []
    n = 16
    for i in range(n):
        a = 2.0 * math.pi * i / n
        rad = r * (1.0 + lobe * math.cos(4.0 * a))
        ang = a + math.radians(twist_deg)
        pts.append([rad * math.cos(ang), rad * math.sin(ang), z])
    pts.append(pts[0])
    rings.append(rs.AddInterpCurve(pts))

bottle = rs.AddLoftSrf(rings)[0]
rs.DeleteObjects(rings)
rs.CapPlanarHoles(bottle)

neck = rs.AddCylinder([0, 0, 72], 14, 8.5)
bottle = rs.BooleanUnion([bottle, neck])[0]

bore = rs.AddCylinder([0, 0, 10], 80, 6.2)
bottle = rs.BooleanDifference(bottle, bore)[0]

rs.ObjectName(bottle, "twisted_bottle")
rs.ObjectColor(bottle, "#2E86AB")
rs.ObjectMaterial(bottle, metallic=0.15, roughness=0.22)

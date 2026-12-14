"""10-Part Precision Rational/Freeform NURBS Centrifugal Turbo-Impeller & 220° Cutaway Venturi Shroud Assembly.

Demonstrates signature NURBS capabilities that polyhedral mesh CSG cannot express smoothly:
1. G2 interpolated concave meridional hub spline (`AddInterpCurve` -> `AddRevSrf`) + boolean shaft bore.
2. Five 3D compound-curvature twisted NACA-cambered airfoil blades (`AddInterpCurve` -> 4-station `AddLoftSrf` + `CapPlanarHoles`).
3. 220° engineering cutaway freeform G2 Venturi bellmouth shroud (`AddInterpCurve` closed wall -> partial `AddRevSrf` + `CapPlanarHoles`).
4. Watertight closed solid ISO-metric M12x1.75 helical V-thread retention stud (`AddThread`) + G2 ogive nose spinner.
5. Bolted diffuser stator base with semantic rolling-ball `"top_rim"` fillet (`FilletEdges`) and exact flush `CONTACT` assembly interfaces.
"""

import math
import rhinoscriptsyntax as rs

# 1. Bolted Diffuser Stator Base + Semantic Rolling-Ball Fillet
flange = rs.AddCylinder([0, 0, 0], 6.0, 56.0)
pedestal = rs.AddCylinder([0, 0, 5.0], 5.0, 34.0)
stator = rs.BooleanUnion([flange, pedestal])[0]

cutters = [rs.AddCylinder([0, 0, -2.0], 16.0, 6.0)]
for i in range(6):
    ang = 2.0 * math.pi * i / 6.0
    cutters.append(rs.AddCylinder([44.0 * math.cos(ang), 44.0 * math.sin(ang), -2.0], 10.0, 3.4))

stator = rs.BooleanDifference(stator, cutters)[0]
rs.FilletEdges(stator, "top_rim", 1.1)
rs.ObjectName(stator, "diffuser_stator_base")
rs.ObjectColor(stator, "#2D3642")
rs.ObjectMaterial(stator, metallic=0.75, roughness=0.34)

# 2. Sculpted G2 Concave Meridional NURBS Hub + Outer Blade Platform Deck (z = 11.4 mm)
bell_spline = rs.AddInterpCurve([
    [12.2, 0.0, 34.0],
    [13.8, 0.0, 26.5],
    [17.8, 0.0, 19.0],
    [23.2, 0.0, 13.2],
    [27.5, 0.0, 11.4],
])
deck_line = rs.AddLine([27.5, 0.0, 11.4], [41.5, 0.0, 11.4])
rim_drop = rs.AddLine([41.5, 0.0, 11.4], [41.5, 0.0, 10.0])
profile = rs.JoinCurves([bell_spline, deck_line, rim_drop], delete_input=True)[0]

hub = rs.AddRevSrf(profile, [[0, 0, 0], [0, 0, 1]])
rs.DeleteObject(profile)
rs.CapPlanarHoles(hub)

shaft_bore = rs.AddCylinder([0, 0, 8.0], 30.0, 6.0)
hub = rs.BooleanDifference(hub, shaft_bore)[0]
rs.ObjectName(hub, "nurbs_aero_hub")
rs.ObjectColor(hub, "#4A789C")
rs.ObjectMaterial(hub, metallic=0.82, roughness=0.26)


# 3. Five 3D Compound-Curvature Twisted NACA-Cambered NURBS Airfoil Blades
def make_planar_cambered_airfoil(z_level, r_in, r_out, twist_deg, sweep_deg, camber_deg, thick_mm):
    n_half = 10
    upper = []
    lower = []
    for k in range(n_half + 1):
        u = k / n_half
        r = r_in + (r_out - r_in) * u
        camber = camber_deg * 4.0 * u * (1.0 - u)
        ang_mid = math.radians(twist_deg + sweep_deg * u + camber)
        env = math.sin(math.pi * (u ** 0.62)) * (1.0 - 0.22 * u)
        half_t = 0.28 + thick_mm * env
        dtheta = half_t / r
        au = ang_mid + dtheta
        al = ang_mid - dtheta
        upper.append([r * math.cos(au), r * math.sin(au), z_level])
        lower.append([r * math.cos(al), r * math.sin(al), z_level])

    loop_pts = upper + list(reversed(lower[1:-1])) + [upper[0]]
    return rs.AddInterpCurve(loop_pts, degree=3, knot_style=1)


s0 = make_planar_cambered_airfoil(11.4, 28.4, 40.6,  0.0, 38.0, 7.5, 1.55)
s1 = make_planar_cambered_airfoil(18.8, 21.8, 40.2, 16.0, 41.0, 6.5, 1.35)
s2 = make_planar_cambered_airfoil(26.4, 17.6, 39.6, 33.0, 44.0, 5.5, 1.12)
s3 = make_planar_cambered_airfoil(34.0, 15.6, 38.8, 50.0, 47.0, 4.5, 0.90)

blade0 = rs.AddLoftSrf([s0, s1, s2, s3])[0]
rs.DeleteObjects([s0, s1, s2, s3])
rs.CapPlanarHoles(blade0)
rs.ObjectName(blade0, "nurbs_blade_1")
rs.ObjectColor(blade0, "#D8A23A")
rs.ObjectMaterial(blade0, metallic=0.86, roughness=0.22)

for idx in range(1, 5):
    bi = rs.RotateObject(blade0, [0, 0, 0], idx * 72.0, [0, 0, 1], copy=True)
    rs.ObjectName(bi, f"nurbs_blade_{idx + 1}")
    rs.ObjectColor(bi, "#D8A23A")
    rs.ObjectMaterial(bi, metallic=0.86, roughness=0.22)

# 4. 220° Cutaway Freeform G2 Venturi Bellmouth Shroud (exposing internal flow channel)
inner_wall = rs.AddInterpCurve([
    [50.4, 0.0,  6.0],
    [46.8, 0.0, 14.0],
    [43.4, 0.0, 23.5],
    [43.0, 0.0, 31.5],
    [46.5, 0.0, 38.5],
])
top_lip = rs.AddLine([46.5, 0.0, 38.5], [49.6, 0.0, 38.5])
outer_wall = rs.AddInterpCurve([
    [49.6, 0.0, 38.5],
    [46.2, 0.0, 31.5],
    [46.8, 0.0, 23.5],
    [50.4, 0.0, 14.0],
    [54.4, 0.0,  6.0],
])
foot_base = rs.AddLine([54.4, 0.0, 6.0], [50.4, 0.0, 6.0])
shroud_loop = rs.JoinCurves([inner_wall, top_lip, outer_wall, foot_base], delete_input=True)[0]

shroud = rs.AddRevSrf(shroud_loop, [[0, 0, 0], [0, 0, 1]], start_angle=80.0, end_angle=300.0)
rs.DeleteObject(shroud_loop)
rs.CapPlanarHoles(shroud)
rs.ObjectName(shroud, "cutaway_venturi_shroud")
rs.ObjectColor(shroud, "#C46D45")
rs.ObjectMaterial(shroud, metallic=0.68, roughness=0.30)

# 5. Watertight ISO-Metric M12x1.75 Helical Retention Thread + G2 Ogive Nose Spinner
stud = rs.AddThread([0, 0, 34.0], 6.0, 1.75, 11.0)
rs.ObjectName(stud, "m12_retention_thread")
rs.ObjectColor(stud, "#8D99A6")
rs.ObjectMaterial(stud, metallic=0.85, roughness=0.24)

ogive_crv = rs.AddInterpCurve([
    [0.0, 0.0, 57.5],
    [4.4, 0.0, 53.8],
    [7.8, 0.0, 48.6],
    [9.2, 0.0, 45.0],
])
spinner = rs.AddRevSrf(ogive_crv, [[0, 0, 0], [0, 0, 1]])
rs.DeleteObject(ogive_crv)
rs.CapPlanarHoles(spinner)
rs.ObjectName(spinner, "nurbs_ogive_spinner")
rs.ObjectColor(spinner, "#2D3642")
rs.ObjectMaterial(spinner, metallic=0.78, roughness=0.25)

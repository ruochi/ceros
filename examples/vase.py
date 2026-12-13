"""Freeform ribbed ceramic vase: NURBS interpolation, revolve, and thickened solid shell."""
import rhinoscriptsyntax as rs

profile = rs.AddInterpCurve([
    [16.0, 0.0, 0.0],
    [26.0, 0.0, 18.0],
    [15.0, 0.0, 46.0],
    [20.0, 0.0, 68.0],
])

outer = rs.AddRevSrf(profile, [[0, 0, 0], [0, 0, 1]])
vase = rs.OffsetSurface(outer, -2.2, create_solid=True)

# Add a flush base disk seated cleanly via relational PlaceOn
foot = rs.AddCylinder([0, 0, 0], 3.5, 15.0)
rs.PlaceOn(vase, foot, "top")
rs.ObjectName(vase, "vase_body")
rs.ObjectColor(vase, "#4E7FA8")
rs.ObjectMaterial(vase, metallic=0.08, roughness=0.28)

rs.ObjectName(foot, "vase_foot")
rs.ObjectColor(foot, "#2F3640")
rs.ObjectMaterial(foot, metallic=0.15, roughness=0.55)

rs.DeleteObject(profile)
rs.DeleteObject(outer)

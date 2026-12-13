"""Machined aluminum L-bracket: extruded polyline with automatic CreaseSplitting, concave fillet, and bolt bore."""
import rhinoscriptsyntax as rs

pts = [[0, 0, 0], [45, 0, 0], [45, 0, 8], [8, 0, 8], [8, 0, 40], [0, 0, 40], [0, 0, 0]]
profile = rs.AddPolyline(pts)
bracket = rs.ExtrudeCurveStraight(profile, [0, 0, 0], [0, 30, 0])
rs.DeleteObject(profile)

rs.CapPlanarHoles(bracket)
rs.FilletEdges(bracket, "concave", 4.0)

hole = rs.AddCylinder([30, 15, -2], 14, 4.5)
bracket = rs.BooleanDifference(bracket, hole)[0]

rs.ObjectName(bracket, "machined_l_bracket")
rs.ObjectColor(bracket, "aluminum")
rs.ObjectMaterial(bracket, metallic=0.82, roughness=0.26)

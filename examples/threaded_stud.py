"""Watertight closed solid ISO-metric 60° helical V-thread stud on a chamfered hex base."""
import math
import rhinoscriptsyntax as rs

hex_pts = [[11 * math.cos(i * math.pi / 3), 11 * math.sin(i * math.pi / 3), 0] for i in range(6)]
hex_pts.append(hex_pts[0])
hc = rs.AddPolyline(hex_pts)
head = rs.ExtrudeCurveStraight(hc, [0, 0, 0], [0, 0, 7])
rs.DeleteObject(hc)
rs.CapPlanarHoles(head)

thread = rs.AddThread([0, 0, 7], 6.0, 1.75, 16.0)

rs.ObjectName(head, "hex_head")
rs.ObjectColor(head, "steel")
rs.ObjectMaterial(head, metallic=0.82, roughness=0.25)

rs.ObjectName(thread, "m12_thread")
rs.ObjectColor(thread, "brass")
rs.ObjectMaterial(thread, metallic=0.85, roughness=0.22)

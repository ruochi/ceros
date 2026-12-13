"""Multi-face shelled aluminum instrument enclosure with semantic vertical edge chamfers."""
import rhinoscriptsyntax as rs

box = rs.AddBox([0, 0, 0], 50, 36, 22)
rs.ChamferEdges(box, "vertical", 3.5)
rs.Shell(box, "top", 2.5)

rs.ObjectName(box, "instrument_enclosure")
rs.ObjectColor(box, "steel")
rs.ObjectMaterial(box, metallic=0.80, roughness=0.26)

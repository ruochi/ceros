"""Multi-part studio mug + coaster assembly exercising booleans, sweep/pipe handle, and contact lint."""
import rhinoscriptsyntax as rs

# Coaster base
coaster = rs.AddCylinder([0, 0, 0], 4.0, 44.0)
rs.FilletEdges(coaster, "top_rim", 1.2)
rs.ObjectName(coaster, "coaster")
rs.ObjectColor(coaster, "copper")
rs.ObjectMaterial(coaster, metallic=0.72, roughness=0.32)

# Mug body hollowed by boolean difference, then placed flush onto coaster top
outer = rs.AddCylinder([0, 0, 0], 76.0, 36.0)
inner = rs.AddCylinder([0, 0, 6.0], 74.0, 31.5)
mug = rs.BooleanDifference(outer, inner)[0]

# Swept ergonomic handle fused onto mug
arch = rs.AddInterpCurve([
    [33.0, 0.0, 58.0],
    [54.0, 0.0, 52.0],
    [56.0, 0.0, 30.0],
    [33.0, 0.0, 20.0],
])
handle = rs.AddPipe(arch, [0.0, 1.0], [4.8, 4.8], cap=1)[0]
rs.DeleteObject(arch)

mug = rs.BooleanUnion([mug, handle])[0]
rs.PlaceOn(mug, coaster, "top")
rs.ObjectName(mug, "ceramic_mug")
rs.ObjectColor(mug, "#E8E4DC")
rs.ObjectMaterial(mug, metallic=0.05, roughness=0.30)

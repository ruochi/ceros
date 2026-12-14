# NEMA-17 Stepper Motor Structural Mounting Bracket & 608-Bearing Hub Assembly
# Showcases SolidWorks-style mechanical engineering features on Ceros's pure-Rust NURBS + B-Rep kernel:
# - 2D rounded-rectangle profile + 1-step ExtrudeSolid (rs.AddRoundedRect, rs.ExtrudeSolid)
# - Rolling-ball outer corner fillets (rs.FilletEdges)
# - Dual triangular structural gusset ribs (rs.AddRib)
# - Standard NEMA-17 31x31mm M3 ISO 4762 socket-head counterbore pattern + pilot recess
# - Dual M4 ISO stadium belt-tension adjustment slots (rs.AddSlot)
# - Captive M3 hex-nut homing-sensor standoff boss (rs.AddBoss + rs.AddHexNutHole)
# - Mating coaxial 608-bearing rounded-square flange housing with M3 countersunk fasteners

import rhinoscriptsyntax as rs

# -----------------------------------------------------------------------------
# Part 1: Reinforced NEMA-17 L-Bracket (6061-T6 Anodized Aluminum)
# -----------------------------------------------------------------------------
# Horizontal base plate (56 x 54 x 6 mm) with R7 front corners
base_box = rs.AddBox([-28.0, 0.0, 0.0], 56.0, 54.0, 6.0)
rs.FilletEdges(base_box, [[-28.0, 54.0, 3.0], [28.0, 54.0, 3.0]], 4.0)

# Vertical motor bulkhead (56 x 7 x 53 mm, embedded z=3..56) with R7 top corners
wall_box = rs.AddBox([-28.0, 0.0, 3.0], 56.0, 7.0, 53.0)
rs.FilletEdges(wall_box, [[-28.0, 3.5, 56.0], [28.0, 3.5, 56.0]], 4.0)

bracket = rs.BooleanUnion([base_box, wall_box])[0]

# Weld two 5mm-thick triangular structural gusset ribs bracing the 90-deg L-junction
rs.AddRib(bracket, [-20.5, 7.0, 44.0], [-20.5, 43.0, 6.0], thickness=5.0)
rs.AddRib(bracket, [ 20.5, 7.0, 44.0], [ 20.5, 43.0, 6.0], thickness=5.0)

# NEMA-17 motor mounting interface on the front (-Y) bulkhead face at (X=0, Z=31):
# - 15.0 mm central shaft clearance bore + 25.0 mm pilot boss recess (2.0 mm deep)
rs.AddHole(bracket, "front", at=[0.0, 0.0, 31.0], spec=15.0, depth="through")
rs.AddPocket(bracket, "front", diameter=25.0, depth=2.0, at=[0.0, 0.0, 31.0])

# - Standard NEMA-17 31.0 x 31.0 mm 4x M3 ISO 4762 socket-head counterbore bolt pattern (from inside Y=7)
nema_back_pts = [
    [-15.5, 7.0, 31.0 - 15.5],
    [ 15.5, 7.0, 31.0 - 15.5],
    [ 15.5, 7.0, 31.0 + 15.5],
    [-15.5, 7.0, 31.0 + 15.5],
]
rs.AddCounterboreHole(bracket, [0.0, 7.0, 31.0], at=nema_back_pts, spec="M3", depth="through")

# Dual M4 stadium belt-tensioning adjustment slots on the horizontal base plate
rs.AddSlot(bracket, [0.0, 30.0, 6.0], start=[-12.0, 21.0, 6.0], end=[-12.0, 42.0, 6.0], width="M4", depth="through")
rs.AddSlot(bracket, [0.0, 30.0, 6.0], start=[ 12.0, 21.0, 6.0], end=[ 12.0, 42.0, 6.0], width="M4", depth="through")

# Central homing-switch boss between the adjustment slots with captive M3 hex-nut trap
rs.AddBoss(bracket, [0.0, 31.5, 6.0], diameter=12.0, height=5.0, at=[0.0, 31.5, 6.0])
rs.AddHexNutHole(bracket, [0.0, 31.5, 11.0], at=[0.0, 31.5, 11.0], spec="M3", depth="through")

rs.ObjectName(bracket, "nema17_motor_bracket")
rs.ObjectColor(bracket, "steel")
rs.ObjectMaterial(bracket, metallic=0.78, roughness=0.28)

# -----------------------------------------------------------------------------
# Part 2: Mating 608-Bearing Brass Flange Cartridge (flush on front face Y=0)
# -----------------------------------------------------------------------------
flange_plane = rs.PlaneFromFrame([0.0, 0.0, 31.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0])
flange_prof = rs.AddRoundedRect(flange_plane, 42.0, 42.0, 5.5, centered=True)
cartridge = rs.ExtrudeSolid(flange_prof, [0.0, -4.0, 0.0])
rs.DeleteObject(flange_prof)

# Grow central bearing barrel outward (-Y) by 7.0 mm, bore 608 bearing seat (D=22.0 x 7.0 mm), then drill D10mm shaft thru-hole
rs.AddBoss(cartridge, "front", diameter=27.5, height=7.0, at=[0.0, -4.0, 31.0])
rs.AddPocket(cartridge, "front", diameter=22.0, depth=7.0, at=[0.0, -11.0, 31.0])
rs.AddHole(cartridge, "front", at=[0.0, -11.0, 31.0], spec=10.0, depth="through")

# 4x M3 90-deg flat-head countersink holes aligned coaxially with the NEMA-17 bracket holes
ear_pts = [
    [-15.5, -4.0, 31.0 - 15.5],
    [ 15.5, -4.0, 31.0 - 15.5],
    [ 15.5, -4.0, 31.0 + 15.5],
    [-15.5, -4.0, 31.0 + 15.5],
]
rs.AddCountersinkHole(cartridge, "front", at=ear_pts, spec="M3", depth="through")

rs.ObjectName(cartridge, "bearing_608_cartridge")
rs.ObjectColor(cartridge, "brass")
rs.ObjectMaterial(cartridge, metallic=0.86, roughness=0.22)

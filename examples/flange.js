// Precision mechanical flange: B-Rep booleans + semantic rolling-ball edge fillets
const base = rs.addCylinder([0, 0, 0], 10, 42);
const hub = rs.addCylinder([0, 0, 8], 22, 20);
let body = rs.booleanUnion([base, hub])[0];

// Center bore
const bore = rs.addCylinder([0, 0, -2], 36, 11);
body = rs.booleanDifference(body, bore)[0];

// 6 bolt holes on PCD = 62 mm (radius 31 mm)
const bolts = [];
for (let i = 0; i < 6; i++) {
  const a = (i * Math.PI * 2) / 6;
  bolts.push(rs.addCylinder([31 * Math.cos(a), 31 * Math.sin(a), -2], 14, 4.2));
}
body = rs.booleanDifference(body, bolts)[0];

// Fillet the top hub rim semantically
rs.filletEdges(body, "top_rim", 1.8);
rs.objectName(body, "machined_flange");
rs.objectColor(body, "steel");
rs.objectMaterial(body, 0.78, 0.28);

return { part: body, volume_mm3: rs.surfaceVolume(body)[0] };

//! Surface offsetting and thickening into closed watertight B-Rep solids (`offset_face`,
//! `offset_walls`, `offset_surface_solid`).

use ceros_core::errors::{fail, fail_hint, NurbsResult};
use ceros_core::offset::{offset_surface, offset_surface_walls};

use crate::brep::{face_region, is_closed_solid, orient_outward};
use crate::objects::NurbsSurface;

/// Offset a single [`NurbsSurface`] by signed distance `d` along its unit normal, carrying over
/// any parameter-space trim region and attributes unchanged.
pub fn offset_face(s: &NurbsSurface, d: f64, tol: f64) -> NurbsResult<NurbsSurface> {
    let data = offset_surface(&s.data, d, tol)?;
    let mut out = NurbsSurface::new(format!("{}-offset", s.id), data)?;
    out.attributes = s.attributes.clone();
    if s.is_trimmed() {
        out.trim = Some(face_region(s));
    }
    Ok(out)
}

/// Construct ruled side-wall [`NurbsSurface`]s closing the perimeter gap between `a` and `b`.
pub fn offset_walls(a: &NurbsSurface, b: &NurbsSurface, tol: f64) -> NurbsResult<Vec<NurbsSurface>> {
    let trim_reg = if a.is_trimmed() {
        Some(face_region(a))
    } else {
        None
    };
    let raw_walls = offset_surface_walls(&a.data, &b.data, trim_reg.as_ref(), tol)?;
    let mut out = Vec::with_capacity(raw_walls.len());
    for (i, w) in raw_walls.into_iter().enumerate() {
        let mut srf = NurbsSurface::new(format!("{}-wall-{i}", a.id), w)?;
        srf.attributes = a.attributes.clone();
        out.push(srf);
    }
    Ok(out)
}

/// Offset `s` by `d` along its normal, optionally offsetting to `both_sides` (`-d` and `+d`)
/// and/or thickening with side walls into a closed outward-oriented solid (`create_solid = true`).
///
/// Returns `(primary_faces, optional_second_unjoined_offset_face)`.
pub fn offset_surface_solid(
    s: &NurbsSurface,
    d: f64,
    tol: f64,
    both_sides: bool,
    create_solid: bool,
) -> NurbsResult<(Vec<NurbsSurface>, Option<NurbsSurface>)> {
    if !(d.abs() > tol && d.is_finite()) {
        return fail(
            "BAD_DISTANCE",
            format!("offset_surface_solid: distance {d} is not larger than tolerance {tol}."),
        );
    }
    let plus = offset_face(s, d, tol)?;
    if !create_solid {
        let minus = if both_sides {
            Some(offset_face(s, -d, tol)?)
        } else {
            None
        };
        return Ok((vec![plus], minus));
    }

    let base = if both_sides {
        offset_face(s, -d, tol)?
    } else {
        s.clone()
    };
    let walls = offset_walls(&base, &plus, tol)?;
    let mut faces = Vec::with_capacity(2 + walls.len());
    faces.push(base);
    faces.push(plus);
    faces.extend(walls);

    if !is_closed_solid(&faces, tol) {
        return fail_hint(
            "OFFSET_FAILED",
            "offset_surface_solid: the offset and its side walls do not close into a solid.",
            "The surface may fold over itself at this distance; try a smaller distance.",
        );
    }
    orient_outward(&mut faces);
    Ok((faces, None))
}

use crate::vec::{normalize, Vec3, Vec4};

/// 4×4 row-major transform matrix acting on column vectors (Rhino `Transform` convention).
pub type Xform = [[f64; 4]; 4];

#[inline]
pub fn identity() -> Xform {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

#[inline]
pub fn translation(v: Vec3) -> Xform {
    let mut m = identity();
    m[0][3] = v[0];
    m[1][3] = v[1];
    m[2][3] = v[2];
    m
}

/// Rotation by `angle` radians around `axis` through `center` (Rodrigues).
pub fn rotation(angle: f64, axis: Vec3, center: Vec3) -> Xform {
    let [x, y, z] = normalize(axis);
    let (s, c) = angle.sin_cos();
    let t = 1.0 - c;
    let r = [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ];
    let mut m = identity();
    for i in 0..3 {
        for j in 0..3 {
            m[i][j] = r[i][j];
        }
        m[i][3] = center[i] - (r[i][0] * center[0] + r[i][1] * center[1] + r[i][2] * center[2]);
    }
    m
}

/// Non-uniform scale about `origin`.
pub fn scaling(factors: Vec3, origin: Vec3) -> Xform {
    let mut m = identity();
    for i in 0..3 {
        m[i][i] = factors[i];
        m[i][3] = origin[i] * (1.0 - factors[i]);
    }
    m
}

/// Reflection across the plane through `point` with `normal`.
pub fn mirror(point: Vec3, normal: Vec3) -> Xform {
    let n = normalize(normal);
    let d = n[0] * point[0] + n[1] * point[1] + n[2] * point[2];
    let mut m = identity();
    for i in 0..3 {
        for j in 0..3 {
            m[i][j] = (if i == j { 1.0 } else { 0.0 }) - 2.0 * n[i] * n[j];
        }
        m[i][3] = 2.0 * d * n[i];
    }
    m
}

pub fn multiply(a: &Xform, b: &Xform) -> Xform {
    let mut m = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            let mut s = 0.0;
            for k in 0..4 {
                s += a[i][k] * b[k][j];
            }
            m[i][j] = s;
        }
    }
    m
}

#[inline]
pub fn apply_to_homogeneous(m: &Xform, h: Vec4) -> Vec4 {
    let mut out = [0.0; 4];
    for i in 0..4 {
        out[i] = m[i][0] * h[0] + m[i][1] * h[1] + m[i][2] * h[2] + m[i][3] * h[3];
    }
    out
}

#[inline]
pub fn apply_to_point(m: &Xform, p: Vec3) -> Vec3 {
    let h = apply_to_homogeneous(m, [p[0], p[1], p[2], 1.0]);
    [h[0] / h[3], h[1] / h[3], h[2] / h[3]]
}

/// Signed determinant of the upper-left 3×3 submatrix (negative for reflections).
pub fn det3(m: &Xform) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

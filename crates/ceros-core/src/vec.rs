/// 2D parameter-space point `[u, v]`.
pub type Vec2 = [f64; 2];
/// 3D Cartesian point / vector `[x, y, z]`.
pub type Vec3 = [f64; 3];
/// Homogeneous 3D control point `[w*x, w*y, w*z, w]`.
pub type Vec4 = [f64; 4];

pub const EPS: f64 = 1e-12;

#[inline]
pub fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
pub fn neg(a: Vec3) -> Vec3 {
    [-a[0], -a[1], -a[2]]
}

#[inline]
pub fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub fn length_sq(a: Vec3) -> f64 {
    dot(a, a)
}

#[inline]
pub fn length(a: Vec3) -> f64 {
    length_sq(a).sqrt()
}

#[inline]
pub fn distance(a: Vec3, b: Vec3) -> f64 {
    length(sub(a, b))
}

#[inline]
pub fn distance_sq(a: Vec3, b: Vec3) -> f64 {
    length_sq(sub(a, b))
}

#[inline]
pub fn normalize(a: Vec3) -> Vec3 {
    let l = length(a);
    if l < EPS {
        [0.0, 0.0, 0.0]
    } else {
        [a[0] / l, a[1] / l, a[2] / l]
    }
}

#[inline]
pub fn lerp(a: Vec3, b: Vec3, t: f64) -> Vec3 {
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    ]
}

/// Deterministic unit vector perpendicular to `v`. A `+Z` normal gives `+X`,
/// aligning `plane_from_normal(o, [0, 0, 1])` with world XY.
pub fn perpendicular(v: Vec3) -> Vec3 {
    let [x, y, z] = v;
    let ax = x.abs();
    let ay = y.abs();
    let az = z.abs();
    let (i, j, k, a, b) = if ay > ax {
        if az > ay {
            (2, 1, 0, z, -y)
        } else if az >= ax {
            (1, 2, 0, -y, z)
        } else {
            (1, 0, 2, y, -x)
        }
    } else if az > ax {
        (2, 0, 1, z, -x)
    } else if az > ay {
        (0, 2, 1, x, -z)
    } else {
        (0, 1, 2, x, -y)
    };
    let mut out = [0.0; 3];
    out[i] = b;
    out[j] = a;
    out[k] = 0.0;
    normalize(out)
}

/// Rotate point `p` around the axis through `origin` with direction `axis` by `angle` radians (Rodrigues).
pub fn rotate_around(p: Vec3, origin: Vec3, axis: Vec3, angle: f64) -> Vec3 {
    let k = normalize(axis);
    let v = sub(p, origin);
    let (s, c) = angle.sin_cos();
    let kv = cross(k, v);
    let kd = dot(k, v) * (1.0 - c);
    add(
        origin,
        [
            v[0] * c + kv[0] * s + k[0] * kd,
            v[1] * c + kv[1] * s + k[1] * kd,
            v[2] * c + kv[2] * s + k[2] * kd,
        ],
    )
}

#[inline]
pub fn to_homogeneous(p: Vec3, w: f64) -> Vec4 {
    [p[0] * w, p[1] * w, p[2] * w, w]
}

#[inline]
pub fn from_homogeneous(h: Vec4) -> Vec3 {
    [h[0] / h[3], h[1] / h[3], h[2] / h[3]]
}

#[inline]
pub fn is_finite_vec3(v: Vec3) -> bool {
    v[0].is_finite() && v[1].is_finite() && v[2].is_finite()
}

pub fn bbox3(points: &[Vec3]) -> Option<(Vec3, Vec3)> {
    if points.is_empty() {
        return None;
    }
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in points {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    Some((lo, hi))
}

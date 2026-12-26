//! Per-body texture mapping and the texture map controls (`ProjectedTextureMapControl`,
//! `TextureMapControl3D`).
//!
//! Every body carries a two-layer mapping: a 2D layer whose mode says how image textures are
//! projected, and a 3D wood layer used while a wood appearance is in effect. The mapping also
//! keeps the body's baked transform `B`, the accumulated rigid motion applied to the body's
//! geometry, so textures stay glued to the body.
//!
//! Native 2D modes: 0 B-rep UV, 1 planar, 2 box, 3 spherical, 4 cylindrical, 5 T-spline,
//! 6 wood (3D), 7 mesh UV, 8 automatic. Lengths are in centimetres.

use cw_math::{Matrix4, Point3, Vector3};

use super::error::{ApiError, ApiResult};

/// The native mode of the wood (3D) layer.
pub const WOOD_MODE: u8 = 6;

/// The tolerance of the parallel test of the principal-axis sign choice: the distance
/// between the two unit vectors (one flipped to the same side).
pub const PARALLEL_TOLERANCE: f64 = 0.05;

/// What kind of body a mapping belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BodyKind {
    /// A B-rep body.
    BRep,
    /// A T-spline body.
    TSpline,
    /// A mesh body.
    Mesh,
}

impl BodyKind {
    /// The 2D mode of a fresh body.
    #[must_use]
    pub const fn initial_mode(self) -> u8 {
        match self {
            Self::BRep => 0,
            Self::TSpline => 5,
            Self::Mesh => 7,
        }
    }

    /// The mode that counts as the body's default when the projection type changes (the
    /// axis is reset to zero when switching to it).
    #[must_use]
    pub const fn default_mode(self) -> u8 {
        match self {
            Self::BRep => 0,
            Self::TSpline => 5,
            Self::Mesh => 8,
        }
    }
}

/// `ProjectedTextureMapTypes`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProjectedType {
    /// Automatic (0).
    Automatic = 0,
    /// Planar (1).
    Planar = 1,
    /// Box (2).
    Box = 2,
    /// Spherical (3).
    Spherical = 3,
    /// Cylindrical (4).
    Cylindrical = 4,
}

impl ProjectedType {
    /// The type for an API value.
    #[must_use]
    pub const fn from_api(value: i64) -> Option<Self> {
        Some(match value {
            0 => Self::Automatic,
            1 => Self::Planar,
            2 => Self::Box,
            3 => Self::Spherical,
            4 => Self::Cylindrical,
            _ => return None,
        })
    }

    /// The native mode the type sets.
    #[must_use]
    pub const fn native_mode(self) -> u8 {
        match self {
            Self::Automatic => 8,
            Self::Planar => 1,
            Self::Box => 2,
            Self::Spherical => 3,
            Self::Cylindrical => 4,
        }
    }
}

/// The 2D layer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Layer2d {
    /// Native mode.
    pub mode: u8,
    /// Projection axis; zero for none.
    pub axis: Vector3,
    /// User transform.
    pub user: Matrix4,
    /// Cylindrical: caps on.
    pub capped: bool,
    /// Cylindrical: square caps.
    pub square_caps: bool,
}

/// The wood (3D) layer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WoodLayer {
    /// Origin in body-local coordinates.
    pub origin: Point3,
    /// Whether the origin has been set.
    pub origin_set: bool,
    /// Grain axis.
    pub grain: Vector3,
    /// Board-face axis.
    pub board_face: Vector3,
    /// User transform.
    pub user: Matrix4,
}

/// A body's texture mapping.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TextureMapping {
    /// Body kind.
    pub kind: BodyKind,
    /// The 2D layer.
    pub layer: Layer2d,
    /// The wood layer.
    pub wood: WoodLayer,
    /// The baked transform `B` (for mesh bodies, the mesh body's own transform).
    pub baked: Matrix4,
}

/// The geometry a control needs, supplied by the design.
#[derive(Debug, Clone, PartialEq)]
pub struct BodyGeometry {
    /// The occurrence transform `O`.
    pub occurrence: Matrix4,
    /// The centre of the body's exact geometric box, in body geometry coordinates (cm).
    pub box_center: Point3,
    /// The display-mesh vertices in body-local coordinates (duplicates kept).
    pub mesh_vertices: Vec<Point3>,
    /// Document orientation: 0 Z-up, 1 Y-up.
    pub orientation: i32,
    /// Whether a wood appearance is in effect on the body.
    pub wood_in_effect: bool,
}

/// Which control `textureMapControl` hands out.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlKind {
    /// `ProjectedTextureMapControl`.
    Projected,
    /// `TextureMapControl3D`.
    ThreeD,
}

const ZERO: Vector3 = Vector3::new(0.0, 0.0, 0.0);

impl TextureMapping {
    /// The mapping of a fresh body: the kind's initial 2D mode, zero axis, identity user
    /// transforms, cylindrical caps and square caps on, zero wood axes, identity `B`.
    #[must_use]
    pub fn new(kind: BodyKind) -> Self {
        Self {
            kind,
            layer: Layer2d {
                mode: kind.initial_mode(),
                axis: ZERO,
                user: Matrix4::IDENTITY,
                capped: true,
                square_caps: true,
            },
            wood: WoodLayer {
                origin: Point3::new(0.0, 0.0, 0.0),
                origin_set: false,
                grain: ZERO,
                board_face: ZERO,
                user: Matrix4::IDENTITY,
            },
            baked: Matrix4::IDENTITY,
        }
    }

    /// Set the wood origin of a B-rep body at construction: `B⁻¹ × box centre`.
    pub fn init_origin(&mut self, box_center: Point3) {
        let inv = self.baked.inverse();
        self.wood.origin = inv.transform_point(box_center);
        self.wood.origin_set = true;
    }

    /// Initialise the wood layer the first time a wood appearance is applied (when the origin
    /// is not set or the board-face axis is zero): origin `B⁻¹ × box centre`, board-face axis
    /// Y and grain Z of the principal-axis frame, identity user transform.
    pub fn apply_wood(&mut self, geom: &BodyGeometry) {
        if self.wood.origin_set && self.wood.board_face != ZERO {
            return;
        }
        self.init_origin(geom.box_center);
        let (_, y, z) = principal_frame(&geom.mesh_vertices, geom.orientation);
        self.wood.board_face = y;
        self.wood.grain = z;
        self.wood.user = Matrix4::IDENTITY;
    }

    /// The mode the controls see: wood while a wood appearance is in effect, else the 2D mode.
    #[must_use]
    pub fn active_mode(&self, wood_in_effect: bool) -> u8 {
        if wood_in_effect {
            WOOD_MODE
        } else {
            self.layer.mode
        }
    }
}

/// The control handed out for the body's current appearance.
#[must_use]
pub fn control_kind(geom: &BodyGeometry) -> ControlKind {
    if geom.wood_in_effect {
        ControlKind::ThreeD
    } else {
        ControlKind::Projected
    }
}

/// `projectedTextureMapType` getter: modes 0, 5, 7 and 8 read as Automatic, 1–4 as
/// themselves.
///
/// # Errors
/// [`ApiError::Invalid`] for any other mode (wood).
pub fn projected_type(m: &TextureMapping, wood_in_effect: bool) -> ApiResult<ProjectedType> {
    match m.active_mode(wood_in_effect) {
        0 | 5 | 7 | 8 => Ok(ProjectedType::Automatic),
        1 => Ok(ProjectedType::Planar),
        2 => Ok(ProjectedType::Box),
        3 => Ok(ProjectedType::Spherical),
        4 => Ok(ProjectedType::Cylindrical),
        _ => Err(ApiError::Invalid),
    }
}

/// `projectedTextureMapType` setter. The value is checked first. Setting the native mode
/// the mapping already has is a no-op (returns `Ok(false)`: nothing to record). Otherwise
/// the mode changes (`Ok(true)`); the user transform is kept; the axis is reset to zero
/// when the new mode is Box or the body kind's default mode; a cylindrical result keeps
/// `capped` when the mapping already was cylindrical and turns it on otherwise, and square
/// caps are on.
///
/// # Errors
/// [`ApiError::Invalid`] for a value outside 0..=4.
pub fn set_projected_type(
    m: &mut TextureMapping,
    wood_in_effect: bool,
    value: i64,
) -> ApiResult<bool> {
    let t = ProjectedType::from_api(value).ok_or(ApiError::Invalid)?;
    let new_mode = t.native_mode();
    let current = m.active_mode(wood_in_effect);
    if current == new_mode {
        return Ok(false);
    }
    let was_cylindrical = m.layer.mode == ProjectedType::Cylindrical.native_mode();
    m.layer.mode = new_mode;
    if new_mode == ProjectedType::Box.native_mode() || new_mode == m.kind.default_mode() {
        m.layer.axis = ZERO;
    }
    if new_mode == ProjectedType::Cylindrical.native_mode() {
        if !was_cylindrical {
            m.layer.capped = true;
        }
        m.layer.square_caps = true;
    }
    Ok(true)
}

fn is_cylindrical(m: &TextureMapping, wood_in_effect: bool) -> bool {
    m.active_mode(wood_in_effect) == ProjectedType::Cylindrical.native_mode()
}

/// `isCapped` getter: false without an error for a mapping that is not cylindrical.
#[must_use]
pub fn is_capped(m: &TextureMapping, wood_in_effect: bool) -> bool {
    is_cylindrical(m, wood_in_effect) && m.layer.capped
}

/// `isCapped` setter. Setting the current value is a no-op (`Ok(false)`).
///
/// # Errors
/// [`ApiError::Invalid`] unless the mapping is cylindrical.
pub fn set_is_capped(
    m: &mut TextureMapping,
    wood_in_effect: bool,
    capped: bool,
) -> ApiResult<bool> {
    if !is_cylindrical(m, wood_in_effect) {
        return Err(ApiError::Invalid);
    }
    if m.layer.capped == capped {
        return Ok(false);
    }
    m.layer.capped = capped;
    m.layer.square_caps = true;
    Ok(true)
}

fn rotation_part(m: &Matrix4) -> Matrix4 {
    let mut r = *m;
    r.set_translation(ZERO);
    r
}

fn axis_frame(a: Vector3, board_face: Option<Vector3>) -> Matrix4 {
    let o = Point3::new(0.0, 0.0, 0.0);
    if a == ZERO {
        return Matrix4::IDENTITY;
    }
    if let Some(f) = board_face.filter(|f| *f != ZERO) {
        return Matrix4::from_coordinate_system(o, f.cross(a), f, a);
    }
    if a == Vector3::new(1.0, 0.0, 0.0) {
        return Matrix4::from_coordinate_system(
            o,
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            a,
        );
    }
    if a == Vector3::new(-1.0, 0.0, 0.0) {
        return Matrix4::from_coordinate_system(
            o,
            Vector3::new(0.0, -1.0, 0.0),
            Vector3::new(0.0, 0.0, -1.0),
            -a,
        );
    }
    let u = a.cross(Vector3::new(1.0, 0.0, 0.0)).normalized();
    let v = u.cross(a).normalized();
    Matrix4::from_coordinate_system(o, v, u, a)
}

struct Frame {
    occ_baked: Matrix4,
    r: Matrix4,
    user: Matrix4,
    a: Matrix4,
    c: Point3,
}

fn frame(m: &TextureMapping, geom: &BodyGeometry) -> Frame {
    let occ_baked = geom.occurrence * m.baked;
    let r = rotation_part(&occ_baked);
    if geom.wood_in_effect {
        let c = match m.kind {
            BodyKind::Mesh => Point3::new(
                m.wood.origin.x / 10.0,
                m.wood.origin.y / 10.0,
                m.wood.origin.z / 10.0,
            ),
            _ => m.baked.transform_point(m.wood.origin),
        };
        Frame {
            occ_baked,
            r,
            user: m.wood.user,
            a: axis_frame(m.wood.grain, Some(m.wood.board_face)),
            c,
        }
    } else {
        Frame {
            occ_baked,
            r,
            user: m.layer.user,
            a: axis_frame(m.layer.axis, None),
            c: geom.box_center,
        }
    }
}

fn compose(f: &Frame, geom: &BodyGeometry) -> Matrix4 {
    let r_inv = f.r.inverse();
    let mut out = (f.r * f.user * r_inv) * (f.occ_baked * f.a);
    let oc = geom.occurrence.transform_point(f.c);
    let rt = f.r.transform_vector(f.user.translation());
    out.set_translation(Vector3::new(oc.x + rt.x, oc.y + rt.y, oc.z + rt.z));
    out
}

/// `transform` getter: `(R·T·R⁻¹)·(O·B·A)` with its translation replaced by `O·c + R·t(T)`,
/// where `R` is the rotation part of `O·B`, `T` the user transform, `A` the frame of the
/// mapping axis and `c` the box centre (wood: the wood origin through `B`, or ÷ 10 for mesh
/// bodies).
#[must_use]
pub fn transform(m: &TextureMapping, geom: &BodyGeometry) -> Matrix4 {
    compose(&frame(m, geom), geom)
}

/// `transform` setter: with `F` the current transform and `C` = `O·B` with its translation
/// set to `O·c`, the new user transform is `C⁻¹·M·F⁻¹·C·T`.
///
/// # Errors
/// [`ApiError::Invalid`] for a null matrix.
pub fn set_transform(
    m: &mut TextureMapping,
    geom: &BodyGeometry,
    matrix: Option<&Matrix4>,
) -> ApiResult<()> {
    let matrix = matrix.ok_or(ApiError::Invalid)?;
    let f = frame(m, geom);
    let current = compose(&f, geom);
    let mut c = f.occ_baked;
    let oc = geom.occurrence.transform_point(f.c);
    c.set_translation(Vector3::new(oc.x, oc.y, oc.z));
    let c_inv = c.inverse();
    let f_inv = current.inverse();
    let new_user = c_inv * *matrix * f_inv * c * f.user;
    if geom.wood_in_effect {
        m.wood.user = new_user;
    } else {
        m.layer.user = new_user;
    }
    Ok(())
}

/// `reset()`: the user transform becomes identity; mode, axis, caps, wood origin and axes are
/// kept.
pub fn reset(m: &mut TextureMapping, wood_in_effect: bool) {
    if wood_in_effect {
        m.wood.user = Matrix4::IDENTITY;
    } else {
        m.layer.user = Matrix4::IDENTITY;
    }
}

/// `TextureMapControl3D.bestFit()`: the user transform becomes identity and the grain axis
/// becomes the largest principal axis of the display mesh. The origin and board-face axis
/// are kept.
///
/// # Errors
/// [`ApiError::Invalid`] when the mapping is not in the wood mode.
pub fn best_fit(m: &mut TextureMapping, geom: &BodyGeometry) -> ApiResult<()> {
    m.wood.user = Matrix4::IDENTITY;
    if m.active_mode(geom.wood_in_effect) != WOOD_MODE {
        return Err(ApiError::Invalid);
    }
    let (_, _, z) = principal_frame(&geom.mesh_vertices, geom.orientation);
    m.wood.grain = z;
    Ok(())
}

fn up_axis(orientation: i32) -> Vector3 {
    match orientation {
        0 => Vector3::new(0.0, 0.0, 1.0),
        1 => Vector3::new(0.0, 1.0, 0.0),
        _ => ZERO,
    }
}

/// The parallel test of the sign choice: both vectors normalised, the second negated when
/// their dot product is negative, parallel when the two unit vectors are at most
/// [`PARALLEL_TOLERANCE`] apart. A zero vector is never parallel.
#[must_use]
pub fn parallel(a: Vector3, b: Vector3) -> bool {
    let (Some(u), Some(mut v)) = (a.try_normalized(), b.try_normalized()) else {
        return false;
    };
    if u.dot(v) < 0.0 {
        v = -v;
    }
    (u - v).length() <= PARALLEL_TOLERANCE
}

/// The principal-axis frame (X, Y, Z) of a vertex set: Z the axis of largest spread, X of
/// smallest, signs chosen against the document's up axis. Fewer than three vertices give
/// the identity frame.
#[must_use]
pub fn principal_frame(vertices: &[Point3], orientation: i32) -> (Vector3, Vector3, Vector3) {
    let identity = (
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
    );
    if vertices.len() < 3 {
        return identity;
    }
    #[allow(clippy::cast_precision_loss)]
    let n = vertices.len() as f64;
    let mut mean = [0.0f64; 3];
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in vertices {
        for (i, v) in [p.x, p.y, p.z].into_iter().enumerate() {
            mean[i] += v;
            lo[i] = lo[i].min(v);
            hi[i] = hi[i].max(v);
        }
    }
    for m in &mut mean {
        *m /= n;
    }
    let largest = (0..3)
        .map(|i| hi[i] - lo[i])
        .fold(f64::NEG_INFINITY, f64::max);
    let eps = 1e-5 * largest;
    let (ny, nz) = if orientation == 0 {
        (2.0 * eps, eps)
    } else {
        (eps, 2.0 * eps)
    };
    let nudge = |v: f64, mean: f64, d: f64| {
        let mut v = v;
        if v > mean {
            v += d;
        }
        if v < mean {
            v -= d;
        }
        v
    };
    let mut sums = [[0.0f64; 3]; 3];
    for p in vertices {
        let q = [p.x, nudge(p.y, mean[1], ny), nudge(p.z, mean[2], nz)];
        for (i, row) in sums.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell += q[i] * q[j];
            }
        }
    }
    let mut cov = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            cov[i][j] = sums[i][j] / n - mean[i] * mean[j];
        }
    }
    let (values, vectors) = symmetric_eigen(cov);
    let col = |k: usize| Vector3::new(vectors[0][k], vectors[1][k], vectors[2][k]);
    let a = values.map(f64::abs);
    let (big, small) = if a[2] <= a[0] { (0, 2) } else { (2, 0) };
    let (largest_i, cand) = if a[1] <= a[big] { (big, 1) } else { (1, big) };
    let (smallest_i, middle_i) = if a[small] <= a[cand] {
        (small, cand)
    } else {
        (cand, small)
    };
    let (mut x, mut y, mut z) = (col(smallest_i), col(middle_i), col(largest_i));
    let up = up_axis(orientation);
    let d = if parallel(z, up) {
        z.dot(up)
    } else if parallel(z, Vector3::new(1.0, 0.0, 0.0)) {
        z.x
    } else if orientation == 0 {
        z.y
    } else {
        z.z
    };
    if d < 0.0 {
        x = -x;
        y = -y;
        z = -z;
    }
    (x, y, z)
}

/// Eigenvalues and eigenvectors (columns) of a symmetric 3×3 matrix: Householder reduction
/// to tridiagonal form, then the implicit QL iteration. Eigenvector `i` is column `i`; the
/// values are not sorted.
#[must_use]
pub fn symmetric_eigen(m: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut a = m;
    let mut d = [0.0f64; 3];
    let mut e = [0.0f64; 3];
    tred2(&mut a, &mut d, &mut e);
    tqli(&mut d, &mut e, &mut a);
    (d, a)
}

#[allow(clippy::many_single_char_names, clippy::needless_range_loop)]
fn tred2(a: &mut [[f64; 3]; 3], d: &mut [f64; 3], e: &mut [f64; 3]) {
    const N: usize = 3;
    for i in (1..N).rev() {
        let l = i - 1;
        let mut h = 0.0;
        if l > 0 {
            let scale: f64 = (0..=l).map(|k| a[i][k].abs()).sum();
            if scale == 0.0 {
                e[i] = a[i][l];
            } else {
                for k in 0..=l {
                    a[i][k] /= scale;
                    h += a[i][k] * a[i][k];
                }
                let f = a[i][l];
                let g = if f >= 0.0 { -h.sqrt() } else { h.sqrt() };
                e[i] = scale * g;
                h -= f * g;
                a[i][l] = f - g;
                let mut f = 0.0;
                for j in 0..=l {
                    a[j][i] = a[i][j] / h;
                    let mut g = 0.0;
                    for k in 0..=j {
                        g += a[j][k] * a[i][k];
                    }
                    for k in (j + 1)..=l {
                        g += a[k][j] * a[i][k];
                    }
                    e[j] = g / h;
                    f += e[j] * a[i][j];
                }
                let hh = f / (h + h);
                for j in 0..=l {
                    let f = a[i][j];
                    let g = e[j] - hh * f;
                    e[j] = g;
                    for k in 0..=j {
                        a[j][k] -= f * e[k] + g * a[i][k];
                    }
                }
            }
        } else {
            e[i] = a[i][l];
        }
        d[i] = h;
    }
    d[0] = 0.0;
    e[0] = 0.0;
    for i in 0..N {
        if d[i] != 0.0 {
            for j in 0..i {
                let mut g = 0.0;
                for k in 0..i {
                    g += a[i][k] * a[k][j];
                }
                for k in 0..i {
                    a[k][j] -= g * a[k][i];
                }
            }
        }
        d[i] = a[i][i];
        a[i][i] = 1.0;
        for j in 0..i {
            a[j][i] = 0.0;
            a[i][j] = 0.0;
        }
    }
}

#[allow(clippy::many_single_char_names)]
fn tqli(d: &mut [f64; 3], e: &mut [f64; 3], z: &mut [[f64; 3]; 3]) {
    const N: usize = 3;
    for i in 1..N {
        e[i - 1] = e[i];
    }
    e[N - 1] = 0.0;
    for l in 0..N {
        let mut iter = 0;
        loop {
            let mut m = l;
            while m < N - 1 {
                let dd = d[m].abs() + d[m + 1].abs();
                if e[m].abs() <= f64::EPSILON * dd {
                    break;
                }
                m += 1;
            }
            if m == l {
                break;
            }
            iter += 1;
            if iter > 60 {
                break;
            }
            let mut g = (d[l + 1] - d[l]) / (2.0 * e[l]);
            let mut r = g.hypot(1.0);
            g = d[m] - d[l] + e[l] / (g + if g >= 0.0 { r.abs() } else { -r.abs() });
            let (mut s, mut c, mut p) = (1.0, 1.0, 0.0);
            let mut i = m;
            let mut early = false;
            while i > l {
                i -= 1;
                let f = s * e[i];
                let b = c * e[i];
                r = f.hypot(g);
                e[i + 1] = r;
                if r == 0.0 {
                    d[i + 1] -= p;
                    e[m] = 0.0;
                    early = true;
                    break;
                }
                s = f / r;
                c = g / r;
                g = d[i + 1] - p;
                r = (d[i] - g) * s + 2.0 * c * b;
                p = s * r;
                d[i + 1] = g + p;
                g = c * r - b;
                for row in z.iter_mut() {
                    let f = row[i + 1];
                    row[i + 1] = s * row[i] + c * f;
                    row[i] = c * row[i] - s * f;
                }
            }
            if early {
                continue;
            }
            d[l] -= p;
            e[l] = g;
            e[m] = 0.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn geom(center: Point3) -> BodyGeometry {
        BodyGeometry {
            occurrence: Matrix4::IDENTITY,
            box_center: center,
            mesh_vertices: Vec::new(),
            orientation: 0,
            wood_in_effect: false,
        }
    }

    fn close(a: &Matrix4, b: &Matrix4) -> bool {
        a.m.iter()
            .flatten()
            .zip(b.m.iter().flatten())
            .all(|(x, y)| (x - y).abs() < 1e-9)
    }

    #[test]
    fn projected_type_rules() {
        let mut m = TextureMapping::new(BodyKind::BRep);
        assert_eq!(projected_type(&m, false), Ok(ProjectedType::Automatic));
        // Automatic on a fresh body changes 0 -> 8 and still reads Automatic.
        assert_eq!(set_projected_type(&mut m, false, 0), Ok(true));
        assert_eq!(m.layer.mode, 8);
        assert_eq!(set_projected_type(&mut m, false, 0), Ok(false));
        assert_eq!(set_projected_type(&mut m, false, 5), Err(ApiError::Invalid));
        assert_eq!(
            set_projected_type(&mut m, false, -1),
            Err(ApiError::Invalid)
        );
        m.layer.axis = Vector3::new(0.0, 1.0, 0.0);
        assert_eq!(set_projected_type(&mut m, false, 1), Ok(true));
        assert_eq!(m.layer.axis, Vector3::new(0.0, 1.0, 0.0));
        assert_eq!(set_projected_type(&mut m, false, 2), Ok(true));
        assert_eq!(m.layer.axis, ZERO);
        assert_eq!(projected_type(&m, false), Ok(ProjectedType::Box));
        // A projected control kept while wood is in effect fails.
        assert_eq!(projected_type(&m, true), Err(ApiError::Invalid));
    }

    #[test]
    fn capping_rules() {
        let mut m = TextureMapping::new(BodyKind::BRep);
        assert!(!is_capped(&m, false));
        assert_eq!(set_is_capped(&mut m, false, false), Err(ApiError::Invalid));
        m.layer.capped = false;
        set_projected_type(&mut m, false, 4).unwrap();
        assert!(is_capped(&m, false));
        assert_eq!(set_is_capped(&mut m, false, true), Ok(false));
        assert_eq!(set_is_capped(&mut m, false, false), Ok(true));
        assert!(!is_capped(&m, false));
        assert!(m.layer.square_caps);
    }

    #[test]
    fn default_transform_is_the_box_centre() {
        let m = TextureMapping::new(BodyKind::BRep);
        let g = geom(Point3::new(1.0, 2.0, 3.0));
        let t = transform(&m, &g);
        assert_eq!(t.translation(), Vector3::new(1.0, 2.0, 3.0));
        let mut g2 = g.clone();
        g2.occurrence = Matrix4::from_translation(Vector3::new(10.0, 0.0, 0.0));
        assert_eq!(
            transform(&m, &g2).translation(),
            Vector3::new(11.0, 2.0, 3.0)
        );
    }

    #[test]
    fn transform_round_trips_and_reset() {
        let mut m = TextureMapping::new(BodyKind::BRep);
        let mut g = geom(Point3::new(1.0, 2.0, 3.0));
        g.occurrence = Matrix4::from_translation(Vector3::new(5.0, 0.0, 0.0));
        let angle = std::f64::consts::PI / 6.0;
        let mut target = Matrix4::rotation_about_unit_axis(angle, Vector3::new(0.0, 0.0, 1.0));
        target.set_translation(Vector3::new(1.0, 1.0, 1.0));
        assert_eq!(set_transform(&mut m, &g, None), Err(ApiError::Invalid));
        set_projected_type(&mut m, false, 2).unwrap();
        set_transform(&mut m, &g, Some(&target)).unwrap();
        assert!(close(&transform(&m, &g), &target));
        reset(&mut m, false);
        assert_eq!(m.layer.mode, 2);
        assert_eq!(transform(&m, &g).translation(), Vector3::new(6.0, 2.0, 3.0));
    }

    #[test]
    fn axis_frames() {
        assert_eq!(axis_frame(ZERO, None), Matrix4::IDENTITY);
        let f = axis_frame(Vector3::new(1.0, 0.0, 0.0), None);
        assert_eq!(f.get_as_coordinate_system().1, Vector3::new(0.0, 1.0, 0.0));
        let f = axis_frame(Vector3::new(0.0, 0.0, 1.0), None);
        let (_, x, y, z) = f.get_as_coordinate_system();
        assert_eq!(z, Vector3::new(0.0, 0.0, 1.0));
        assert!((x.dot(y)).abs() < 1e-12 && (y.dot(z)).abs() < 1e-12);
    }

    #[test]
    fn eigen_of_a_diagonal_and_a_rotated_matrix() {
        let (v, _) = symmetric_eigen([[3.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 2.0]]);
        let mut sorted = v;
        sorted.sort_by(f64::total_cmp);
        assert_eq!(sorted, [1.0, 2.0, 3.0]);
        let m = [[2.0, 1.0, 0.0], [1.0, 2.0, 0.0], [0.0, 0.0, 5.0]];
        let (vals, vecs) = symmetric_eigen(m);
        for k in 0..3 {
            let col = [vecs[0][k], vecs[1][k], vecs[2][k]];
            for i in 0..3 {
                let mv: f64 = (0..3).map(|j| m[i][j] * col[j]).sum();
                assert!((mv - vals[k] * col[i]).abs() < 1e-9);
            }
        }
    }

    #[test]
    fn best_fit_follows_the_long_axis() {
        let mut verts = Vec::new();
        for x in [0.0, 10.0] {
            for y in [0.0, 2.0] {
                for z in [0.0, 1.0] {
                    verts.push(Point3::new(x, y, z));
                }
            }
        }
        let (_, _, z) = principal_frame(&verts, 0);
        assert!((z.x.abs() - 1.0).abs() < 1e-9);
        assert!(z.x > 0.0);
        let mut m = TextureMapping::new(BodyKind::BRep);
        let mut g = geom(Point3::new(5.0, 1.0, 0.5));
        g.mesh_vertices = verts;
        assert_eq!(best_fit(&mut m, &g), Err(ApiError::Invalid));
        g.wood_in_effect = true;
        m.apply_wood(&g);
        assert_eq!(m.wood.origin, Point3::new(5.0, 1.0, 0.5));
        best_fit(&mut m, &g).unwrap();
        assert!((m.wood.grain.x.abs() - 1.0).abs() < 1e-9);
        // Fewer than three vertices give the identity frame.
        assert_eq!(principal_frame(&[], 0).2, Vector3::new(0.0, 0.0, 1.0));
    }

    #[test]
    fn parallel_test() {
        assert!(parallel(
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(0.0, 0.0, -1.0)
        ));
        assert!(!parallel(ZERO, Vector3::new(0.0, 0.0, 1.0)));
        assert!(!parallel(
            Vector3::new(0.0, 0.1, 1.0),
            Vector3::new(0.0, 0.0, 1.0)
        ));
    }
}

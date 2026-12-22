//! `AreaProperties` (design-structure.md §14.2).
//!
//! `Design.areaProperties(inputs, accuracy)` keeps its inputs; every getter collects and
//! checks them again and measures them, the way the reference does. The inputs are planar
//! faces and sketch profiles, all coplanar. When every input is a profile of one sketch,
//! everything is measured in that sketch's coordinates (z = 0); otherwise in world space
//! (a face seen through an occurrence moved by the occurrence's placement).
//!
//! The moments are pure surface second moments (cm⁴, no density) in the inertia
//! convention: the diagonal holds `∫(y² + z²) dA` and so on, the products are negated.
//! The getters write the products in the order the reference's kernel hands them over:
//! `ixy = −∫xy`, then `iyz = −∫xz`, then `ixz = −∫yz`.
//!
//! The principal moments are the eigenvalues of the centroidal tensor from a cyclic
//! Jacobi solve, in their natural (unsorted) order.

use crate::construction::{ConstructionEntity, CurveGeometry, PlaneFrame, SurfaceGeometry};
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::properties::inertia::Matrix3;
use crate::properties::physical::CalculationAccuracy;
use crate::properties::region::{JOIN_TOLERANCE, RegionMoments, region_moments};
use crate::properties::solid::{cross, dot, norm, sub};

/// The most sweeps of the cyclic Jacobi solve.
const MAX_SWEEPS: usize = 50;
/// The tolerance of the principal-axes solve (the orthogonality check of the axes).
const AXES_TOLERANCE: f64 = 0.01;
/// An eigenvalue at or below this fails the principal solve.
const NEGATIVE_LIMIT: f64 = -1e-5;
/// The value a slightly negative or zero eigenvalue is replaced with.
const SMALL_EIGENVALUE: f64 = 7.7777e-6;

/// The result of `Design.areaProperties`.
#[derive(Clone, Debug, PartialEq)]
pub struct AreaProperties {
    inputs: Vec<ConstructionEntity>,
    accuracy: i32,
}

/// The measured sums of the inputs, in the reporting frame.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Measure {
    area: f64,
    perimeter: f64,
    /// `∫p dA`.
    first: [f64; 3],
    /// `∫p_i p_j dA`.
    second: Matrix3,
}

fn internal(message: &str) -> DesignError {
    DesignError::internal(message.to_owned())
}

/// The plane of an input and its boundary curves, in the space the input lives in
/// (world, or the native component's space).
fn input_region(
    d: &Design,
    e: &ConstructionEntity,
) -> DesignResult<(PlaneFrame, Vec<CurveGeometry>)> {
    match e {
        ConstructionEntity::Face(f) => {
            let SurfaceGeometry::Plane(plane) = &f.surface else {
                return Err(internal("the face is not planar"));
            };
            let place = if f.context.is_empty() {
                None
            } else {
                Some(
                    d.state()
                        .path_transform(&f.context)
                        .ok_or_else(|| internal("the occurrence path is not valid"))?,
                )
            };
            let curves: Vec<CurveGeometry> = f
                .boundary
                .iter()
                .map(|c| {
                    place
                        .as_ref()
                        .map_or_else(|| c.clone(), |t| c.transformed(t))
                })
                .collect();
            let plane = place.as_ref().map_or(*plane, |t| plane.transformed(t));
            Ok((plane, curves))
        }
        ConstructionEntity::Profile(p) => {
            if p.curves.is_empty() {
                return Err(internal("the profile has no face"));
            }
            Ok((p.plane, p.curves.iter().map(|c| c.curve.clone()).collect()))
        }
        _ => Err(internal("an input is neither a planar face nor a profile")),
    }
}

/// Whether two planes are the same plane (normals either way).
fn coplanar(a: &PlaneFrame, b: &PlaneFrame) -> bool {
    let (na, nb) = (a.normal(), b.normal());
    norm(cross(na, nb)) <= JOIN_TOLERANCE
        && dot(sub(b.origin, a.origin), na).abs() <= JOIN_TOLERANCE
}

/// The sums of one region measured in `frame` (the frame's U, V and normal as x, y, z).
fn in_frame(m: &RegionMoments, plane: &PlaneFrame, frame: &PlaneFrame) -> ([f64; 3], Matrix3) {
    let (first, second) = m.world(plane);
    // Express world integrals in the frame's axes about its origin.
    let axes = [frame.u_direction, frame.v_direction, frame.normal()];
    let o = frame.origin;
    let area = m.area;
    // ∫(p − o) = first − o·A.
    let shifted: [f64; 3] = std::array::from_fn(|i| first[i] - o[i] * area);
    // ∫(p − o)_i (p − o)_j = S_ij − o_i F_j − o_j F_i + o_i o_j A.
    let s: Matrix3 = std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            second[i][j] - o[i] * first[j] - o[j] * first[i] + o[i] * o[j] * area
        })
    });
    let f: [f64; 3] = std::array::from_fn(|a| dot(axes[a], shifted));
    let q: Matrix3 = std::array::from_fn(|a| {
        std::array::from_fn(|b| {
            let mut v = 0.0;
            for i in 0..3 {
                for j in 0..3 {
                    v += axes[a][i] * s[i][j] * axes[b][j];
                }
            }
            v
        })
    });
    (f, q)
}

/// The world frame.
const WORLD: PlaneFrame = PlaneFrame::XY;

impl AreaProperties {
    /// `accuracy`: the value given at creation, as given.
    #[must_use]
    pub const fn accuracy(&self) -> i32 {
        self.accuracy
    }

    /// Collects, checks and measures the inputs.
    fn measure(&self, d: &Design) -> DesignResult<Measure> {
        if self.inputs.is_empty() {
            return Err(internal("there is nothing to measure"));
        }
        let tolerance = CalculationAccuracy::from_api(self.accuracy).relative_tolerance();
        let mut regions = Vec::new();
        let mut previous: Option<PlaneFrame> = None;
        for e in &self.inputs {
            let (plane, curves) = input_region(d, e)?;
            if let Some(p) = &previous
                && !coplanar(p, &plane)
            {
                return Err(internal("the inputs are not coplanar"));
            }
            previous = Some(plane);
            let m = region_moments(&plane, &curves, tolerance)
                .ok_or_else(|| internal("the region cannot be measured"))?;
            regions.push((plane, m));
        }
        // All profiles of one sketch: that sketch's coordinates; otherwise world space.
        let sketch = |e: &ConstructionEntity| match e {
            ConstructionEntity::Profile(p) => Some(p.sketch),
            _ => None,
        };
        let first = sketch(&self.inputs[0]);
        let frame = match (first, &self.inputs[0]) {
            (Some(s), ConstructionEntity::Profile(p))
                if self.inputs.iter().all(|e| sketch(e) == Some(s)) =>
            {
                p.plane
            }
            _ => WORLD,
        };
        let mut out = Measure::default();
        for (plane, m) in &regions {
            let (f, q) = in_frame(m, plane, &frame);
            out.area += m.area;
            out.perimeter += m.perimeter;
            for i in 0..3 {
                out.first[i] += f[i];
                for j in 0..3 {
                    out.second[i][j] += q[i][j];
                }
            }
        }
        Ok(out)
    }

    /// `area` (cm²).
    ///
    /// # Errors
    /// Code 2 when the inputs cannot be measured.
    pub fn area(&self, d: &Design) -> DesignResult<f64> {
        api(|| Ok(self.measure(d)?.area))
    }

    /// `perimeter` (cm): every boundary curve of every input, inner loops included.
    ///
    /// # Errors
    /// As [`AreaProperties::area`].
    pub fn perimeter(&self, d: &Design) -> DesignResult<f64> {
        api(|| Ok(self.measure(d)?.perimeter))
    }

    /// `centroid`, in the reporting frame.
    ///
    /// # Errors
    /// As [`AreaProperties::area`].
    pub fn centroid(&self, d: &Design) -> DesignResult<[f64; 3]> {
        api(|| {
            let m = self.measure(d)?;
            Ok(centroid_of(&m))
        })
    }

    /// `getMomentsOfInertia`: `(ixx, iyy, izz, ixy, iyz, ixz)` about the frame's origin.
    /// Every output is zero when the call fails.
    #[must_use]
    pub fn moments_of_inertia(&self, d: &Design) -> (bool, [f64; 6]) {
        self.measure(d)
            .map_or((false, [0.0; 6]), |m| (true, outputs(&tensor(&m))))
    }

    /// `getCentroidMomentsOfInertia`: the same about the centroid.
    #[must_use]
    pub fn centroid_moments_of_inertia(&self, d: &Design) -> (bool, [f64; 6]) {
        self.measure(d)
            .map_or((false, [0.0; 6]), |m| (true, outputs(&centroidal(&m))))
    }

    /// The principal solve of the centroidal tensor: the moments and the axes (columns).
    fn principal(&self, d: &Design) -> Option<(f64, [f64; 3], Matrix3)> {
        let m = self.measure(d).ok()?;
        let (values, axes) = cyclic_jacobi(&centroidal(&m))?;
        let mut moments = [0.0; 3];
        for (k, v) in values.into_iter().enumerate() {
            if v <= NEGATIVE_LIMIT {
                return None;
            }
            moments[k] = if v <= 0.0 { SMALL_EIGENVALUE } else { v };
        }
        Some((m.area, moments, axes))
    }

    /// `getPrincipalMomentsOfInertia`: the eigenvalues in their natural order.
    #[must_use]
    pub fn principal_moments_of_inertia(&self, d: &Design) -> (bool, [f64; 3]) {
        self.principal(d)
            .map_or((false, [0.0; 3]), |(_, m, _)| (true, m))
    }

    /// `getRadiusOfGyration`: `√(i_k / area)` over the principal moments (zero for a
    /// zero area).
    #[must_use]
    pub fn radius_of_gyration(&self, d: &Design) -> (bool, [f64; 3]) {
        self.principal(d).map_or((false, [0.0; 3]), |(a, m, _)| {
            if a == 0.0 {
                return (true, [0.0; 3]);
            }
            (true, m.map(|i| (i / a).sqrt()))
        })
    }

    /// `getPrincipalAxes(xAxis, yAxis)`: the two principal axes left once the one with
    /// the largest moment (the normal, for a planar area) is dropped, in index order.
    #[must_use]
    pub fn principal_axes(&self, d: &Design) -> Option<([f64; 3], [f64; 3])> {
        let (_, m, a) = self.principal(d)?;
        let drop = if m[0] > m[1] && m[0] >= m[2] {
            0
        } else if m[2] >= m[1] {
            2
        } else {
            1
        };
        let column = |k: usize| {
            let v = [a[0][k], a[1][k], a[2][k]];
            if norm(v) == 0.0 { [1.0, 0.0, 0.0] } else { v }
        };
        let kept: Vec<usize> = (0..3).filter(|k| *k != drop).collect();
        Some((column(kept[0]), column(kept[1])))
    }

    /// `rotationToPrincipal`: the first strictly positive angle of the X-then-Y-then-Z
    /// decomposition of the principal axes, or 0.
    ///
    /// # Errors
    /// Code 2 when the inputs cannot be measured or the principal solve fails.
    pub fn rotation_to_principal(&self, d: &Design) -> DesignResult<f64> {
        api(|| {
            let (_, _, a) = self
                .principal(d)
                .ok_or_else(|| internal("the principal axes cannot be computed"))?;
            Ok(rotation_angles(&a)
                .into_iter()
                .find(|v| *v > 0.0)
                .unwrap_or(0.0))
        })
    }
}

fn centroid_of(m: &Measure) -> [f64; 3] {
    if m.area == 0.0 {
        return [0.0; 3];
    }
    m.first.map(|v| v / m.area)
}

/// The inertia tensor (negated products) of the sums.
fn tensor(m: &Measure) -> Matrix3 {
    let s = &m.second;
    [
        [s[1][1] + s[2][2], -s[0][1], -s[0][2]],
        [-s[0][1], s[0][0] + s[2][2], -s[1][2]],
        [-s[0][2], -s[1][2], s[0][0] + s[1][1]],
    ]
}

/// The tensor moved to the centroid: `M − A·T(c)`.
fn centroidal(m: &Measure) -> Matrix3 {
    let c = centroid_of(m);
    let a = m.area;
    let t = tensor(m);
    let point = [
        [c[1] * c[1] + c[2] * c[2], -c[0] * c[1], -c[0] * c[2]],
        [-c[0] * c[1], c[0] * c[0] + c[2] * c[2], -c[1] * c[2]],
        [-c[0] * c[2], -c[1] * c[2], c[0] * c[0] + c[1] * c[1]],
    ];
    std::array::from_fn(|i| std::array::from_fn(|j| t[i][j] - a * point[i][j]))
}

/// The six outputs in the reference's order: the diagonal, then the products xy, xz, yz
/// written to `ixy`, `iyz`, `ixz`.
fn outputs(t: &Matrix3) -> [f64; 6] {
    [t[0][0], t[1][1], t[2][2], t[0][1], t[0][2], t[1][2]]
}

/// The cyclic Jacobi solve of a symmetric matrix: eigenvalues in diagonal order and the
/// eigenvectors as columns. `None` when it does not settle within the sweep limit or the
/// axes come out not orthogonal.
fn cyclic_jacobi(input: &Matrix3) -> Option<([f64; 3], Matrix3)> {
    let mut a = *input;
    let mut v = crate::properties::inertia::IDENTITY3;
    let mut settled = false;
    for _ in 0..MAX_SWEEPS {
        if a[0][1] == 0.0 && a[0][2] == 0.0 && a[1][2] == 0.0 {
            settled = true;
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q] == 0.0 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            let tau = s / (1.0 + c);
            let apq = a[p][q];
            a[p][p] -= t * apq;
            a[q][q] += t * apq;
            a[p][q] = 0.0;
            a[q][p] = 0.0;
            for r in 0..3 {
                if r != p && r != q {
                    let (arp, arq) = (a[r][p], a[r][q]);
                    a[r][p] = arp - s * (arq + tau * arp);
                    a[p][r] = a[r][p];
                    a[r][q] = arq + s * (arp - tau * arq);
                    a[q][r] = a[r][q];
                }
            }
            for row in &mut v {
                let (vp, vq) = (row[p], row[q]);
                row[p] = vp - s * (vq + tau * vp);
                row[q] = vq + s * (vp - tau * vq);
            }
        }
    }
    if !settled && (a[0][1] != 0.0 || a[0][2] != 0.0 || a[1][2] != 0.0) {
        return None;
    }
    let col = |k: usize| [v[0][k], v[1][k], v[2][k]];
    if dot(col(0), col(1)).abs() > AXES_TOLERANCE || dot(col(0), col(2)).abs() > AXES_TOLERANCE {
        return None;
    }
    Some(([a[0][0], a[1][1], a[2][2]], v))
}

/// `acos` with its argument clamped to [−1, 1].
fn acos_clamped(x: f64) -> f64 {
    x.clamp(-1.0, 1.0).acos()
}

/// The sign rule of the decomposition: + for a value at or above zero.
fn sign(x: f64) -> f64 {
    if x >= 0.0 { 1.0 } else { -1.0 }
}

/// The X, then Y, then Z rotation angles that take the principal axes (columns of `a`)
/// to the frame's axes.
fn rotation_angles(axes: &Matrix3) -> [f64; 3] {
    let mut a = *axes;
    let r = a[2][2].hypot(a[1][2]);
    let rx = if r < 1e-12 {
        0.0
    } else {
        sign(a[1][2]) * acos_clamped(a[2][2] / r)
    };
    let (s, c) = rx.sin_cos();
    for col in 0..3 {
        let (y, z) = (a[1][col], a[2][col]);
        a[1][col] = c * y - s * z;
        a[2][col] = s * y + c * z;
    }
    let ry = sign(-a[0][2]) * acos_clamped(a[2][2]);
    let (s, c) = ry.sin_cos();
    for col in 0..3 {
        let (x, z) = (a[0][col], a[2][col]);
        a[0][col] = c * x + s * z;
        a[2][col] = -s * x + c * z;
    }
    let rz = sign(-a[1][0]) * acos_clamped(a[0][0]);
    [rx, ry, rz]
}

impl Design {
    /// `Design.areaProperties(inputs, accuracy)`: keeps the inputs; each getter checks and
    /// measures them.
    ///
    /// # Errors
    /// Code 3 for a null input collection.
    pub fn area_properties(
        &self,
        inputs: Option<&[ConstructionEntity]>,
        accuracy: i32,
    ) -> DesignResult<AreaProperties> {
        api(|| {
            let inputs = inputs.ok_or_else(|| DesignError::bad_call("the inputs are required"))?;
            Ok(AreaProperties {
                inputs: inputs.to_vec(),
                accuracy,
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_rotated_rectangle_principal_solve_gives_its_angle() {
        // A 4 x 2 rectangle turned 30° about Z, centred at the origin: second moments.
        let (w, h) = (4.0f64, 2.0f64);
        let area = w * h;
        let (ix, iy) = (area * w * w / 12.0, area * h * h / 12.0);
        let (s, c) = (30f64.to_radians()).sin_cos();
        let sxx = c * c * ix + s * s * iy;
        let syy = s * s * ix + c * c * iy;
        let sxy = s * c * (ix - iy);
        let m = Measure {
            area,
            perimeter: 12.0,
            first: [0.0; 3],
            second: [[sxx, sxy, 0.0], [sxy, syy, 0.0], [0.0, 0.0, 0.0]],
        };
        let tensor = centroidal(&m);
        let (values, axes) = cyclic_jacobi(&tensor).unwrap();
        // About Z the polar moment.
        assert!((values[2] - (ix + iy)).abs() < 1e-9);
        let angles = rotation_angles(&axes);
        assert_eq!(angles[0], 0.0);
        assert_eq!(angles[1], 0.0);
        // The Jacobi tangent of the XY pair gives the reported angle when it is positive.
        let theta = (tensor[1][1] - tensor[0][0]) / (2.0 * tensor[0][1]);
        let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
        let expected = if t > 0.0 { t.atan() } else { 0.0 };
        let reported = angles.into_iter().find(|v| *v > 0.0).unwrap_or(0.0);
        assert!((reported - expected).abs() < 1e-12, "{reported} {expected}");
        // Axis 0 lies at −atan(t) from +X.
        assert!((axes[1][0].atan2(axes[0][0]) + t.atan()).abs() < 1e-12);
    }

    #[test]
    fn outputs_write_xz_before_yz() {
        let t = [[1.0, 2.0, 3.0], [2.0, 4.0, 5.0], [3.0, 5.0, 6.0]];
        assert_eq!(outputs(&t), [1.0, 4.0, 6.0, 2.0, 3.0, 5.0]);
    }

    #[test]
    fn a_diagonal_tensor_keeps_its_order_and_frame_axes() {
        let m = [[3.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 2.0]];
        let (v, a) = cyclic_jacobi(&m).unwrap();
        assert_eq!(v, [3.0, 1.0, 2.0]);
        assert_eq!(a, crate::properties::inertia::IDENTITY3);
        assert_eq!(rotation_angles(&a), [0.0, 0.0, 0.0]);
    }
}

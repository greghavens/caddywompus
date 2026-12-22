//! The solid geometry a body reports for mass properties and interference.
//!
//! The design layer keeps no B-Rep topology of its own (see `construction::entity`): the
//! modelling layer reports a body's solid as a union of non-overlapping convex pieces,
//! each a closed polyhedron given by its planar faces. That is exact for every body
//! bounded by planes (boxes, prisms, any polyhedron after a convex decomposition) and a
//! faceted approximation of a curved body at whatever resolution the reporting layer
//! chooses.
//!
//! On that representation the design layer computes what the reference's kernel reports
//! per body: the volume, the surface area, the centroid and the volume second moments
//! about the body's origin (divergence theorem over the faces), and the overlap of two
//! bodies (a convex piece clipped by the planes of another).

use crate::matrix;
use crate::properties::inertia::InertiaTensor;
use crate::types::Transform;

/// The tolerance used to decide that a point lies on a plane (cm).
pub const PLANE_TOLERANCE: f64 = 1e-9;

pub(crate) fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub(crate) fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub(crate) fn scale(a: [f64; 3], k: f64) -> [f64; 3] {
    [a[0] * k, a[1] * k, a[2] * k]
}

pub(crate) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(crate) fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub(crate) fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

pub(crate) fn unit(a: [f64; 3]) -> Option<[f64; 3]> {
    let n = norm(a);
    (n > 1e-300 && n.is_finite()).then(|| scale(a, 1.0 / n))
}

/// The area vector of a polygon (half the sum of the edge cross products): its length is
/// the area and its direction the normal by the right-hand rule.
pub(crate) fn area_vector(polygon: &[[f64; 3]]) -> [f64; 3] {
    let mut s = [0.0; 3];
    if polygon.len() < 3 {
        return s;
    }
    let o = polygon[0];
    for w in polygon[1..].windows(2) {
        s = add(s, cross(sub(w[0], o), sub(w[1], o)));
    }
    scale(s, 0.5)
}

/// A plane `n · x = d` with a unit normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HalfSpace {
    /// The outward unit normal.
    pub normal: [f64; 3],
    /// The offset along the normal.
    pub offset: f64,
}

impl HalfSpace {
    /// The signed distance of a point (positive outside).
    #[must_use]
    pub fn distance(&self, p: [f64; 3]) -> f64 {
        dot(self.normal, p) - self.offset
    }
}

/// A closed convex polyhedron given by its planar faces, each a convex polygon whose
/// vertices run counter-clockwise seen from outside.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ConvexPiece {
    /// The faces.
    pub faces: Vec<Vec<[f64; 3]>>,
}

/// What the kernel reports for a body or a piece: per unit density.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SolidMoments {
    /// The volume (cm³).
    pub volume: f64,
    /// The surface area (cm²).
    pub area: f64,
    /// The centroid (cm); the origin for an empty solid.
    pub centroid: [f64; 3],
    /// The volume second moments about the origin in the tensor convention (cm⁵).
    pub second: InertiaTensor,
}

impl ConvexPiece {
    /// The box between two corners.
    #[must_use]
    pub fn cuboid(min: [f64; 3], max: [f64; 3]) -> Self {
        let [x0, y0, z0] = min;
        let [x1, y1, z1] = max;
        let faces = vec![
            vec![[x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]], // −Z
            vec![[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], // +Z
            vec![[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]], // −Y
            vec![[x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]], // +Y
            vec![[x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]], // −X
            vec![[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]], // +X
        ];
        Self { faces }
    }

    /// The prism swept by a convex polygon along a vector. `None` when the polygon is
    /// degenerate or the vector lies in its plane.
    #[must_use]
    pub fn prism(polygon: &[[f64; 3]], sweep: [f64; 3]) -> Option<Self> {
        let n = area_vector(polygon);
        let side = dot(n, sweep);
        if polygon.len() < 3 || side.abs() <= 1e-300 {
            return None;
        }
        // The bottom must face against the sweep.
        let bottom: Vec<[f64; 3]> = if side > 0.0 {
            polygon.iter().rev().copied().collect()
        } else {
            polygon.to_vec()
        };
        let top: Vec<[f64; 3]> = bottom.iter().rev().map(|p| add(*p, sweep)).collect();
        let mut faces = vec![bottom.clone(), top];
        let k = bottom.len();
        for i in 0..k {
            let a = bottom[i];
            let b = bottom[(i + 1) % k];
            // Bottom runs clockwise seen along the sweep, so a side is a, a+s, b+s, b.
            faces.push(vec![a, add(a, sweep), add(b, sweep), b]);
        }
        Some(Self { faces })
    }

    /// The piece mapped by a placement.
    #[must_use]
    pub fn transformed(&self, m: &Transform) -> Self {
        let flip = matrix::determinant(m) < 0.0;
        Self {
            faces: self
                .faces
                .iter()
                .map(|f| {
                    let mut g: Vec<[f64; 3]> =
                        f.iter().map(|p| matrix::apply_point(m, *p)).collect();
                    if flip {
                        g.reverse();
                    }
                    g
                })
                .collect(),
        }
    }

    /// The bounding planes, one per non-degenerate face.
    #[must_use]
    pub fn half_spaces(&self) -> Vec<HalfSpace> {
        self.faces
            .iter()
            .filter_map(|f| {
                let normal = unit(area_vector(f))?;
                Some(HalfSpace {
                    normal,
                    offset: dot(normal, f[0]),
                })
            })
            .collect()
    }

    /// The volume, area, centroid and second moments about the origin (unit density).
    #[must_use]
    pub fn moments(&self) -> SolidMoments {
        let mut volume = 0.0;
        let mut first = [0.0; 3];
        let mut xx = [[0.0; 3]; 3];
        let mut area = 0.0;
        for f in &self.faces {
            area += norm(area_vector(f));
            if f.len() < 3 {
                continue;
            }
            let a = f[0];
            for w in f[1..].windows(2) {
                let (b, c) = (w[0], w[1]);
                // The tetrahedron (0, a, b, c).
                let v = dot(a, cross(b, c)) / 6.0;
                volume += v;
                let s = add(add(a, b), c);
                first = add(first, scale(s, v / 4.0));
                for i in 0..3 {
                    for j in 0..3 {
                        let own = a[i] * a[j] + b[i] * b[j] + c[i] * c[j];
                        xx[i][j] += v / 20.0 * (own + s[i] * s[j]);
                    }
                }
            }
        }
        let centroid = if volume.abs() > 0.0 {
            scale(first, 1.0 / volume)
        } else {
            [0.0; 3]
        };
        let second = InertiaTensor::from_parts(
            [
                xx[1][1] + xx[2][2],
                xx[0][0] + xx[2][2],
                xx[0][0] + xx[1][1],
            ],
            [-xx[0][1], -xx[0][2], -xx[1][2]],
        );
        SolidMoments {
            volume,
            area,
            centroid,
            second,
        }
    }

    /// The part of the piece on the inner side of a plane (distance ≤ tolerance), with
    /// the cut closed by a cap face. `None` when nothing is left.
    #[must_use]
    pub fn clipped(&self, plane: &HalfSpace) -> Option<Self> {
        let mut faces = Vec::new();
        let mut cut_points: Vec<[f64; 3]> = Vec::new();
        for f in &self.faces {
            let mut out = Vec::new();
            let k = f.len();
            for i in 0..k {
                let p = f[i];
                let q = f[(i + 1) % k];
                let dp = plane.distance(p);
                let dq = plane.distance(q);
                let p_in = dp <= PLANE_TOLERANCE;
                let q_in = dq <= PLANE_TOLERANCE;
                if p_in {
                    out.push(p);
                    if dp.abs() <= PLANE_TOLERANCE {
                        cut_points.push(p);
                    }
                }
                if p_in != q_in && (dp.abs() > PLANE_TOLERANCE && dq.abs() > PLANE_TOLERANCE) {
                    let t = dp / (dp - dq);
                    let x = add(p, scale(sub(q, p), t));
                    out.push(x);
                    cut_points.push(x);
                }
            }
            dedup_polygon(&mut out);
            if out.len() >= 3 {
                faces.push(out);
            }
        }
        if faces.is_empty() {
            return None;
        }
        // The cap: the cut points ordered about the plane normal, when they span an area
        // that is not already a face lying on the plane.
        let on_plane = faces.iter().any(|f| {
            f.iter()
                .all(|p| plane.distance(*p).abs() <= PLANE_TOLERANCE)
                && dot(area_vector(f), plane.normal) > 0.0
        });
        if !on_plane && let Some(cap) = convex_polygon_on_plane(&cut_points, plane.normal) {
            faces.push(cap);
        }
        Some(Self { faces })
    }

    /// The intersection with another convex piece (possibly a degenerate piece of zero
    /// volume where the two only touch). `None` when they are apart.
    #[must_use]
    pub fn intersection(&self, other: &Self) -> Option<Self> {
        let mut piece = self.clone();
        for h in other.half_spaces() {
            piece = piece.clipped(&h)?;
        }
        Some(piece)
    }
}

/// Removes consecutive duplicate points (and a closing duplicate).
fn dedup_polygon(poly: &mut Vec<[f64; 3]>) {
    poly.dedup_by(|a, b| norm(sub(*a, *b)) <= PLANE_TOLERANCE);
    while poly.len() > 1 && norm(sub(poly[0], poly[poly.len() - 1])) <= PLANE_TOLERANCE {
        poly.pop();
    }
}

/// The convex polygon through points lying on a plane, counter-clockwise about `normal`.
/// `None` when the points span no area.
fn convex_polygon_on_plane(points: &[[f64; 3]], normal: [f64; 3]) -> Option<Vec<[f64; 3]>> {
    let mut pts: Vec<[f64; 3]> = Vec::new();
    for p in points {
        if !pts.iter().any(|q| norm(sub(*p, *q)) <= PLANE_TOLERANCE) {
            pts.push(*p);
        }
    }
    if pts.len() < 3 {
        return None;
    }
    let n = pts.len() as f64;
    let c = scale(pts.iter().fold([0.0; 3], |s, p| add(s, *p)), 1.0 / n);
    let u = unit(sub(pts[0], c))?;
    let v = cross(normal, u);
    pts.sort_by(|a, b| {
        let da = sub(*a, c);
        let db = sub(*b, c);
        let ta = dot(da, v).atan2(dot(da, u));
        let tb = dot(db, v).atan2(dot(db, u));
        ta.total_cmp(&tb)
    });
    (norm(area_vector(&pts)) > PLANE_TOLERANCE).then_some(pts)
}

/// The overlap area of two coplanar convex polygons with opposite normals.
fn opposite_overlap(a: &[[f64; 3]], b: &[[f64; 3]]) -> f64 {
    let (Some(na), Some(nb)) = (unit(area_vector(a)), unit(area_vector(b))) else {
        return 0.0;
    };
    if dot(na, nb) > -1.0 + 1e-9 || (dot(na, a[0]) - dot(na, b[0])).abs() > PLANE_TOLERANCE {
        return 0.0;
    }
    // Clip a by b's edges (b runs clockwise about na).
    let mut poly = a.to_vec();
    let k = b.len();
    for i in 0..k {
        let p = b[i];
        let q = b[(i + 1) % k];
        // Inside of b seen about na is to the right of p→q.
        let inward = cross(sub(q, p), na);
        let h = HalfSpace {
            normal: scale(inward, -1.0),
            offset: dot(scale(inward, -1.0), p),
        };
        let mut out = Vec::new();
        let m = poly.len();
        for j in 0..m {
            let s = poly[j];
            let e = poly[(j + 1) % m];
            let ds = h.distance(s);
            let de = h.distance(e);
            if ds <= 0.0 {
                out.push(s);
            }
            if (ds <= 0.0) != (de <= 0.0) {
                out.push(add(s, scale(sub(e, s), ds / (ds - de))));
            }
        }
        poly = out;
        if poly.len() < 3 {
            return 0.0;
        }
    }
    norm(area_vector(&poly))
}

/// A body's solid: non-overlapping convex pieces.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BodySolid {
    /// The pieces.
    pub pieces: Vec<ConvexPiece>,
}

impl BodySolid {
    /// The size box of the solid (`None` when it has no vertex).
    #[must_use]
    pub fn extent(&self) -> Option<crate::recompute::BodyExtent> {
        let mut points = self.pieces.iter().flat_map(|p| p.faces.iter().flatten());
        let first = *points.next()?;
        let (mut min, mut max) = (first, first);
        for p in points {
            for k in 0..3 {
                min[k] = min[k].min(p[k]);
                max[k] = max[k].max(p[k]);
            }
        }
        Some(crate::recompute::BodyExtent { min, max })
    }

    /// A solid of one piece.
    #[must_use]
    pub fn single(piece: ConvexPiece) -> Self {
        Self {
            pieces: vec![piece],
        }
    }

    /// The box between two corners.
    #[must_use]
    pub fn cuboid(min: [f64; 3], max: [f64; 3]) -> Self {
        Self::single(ConvexPiece::cuboid(min, max))
    }

    /// The solid mapped by a placement.
    #[must_use]
    pub fn transformed(&self, m: &Transform) -> Self {
        Self {
            pieces: self.pieces.iter().map(|p| p.transformed(m)).collect(),
        }
    }

    /// Whether the solid has no pieces.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.pieces.is_empty()
    }

    /// The summed moments of the pieces; the area leaves out the faces two pieces share.
    #[must_use]
    pub fn moments(&self) -> SolidMoments {
        let mut total = SolidMoments::default();
        let mut first = [0.0; 3];
        for p in &self.pieces {
            let m = p.moments();
            total.volume += m.volume;
            total.area += m.area;
            first = add(first, scale(m.centroid, m.volume));
            total.second = total.second.add(&m.second);
        }
        for (i, a) in self.pieces.iter().enumerate() {
            for b in &self.pieces[i + 1..] {
                for fa in &a.faces {
                    for fb in &b.faces {
                        total.area -= 2.0 * opposite_overlap(fa, fb);
                    }
                }
            }
        }
        if total.volume.abs() > 0.0 {
            total.centroid = scale(first, 1.0 / total.volume);
        }
        total
    }

    /// The overlap with another solid: the intersection pieces, their volume and the
    /// contact area of the pieces that only touch.
    #[must_use]
    pub fn overlap(&self, other: &Self) -> Overlap {
        let mut out = Overlap::default();
        for a in &self.pieces {
            for b in &other.pieces {
                let Some(piece) = a.intersection(b) else {
                    continue;
                };
                let m = piece.moments();
                if m.volume > PLANE_TOLERANCE {
                    out.volume += m.volume;
                    out.solid.pieces.push(piece);
                } else {
                    // A touching contact: the largest face of the degenerate piece.
                    let contact = piece
                        .faces
                        .iter()
                        .map(|f| norm(area_vector(f)))
                        .fold(0.0, f64::max);
                    if contact > PLANE_TOLERANCE {
                        out.contact_area += contact;
                        out.contact.pieces.push(piece);
                    }
                }
            }
        }
        out
    }
}

/// The overlap of two solids.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Overlap {
    /// The overlapping volume as a solid.
    pub solid: BodySolid,
    /// Its volume.
    pub volume: f64,
    /// The degenerate pieces where the solids only touch.
    pub contact: BodySolid,
    /// The touching area.
    pub contact_area: f64,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-9
    }

    #[test]
    fn a_box_has_the_textbook_moments() {
        // The fixture box: x 1..3, y 2..4, z 0..4.
        let m = ConvexPiece::cuboid([1.0, 2.0, 0.0], [3.0, 4.0, 4.0]).moments();
        assert!(near(m.volume, 16.0));
        assert!(near(m.area, 2.0 * (4.0 + 8.0 + 8.0)));
        assert!(near(m.centroid[0], 2.0) && near(m.centroid[1], 3.0) && near(m.centroid[2], 2.0));
        // Products about the origin: −∫xy = −V·cx·cy for a box.
        let s = m.second.stored();
        assert!(near(s[5], -96.0), "xy {}", s[5]);
        assert!(near(s[4], -64.0), "xz {}", s[4]);
        assert!(near(s[3], -96.0), "yz {}", s[3]);
        // ∫(y²+z²): about the centroid V(b²+c²)/12 plus V(cy²+cz²).
        let ixx = 16.0 * (4.0 + 16.0) / 12.0 + 16.0 * (9.0 + 4.0);
        assert!(near(s[0], ixx));
    }

    #[test]
    fn a_prism_matches_the_box_it_sweeps() {
        let base = [
            [1.0, 2.0, 0.0],
            [3.0, 2.0, 0.0],
            [3.0, 4.0, 0.0],
            [1.0, 4.0, 0.0],
        ];
        let p = ConvexPiece::prism(&base, [0.0, 0.0, 4.0])
            .unwrap()
            .moments();
        let b = ConvexPiece::cuboid([1.0, 2.0, 0.0], [3.0, 4.0, 4.0]).moments();
        assert!(near(p.volume, b.volume) && near(p.area, b.area));
        for (x, y) in p.second.stored().iter().zip(b.second.stored()) {
            assert!(near(*x, y));
        }
        // The reversed polygon sweeps the same solid.
        let rev: Vec<_> = base.iter().rev().copied().collect();
        let q = ConvexPiece::prism(&rev, [0.0, 0.0, 4.0]).unwrap().moments();
        assert!(near(q.volume, 16.0));
        assert!(ConvexPiece::prism(&base, [1.0, 0.0, 0.0]).is_none());
    }

    #[test]
    fn overlapping_boxes_intersect_in_their_common_box() {
        let a = BodySolid::cuboid([1.0, 2.0, 0.0], [3.0, 4.0, 4.0]);
        let b = BodySolid::cuboid([2.0, 2.0, 0.0], [4.0, 4.0, 4.0]);
        let o = a.overlap(&b);
        assert!(near(o.volume, 8.0));
        assert_eq!(o.contact_area, 0.0);
        let m = o.solid.moments();
        assert!(near(m.centroid[0], 2.5));
    }

    #[test]
    fn touching_boxes_have_a_contact_and_no_volume() {
        let a = BodySolid::cuboid([2.0, 2.0, 0.0], [4.0, 4.0, 4.0]);
        let b = BodySolid::cuboid([4.0, 2.0, 0.0], [6.0, 4.0, 4.0]);
        let o = a.overlap(&b);
        assert_eq!(o.volume, 0.0);
        assert!(near(o.contact_area, 8.0));
        let c = BodySolid::cuboid([5.0, 2.0, 0.0], [7.0, 4.0, 4.0]);
        let o = a.overlap(&c);
        assert_eq!(o.volume, 0.0);
        assert_eq!(o.contact_area, 0.0);
    }

    #[test]
    fn two_pieces_sharing_a_face_count_the_outer_area_only() {
        let s = BodySolid {
            pieces: vec![
                ConvexPiece::cuboid([0.0; 3], [1.0, 1.0, 1.0]),
                ConvexPiece::cuboid([1.0, 0.0, 0.0], [2.0, 1.0, 1.0]),
            ],
        };
        let m = s.moments();
        assert!(near(m.volume, 2.0));
        assert!(near(m.area, 10.0));
        assert!(near(m.centroid[0], 1.0));
    }

    #[test]
    fn a_mirroring_placement_keeps_the_faces_outward() {
        let mirror = [
            -1.0, 0.0, 0.0, 0.0, //
            0.0, 1.0, 0.0, 0.0, //
            0.0, 0.0, 1.0, 0.0, //
            0.0, 0.0, 0.0, 1.0,
        ];
        let m = ConvexPiece::cuboid([1.0, 2.0, 0.0], [3.0, 4.0, 4.0])
            .transformed(&mirror)
            .moments();
        assert!(near(m.volume, 16.0));
        assert!(near(m.centroid[0], -2.0));
    }
}

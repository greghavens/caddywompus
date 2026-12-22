//! Symmetry relations of a body (§5.2 mirror flags, §5.3 circular symmetry).
//!
//! A primitive built with mirror or circular symmetry keeps that symmetry as a
//! relation for editing: every later cage edit made through the body or the
//! manager is repeated on the symmetric partners of the moved vertices. The
//! relation is a finite group of affine maps of body space (the identity
//! excluded): the reflections about the selected mirror planes and their
//! compositions, or the rotations of a circular pattern. Partners are found
//! geometrically — a partner of `v` under `S` is the vertex at `S(v)` — so the
//! relation survives topology edits that keep the cage symmetric.
//!
//! Propagation rules (model choices; reference behaviour is pinned in
//! UNCERTAIN-14):
//! * a partner that was itself moved explicitly keeps its explicit move;
//! * any other partner `p = S(v)` moves to `S(v')`;
//! * a vertex that is its own partner (it lies on a mirror plane or the
//!   rotation axis) is projected back onto the fixed set: its new position is
//!   the average of its images under the whole group.

use std::collections::HashMap;

use cw_math::{Matrix4, Point3, Vector3};

use crate::cage::Cage;

/// The symmetry relation of a body: the non-identity elements of a finite
/// symmetry group of body space.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Symmetry {
    elements: Vec<Matrix4>,
}

/// The reflection about the plane through `point` with unit normal `normal`.
fn reflection(point: Point3, normal: Vector3) -> Matrix4 {
    let n = normal;
    let d = 2.0 * point.as_vector().dot(n);
    let c = [n.x, n.y, n.z];
    let mut m = [[0.0; 4]; 4];
    for (r, row) in m.iter_mut().enumerate().take(3) {
        for (k, cell) in row.iter_mut().enumerate().take(3) {
            let identity = if r == k { 1.0 } else { 0.0 };
            *cell = identity - 2.0 * c[r] * c[k];
        }
        row[3] = d * c[r];
    }
    m[3][3] = 1.0;
    Matrix4::from_rows(m)
}

impl Symmetry {
    /// No symmetry.
    #[must_use]
    pub fn none() -> Self {
        Self::default()
    }

    /// Mirror symmetry about the given planes (point and unit normal each),
    /// closed under composition.
    #[must_use]
    pub fn mirror(planes: &[(Point3, Vector3)]) -> Self {
        let generators: Vec<Matrix4> = planes.iter().map(|&(p, n)| reflection(p, n)).collect();
        let mut elements = Vec::new();
        for mask in 1u32..(1 << generators.len()) {
            let mut m = Matrix4::IDENTITY;
            for (bit, g) in generators.iter().enumerate() {
                if mask & (1 << bit) != 0 {
                    m = *g * m;
                }
            }
            elements.push(m);
        }
        Self { elements }
    }

    /// Circular symmetry: `count` sectors about the axis through `origin`
    /// along the unit `axis`.
    #[must_use]
    pub fn circular(origin: Point3, axis: Vector3, count: u32) -> Self {
        let to_origin = Matrix4::from_translation(-origin.as_vector());
        let back = Matrix4::from_translation(origin.as_vector());
        let elements = (1..count)
            .map(|k| {
                let angle = std::f64::consts::TAU * f64::from(k) / f64::from(count);
                back * Matrix4::rotation_about_unit_axis(angle, axis) * to_origin
            })
            .collect();
        Self { elements }
    }

    /// Whether the body has no symmetry relation.
    #[must_use]
    pub fn is_none(&self) -> bool {
        self.elements.is_empty()
    }

    /// The number of group elements, the identity included.
    #[must_use]
    pub fn order(&self) -> usize {
        self.elements.len() + 1
    }

    /// The non-identity elements.
    #[must_use]
    pub fn elements(&self) -> &[Matrix4] {
        &self.elements
    }

    /// The relation after the whole body was mapped by `matrix`: every
    /// element is conjugated, `M·S·M⁻¹`. A singular matrix drops the relation.
    #[must_use]
    pub fn conjugated(&self, matrix: &Matrix4) -> Self {
        match matrix.inverse() {
            Ok(inverse) => Self {
                elements: self
                    .elements
                    .iter()
                    .map(|s| *matrix * *s * inverse)
                    .collect(),
            },
            Err(_) => Self::none(),
        }
    }

    /// Whether the cage is symmetric under every element: each vertex has a
    /// partner at its image.
    #[must_use]
    pub fn holds_for(&self, cage: &Cage) -> bool {
        let tol = tolerance(cage);
        self.elements.iter().all(|s| {
            cage.vertices()
                .all(|v| find_vertex_at(cage, s.transform_point(v.position()), tol).is_some())
        })
    }

    /// Extends explicit vertex moves (`vertex → new position`, positions
    /// before the move read from `cage`) to the symmetric partners.
    #[must_use]
    pub(crate) fn propagate(
        &self,
        cage: &Cage,
        moves: &HashMap<u32, Point3>,
    ) -> HashMap<u32, Point3> {
        if self.elements.is_empty() {
            return moves.clone();
        }
        let tol = tolerance(cage);
        let mut out = moves.clone();
        let mut order: Vec<u32> = moves.keys().copied().collect();
        order.sort_unstable();
        for &vertex in &order {
            let old = cage.position_of(vertex);
            let new = moves[&vertex];
            let mut self_images = vec![new];
            for s in &self.elements {
                let Some(partner) = find_vertex_at(cage, s.transform_point(old), tol) else {
                    continue;
                };
                if partner == vertex {
                    self_images.push(s.transform_point(new));
                } else if !moves.contains_key(&partner) {
                    out.insert(partner, s.transform_point(new));
                }
            }
            if self_images.len() > 1 {
                let sum = self_images
                    .iter()
                    .fold(Vector3::ZERO, |acc, p| acc + p.as_vector());
                out.insert(vertex, (sum / self_images.len() as f64).as_point());
            }
        }
        out
    }
}

/// The matching tolerance for partner lookup: relative to the cage size.
fn tolerance(cage: &Cage) -> f64 {
    let size = cage
        .bounding_box()
        .map(|b| b.min().distance_to(b.max()))
        .unwrap_or(0.0);
    1e-9 * (1.0 + size)
}

/// The vertex at a position, within the tolerance.
fn find_vertex_at(cage: &Cage, position: Point3, tol: f64) -> Option<u32> {
    cage.vertices()
        .find(|v| v.position().distance_to(position) <= tol)
        .map(|v| v.id().index())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row() -> (Cage, Vec<u32>) {
        let mut cage = Cage::new();
        let v: Vec<_> = [-2.0, -1.0, 0.0, 1.0, 2.0]
            .iter()
            .map(|&x| cage.add_vertex(Point3::new(x, 0.0, 0.0)).unwrap().index())
            .collect();
        (cage, v)
    }

    #[test]
    fn mirror_moves_partners_and_projects_plane_vertices() {
        let (cage, v) = row();
        let sym = Symmetry::mirror(&[(Point3::ORIGIN, Vector3::X)]);
        assert!(sym.holds_for(&cage));
        let moves = HashMap::from([(v[3], Point3::new(1.5, 0.5, 0.0))]);
        let out = sym.propagate(&cage, &moves);
        assert_eq!(out[&v[1]], Point3::new(-1.5, 0.5, 0.0));
        // A vertex on the plane keeps x = 0.
        let moves = HashMap::from([(v[2], Point3::new(0.4, 1.0, 0.0))]);
        let out = sym.propagate(&cage, &moves);
        assert_eq!(out[&v[2]], Point3::new(0.0, 1.0, 0.0));
        // An explicitly moved partner keeps its own move.
        let moves = HashMap::from([
            (v[3], Point3::new(1.0, 1.0, 0.0)),
            (v[1], Point3::new(-1.0, 2.0, 0.0)),
        ]);
        let out = sym.propagate(&cage, &moves);
        assert_eq!(out[&v[1]], Point3::new(-1.0, 2.0, 0.0));
    }

    #[test]
    fn circular_symmetry_has_one_element_per_sector() {
        let sym = Symmetry::circular(Point3::ORIGIN, Vector3::Z, 3);
        assert_eq!(sym.order(), 3);
        let p = sym.elements()[0].transform_point(Point3::new(1.0, 0.0, 0.0));
        let angle = p.y.atan2(p.x);
        assert!((angle - std::f64::consts::TAU / 3.0).abs() < 1e-12);
        // Two mirror planes generate a group of four.
        let both = Symmetry::mirror(&[
            (Point3::ORIGIN, Vector3::X),
            (Point3::ORIGIN, Vector3::Y),
        ]);
        assert_eq!(both.order(), 4);
    }

    #[test]
    fn conjugation_follows_a_body_move() {
        let (mut cage, v) = row();
        let sym = Symmetry::mirror(&[(Point3::ORIGIN, Vector3::X)]);
        let shift = Matrix4::from_translation(Vector3::new(10.0, 0.0, 0.0));
        cage.transform_all(&shift);
        let moved = sym.conjugated(&shift);
        assert!(moved.holds_for(&cage));
        assert!(!sym.holds_for(&cage));
        let _ = v;
    }
}

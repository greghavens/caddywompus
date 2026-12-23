//! The hole feature of the validation library (§11.3): its parameters and how it
//! measures them from its faces.

use crate::feature_fillet::is_valid_face as is_valid_fillet_face;
use crate::fr_feature::{FrFeature, types};
use std::cmp::Ordering;

use crate::recognition_geometry::{
    EQUAL_POINT, EQUAL_VECTOR, Kernel, V3, add, distance, dot, is_codirectional_to, is_parallel_to,
    points_equal, scale, sub,
};
use crate::recognition_geometry::{
    cone_base_point_and_axis, cone_half_angle, cylinder_radius, extreme_points_project_to_axis,
};
use crate::recognition_templates::roles;

/// Hole types.
pub mod hole_types {
    /// Simple (drilled).
    pub const SIMPLE: i32 = 0;
    /// Counterbore.
    pub const CBORE: i32 = 1;
    /// Countersink.
    pub const CSINK: i32 = 2;
}

/// A recognised hole.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureHole {
    /// The feature base.
    pub base: FrFeature,
    /// The centre of the hole's start.
    pub center: V3,
    /// The direction the hole runs from its start.
    pub direction: V3,
    /// The diameter.
    pub diameter: f64,
    /// The depth.
    pub depth: f64,
    /// The bottom tip angle.
    pub tip_angle: f64,
    /// Whether the tip angle was measured.
    pub tip_angle_parameterized: bool,
    /// The hole type.
    pub hole_type: i32,
    /// The tap type.
    pub tap_type: i32,
    /// The counterbore or countersink diameter.
    pub head_diameter: f64,
    /// The counterbore depth, or the countersink angle.
    pub head_depth: f64,
    /// The base plane face.
    pub base_plane: Option<usize>,
    /// The face the hole runs to.
    pub extent_to_face: Option<usize>,
}

impl Default for FeatureHole {
    fn default() -> Self {
        Self::new()
    }
}

impl FeatureHole {
    /// An empty simple hole with the next feature id.
    #[must_use]
    pub fn new() -> Self {
        Self {
            base: FrFeature::new(types::HOLE),
            center: [0.0; 3],
            direction: [0.0; 3],
            diameter: 0.0,
            depth: 0.0,
            tip_angle: 0.0,
            tip_angle_parameterized: false,
            hole_type: hole_types::SIMPLE,
            tap_type: 0,
            head_diameter: 0.0,
            head_depth: 0.0,
            base_plane: None,
            extent_to_face: None,
        }
    }

    /// The faces of each role the parameters read, in face order: main cylinders,
    /// bottom faces, counterbore cylinders and countersink cones.
    fn faces_by_role(&mut self) -> [Vec<usize>; 4] {
        let mut out: [Vec<usize>; 4] = Default::default();
        for face in self.base.faces.clone() {
            let slot = match self.base.role_of(face) {
                roles::HOLE_MAIN => 0,
                roles::HOLE_FLAT_BOTTOM | roles::HOLE_CONE_TIP => 1,
                roles::HOLE_CBORE => 2,
                roles::HOLE_CSINK => 3,
                _ => continue,
            };
            out[slot].push(face);
        }
        out
    }

    /// Sets the start and direction from the extremes of all faces against those of
    /// the head: the hole starts at the head's end.
    fn set_start(&mut self, axis: V3, all: (V3, V3), head_low: V3) {
        if points_equal(all.0, head_low, EQUAL_POINT) {
            self.direction = axis;
            self.center = all.0;
        } else {
            self.direction = scale(axis, -1.0);
            self.center = all.1;
        }
        self.base.profile_center = self.center;
    }

    /// Measures the tip angle when the first bottom face is a cone; false when its
    /// half angle cannot be read.
    fn set_tip_angle(&mut self, k: &dyn Kernel, bottoms: &[usize]) -> bool {
        if let Some(b) = bottoms.first()
            && k.is_face_conical(*b)
        {
            let Some(h) = cone_half_angle(k, *b) else {
                return false;
            };
            self.tip_angle = (h.abs() + h.abs()).abs();
            self.tip_angle_parameterized = true;
        }
        true
    }

    /// `isThroughAll`: whether no face of the hole is a flat bottom or a cone tip.
    #[must_use]
    pub fn is_through_all(&self) -> bool {
        self.base.faces.iter().all(|f| {
            let role = self.base.face_roles.get(f).copied().unwrap_or(0);
            role != roles::HOLE_FLAT_BOTTOM && role != roles::HOLE_CONE_TIP
        })
    }

    /// `isMirrorToFeature`: whether `other` is a hole of the same kind along a
    /// parallel axis with the same diameter, depth, tip angle and head size.
    #[must_use]
    pub fn is_mirror_to_feature(&self, other: &Self) -> bool {
        let near = |a: f64, b: f64| (a - b).abs() <= 1e-6;
        self.base.feature_type == other.base.feature_type
            && self.hole_type == other.hole_type
            && is_parallel_to(self.direction, other.direction, EQUAL_VECTOR)
            && near(self.diameter, other.diameter)
            && near(self.depth, other.depth)
            && near(self.tip_angle, other.tip_angle)
            && near(self.head_diameter, other.head_diameter)
            && near(self.head_depth, other.head_depth)
    }

    /// `compare`: by type code, hole type and tap type; then, when the holes sit at
    /// different heights along this hole's direction, by the direction's Z; then by
    /// diameter, depth, tip angle and the head's diameter and depth.
    #[must_use]
    pub fn compare(&self, other: &Self) -> Ordering {
        let by_type = self.base.feature_type.cmp(&other.base.feature_type);
        if by_type != Ordering::Equal {
            return by_type;
        }
        let by_kind = self
            .hole_type
            .cmp(&other.hole_type)
            .then(self.tap_type.cmp(&other.tap_type));
        if by_kind != Ordering::Equal {
            return by_kind;
        }
        let mut p = self.base.profile_center;
        if !is_codirectional_to(self.direction, other.direction, EQUAL_VECTOR)
            && self.hole_type == hole_types::SIMPLE
            && self.is_through_all()
            && is_codirectional_to(self.direction, scale(other.direction, -1.0), EQUAL_VECTOR)
        {
            p = add(p, scale(self.direction, self.depth));
        }
        let height = dot(sub(p, other.base.profile_center), self.direction);
        if height.abs() > 1e-6 {
            let e = self.direction[2] - other.direction[2];
            if e < -1e-6 {
                return Ordering::Less;
            }
            if e > 1e-6 {
                return Ordering::Greater;
            }
        }
        for (a, b) in [
            (self.diameter, other.diameter),
            (self.depth, other.depth),
            (self.tip_angle, other.tip_angle),
            (self.head_diameter, other.head_diameter),
            (self.head_depth, other.head_depth),
        ] {
            let d = a - b;
            if d < -1e-6 {
                return Ordering::Less;
            }
            if d > 1e-6 {
                return Ordering::Greater;
            }
        }
        Ordering::Equal
    }

    /// `isInClosedRegion`: whether, over all edges of the hole's faces, at most one
    /// face beside an edge lies outside the hole.
    #[must_use]
    pub fn is_in_closed_region(&self, k: &dyn Kernel) -> bool {
        let mut outside = 0;
        for face in &self.base.faces {
            for e in k.face_edges(*face) {
                for f in k.edge_faces(e) {
                    if self.base.faces.contains(&f) {
                        continue;
                    }
                    outside += 1;
                    if outside > 1 {
                        return false;
                    }
                }
            }
        }
        true
    }

    /// `parameterize`: measures the hole from its faces.
    pub fn parameterize(&mut self, k: &dyn Kernel) -> bool {
        match self.hole_type {
            hole_types::CBORE => self.parameterize_cbore_hole(k),
            hole_types::CSINK => self.parameterize_csink_hole(k),
            _ => self.parameterize_simple_hole(k),
        }
    }

    /// `parameterizeSimpleHole`.
    pub fn parameterize_simple_hole(&mut self, k: &dyn Kernel) -> bool {
        if self.hole_type != hole_types::SIMPLE {
            return false;
        }
        let [cylinders, bottoms, _, _] = self.faces_by_role();
        let Some(&main) = cylinders.first() else {
            return false;
        };
        let Some((origin, axis)) = cone_base_point_and_axis(k, main) else {
            return false;
        };
        let Some(r) = cylinder_radius(k, main) else {
            return false;
        };
        self.diameter = r * 2.0;
        let grown = grow_by_fillet_faces(k, cylinders);
        let (low, high) = extreme_points_project_to_axis(k, &grown, origin, axis);
        self.depth = distance(low, high);
        let mut center = low;
        let mut direction = axis;
        if let Some(&b) = bottoms.first() {
            if k.is_face_conical(b) {
                let Some(h) = cone_half_angle(k, b) else {
                    return false;
                };
                self.tip_angle = (h.abs() + h.abs()).abs();
                self.tip_angle_parameterized = true;
            }
            let (bottom_low, _) = extreme_points_project_to_axis(k, &bottoms, origin, axis);
            let below = crate::recognition_geometry::dot(
                crate::recognition_geometry::sub(low, bottom_low),
                axis,
            );
            if below > 1e-6 {
                center = high;
                direction = scale(axis, -1.0);
            }
        }
        self.direction = direction;
        self.center = center;
        self.base.profile_center = center;
        true
    }

    /// `parameterizeCBoreHole`.
    pub fn parameterize_cbore_hole(&mut self, k: &dyn Kernel) -> bool {
        if self.hole_type != hole_types::CBORE {
            return false;
        }
        let [cylinders, bottoms, bores, _] = self.faces_by_role();
        let Some(&main) = cylinders.first() else {
            return false;
        };
        let Some((origin, axis)) = cone_base_point_and_axis(k, main) else {
            return false;
        };
        let Some(r) = cylinder_radius(k, main) else {
            return false;
        };
        self.diameter = r * 2.0;
        let mut all = cylinders.clone();
        all.extend(&bores);
        let bore = bores.first().copied();
        let head = extreme_points_project_to_axis(k, &grow_by_fillet_faces(k, bores), origin, axis);
        self.head_depth = distance(head.0, head.1);
        let Some(bore_r) = bore.and_then(|b| cylinder_radius(k, b)) else {
            return false;
        };
        self.head_diameter = bore_r * 2.0;
        let whole = extreme_points_project_to_axis(k, &grow_by_fillet_faces(k, all), origin, axis);
        self.depth = distance(whole.0, whole.1);
        self.set_start(axis, whole, head.0);
        self.set_tip_angle(k, &bottoms)
    }

    /// `parameterizeCSinkHole`.
    pub fn parameterize_csink_hole(&mut self, k: &dyn Kernel) -> bool {
        if self.hole_type != hole_types::CSINK {
            return false;
        }
        let [cylinders, bottoms, _, sinks] = self.faces_by_role();
        let Some(&main) = cylinders.first() else {
            return false;
        };
        let Some((origin, axis)) = cone_base_point_and_axis(k, main) else {
            return false;
        };
        let Some(r) = cylinder_radius(k, main) else {
            return false;
        };
        self.diameter = r * 2.0;
        let mut all = cylinders.clone();
        all.extend(&sinks);
        let Some(h) = sinks.first().and_then(|s| cone_half_angle(k, *s)) else {
            return false;
        };
        let h = h.abs();
        self.head_depth = h + h;
        let head = extreme_points_project_to_axis(k, &grow_by_fillet_faces(k, sinks), origin, axis);
        let top_r = h.tan() * distance(head.0, head.1) + r;
        self.head_diameter = top_r + top_r;
        let whole = extreme_points_project_to_axis(k, &grow_by_fillet_faces(k, all), origin, axis);
        self.depth = distance(whole.0, whole.1);
        self.set_start(axis, whole, head.0);
        self.set_tip_angle(k, &bottoms)
    }
}

/// Adds to `faces` every fillet face across a two-sided edge of a listed face,
/// including faces added on the way.
#[must_use]
pub fn grow_by_fillet_faces(k: &dyn Kernel, mut faces: Vec<usize>) -> Vec<usize> {
    let mut i = 0;
    while i < faces.len() {
        let face = faces[i];
        for e in k.face_edges(face) {
            let across = k.edge_faces(e);
            if across.len() != 2 {
                continue;
            }
            let other = if across[0] == face {
                across[1]
            } else {
                across[0]
            };
            if !faces.contains(&other) && is_valid_fillet_face(k, other) {
                faces.push(other);
            }
        }
        i += 1;
    }
    faces
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recognition_geometry::ConeInfo;
    use crate::recognition_testkit::{TEdge, TableKernel};

    /// A circle edge of `radius` at height `z` on the z axis.
    fn circle(k: &mut TableKernel, radius: f64, z: f64) -> usize {
        k.edge(TEdge {
            curve: 1,
            closed: true,
            ellipse: crate::recognition_geometry::EllipseParameters {
                centre: [0.0, 0.0, z],
                normal: [0.0, 0.0, 1.0],
                major_axis: [radius, 0.0, 0.0],
                ratio: 1.0,
                ..Default::default()
            },
            ..TEdge::default()
        })
    }

    /// A cylinder face of `radius` between two of its circles.
    fn cylinder(k: &mut TableKernel, radius: f64, z0: f64, z1: f64) -> usize {
        let a = circle(k, radius, z0);
        let b = circle(k, radius, z1);
        let f = k.face(1, &[a, b]);
        k.faces[f].cone = Some(ConeInfo {
            base: [0.0, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
            major_axis: [radius, 0.0, 0.0],
            sine: 0.0,
            cosine: 1.0,
            ratio: 1.0,
            reversed: false,
        });
        f
    }

    #[test]
    fn a_simple_hole_starts_away_from_its_floor() {
        let mut k = TableKernel::default();
        let wall = cylinder(&mut k, 0.5, 0.0, 2.0);
        let floor_edge = circle(&mut k, 0.5, 2.0);
        let floor = k.face(0, &[floor_edge]);
        let mut hole = FeatureHole::new();
        hole.base.add_face(wall, roles::HOLE_MAIN);
        hole.base.add_face(floor, roles::HOLE_FLAT_BOTTOM);
        assert!(hole.parameterize(&k));
        assert_eq!(hole.diameter, 1.0);
        assert_eq!(hole.depth, 2.0);
        assert_eq!(hole.center, [0.0, 0.0, 0.0]);
        assert_eq!(hole.direction, [0.0, 0.0, 1.0]);
        assert_eq!(hole.base.profile_center, hole.center);

        let mut k2 = k.clone();
        let mut flipped = FeatureHole::new();
        flipped.base.add_face(wall, roles::HOLE_MAIN);
        flipped.base.add_face(floor, roles::HOLE_FLAT_BOTTOM);
        k2.edges[floor_edge].ellipse.centre = [0.0, 0.0, -1.0];
        assert!(flipped.parameterize(&k2));
        assert_eq!(flipped.center, [0.0, 0.0, 2.0]);
        assert_eq!(flipped.direction, [0.0, 0.0, -1.0]);
    }

    #[test]
    fn a_counterbore_hole_measures_its_bore_and_starts_at_it() {
        let mut k = TableKernel::default();
        let wall = cylinder(&mut k, 0.5, 0.0, 3.0);
        let bore = cylinder(&mut k, 1.0, 2.0, 3.0);
        let mut hole = FeatureHole::new();
        hole.hole_type = hole_types::CBORE;
        hole.base.add_face(wall, roles::HOLE_MAIN);
        hole.base.add_face(bore, roles::HOLE_CBORE);
        assert!(hole.parameterize(&k));
        assert_eq!(hole.head_diameter, 2.0);
        assert_eq!(hole.head_depth, 1.0);
        assert_eq!(hole.depth, 3.0);
        assert_eq!(hole.center, [0.0, 0.0, 3.0]);
        assert_eq!(hole.direction, [0.0, 0.0, -1.0]);
    }
}

//! The pattern features of the validation library (§11.3): a pattern's occurrences,
//! each a set of recognised features, the rectangular pattern that places them on a
//! grid, the circular pattern that places them about an axis, and the mirror
//! pattern that places two either side of a plane.

use crate::found_feature::FoundFeature;
use crate::fr_feature::{FrFeature, types};
use crate::recognition_geometry::{
    Affine, EQUAL_VECTOR, Kernel, V3, add, face_center, normalize, points_equal, scale,
};

/// One occurrence of a pattern: the features it is made of.
#[derive(Clone, Debug, PartialEq)]
pub struct PatternOccurrence {
    /// The occurrence id.
    pub id: i32,
    /// The number of split faces.
    pub split_faces_count: i32,
    /// The features, each listed once, in the order added.
    pub features: Vec<FoundFeature>,
}

impl PatternOccurrence {
    /// An empty occurrence with `id`.
    #[must_use]
    pub fn new(id: i32) -> Self {
        Self {
            id,
            split_faces_count: 0,
            features: Vec::new(),
        }
    }

    /// `addFeature`: appends `feature` unless a feature with its id is listed.
    pub fn add_feature(&mut self, feature: FoundFeature) {
        if self.features.iter().any(|f| {
            f.base().id == feature.base().id && f.base().feature_type == feature.base().feature_type
        }) {
            return;
        }
        self.features.push(feature);
    }

    /// `getFaces`: the faces of every feature, feature by feature.
    #[must_use]
    pub fn get_faces(&self) -> Vec<usize> {
        self.features
            .iter()
            .flat_map(|f| f.base().faces.iter().copied())
            .collect()
    }

    /// `getFaceCount`: the sum of the features' face counts.
    #[must_use]
    pub fn get_face_count(&self) -> i32 {
        self.features
            .iter()
            .map(|f| f.base().get_face_count())
            .sum()
    }

    /// `getProfileCenter`: the mean centre of the occurrence's faces; the origin when
    /// it has none.
    #[must_use]
    pub fn get_profile_center(&self, k: &dyn Kernel) -> V3 {
        let faces = self.get_faces();
        if faces.is_empty() {
            return [0.0; 3];
        }
        let mut sum = [0.0; 3];
        for f in &faces {
            sum = add(sum, face_center(k, *f));
        }
        scale(sum, 1.0 / faces.len() as f64)
    }

    /// `compare`: occurrences of different sizes are unordered (−1); otherwise the
    /// first feature pair that differs decides.
    #[must_use]
    pub fn compare(&self, other: &Self) -> i32 {
        if self.features.len() != other.features.len() {
            return -1;
        }
        for (a, b) in self.features.iter().zip(&other.features) {
            match a.compare(b) {
                std::cmp::Ordering::Equal => {}
                std::cmp::Ordering::Less => return -1,
                std::cmp::Ordering::Greater => return 1,
            }
        }
        0
    }
}

/// The base of every pattern feature.
#[derive(Clone, Debug, PartialEq)]
pub struct FeaturePattern {
    /// The feature base; its faces are those of every occurrence.
    pub base: FrFeature,
    /// The occurrences, in the order added.
    pub occurrences: Vec<PatternOccurrence>,
    /// The occurrences a validation turned away.
    pub bad_occurrences: Vec<PatternOccurrence>,
    /// For each face of the base occurrence, that face and the faces of the other
    /// occurrences it corresponds to.
    pub face_association: Vec<Vec<usize>>,
}

impl FeaturePattern {
    /// An empty pattern of `feature_type` with the next feature id.
    #[must_use]
    pub fn new(feature_type: i32) -> Self {
        Self {
            base: FrFeature::new(feature_type),
            occurrences: Vec::new(),
            bad_occurrences: Vec::new(),
            face_association: Vec::new(),
        }
    }

    /// `addFaceList`: adds each face with role 0.
    pub fn add_face_list(&mut self, faces: &[usize]) {
        for f in faces {
            self.base.add_face(*f, 0);
        }
    }

    /// `addOccurrence`: appends `occurrence` and adds its faces.
    pub fn add_occurrence(&mut self, occurrence: PatternOccurrence) {
        let faces = occurrence.get_faces();
        self.occurrences.push(occurrence);
        self.add_face_list(&faces);
    }

    /// `checkForSmartEditable`: whether the first occurrence's faces meet faces
    /// outside the pattern only across their outer loops.
    #[must_use]
    pub fn check_for_smart_editable(&self, k: &dyn Kernel) -> bool {
        let Some(first) = self.occurrences.first() else {
            return false;
        };
        for face in first.get_faces() {
            for lp in k.face_loops(face) {
                let external = k.loop_is_external(lp);
                for edge in k.loop_edges(lp) {
                    for f in k.edge_faces(edge) {
                        if !self.base.faces.contains(&f) && !external {
                            return false;
                        }
                    }
                }
            }
        }
        true
    }

    /// `clearTheLists`: drops the occurrences and the turned-away occurrences.
    pub fn clear_the_lists(&mut self) {
        self.occurrences.clear();
        self.bad_occurrences.clear();
    }
}

/// A rectangular pattern: occurrences on a grid of `count_u` by `count_v` steps.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureRectangularPattern {
    /// The pattern base.
    pub pattern: FeaturePattern,
    /// The root point.
    pub root: V3,
    /// The first direction.
    pub direction_u: V3,
    /// The number of steps along the first direction.
    pub count_u: i32,
    /// The spacing along the first direction.
    pub spacing_u: f64,
    /// The second direction.
    pub direction_v: V3,
    /// The number of steps along the second direction.
    pub count_v: i32,
    /// The spacing along the second direction.
    pub spacing_v: f64,
    /// Whether the first direction is symmetric about the root.
    pub mid_u: bool,
    /// Whether the second direction is symmetric about the root.
    pub mid_v: bool,
}

impl Default for FeatureRectangularPattern {
    fn default() -> Self {
        Self::new()
    }
}

impl FeatureRectangularPattern {
    /// An empty rectangular pattern with the next feature id.
    #[must_use]
    pub fn new() -> Self {
        Self {
            pattern: FeaturePattern::new(types::RECTANGULAR_PATTERN),
            root: [0.0; 3],
            direction_u: [0.0; 3],
            count_u: 0,
            spacing_u: 0.0,
            direction_v: [0.0; 3],
            count_v: 0,
            spacing_v: 0.0,
            mid_u: false,
            mid_v: false,
        }
    }

    /// The point `i` steps along the first direction and `j` along the second from
    /// `from`.
    fn step(&self, from: V3, i: i32, j: i32) -> V3 {
        let u = scale(self.direction_u, f64::from(i) * self.spacing_u);
        let v = scale(self.direction_v, f64::from(j) * self.spacing_v);
        add(add(from, u), v)
    }

    /// `calculateFaceAssociation`: for each face of the occurrence at the root, the
    /// faces of the pattern at each grid step from it. True when every face of the
    /// pattern is associated; false when no occurrence sits at the root.
    pub fn calculate_face_association(&mut self, k: &dyn Kernel) -> bool {
        let Some(root_occ) = self
            .pattern
            .occurrences
            .iter()
            .find(|o| points_equal(o.get_profile_center(k), self.root, 1e-6))
        else {
            return false;
        };
        let occ_faces = root_occ.get_faces();
        let mut remaining: Vec<usize> = self.pattern.base.faces.clone();
        remaining.retain(|f| !occ_faces.contains(f));
        for &face in &occ_faces {
            let mut assoc = vec![face];
            let fp = k.face_point(face);
            let vp = k.face_vertices(face).first().map(|v| k.vertex_position(*v));
            for i in 0..self.count_u {
                for j in 0..self.count_v {
                    let p = self.step(fp, i, j);
                    let q = vp.map(|v| self.step(v, i, j));
                    let hit = remaining.iter().copied().find(|g| {
                        k.check_position_on_face(p, *g)
                            && q.is_none_or(|q| k.face_point_distance(*g, q) < 1e-6)
                    });
                    if let Some(g) = hit {
                        assoc.push(g);
                        remaining.retain(|f| *f != g);
                    }
                }
            }
            self.pattern.face_association.push(assoc);
        }
        remaining.is_empty()
    }
}

/// A circular pattern: occurrences at equal angles about an axis.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureCircularPattern {
    /// The pattern base.
    pub pattern: FeaturePattern,
    /// The centre of the circle.
    pub center: V3,
    /// The radius of the circle.
    pub radius: f64,
    /// The unit axis.
    pub normal: V3,
    /// The number of occurrences.
    pub unit_count: i32,
    /// The angle the pattern spans.
    pub angle: f64,
    /// The angle between neighbouring occurrences.
    pub unit_angle: f64,
    /// Whether the occurrences go all the way round.
    pub full: bool,
    /// Whether the pattern is symmetric about its root.
    pub mid: bool,
    /// Whether the occurrences turn with the pattern.
    pub rotate: bool,
    /// The root point.
    pub root: V3,
}

impl Default for FeatureCircularPattern {
    fn default() -> Self {
        Self::new()
    }
}

impl FeatureCircularPattern {
    /// An empty circular pattern spanning a full turn, with the next feature id.
    #[must_use]
    pub fn new() -> Self {
        Self {
            pattern: FeaturePattern::new(types::CIRCULAR_PATTERN),
            center: [0.0; 3],
            radius: 0.0,
            normal: [0.0; 3],
            unit_count: 0,
            angle: std::f64::consts::TAU,
            unit_angle: 0.0,
            full: false,
            mid: false,
            rotate: true,
            root: [0.0; 3],
        }
    }

    /// `setCircleData`: the radius, the centre and the axis, made a unit vector.
    pub fn set_circle_data(&mut self, radius: f64, center: V3, normal: V3) {
        self.center = center;
        self.radius = radius;
        self.normal = normalize(normal);
    }

    /// The rotation by `steps` unit angles about the axis.
    #[must_use]
    pub fn step_transform(&self, steps: i32) -> Affine {
        Affine::rotation(f64::from(steps) * self.unit_angle, self.normal, self.center)
    }

    /// `calculateFaceAssociation`: for each face of the first occurrence, the faces
    /// of the pattern at each whole number of unit angles either way, until as many
    /// faces as occurrences are found. True when every face of the pattern is
    /// associated.
    pub fn calculate_face_association(&mut self, k: &dyn Kernel) -> bool {
        let Some(first) = self.pattern.occurrences.first() else {
            return false;
        };
        let occ_faces = first.get_faces();
        let mut remaining: Vec<usize> = self.pattern.base.faces.clone();
        remaining.retain(|f| !occ_faces.contains(f));
        let n = self.unit_count;
        for &face in &occ_faces {
            let mut assoc = vec![face];
            let fp = k.face_point(face);
            let vp = k.face_vertices(face).first().map(|v| k.vertex_position(*v));
            let mut i = 1 - n;
            while i < n {
                if i != 0 {
                    let m = self.step_transform(i);
                    let p = m.point(fp);
                    let q = vp.map(|v| m.point(v));
                    let hit = remaining.iter().copied().find(|g| {
                        k.check_position_on_face(p, *g)
                            && q.is_none_or(|q| k.face_point_distance(*g, q) < 1e-6)
                    });
                    if let Some(g) = hit {
                        assoc.push(g);
                        remaining.retain(|f| *f != g);
                    }
                    if assoc.len() == usize::try_from(n).unwrap_or(0) {
                        break;
                    }
                }
                i += 1;
            }
            self.pattern.face_association.push(assoc);
        }
        remaining.is_empty()
    }

    /// `calculateBaseOccurrence`: renumbers the occurrences from the smallest id,
    /// and lowers the occurrence count by that id as well.
    pub fn calculate_base_occurrence(&mut self) -> bool {
        let least = self
            .pattern
            .occurrences
            .iter()
            .map(|o| o.id)
            .fold(i32::MAX, i32::min);
        self.unit_count -= least;
        for o in &mut self.pattern.occurrences {
            o.id -= least;
        }
        true
    }

    /// `compare`: by type code; then by radius, unit angle and occurrence count;
    /// then the first occurrences decide.
    #[must_use]
    pub fn compare(&self, other: &FrFeature, other_pattern: Option<&Self>) -> i32 {
        let t = self.pattern.base.feature_type;
        if t < other.feature_type {
            return -1;
        }
        let Some(o) = other_pattern.filter(|_| t <= other.feature_type) else {
            return 1;
        };
        let by = |d: f64| {
            if d < -1e-6 {
                Some(-1)
            } else if d > 1e-6 {
                Some(1)
            } else {
                None
            }
        };
        if let Some(r) = by(self.radius - o.radius) {
            return r;
        }
        if let Some(r) = by(self.unit_angle - o.unit_angle) {
            return r;
        }
        match self.unit_count.cmp(&o.unit_count) {
            std::cmp::Ordering::Less => return -1,
            std::cmp::Ordering::Greater => return 1,
            std::cmp::Ordering::Equal => {}
        }
        match (
            self.pattern.occurrences.first(),
            o.pattern.occurrences.first(),
        ) {
            (Some(a), Some(b)) => a.compare(b),
            _ => 1,
        }
    }
}

/// A mirror pattern: two occurrences either side of a plane.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureMirrorPattern {
    /// The pattern base.
    pub pattern: FeaturePattern,
    /// A point of the mirror plane.
    pub plane_point: V3,
    /// The mirror plane's normal.
    pub plane_normal: V3,
}

impl Default for FeatureMirrorPattern {
    fn default() -> Self {
        Self::new()
    }
}

impl FeatureMirrorPattern {
    /// An empty mirror pattern in the XY plane, with the next feature id.
    #[must_use]
    pub fn new() -> Self {
        Self {
            pattern: FeaturePattern::new(types::MIRROR_PATTERN),
            plane_point: [0.0; 3],
            plane_normal: [0.0, 0.0, 1.0],
        }
    }

    /// `setMirrorPlane`.
    pub fn set_mirror_plane(&mut self, point: V3, normal: V3) {
        self.plane_point = point;
        self.plane_normal = normal;
    }

    /// `getTransform`: the mirror in the plane.
    #[must_use]
    pub fn get_transform(&self) -> Affine {
        Affine::mirroring(self.plane_point, self.plane_normal)
    }

    /// `calculateFaceAssociation`: for each face of the first occurrence, the face
    /// of the pattern at its mirror image. True when every face of the pattern is
    /// associated.
    pub fn calculate_face_association(&mut self, k: &dyn Kernel) -> bool {
        let Some(first) = self.pattern.occurrences.first() else {
            return false;
        };
        let occ_faces = first.get_faces();
        let mut remaining: Vec<usize> = self.pattern.base.faces.clone();
        remaining.retain(|f| !occ_faces.contains(f));
        let m = self.get_transform();
        for &face in &occ_faces {
            let mut assoc = vec![face];
            let p = m.point(k.face_point(face));
            let q = k
                .face_vertices(face)
                .first()
                .map(|v| m.point(k.vertex_position(*v)));
            let hit = remaining.iter().copied().find(|g| {
                k.check_position_on_face(p, *g)
                    && q.is_none_or(|q| k.face_point_distance(*g, q) < 1e-6)
            });
            if let Some(g) = hit {
                assoc.push(g);
                remaining.retain(|f| *f != g);
            }
            self.pattern.face_association.push(assoc);
        }
        remaining.is_empty()
    }

    /// `parameterize`: with two occurrences, the plane half way between the first
    /// pair of associated faces whose centres differ.
    pub fn parameterize(&mut self, k: &dyn Kernel) -> bool {
        if self.pattern.occurrences.len() != 2 {
            return false;
        }
        for assoc in &self.pattern.face_association {
            if assoc.len() != 2 {
                continue;
            }
            let a = face_center(k, assoc[0]);
            let d = crate::recognition_geometry::sub(face_center(k, assoc[1]), a);
            if !crate::recognition_geometry::is_zero_length(d, EQUAL_VECTOR) {
                self.plane_point = add(a, scale(d, 0.5));
                self.plane_normal = normalize(d);
                return true;
            }
        }
        false
    }
}

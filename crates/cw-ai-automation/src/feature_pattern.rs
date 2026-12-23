//! The pattern features of the validation library (§11.3): a pattern's occurrences,
//! each a set of recognised features, and the rectangular pattern that places them
//! on a grid.

use crate::found_feature::FoundFeature;
use crate::fr_feature::{FrFeature, types};
use crate::recognition_geometry::{Kernel, V3, add, face_center, points_equal, scale};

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

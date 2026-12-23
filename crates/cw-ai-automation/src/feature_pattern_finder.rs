//! The pattern finders of the recogniser (§11.3): they group the recognised
//! features that compare equal, look for grids of their profile centres, and replace
//! each grid's features with one pattern of them.

use std::cmp::Ordering;

use crate::feature_hole::hole_types;
use crate::feature_pattern::{FeatureRectangularPattern, PatternOccurrence};
use crate::found_feature::FoundFeature;
use crate::recognition_geometry::{
    EQUAL_POINT, Kernel, V3, add, antiparallel, biparallel, cross, dot, equivalent_double_values,
    length, normalize, points_equal, scale, sub,
};

/// A feature's identity in the feature list: its type code and id.
pub type FeatureKey = (i32, i32);

/// The identity of `f`.
#[must_use]
pub fn key_of(f: &FoundFeature) -> FeatureKey {
    (f.base().feature_type, f.base().id)
}

/// A profile centre of a grouped feature.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PatternPoint {
    /// The point.
    pub point: V3,
    /// The feature it belongs to.
    pub feature: FeatureKey,
}

/// Features that compare equal, under the first of them, with their points.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureGroup {
    /// The index in the feature list of the group's first feature.
    pub key: usize,
    /// The points of the group's features, in feature-list order.
    pub points: Vec<PatternPoint>,
}

/// Groups `features` by their own comparison, ordered as the comparison orders the
/// groups' first features. A simple through hole that runs against its group's
/// first hole is turned round first: its centre moves to its far end and its
/// direction reverses.
pub fn group_features(features: &mut [FoundFeature]) -> Vec<FeatureGroup> {
    let mut groups: Vec<FeatureGroup> = Vec::new();
    for idx in 0..features.len() {
        let pos = groups
            .iter()
            .position(|g| features[g.key].compare(&features[idx]) != Ordering::Less)
            .unwrap_or(groups.len());
        let found = pos < groups.len()
            && features[idx].compare(&features[groups[pos].key]) != Ordering::Less;
        if !found {
            let point = PatternPoint {
                point: features[idx].base().profile_center,
                feature: key_of(&features[idx]),
            };
            groups.insert(
                pos,
                FeatureGroup {
                    key: idx,
                    points: vec![point],
                },
            );
            continue;
        }
        let mut c = features[idx].base().profile_center;
        let key_direction = match &features[groups[pos].key] {
            FoundFeature::Hole(h) => Some(h.direction),
            _ => None,
        };
        if let (FoundFeature::Hole(h), Some(kd)) = (&mut features[idx], key_direction)
            && h.hole_type == hole_types::SIMPLE
            && h.is_through_all()
            && antiparallel(h.direction, kd, 1e-6)
        {
            c = add(c, scale(h.direction, h.depth));
            h.center = c;
            h.direction = scale(h.direction, -1.0);
        }
        let point = PatternPoint {
            point: c,
            feature: key_of(&features[idx]),
        };
        groups[pos].points.push(point);
    }
    groups
}

/// The rectangular pattern finder.
#[derive(Clone, Debug, Default)]
pub struct RectangularPatternFinder {
    /// The points of the group being searched.
    pub points: Vec<PatternPoint>,
    /// Whether only two-by-two grids are accepted.
    pub two_by_two: bool,
}

/// The nearest point from `root` along `dir` either way, and the farthest point
/// against `dir`: the spacing, and the root to move to. `None` when no point lies
/// along `dir`.
fn spacing_along(points: &[PatternPoint], root: V3, dir: V3) -> Option<(f64, Option<V3>)> {
    let mut spacing = f64::from(i32::MAX);
    let mut far = None;
    let mut best = 0.0;
    for p in points {
        if points_equal(p.point, root, EQUAL_POINT) {
            continue;
        }
        let d = sub(p.point, root);
        if !biparallel(dir, d, 1e-6) {
            continue;
        }
        let len = length(d);
        if len < spacing {
            spacing = len;
        }
        if antiparallel(dir, d, 1e-6) && len > best {
            far = Some(p.point);
            best = len;
        }
    }
    (spacing < f64::from(i32::MAX)).then_some((spacing, far))
}

impl RectangularPatternFinder {
    /// A finder for patterns of more than two steps in a direction.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The grid the pattern's root, directions and spacings lay over the points: the
    /// counts along each direction, and the points on the grid, row by row.
    pub fn grid(&self, pat: &FeatureRectangularPattern) -> (i32, i32, Vec<PatternPoint>) {
        let n = i32::try_from(self.points.len()).unwrap_or(i32::MAX);
        let (mut cu, mut cv) = (n, n);
        let mut on_grid: Vec<((i32, i32), PatternPoint)> = Vec::new();
        let mut i = 0;
        while i < cu {
            let mut j = 0;
            while j < cv {
                let at = add(
                    add(
                        pat.root,
                        scale(pat.direction_u, f64::from(i) * pat.spacing_u),
                    ),
                    scale(pat.direction_v, f64::from(j) * pat.spacing_v),
                );
                let hit = self
                    .points
                    .iter()
                    .find(|p| points_equal(p.point, at, EQUAL_POINT));
                if let Some(p) = hit
                    && !on_grid.iter().any(|(k, _)| *k == (i, j))
                {
                    on_grid.push(((i, j), *p));
                }
                if equivalent_double_values(pat.spacing_v, 0.0) {
                    cv = 1;
                    if hit.is_none() {
                        cu = i;
                    }
                    break;
                }
                if hit.is_none() {
                    if j < 2 {
                        cu = i;
                    } else {
                        cv = j;
                    }
                    break;
                }
                j += 1;
            }
            i += 1;
        }
        let mut members = Vec::new();
        for j in 0..cv {
            for i in 0..cu {
                if let Some((_, p)) = on_grid.iter().find(|(k, _)| *k == (i, j)) {
                    members.push(*p);
                }
            }
        }
        (cu, cv, members)
    }

    /// Searches each group of `features` for grids and replaces each accepted grid's
    /// features with a rectangular pattern of them.
    pub fn run(&mut self, k: &dyn Kernel, features: &mut Vec<FoundFeature>) -> bool {
        if features.len() <= 2 {
            return false;
        }
        let groups = group_features(features);
        for group in groups {
            self.points = group.points;
            while self.points.len() > 2 {
                if !self.search_once(k, features) {
                    break;
                }
            }
            self.points.clear();
        }
        true
    }

    /// One grid search over the current points; false when the search stops.
    fn search_once(&mut self, k: &dyn Kernel, features: &mut Vec<FoundFeature>) -> bool {
        let mut root = self.points[0].point;
        let mut u = [0.0; 3];
        let mut v = [0.0; 3];
        let mut no_v = false;
        let mut found_v = false;
        'scan: for (a, p) in self.points.iter().enumerate() {
            if points_equal(p.point, root, EQUAL_POINT) {
                continue;
            }
            u = normalize(sub(p.point, root));
            no_v = true;
            for q in &self.points[a + 1..] {
                if points_equal(q.point, root, EQUAL_POINT) {
                    continue;
                }
                let w = normalize(sub(q.point, root));
                if dot(w, u).abs() < 1e-6 {
                    v = w;
                    no_v = false;
                    found_v = true;
                    break 'scan;
                }
            }
        }
        if !found_v && !no_v {
            return false;
        }
        let Some((spacing_u, far)) = spacing_along(&self.points, root, u) else {
            return false;
        };
        if let Some(f) = far {
            root = f;
        }
        let spacing_v;
        if no_v {
            let n = if biparallel([0.0, 0.0, 1.0], u, 1e-6) {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 0.0, 1.0]
            };
            v = normalize(cross(u, n));
            spacing_v = 0.0;
        } else {
            let Some((s, far)) = spacing_along(&self.points, root, v) else {
                return false;
            };
            spacing_v = s;
            if let Some(f) = far {
                root = f;
            }
        }
        let mut pat = FeatureRectangularPattern::new();
        pat.root = root;
        pat.direction_u = u;
        pat.direction_v = v;
        pat.spacing_u = spacing_u;
        pat.spacing_v = spacing_v;
        let (cu, cv, members) = self.grid(&pat);
        if members.is_empty() {
            return false;
        }
        let shape_ok = if self.two_by_two {
            cu == 2 && cv == 2
        } else {
            cu > 2 || cv > 2
        };
        if !shape_ok {
            return false;
        }
        pat.count_u = cu;
        pat.count_v = cv;
        let insert_at = features
            .iter()
            .position(|f| key_of(f) == members[0].feature)
            .unwrap_or(features.len());
        for m in &members {
            let Some(feature) = features.iter().find(|f| key_of(f) == m.feature).cloned() else {
                continue;
            };
            let mut occ = PatternOccurrence::new(feature.base().id);
            occ.add_feature(feature);
            if points_equal(m.point, root, EQUAL_POINT) {
                pat.root = occ.get_profile_center(k);
            }
            pat.pattern.add_occurrence(occ);
            if let Some(i) = self.points.iter().position(|p| p == m) {
                self.points.remove(i);
            }
        }
        if !pat.calculate_face_association(k) {
            return false;
        }
        features.insert(insert_at, FoundFeature::RectangularPattern(Box::new(pat)));
        features.retain(|f| !members.iter().any(|m| m.feature == key_of(f)));
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::feature_hole::FeatureHole;
    use crate::recognition_testkit::TableKernel;

    /// A hole of `diameter` whose one face sits at `at`.
    fn hole(k: &mut TableKernel, at: V3, diameter: f64) -> FoundFeature {
        let e = k.line(at, at);
        let f = k.face(1, &[e]);
        k.faces[f].point = at;
        k.faces[f].extent = Some((at, at));
        let mut h = FeatureHole::new();
        h.base.add_face(f, 101);
        h.base.profile_center = at;
        h.direction = [0.0, 0.0, 1.0];
        h.diameter = diameter;
        FoundFeature::Hole(h)
    }

    #[test]
    fn three_equal_holes_in_a_row_become_one_pattern() {
        let mut k = TableKernel::default();
        let mut features: Vec<FoundFeature> = (0..3)
            .map(|i| hole(&mut k, [f64::from(i), 0.0, 0.0], 0.5))
            .collect();
        let mut finder = RectangularPatternFinder::new();
        assert!(finder.run(&k, &mut features));
        assert_eq!(features.len(), 1);
        let FoundFeature::RectangularPattern(p) = &features[0] else {
            panic!("expected a pattern");
        };
        assert_eq!((p.count_u, p.count_v), (3, 1));
        assert!(equivalent_double_values(p.spacing_u, 1.0));
        assert_eq!(p.pattern.occurrences.len(), 3);
        assert_eq!(p.pattern.face_association.len(), 1);
        assert_eq!(p.pattern.face_association[0].len(), 3);
    }

    #[test]
    fn holes_that_do_not_compare_equal_are_not_patterned() {
        let mut k = TableKernel::default();
        let mut features: Vec<FoundFeature> = (0..3)
            .map(|i| hole(&mut k, [f64::from(i), 0.0, 0.0], 0.5 + f64::from(i)))
            .collect();
        let groups = group_features(&mut features);
        assert_eq!(groups.len(), 3);
        RectangularPatternFinder::new().run(&k, &mut features);
        assert_eq!(features.len(), 3);
    }

    #[test]
    fn a_two_by_two_grid_needs_the_second_pass() {
        let mut k = TableKernel::default();
        let corners = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 3.0, 0.0],
            [2.0, 3.0, 0.0],
        ];
        let mut features: Vec<FoundFeature> =
            corners.iter().map(|c| hole(&mut k, *c, 0.5)).collect();
        let mut finder = RectangularPatternFinder::new();
        finder.run(&k, &mut features);
        assert_eq!(features.len(), 4);
        finder.two_by_two = true;
        finder.run(&k, &mut features);
        assert_eq!(features.len(), 1);
        let FoundFeature::RectangularPattern(p) = &features[0] else {
            panic!("expected a pattern");
        };
        assert_eq!((p.count_u, p.count_v), (2, 2));
        assert_eq!(p.pattern.occurrences.len(), 4);
    }

    #[test]
    fn an_opposed_through_hole_is_turned_round_into_its_group() {
        let mut k = TableKernel::default();
        let mut a = hole(&mut k, [0.0, 0.0, 0.0], 0.5);
        let mut b = hole(&mut k, [1.0, 0.0, 0.0], 0.5);
        if let (FoundFeature::Hole(ha), FoundFeature::Hole(hb)) = (&mut a, &mut b) {
            ha.depth = 2.0;
            hb.depth = 2.0;
            hb.direction = [0.0, 0.0, -1.0];
            hb.base.profile_center = [1.0, 0.0, 2.0];
        }
        let mut features = vec![a, b];
        let groups = group_features(&mut features);
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].points[1].point, [1.0, 0.0, 0.0]);
        let FoundFeature::Hole(hb) = &features[1] else {
            panic!()
        };
        assert_eq!(hb.direction, [0.0, 0.0, 1.0]);
    }
}

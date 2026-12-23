//! The pattern finders of the recogniser (§11.3): they group the recognised
//! features that compare equal, look for grids and circles of their profile
//! centres and for pairs either side of a plane, and replace each found set's
//! features with one pattern of them.

use std::cmp::Ordering;

use crate::feature_hole::hole_types;
use crate::feature_pattern::{
    FeatureCircularPattern, FeatureMirrorPattern, FeatureRectangularPattern, PatternOccurrence,
};
use crate::found_feature::FoundFeature;
use crate::fr_data::{ProfileData, compare_data_list};
use crate::recognition_geometry::{
    Affine, EQUAL_POINT, EQUAL_VECTOR, Kernel, V3, add, antiparallel, biparallel, cross, dot,
    equivalent_double_values, length, normalize, points_equal, scale, sub,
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

/// A grouped point the circular search works on.
#[derive(Clone, Debug, PartialEq)]
struct CircleRecord {
    /// The profile centre.
    point: V3,
    /// The feature it belongs to.
    feature: FeatureKey,
    /// The candidate circles through it.
    candidates: Vec<usize>,
    /// Whether it is already in a pattern.
    used: bool,
}

/// A candidate circle through grouped points.
#[derive(Clone, Debug, PartialEq)]
struct CircleCandidate {
    /// The centre.
    centre: V3,
    /// The radius.
    radius: f64,
    /// The unit axis.
    normal: V3,
    /// The points on it, in the order added.
    points: Vec<usize>,
    /// Whether no more points are to be added.
    closed: bool,
    /// The feature id pairs of the points on it.
    pairs: Vec<i32>,
    /// Whether a pattern was already made from it.
    done: bool,
}

/// The key of a pair of feature ids: the first id's low half over the second's.
fn pair_key(a: i32, b: i32) -> i32 {
    i32::from(a as i16).wrapping_mul(0x10000) + i32::from(b as i16)
}

/// The circular pattern finder.
#[derive(Clone, Debug, Default)]
pub struct CircularPatternFinder {
    records: Vec<CircleRecord>,
    candidates: Vec<CircleCandidate>,
}

impl CircularPatternFinder {
    /// A finder.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds record `r` to candidate `c`, with the id pairs it makes with the points
    /// already on it.
    fn add_point(&mut self, c: usize, r: usize) {
        let id = self.records[r].feature.1;
        let others: Vec<i32> = self.candidates[c]
            .points
            .iter()
            .map(|q| self.records[*q].feature.1)
            .collect();
        let cand = &mut self.candidates[c];
        for q in others {
            cand.pairs.push(pair_key(q, id));
            cand.pairs.push(pair_key(id, q));
        }
        cand.points.push(r);
        self.records[r].candidates.push(c);
    }

    /// The circle through records `a`, `b` and `c`, added as a candidate; none when
    /// the points are in a line.
    fn circle(&mut self, a: usize, b: usize, c: usize) -> bool {
        let (p0, p1, p2) = (
            self.records[a].point,
            self.records[b].point,
            self.records[c].point,
        );
        let u = sub(p1, p0);
        let w = sub(p2, p1);
        let (uu, ww, d) = (dot(u, u), dot(w, w), dot(u, w));
        let den = 2.0 * (d * d - uu * ww);
        if den.abs() <= 1e-10 {
            return false;
        }
        let centre = add(
            add(p0, scale(u, (2.0 * d * d + d * ww - uu * ww) / den)),
            scale(w, -(uu * d + uu * ww) / den),
        );
        self.candidates.push(CircleCandidate {
            centre,
            radius: length(sub(p0, centre)),
            normal: normalize(cross(u, w)),
            points: Vec::new(),
            closed: false,
            pairs: Vec::new(),
            done: false,
        });
        let i = self.candidates.len() - 1;
        for r in [a, b, c] {
            self.add_point(i, r);
        }
        true
    }

    /// Whether `p` lies on candidate `c`: in its plane and at its radius.
    fn on_circle(&self, c: usize, p: V3) -> bool {
        let cand = &self.candidates[c];
        let d = sub(p, cand.centre);
        dot(d, cand.normal).abs() <= 1e-10 && (length(d) - cand.radius).abs() <= 1e-10
    }

    /// The candidate order: more points first, then the smaller radius, then the
    /// later candidate.
    fn before(&self, a: usize, b: usize) -> bool {
        let (ca, cb) = (&self.candidates[a], &self.candidates[b]);
        let dr = ca.radius - cb.radius;
        ca.points.len() > cb.points.len()
            || (ca.points.len() == cb.points.len() && (dr < -1e-10 || (dr.abs() < 1e-10 && a > b)))
    }

    /// Puts candidate `c` into the ordered set `set`.
    fn insert_ordered(&self, set: &mut Vec<usize>, c: usize) {
        let at = set.partition_point(|x| self.before(*x, c));
        set.insert(at, c);
    }

    /// Searches each group of `features` for profile centres on a circle and
    /// replaces each accepted circle's features with a circular pattern of them,
    /// again while the list keeps shrinking.
    pub fn run(&mut self, k: &dyn Kernel, features: &mut Vec<FoundFeature>) -> bool {
        if features.len() <= 2 {
            return false;
        }
        let before = features.len();
        for group in group_features(features) {
            if group.points.len() > 2 {
                self.search_group(k, features, &group.points);
            }
        }
        if before != features.len() {
            self.run(k, features);
        }
        true
    }

    /// The circle search over one group's points.
    fn search_group(
        &mut self,
        k: &dyn Kernel,
        features: &mut Vec<FoundFeature>,
        pts: &[PatternPoint],
    ) {
        self.records = pts
            .iter()
            .map(|p| CircleRecord {
                point: p.point,
                feature: p.feature,
                candidates: Vec::new(),
                used: false,
            })
            .collect();
        self.candidates.clear();
        self.circle(0, 1, 2);
        let n = self.records.len();
        for at in 3..n {
            if self.records[at].used {
                continue;
            }
            let mut ids = std::collections::BTreeSet::new();
            let mut taken = false;
            for c in 0..self.candidates.len() {
                if !self.on_circle(c, self.records[at].point) {
                    continue;
                }
                if !self.candidates[c].closed {
                    self.add_point(c, at);
                    if self.candidates[c].points.len() > 3 && self.take_rest(k, features, at + 1, c)
                    {
                        self.candidates[c].done = true;
                        taken = true;
                        break;
                    }
                }
                ids.extend(self.candidates[c].pairs.iter().copied());
            }
            if taken {
                continue;
            }
            if self.candidates.len() < 10000 {
                for i in 0..at - 1 {
                    if self.records[i].used {
                        continue;
                    }
                    let id_i = self.records[i].feature.1;
                    for j in i + 1..at {
                        if self.records[j].used {
                            continue;
                        }
                        if !ids.contains(&pair_key(id_i, self.records[j].feature.1)) {
                            self.circle(at, i, j);
                        }
                    }
                }
            } else {
                let mut first = at - 1;
                while first > 0 && self.records[first].used {
                    first -= 1;
                }
                let second = (0..first).rev().find(|i| !self.records[*i].used);
                if let Some(second) = second {
                    self.circle(at, first, second);
                }
            }
        }
        let mut set = Vec::new();
        for c in 0..self.candidates.len() {
            if !self.candidates[c].done && self.candidates[c].points.len() > 2 {
                self.insert_ordered(&mut set, c);
            }
        }
        self.build(k, features, &mut set);
        self.records.clear();
        self.candidates.clear();
    }

    /// Adds every free point from `start` on that lies on candidate `c`, closes it,
    /// and builds patterns from it alone.
    fn take_rest(
        &mut self,
        k: &dyn Kernel,
        features: &mut Vec<FoundFeature>,
        start: usize,
        c: usize,
    ) -> bool {
        for r in start..self.records.len() {
            if !self.records[r].used && self.on_circle(c, self.records[r].point) {
                self.add_point(c, r);
            }
        }
        self.candidates[c].closed = true;
        self.build(k, features, &mut vec![c])
    }

    /// Builds patterns from the candidates of `set`, best first. A candidate of
    /// three points needs two equal spacings. The points of a candidate that sit
    /// at its nearest spacing from a neighbour are tried at that spacing, then at
    /// twice it, and what is left at twice it again.
    fn build(
        &mut self,
        k: &dyn Kernel,
        features: &mut Vec<FoundFeature>,
        set: &mut Vec<usize>,
    ) -> bool {
        let mut result = false;
        while let Some(&c) = set.first() {
            let cand = self.candidates[c].clone();
            let rel = |r: usize| sub(self.records[r].point, cand.centre);
            if cand.points.len() == 3 {
                let (a, b, d) = (cand.points[0], cand.points[1], cand.points[2]);
                let d0 = dot(rel(a), rel(b));
                let d1 = dot(rel(a), rel(d));
                let d2 = dot(rel(b), rel(d));
                if (d0 - d1).abs() > 1e-6 && (d1 - d2).abs() > 1e-6 && (d0 - d2).abs() > 1e-6 {
                    set.retain(|x| *x != c);
                    continue;
                }
            }
            let mut best = -2_147_483_647.0;
            let mut pairs: Vec<(usize, usize)> = Vec::new();
            let mut count: std::collections::BTreeMap<usize, i32> =
                std::collections::BTreeMap::new();
            for (i, &a) in cand.points.iter().enumerate() {
                for &b in &cand.points[i + 1..] {
                    let d = dot(rel(a), rel(b));
                    if d - best > 1e-6 {
                        pairs = vec![(a, b)];
                        count.clear();
                        count.insert(a, 1);
                        count.insert(b, 1);
                        best = d;
                    } else if (d - best).abs() < 1e-6 {
                        pairs.push((a, b));
                        *count.entry(a).or_insert(0) += 1;
                        *count.entry(b).or_insert(0) += 1;
                    }
                }
            }
            let mut members: std::collections::BTreeSet<usize> = std::collections::BTreeSet::new();
            for (&r, &n) in &count {
                let linked = n == 1
                    && pairs.iter().any(|&(a, b)| {
                        (a == r && count.get(&b).is_some_and(|m| *m >= 2))
                            || (b == r && count.get(&a).is_some_and(|m| *m >= 2))
                    });
                if n == 2 || linked {
                    members.insert(r);
                }
            }
            let full = !count.values().any(|n| *n == 1);
            let step = (best / (cand.radius * cand.radius)).acos();
            let mut q = members.clone();
            if self.instances(features, &mut q, c, step) {
                self.make_pattern(k, features, set, c, &q, full, step);
            } else {
                let mut q = members.clone();
                if self.instances(features, &mut q, c, step + step) {
                    self.make_pattern(k, features, set, c, &q, full, step + step);
                    let mut rest: std::collections::BTreeSet<usize> =
                        members.difference(&q).copied().collect();
                    if self.instances(features, &mut rest, c, step + step) {
                        self.make_pattern(k, features, set, c, &rest, full, step + step);
                    }
                }
            }
            result = true;
            set.retain(|x| *x != c);
        }
        result
    }

    /// The profile of the extrude a record belongs to.
    fn profile_of(features: &[FoundFeature], key: FeatureKey) -> Vec<ProfileData> {
        match features.iter().find(|f| key_of(f) == key) {
            Some(FoundFeature::Extrude(e)) => e.profile.clone(),
            _ => Vec::new(),
        }
    }

    /// Whether the records of `q` are instances of one another by turns of `step`
    /// about candidate `c`. Only extrudes are checked: their profiles must move onto
    /// one another. `q` is narrowed to the instances found.
    fn instances(
        &self,
        features: &[FoundFeature],
        q: &mut std::collections::BTreeSet<usize>,
        c: usize,
        step: f64,
    ) -> bool {
        if q.len() < 3 {
            return false;
        }
        let Some(&first) = q.first() else {
            return false;
        };
        let key = self.records[first].feature;
        if !matches!(
            features.iter().find(|f| key_of(f) == key),
            Some(FoundFeature::Extrude(_))
        ) {
            return true;
        }
        let profile = Self::profile_of(features, key);
        let cand = &self.candidates[c];
        let mut found = std::collections::BTreeSet::from([first]);
        let mut a = step;
        loop {
            let m = Affine::rotation(a, cand.normal, cand.centre);
            let at = m.point(self.records[first].point);
            let mut hit = false;
            for &r in q.iter().skip(1) {
                if found.contains(&r) {
                    continue;
                }
                if points_equal(self.records[r].point, at, EQUAL_POINT)
                    && compare_data_list(
                        &profile,
                        &Self::profile_of(features, self.records[r].feature),
                        &m,
                    )
                {
                    found.insert(r);
                    hit = true;
                    break;
                }
            }
            if found.len() == q.len() {
                break;
            }
            a = if a <= 0.0 { a - step } else { a + step };
            if a - std::f64::consts::TAU > -1e-6 || (a > 0.0 && !hit) {
                a = -step;
                continue;
            }
            if a + std::f64::consts::TAU < 1e-6 || (a < 0.0 && !hit) {
                break;
            }
        }
        if found.len() == 1 {
            q.remove(&first);
            return self.instances(features, q, c, step);
        }
        *q = found;
        q.len() > 2
    }

    /// Makes a circular pattern of the records of `q` on candidate `c`, takes them
    /// off every other candidate, and replaces their features with it.
    #[allow(clippy::too_many_arguments)]
    fn make_pattern(
        &mut self,
        k: &dyn Kernel,
        features: &mut Vec<FoundFeature>,
        set: &mut Vec<usize>,
        c: usize,
        q: &std::collections::BTreeSet<usize>,
        full: bool,
        step: f64,
    ) {
        let cand = self.candidates[c].clone();
        let mut pat = FeatureCircularPattern::new();
        pat.set_circle_data(cand.radius, cand.centre, cand.normal);
        pat.unit_count = i32::try_from(q.len()).unwrap_or(i32::MAX);
        pat.full = full;
        pat.unit_angle = step;
        pat.pattern.base.profile_center = cand.centre;
        if !pat.full {
            pat.angle = f64::from(pat.unit_count - 1) * step;
        }
        let first_key = q.first().map(|r| self.records[*r].feature);
        let insert_at = features
            .iter()
            .position(|f| Some(key_of(f)) == first_key)
            .unwrap_or(features.len());
        let mut members = Vec::new();
        for &r in q {
            for other in self.records[r].candidates.clone() {
                if other == c {
                    continue;
                }
                let was = set.iter().position(|x| *x == other);
                if let Some(i) = was {
                    set.remove(i);
                }
                self.candidates[other].points.retain(|p| *p != r);
                if was.is_some() && self.candidates[other].points.len() > 2 {
                    self.insert_ordered(set, other);
                }
            }
            self.records[r].candidates.clear();
            self.records[r].used = true;
            let key = self.records[r].feature;
            if let Some(feature) = features.iter().find(|f| key_of(f) == key).cloned() {
                let mut occ = PatternOccurrence::new(feature.base().id);
                occ.add_feature(feature);
                pat.pattern.add_occurrence(occ);
            }
            members.push(key);
        }
        order_occurrences(k, &mut pat);
        pat.calculate_face_association(k);
        features.insert(insert_at, FoundFeature::CircularPattern(Box::new(pat)));
        features.retain(|f| !members.contains(&key_of(f)));
    }
}

/// Orders a circular pattern's occurrences round the circle from the first: on by
/// a unit angle while an occurrence is there, then back from the first. When the
/// first has no neighbour ahead, the axis is turned round once.
pub fn order_occurrences(k: &dyn Kernel, pat: &mut FeatureCircularPattern) {
    let mut rest = std::mem::take(&mut pat.pattern.occurrences);
    if rest.is_empty() {
        return;
    }
    let mut order = std::collections::VecDeque::from([rest.remove(0)]);
    let mut m = Affine::rotation(pat.unit_angle, pat.normal, pat.center);
    let mut forward = true;
    let mut may_turn = true;
    while !rest.is_empty() {
        if forward {
            let at = m.point(order.back().map_or([0.0; 3], |o| o.get_profile_center(k)));
            forward = false;
            if let Some(i) = rest
                .iter()
                .position(|o| points_equal(o.get_profile_center(k), at, EQUAL_POINT))
            {
                order.push_back(rest.remove(i));
                forward = true;
                continue;
            }
        } else {
            let at = m
                .inverse()
                .point(order.front().map_or([0.0; 3], |o| o.get_profile_center(k)));
            let Some(i) = rest
                .iter()
                .position(|o| points_equal(o.get_profile_center(k), at, EQUAL_POINT))
            else {
                break;
            };
            order.push_front(rest.remove(i));
        }
        if order.len() == 1 && may_turn {
            forward = true;
            m = m.inverse();
            let (r, c, n) = (pat.radius, pat.center, pat.normal);
            pat.set_circle_data(r, c, scale(n, -1.0));
            may_turn = false;
        }
    }
    rest.extend(order);
    pat.pattern.occurrences = rest;
}

/// The mirror pattern finder.
#[derive(Clone, Copy, Debug, Default)]
pub struct MirrorPatternFinder;

impl MirrorPatternFinder {
    /// A finder.
    #[must_use]
    pub fn new() -> Self {
        Self
    }

    /// The group of `f` among `groups`: an equal key for features other than
    /// extrudes and holes, else the first key `f` mirrors.
    fn lookup(
        features: &[FoundFeature],
        groups: &[(FeatureKey, Vec<FeatureKey>)],
        f: &FoundFeature,
    ) -> Option<usize> {
        let find = |key: FeatureKey| features.iter().find(|x| key_of(x) == key);
        if !matches!(f, FoundFeature::Extrude(_) | FoundFeature::Hole(_)) {
            let pos = groups
                .iter()
                .position(|(g, _)| find(*g).is_some_and(|g| g.compare(f) != Ordering::Less));
            if let Some(i) = pos
                && find(groups[i].0).is_some_and(|g| f.compare(g) != Ordering::Less)
            {
                return Some(i);
            }
        }
        groups.iter().position(|(g, _)| match (find(*g), f) {
            (Some(FoundFeature::Extrude(a)), FoundFeature::Extrude(b)) => a.is_mirror_to_feature(b),
            (Some(FoundFeature::Hole(a)), FoundFeature::Hole(b)) => a.is_mirror_to_feature(b),
            _ => false,
        })
    }

    /// Groups `features` for the mirror search, the groups ordered as their first
    /// features compare. A feature that starts a group whose first feature compares
    /// equal to an existing group's is left out.
    fn group(features: &[FoundFeature]) -> Vec<(FeatureKey, Vec<FeatureKey>)> {
        let mut groups: Vec<(FeatureKey, Vec<FeatureKey>)> = Vec::new();
        for f in features {
            if let Some(i) = Self::lookup(features, &groups, f) {
                groups[i].1.push(key_of(f));
                continue;
            }
            let find = |key: FeatureKey| features.iter().find(|x| key_of(x) == key);
            let pos = groups
                .iter()
                .position(|(g, _)| find(*g).is_some_and(|g| g.compare(f) != Ordering::Less))
                .unwrap_or(groups.len());
            let equal = pos < groups.len()
                && find(groups[pos].0).is_some_and(|g| f.compare(g) != Ordering::Less);
            if !equal {
                groups.insert(pos, (key_of(f), vec![key_of(f)]));
            }
        }
        groups
    }

    /// Makes a mirror pattern of `a` and `b` when they sit either side of a plane
    /// square to an axis: holes always, extrudes when their profiles mirror onto
    /// each other. The plane passes half way between the features' mid points.
    fn pair(
        k: &dyn Kernel,
        features: &mut Vec<FoundFeature>,
        a: FeatureKey,
        b: FeatureKey,
    ) -> bool {
        let (Some(fa), Some(fb)) = (
            features.iter().find(|x| key_of(x) == a).cloned(),
            features.iter().find(|x| key_of(x) == b).cloned(),
        ) else {
            return false;
        };
        let (pa, pb) = (fa.base().profile_center, fb.base().profile_center);
        let d = sub(pa, pb);
        if length(d) <= EQUAL_VECTOR {
            return false;
        }
        let mut point = add(pb, scale(d, 0.5));
        let axis_aligned = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
            .iter()
            .any(|axis| biparallel(d, *axis, 1e-6));
        if !axis_aligned {
            return false;
        }
        let normal = normalize(d);
        let mid = |p: V3, dir: V3, len: f64| add(p, scale(normalize(dir), len * 0.5));
        match (&fa, &fb) {
            (FoundFeature::Hole(ha), FoundFeature::Hole(hb)) => {
                point = add(
                    mid(pb, hb.direction, hb.depth),
                    mid(pa, ha.direction, ha.depth),
                );
            }
            (FoundFeature::Extrude(ea), FoundFeature::Extrude(eb)) => {
                let m = Affine::mirroring(point, d);
                if !compare_data_list(&ea.profile, &eb.profile, &m) {
                    return false;
                }
                point = add(
                    mid(pb, eb.direction, eb.distance),
                    mid(pa, ea.direction, ea.distance),
                );
            }
            _ => return false,
        }
        point = scale(point, 0.5);
        let mut pat = FeatureMirrorPattern::new();
        pat.set_mirror_plane(point, normal);
        for f in [fa, fb] {
            let mut occ = PatternOccurrence::new(f.base().id);
            occ.add_feature(f);
            pat.pattern.add_occurrence(occ);
        }
        if !pat.calculate_face_association(k) {
            return false;
        }
        let at = features
            .iter()
            .position(|x| key_of(x) == b)
            .unwrap_or(features.len());
        features.insert(at, FoundFeature::MirrorPattern(Box::new(pat)));
        features.retain(|x| key_of(x) != a && key_of(x) != b);
        true
    }

    /// Pairs the features of each group into mirror patterns: each first feature
    /// with the first later one it mirrors, or else is dropped from the search.
    pub fn run(&self, k: &dyn Kernel, features: &mut Vec<FoundFeature>) -> bool {
        for (_, mut list) in Self::group(features) {
            while list.len() > 1 {
                let a = list[0];
                let partner = list[1..]
                    .iter()
                    .copied()
                    .find(|b| Self::pair(k, features, a, *b));
                list.retain(|x| *x != a && Some(*x) != partner);
            }
        }
        true
    }
}

/// `searchPatterns`: the rectangular, circular and mirror searches the target
/// types ask for, with a second rectangular pass for two-by-two grids.
pub fn search_patterns(k: &dyn Kernel, targets: &[i32], features: &mut Vec<FoundFeature>) {
    use crate::fr_feature::types;
    let mut rectangular = targets
        .contains(&types::RECTANGULAR_PATTERN)
        .then(RectangularPatternFinder::new);
    if let Some(r) = rectangular.as_mut() {
        r.run(k, features);
    }
    if targets.contains(&types::CIRCULAR_PATTERN) {
        CircularPatternFinder::new().run(k, features);
    }
    if let Some(r) = rectangular.as_mut() {
        r.two_by_two = true;
        r.run(k, features);
    }
    if targets.contains(&types::MIRROR_PATTERN) {
        MirrorPatternFinder::new().run(k, features);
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

    fn on_circle(r: f64, degrees: f64) -> V3 {
        let a = degrees.to_radians();
        [r * a.cos(), r * a.sin(), 0.0]
    }

    #[test]
    fn six_equal_holes_round_a_circle_become_one_full_pattern() {
        let mut k = TableKernel::default();
        let mut features: Vec<FoundFeature> = [0.0, 60.0, 120.0, 180.0, 240.0, 300.0]
            .iter()
            .map(|d| hole(&mut k, on_circle(2.0, *d), 0.5))
            .collect();
        assert!(CircularPatternFinder::new().run(&k, &mut features));
        assert_eq!(features.len(), 1);
        let FoundFeature::CircularPattern(p) = &features[0] else {
            panic!("expected a circular pattern");
        };
        assert_eq!(p.unit_count, 6);
        assert!(p.full);
        assert!(equivalent_double_values(p.unit_angle, 60f64.to_radians()));
        assert!(equivalent_double_values(p.radius, 2.0));
        assert!(points_equal(p.center, [0.0; 3], 1e-9));
        assert_eq!(p.pattern.occurrences.len(), 6);
        let step = Affine::rotation(p.unit_angle, p.normal, p.center);
        for w in p.pattern.occurrences.windows(2) {
            let next = step.point(w[0].get_profile_center(&k));
            assert!(points_equal(next, w[1].get_profile_center(&k), 1e-9));
        }
    }

    #[test]
    fn holes_over_a_quarter_turn_make_an_open_pattern_spanning_it() {
        let mut k = TableKernel::default();
        let mut features: Vec<FoundFeature> = [0.0, 30.0, 60.0, 90.0]
            .iter()
            .map(|d| hole(&mut k, on_circle(2.0, *d), 0.5))
            .collect();
        CircularPatternFinder::new().run(&k, &mut features);
        assert_eq!(features.len(), 1);
        let FoundFeature::CircularPattern(p) = &features[0] else {
            panic!("expected a circular pattern");
        };
        assert_eq!(p.unit_count, 4);
        assert!(!p.full);
        assert!(equivalent_double_values(p.angle, 90f64.to_radians()));
    }

    #[test]
    fn three_unevenly_spaced_holes_on_a_circle_are_left_alone() {
        let mut k = TableKernel::default();
        let mut features: Vec<FoundFeature> = [0.0, 40.0, 130.0]
            .iter()
            .map(|d| hole(&mut k, on_circle(2.0, *d), 0.5))
            .collect();
        CircularPatternFinder::new().run(&k, &mut features);
        assert_eq!(features.len(), 3);
    }

    #[test]
    fn two_equal_holes_either_side_of_a_plane_become_a_mirror_pattern() {
        let mut k = TableKernel::default();
        let mut features = vec![
            hole(&mut k, [-3.0, 1.0, 0.0], 0.5),
            hole(&mut k, [3.0, 1.0, 0.0], 0.5),
        ];
        assert!(MirrorPatternFinder::new().run(&k, &mut features));
        assert_eq!(features.len(), 1);
        let FoundFeature::MirrorPattern(p) = &features[0] else {
            panic!("expected a mirror pattern");
        };
        assert!(points_equal(p.plane_point, [0.0, 1.0, 0.0], 1e-9));
        assert!(biparallel(p.plane_normal, [1.0, 0.0, 0.0], 1e-9));
        assert_eq!(p.pattern.occurrences.len(), 2);
    }

    #[test]
    fn holes_offset_off_every_axis_are_not_mirrored() {
        let mut k = TableKernel::default();
        let mut features = vec![
            hole(&mut k, [-3.0, 0.0, 0.0], 0.5),
            hole(&mut k, [3.0, 2.0, 0.0], 0.5),
        ];
        MirrorPatternFinder::new().run(&k, &mut features);
        assert_eq!(features.len(), 2);
    }

    #[test]
    fn the_pattern_search_runs_only_the_targeted_finders() {
        let mut k = TableKernel::default();
        let corners = [
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [0.0, 3.0, 0.0],
            [2.0, 3.0, 0.0],
        ];
        let mut features: Vec<FoundFeature> =
            corners.iter().map(|c| hole(&mut k, *c, 0.5)).collect();
        search_patterns(
            &k,
            &[crate::fr_feature::types::MIRROR_PATTERN],
            &mut features,
        );
        assert_eq!(features.len(), 2);
        assert!(
            features
                .iter()
                .all(|f| matches!(f, FoundFeature::MirrorPattern(_)))
        );
        let mut features: Vec<FoundFeature> =
            corners.iter().map(|c| hole(&mut k, *c, 0.5)).collect();
        search_patterns(
            &k,
            &[crate::fr_feature::types::RECTANGULAR_PATTERN],
            &mut features,
        );
        assert_eq!(features.len(), 1);
        assert!(matches!(features[0], FoundFeature::RectangularPattern(_)));
    }
}

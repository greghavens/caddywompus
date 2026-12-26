//! Hole ordering, grouping by signature and the hole signature tree.
//!
//! The flat list is ordered by inclination, then azimuth, then top z, y and x (ascending,
//! tolerance 1e-9). Groups collect holes whose signatures match the group's first hole;
//! inside a group holes are ordered by their rounded direction and then by top z, y and x;
//! groups are ordered by their first hole like the flat list.

use std::cmp::Ordering;

use super::recognition::{FaceRef, Hole, HoleCode, HoleModel, RadialChange, Segment, SegmentKind};
use crate::additive::fea::format_f;
use crate::xml::Element;

/// Namespace of hole signatures.
pub const SIGNATURE_NAMESPACE: &str =
    "http://www.hsmworks.com/namespace/hsmworks/document/template";

/// Inclination of an axis from +Z (radians, 0..π).
#[must_use]
pub fn inclination(axis: [f64; 3]) -> f64 {
    let off = (axis[0] * axis[0] + axis[1] * axis[1]).sqrt();
    if off < 1e-5 {
        return if axis[2] < 0.0 {
            std::f64::consts::PI
        } else {
            0.0
        };
    }
    axis[2].clamp(-1.0, 1.0).acos()
}

/// Azimuth of an axis about Z (radians, −π excluded: values within 1e-9 of −π become π).
#[must_use]
pub fn azimuth(axis: [f64; 3]) -> f64 {
    let off = (axis[0] * axis[0] + axis[1] * axis[1]).sqrt();
    if off < 1e-5 {
        return 0.0;
    }
    let a = axis[1].atan2(axis[0]);
    if (a + std::f64::consts::PI).abs() <= 1e-9 {
        std::f64::consts::PI
    } else {
        a
    }
}

fn tol_cmp(a: f64, b: f64) -> Ordering {
    if a - b < -1e-9 {
        Ordering::Less
    } else if b - a < -1e-9 {
        Ordering::Greater
    } else {
        Ordering::Equal
    }
}

/// The flat-list order: inclination, azimuth, top z, y, x.
#[must_use]
pub fn compare_holes(a: &Hole, b: &Hole) -> Ordering {
    tol_cmp(inclination(a.normal), inclination(b.normal))
        .then_with(|| tol_cmp(azimuth(a.normal), azimuth(b.normal)))
        .then_with(|| tol_cmp(a.top[2], b.top[2]))
        .then_with(|| tol_cmp(a.top[1], b.top[1]))
        .then_with(|| tol_cmp(a.top[0], b.top[0]))
}

/// Sorts the flat hole list (`sortHoleSignatures`); ties keep their order.
pub fn sort_holes(holes: &mut [Hole]) {
    holes.sort_by(compare_holes);
}

#[allow(clippy::cast_possible_truncation)]
fn rounded_direction(h: &Hole) -> (i64, i64) {
    (
        (inclination(h.normal) * 10000.0).floor() as i64,
        (h.normal[1].atan2(h.normal[0]) * 10000.0).floor() as i64,
    )
}

const T: f64 = 1e-5;

fn within(a: f64, b: f64, t: f64) -> bool {
    let d = a - b;
    -t < d && d < t
}

fn segments_match(model: &dyn HoleModel, a: &Segment, b: &Segment) -> bool {
    if a.kind != b.kind {
        return false;
    }
    if a.codes.iter().any(|c| c.is_error()) || b.codes.iter().any(|c| c.is_error()) {
        return false;
    }
    for code in [HoleCode::WarningSplitFace, HoleCode::WarningFaceTooLarge] {
        if a.codes.contains(&code) != b.codes.contains(&code) {
            return false;
        }
    }
    let thread = |s: &Segment| -> Vec<String> {
        s.faces
            .iter()
            .filter_map(|f| model.thread_data(*f))
            .collect()
    };
    match a.kind {
        SegmentKind::Cylinder => {
            within(a.top_radius, b.top_radius, T / 2.0)
                && within(a.height(), b.height(), T)
                && thread(a) == thread(b)
        }
        SegmentKind::Cone => {
            within(a.top_radius, b.top_radius, T / 2.0)
                && within(a.bottom_radius, b.bottom_radius, T / 2.0)
                && within(a.height(), b.height(), T)
        }
        SegmentKind::Torus => {
            let (ma, ja, ta, sa) = a.torus.unwrap_or_default();
            let (mb, jb, tb, sb) = b.torus.unwrap_or_default();
            within(ma, mb, T) && within(ja, jb, T / 2.0) && within(ta, tb, T) && within(sa, sb, T)
        }
        SegmentKind::Flat => true,
    }
}

/// Whether two holes have matching signatures.
#[must_use]
pub fn holes_match(model: &dyn HoleModel, a: &Hole, b: &Hole) -> bool {
    if a.segments.is_empty() || b.segments.is_empty() || a.has_errors() || b.has_errors() {
        return false;
    }
    if a.segments.len() != b.segments.len()
        || a.hole_type != b.hole_type
        || a.segments.last().map(|s| s.kind) != b.segments.last().map(|s| s.kind)
    {
        return false;
    }
    let non_flat = |h: &'_ Hole| -> Vec<Segment> {
        h.segments
            .iter()
            .filter(|s| s.kind != SegmentKind::Flat)
            .cloned()
            .collect()
    };
    let (sa, sb) = (non_flat(a), non_flat(b));
    if sa.len() != sb.len() || !sa.iter().zip(&sb).all(|(x, y)| segments_match(model, x, y)) {
        return false;
    }
    (0..3).all(|i| (a.normal[i] - b.normal[i]).abs() <= 1e-9)
        && a.codes == b.codes
        && a.partial == b.partial
}

/// Groups holes given in builder order (`identifyHoleGroups`).
#[must_use]
pub fn group_holes(model: &dyn HoleModel, holes: Vec<Hole>) -> Vec<Vec<Hole>> {
    let mut groups: Vec<Vec<Hole>> = Vec::new();
    for h in holes {
        match groups.iter_mut().find(|g| holes_match(model, &g[0], &h)) {
            Some(g) => g.push(h),
            None => groups.push(vec![h]),
        }
    }
    for g in &mut groups {
        g.sort_by(|a, b| {
            tol_cmp(a.top[2], b.top[2])
                .then_with(|| tol_cmp(a.top[1], b.top[1]))
                .then_with(|| tol_cmp(a.top[0], b.top[0]))
        });
        g.sort_by_key(rounded_direction);
    }
    groups.sort_by(|a, b| compare_holes(&a[0], &b[0]));
    groups
}

fn dim(name: &str, value: f64) -> Element {
    Element::new(name)
        .attr("type", "Exact")
        .attr("value", format_f(value))
}

fn radial(r: RadialChange) -> &'static str {
    match r {
        RadialChange::Constant => "Constant",
        RadialChange::Increasing => "Increasing",
        RadialChange::Decreasing => "Decreasing",
    }
}

fn colour_of(model: &dyn HoleModel, faces: &[FaceRef]) -> Option<u32> {
    let mut colours: Vec<u32> = faces.iter().filter_map(|f| model.colour(*f)).collect();
    if colours.len() != faces.len() {
        return None;
    }
    colours.dedup();
    (colours.len() == 1).then(|| colours[0])
}

/// The signature tree of a hole (`getHoleSignatureXML`), lengths in millimetres.
#[must_use]
pub fn signature(model: &dyn HoleModel, h: &Hole) -> Element {
    let mut root = Element::new("holeSignature")
        .attr("version", "19")
        .attr("tolerance", format_f(0.005))
        .attr(
            "holeType",
            if h.hole_type == 0 { "blind" } else { "through" },
        );
    root.namespace = Some(SIGNATURE_NAMESPACE.to_string());
    for s in &h.segments {
        let type_name = match s.kind {
            SegmentKind::Cylinder => "Cylinder",
            SegmentKind::Cone => "Cone",
            SegmentKind::Flat => "Flat",
            SegmentKind::Torus => "Torus",
        };
        let mut e = Element::new("segment").attr("type", type_name);
        if let Some(c) = colour_of(model, &s.faces) {
            e = e.attr("color", c.to_string());
        }
        e = e
            .attr("filletType", "None")
            .attr("segmentId", s.id.to_string());
        match s.kind {
            SegmentKind::Cylinder => {
                e = e
                    .attr("radiusMatchingType", "Geometry")
                    .attr("heightMatchingType", "Geometry")
                    .attr("threadMatchingType", "Geometry")
                    .child(dim("radius", s.top_radius))
                    .child(dim("height", s.height()));
                let threads: Vec<String> = s
                    .faces
                    .iter()
                    .filter_map(|f| model.thread_data(*f))
                    .collect();
                if let Some(t) = threads.first() {
                    e = e.child(Element::new("threadData").with_text(t.clone()));
                }
                e = e.child(dim("fullHeight", s.height()));
                if !threads.is_empty() {
                    e = e.child(dim("threadDepth", s.height()));
                }
            }
            SegmentKind::Cone => {
                e = e
                    .attr("radialChange", radial(s.radial_change))
                    .attr("definitionType", "TopRadiusBottomRadiusHeight")
                    .attr("matchingType", "Geometry")
                    .child(dim("topRadius", s.top_radius))
                    .child(dim("bottomRadius", s.bottom_radius))
                    .child(dim("height", s.height()))
                    .child(dim("halfAngle", s.half_angle()));
            }
            SegmentKind::Flat => {
                e = e
                    .attr("radialChange", radial(s.radial_change))
                    .child(dim("topRadius", s.top_radius))
                    .child(dim("bottomRadius", s.bottom_radius));
            }
            SegmentKind::Torus => {
                let (minor, major, top, sweep) = s.torus.unwrap_or_default();
                e = e
                    .attr("radialChange", radial(s.radial_change))
                    .attr("isConvex", if s.boss { "1" } else { "0" })
                    .attr("topAngle", format_f(top))
                    .attr("bottomAngle", format_f(top + sweep))
                    .attr("sweepAngle", format_f(sweep))
                    .child(dim("minorRadius", minor))
                    .child(dim("majorRadius", major))
                    .child(dim("topAngle", top))
                    .child(dim("sweepAngle", sweep));
            }
        }
        root = root.child(e);
    }
    root
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::holes::recognition::{EdgeConvexity as _E, HoleSurface, ModelLoop};
    use cw_math::{Point3, Vector3};

    struct Plain;
    impl HoleModel for Plain {
        fn faces(&self, _b: usize) -> Vec<FaceRef> {
            Vec::new()
        }
        fn surface(&self, _f: FaceRef) -> HoleSurface {
            HoleSurface::Other
        }
        fn loops(&self, _f: FaceRef) -> Vec<ModelLoop> {
            Vec::new()
        }
        fn point_on(&self, _f: FaceRef) -> Point3 {
            Point3::new(0.0, 0.0, 0.0)
        }
        fn normal_at(&self, _f: FaceRef, _p: Point3) -> Vector3 {
            Vector3::new(0.0, 0.0, 1.0)
        }
        fn thread_features(&self, _f: FaceRef) -> Vec<String> {
            Vec::new()
        }
        fn colour(&self, f: FaceRef) -> Option<u32> {
            (f < 10).then_some(0xFF00_00FF)
        }
    }

    fn cyl(id: u32, r: f64, top: [f64; 3], h: f64, n: [f64; 3]) -> Segment {
        Segment {
            kind: SegmentKind::Cylinder,
            faces: vec![1],
            top_radius: r,
            bottom_radius: r,
            top_point: top,
            bottom_point: [top[0] - n[0] * h, top[1] - n[1] * h, top[2] - n[2] * h],
            flat_normal: n,
            torus: None,
            radial_change: RadialChange::Constant,
            id,
            codes: Vec::new(),
            split: false,
            boss: false,
            ends: (1, 1),
        }
    }

    fn hole(top: [f64; 3], r: f64, n: [f64; 3]) -> Hole {
        Hole {
            body: 0,
            segments: vec![cyl(0, r, top, 10.0, n)],
            top,
            normal: n,
            hole_type: 1,
            codes: Vec::new(),
            partial: false,
        }
    }

    #[test]
    fn direction_angles() {
        assert_eq!(inclination([0.0, 0.0, 1.0]), 0.0);
        assert_eq!(inclination([0.0, 0.0, -1.0]), std::f64::consts::PI);
        assert!((inclination([1.0, 0.0, 0.0]) - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
        assert_eq!(azimuth([0.0, 0.0, 1.0]), 0.0);
        assert_eq!(azimuth([-1.0, -1e-12, 0.0]), std::f64::consts::PI);
        assert!((azimuth([0.0, 1.0, 0.0]) - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
    }

    #[test]
    fn flat_list_orders_by_direction_then_position() {
        let up = [0.0, 0.0, 1.0];
        let side = [1.0, 0.0, 0.0];
        let mut holes = vec![
            hole([5.0, 0.0, 0.0], 1.0, up),
            hole([0.0, 0.0, 3.0], 1.0, side),
            hole([0.0, 2.0, 0.0], 1.0, up),
            hole([0.0, 0.0, -1.0], 1.0, up),
        ];
        sort_holes(&mut holes);
        let tops: Vec<[f64; 3]> = holes.iter().map(|h| h.top).collect();
        assert_eq!(
            tops,
            vec![
                [0.0, 0.0, -1.0],
                [5.0, 0.0, 0.0],
                [0.0, 2.0, 0.0],
                [0.0, 0.0, 3.0]
            ]
        );
    }

    #[test]
    fn groups_collect_matching_holes_and_are_ordered() {
        let up = [0.0, 0.0, 1.0];
        let holes = vec![
            hole([9.0, 0.0, 0.0], 2.0, up),
            hole([1.0, 0.0, 0.0], 1.0, up),
            hole([3.0, 0.0, 0.0], 2.0 + 4e-6, up),
            hole([2.0, 0.0, 0.0], 2.0 + 6e-6, up),
            hole([0.0, 0.0, 0.0], 1.0, [0.0, 0.0, -1.0]),
        ];
        let groups = group_holes(&Plain, holes);
        let summary: Vec<Vec<f64>> = groups
            .iter()
            .map(|g| g.iter().map(|h| h.top[0]).collect())
            .collect();
        // 2 and 2+4e-6 match (|d| < 5e-6); 2+6e-6 does not; opposite axes never match.
        assert_eq!(
            summary,
            vec![vec![1.0], vec![2.0], vec![3.0, 9.0], vec![0.0]]
        );
        let mut err = hole([0.0, 0.0, 0.0], 1.0, up);
        err.codes.push(HoleCode::ErrorMissingFlatFace);
        assert!(!holes_match(&Plain, &err, &err.clone()));
    }

    #[test]
    fn signature_tree_lists_segments() {
        let h = hole([0.0, 0.0, 0.0], 2.5, [0.0, 0.0, 1.0]);
        let s = signature(&Plain, &h);
        assert_eq!(s.namespace.as_deref(), Some(SIGNATURE_NAMESPACE));
        assert_eq!(s.get("version"), Some("19"));
        assert_eq!(s.get("tolerance"), Some("0.005000"));
        assert_eq!(s.get("holeType"), Some("through"));
        let seg = &s.children[0];
        assert_eq!(seg.get("type"), Some("Cylinder"));
        assert_eq!(seg.get("color"), Some("4278190335"));
        assert_eq!(seg.get("segmentId"), Some("0"));
        let names: Vec<&str> = seg.children.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, vec!["radius", "height", "fullHeight"]);
        assert_eq!(seg.children[0].get("value"), Some("2.500000"));
        assert_eq!(seg.children[1].get("value"), Some("10.000000"));
        let _ = _E::Smooth;
    }
}

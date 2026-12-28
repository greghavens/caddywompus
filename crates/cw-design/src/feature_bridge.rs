//! Bodies from the feature layer's computes and the kernel's operations: a revolve and a
//! shell through `cw-features`, and moving, copying and scaling bodies through the
//! `cw-brep` transform.
//!
//! The feature layer computes in a component of its own: each build hands it the
//! profile or body it needs and takes back the topology it settles.

use cw_brep::{BRepBody, TemporaryBRepManager};
use cw_features::component::Component;
use cw_features::extent::ValueInput;
use cw_features::extrude::{ProfileGeometry, ProfileShape};
use cw_features::revolve::{
    RevolveAxis, RevolveFeatures, RevolveProfileItem, revolve_sketch_topology,
};
use cw_features::shell::{ShellFeatures, ShellInputEntity, add_shell, compute_shell};
use cw_math::{BoundingBox3, Matrix4, Point3, Vector3};
use cw_topology::{BodyId, FaceId, Topology};

use crate::geometry::{ProfileLoop, SketchPlane, SketchProfile, copy_body};

fn point(p: [f64; 3]) -> Point3 {
    Point3::new(p[0], p[1], p[2])
}

fn vector(v: [f64; 3]) -> Vector3 {
    Vector3::new(v[0], v[1], v[2])
}

/// A body holding a settled topology, its extent from its vertices.
pub(crate) fn body_of(topo: Topology) -> BRepBody {
    let mut body = BRepBody::new_empty();
    *body.topology_mut() = topo;
    let points: Vec<Point3> = body
        .vertices()
        .into_iter()
        .filter_map(|v| body.vertex(v).map(|v| v.point))
        .collect();
    if let Some(b) = BoundingBox3::from_points(&points) {
        body.set_bounding_box(b);
    }
    body
}

/// The face of a body a model point lies on: of the faces whose surface passes through
/// the point, the one whose vertices centre nearest it.
pub(crate) fn face_at(body: &BRepBody, p: [f64; 3]) -> Option<FaceId> {
    let p = point(p);
    let topo = body.topology();
    let centre = |f: FaceId| -> Option<Point3> {
        let face = body.face(f)?;
        let mut pts = Vec::new();
        for l in &face.loops {
            for c in &topo.loop_(*l)?.coedges {
                let e = topo.edge(topo.coedge(*c)?.edge)?;
                pts.push(topo.vertex(e.start)?.point);
            }
        }
        let n = pts.len();
        if n == 0 {
            return None;
        }
        #[allow(clippy::cast_precision_loss)]
        let k = 1.0 / n as f64;
        let s = pts.iter().fold(Vector3::new(0.0, 0.0, 0.0), |s, q| {
            s + Point3::ORIGIN.vector_to(*q)
        });
        Some(Point3::ORIGIN + s * k)
    };
    body.faces()
        .into_iter()
        .filter_map(|f| {
            let d = body.face(f)?.surface.distance_to(p);
            (d <= 1e-6).then_some(f)
        })
        .min_by(|a, b| {
            let da = centre(*a).map_or(f64::INFINITY, |c| c.distance_to(p));
            let db = centre(*b).map_or(f64::INFINITY, |c| c.distance_to(p));
            da.total_cmp(&db)
        })
}

/// A sketch profile loop as the feature layer's profile geometry, in model space.
pub(crate) fn profile_geometry(plane: &SketchPlane, profile: &ProfileLoop) -> ProfileGeometry {
    let shape = match profile {
        ProfileLoop::Polygon(points) => ProfileShape::Polygon {
            points: points.iter().map(|q| point(plane.to_world(*q))).collect(),
            closed: true,
        },
        ProfileLoop::Circle { center, radius } => ProfileShape::Circle {
            center: point(plane.to_world(*center)),
            radius: *radius,
        },
        ProfileLoop::Spans(_) => ProfileShape::Polygon {
            points: profile
                .points()
                .iter()
                .map(|q| point(plane.to_world(*q)))
                .collect(),
            closed: true,
        },
    };
    ProfileGeometry {
        normal: vector(plane.normal()),
        origin: point(plane.origin),
        shape,
    }
}

/// Build the selected path using the same section and path evaluators as a
/// standalone feature. Look up parameter roles at each timeline rebuild.
pub(crate) fn path_body(
    curves: &[crate::geometry::PathSegment],
    section: &crate::geometry::PathSection,
    profile: Option<&(SketchPlane, SketchProfile)>,
    values: &[(String, f64)],
) -> Option<BRepBody> {
    use crate::geometry::{PathSection, PipeSection};
    use cw_features::{
        Path, PathEntity, PipeFeatures, PipeSectionTypes, SweepFeatures, SweepProfile, add_pipe,
        add_sweep, extrude::FeatureOperations,
    };
    let mut comp = Component::new();
    // Detect closed paths independently of the direction of the first curve.
    let mut ends = curves.first()?.endpoints();
    for curve in curves.iter().skip(1) {
        let (a, b) = curve.endpoints();
        let near = |p: Point3, q: Point3| (p - q).length() < 1e-6;
        ends = if near(ends.1, a) {
            (ends.0, b)
        } else if near(ends.1, b) {
            (ends.0, a)
        } else if near(ends.0, a) {
            (ends.1, b)
        } else if near(ends.0, b) {
            (ends.1, a)
        } else {
            return None;
        };
    }
    let closed = (ends.0 - ends.1).length() < 1e-8;
    let path = Path::from_entities_closed(
        curves
            .iter()
            .map(|c| Some(PathEntity::SketchCurve(comp.add_sketch_curve(c.curve()?))))
            .collect::<Option<_>>()?,
        closed,
    );
    let value = |role: &str| {
        values
            .iter()
            .find(|p| p.0 == role)
            .map(|p| ValueInput::Real(p.1))
    };
    let op = FeatureOperations::NewBodyFeatureOperation;
    let id = match *section {
        PathSection::Profile(..) => {
            let (plane, region) = profile?;
            if !region.voids.is_empty() {
                let sweep = |ring: &ProfileLoop| {
                    let p = SketchProfile {
                        outer: ring.clone(),
                        voids: Vec::new(),
                    };
                    path_body(curves, section, Some(&(*plane, p)), values)
                };
                let mut body = sweep(&region.outer)?;
                for ring in &region.voids {
                    let tool = sweep(ring)?;
                    cut_void(&mut body, &tool)?;
                }
                return Some(body);
            }
            let id = comp.add_profile(profile_geometry(plane, &region.outer));
            let mut input = SweepFeatures::create_input(SweepProfile::Profile(id), path, op);
            input.set_taper_angle(value("TaperAngle")?);
            input.set_twist_angle(value("TwistAngle")?);
            add_sweep(&mut comp, &mut input).ok()?
        }
        PathSection::Pipe(kind, hollow) => {
            let mut input = PipeFeatures::create_input(path, op);
            input.set_section_type(match kind {
                PipeSection::Circular => PipeSectionTypes::Circular,
                PipeSection::Square => PipeSectionTypes::Square,
                PipeSection::Triangular => PipeSectionTypes::Triangular,
            });
            input.set_section_size(value("SectionSize")?).ok()?;
            input.set_distance_one(value("DistanceOne")?).ok()?;
            input.set_distance_two(value("DistanceTwo")?).ok()?;
            if hollow {
                input
                    .set_section_thickness(Some(value("SectionThickness")?))
                    .ok()?;
            }
            add_pipe(&mut comp, &mut input).ok()?
        }
    };
    let [body] = comp.result_bodies(id) else {
        return None;
    };
    comp.body_geometry(*body).cloned()
}

/// Build one layer through the ordered sketch sections. Matching void loops
/// form their own loft tools so a hollow profile retains its inner walls.
pub(crate) fn loft_body(sections: &[(SketchPlane, SketchProfile)]) -> Option<BRepBody> {
    use cw_features::extrude::FeatureOperations;
    use cw_features::loft::{LoftFeatures, LoftSectionEntity};
    let (_, first) = sections.first()?;
    if sections.len() < 2
        || sections
            .iter()
            .any(|(_, s)| s.voids.len() != first.voids.len())
    {
        return None;
    }
    let build = |inner: Option<usize>| {
        let mut comp = Component::new();
        let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
        for (plane, profile) in sections {
            let ring = match inner {
                None => &profile.outer,
                Some(i) => profile.voids.get(i)?,
            };
            let id = comp.add_profile(profile_geometry(plane, ring));
            input
                .loft_sections
                .add(LoftSectionEntity::Profile(id))
                .ok()?;
        }
        let feature = LoftFeatures::add(&mut comp, &input).ok()?;
        let [body] = comp.result_bodies(feature) else {
            return None;
        };
        comp.body_geometry(*body).cloned()
    };
    let mut result = build(None)?;
    for i in 0..first.voids.len() {
        let tool = build(Some(i))?;
        cut_void(&mut result, &tool)?;
    }
    Some(result)
}

fn cut_void(result: &mut BRepBody, tool: &BRepBody) -> Option<()> {
    use cw_brep::BooleanType;
    let done = TemporaryBRepManager::get()
        .boolean_operation(Some(result), Some(tool), BooleanType::Difference.to_raw())
        .ok()?;
    (done && !result.faces().is_empty()).then_some(())
}

/// The body a profile swept `angle` (rad) about an axis makes.
pub(crate) fn revolve_body(
    plane: &SketchPlane,
    profile: &SketchProfile,
    origin: [f64; 3],
    axis: [f64; 3],
    angle: f64,
    against: Option<f64>,
) -> Option<BRepBody> {
    let mut comp = Component::new();
    let pid = comp.add_profile(profile_geometry(plane, &profile.outer));
    let voids = profile
        .voids
        .iter()
        .map(|v| comp.add_profile(profile_geometry(plane, v)))
        .collect::<Vec<_>>();
    let start = point(origin);
    let line = RevolveAxis::SketchLine {
        id: 1,
        start,
        end: start + vector(axis),
    };
    let mut input =
        RevolveFeatures::create_input(Some(vec![RevolveProfileItem::Profile(pid)]), Some(line), 3)
            .ok()?;
    if let Some(other) = against {
        input
            .set_two_side_angle_extent(Some(ValueInput::Real(angle)), Some(ValueInput::Real(other)))
            .ok()?;
    } else {
        input
            .set_angle_extent(false, Some(ValueInput::Real(angle)))
            .ok()?;
    }
    let curves = std::iter::once(&profile.outer)
        .chain(&profile.voids)
        .enumerate()
        .map(|(i, p)| crate::geometry::revolve_curves(plane, p, i != 0))
        .collect::<Option<Vec<_>>>()?;
    revolve_sketch_topology(&comp, &input, &voids, &curves)
        .ok()?
        .map(BRepBody::from_built_topology)
}

/// The bodies a shell of a body leaves: the faces at the open points removed (none: a
/// closed hollow body) and the walls `thickness` thick inward.
pub(crate) fn shell_bodies(
    body: &BRepBody,
    open: &[[f64; 3]],
    thickness: f64,
) -> Option<Vec<BRepBody>> {
    let mut comp = Component::new();
    let id = BodyId::new(1);
    comp.register_body_geometry(id, copy_body(body)?);
    let g = comp.body_geometry(id)?;
    let faces: Vec<FaceId> = open.iter().filter_map(|p| face_at(g, *p)).collect();
    if faces.len() != open.len() {
        return None;
    }
    build_shell(&mut comp, id, faces, thickness, 0., true)
}

pub(crate) fn shell_slots(
    body: &BRepBody,
    open: &[usize],
    inside: f64,
    outside: f64,
    chain: bool,
) -> Option<BRepBody> {
    if ![inside, outside].iter().all(|x| x.is_finite() && *x >= 0.) || inside + outside <= 0. {
        return None;
    }
    let mut comp = Component::new();
    let id = BodyId::new(1);
    comp.register_body_geometry(id, copy_body(body)?);
    let face_ids = comp.body_geometry(id)?.faces();
    let faces = open
        .iter()
        .map(|&slot| face_ids.get(slot).copied())
        .collect::<Option<Vec<_>>>()?;
    let mut results = build_shell(&mut comp, id, faces, inside, outside, chain)?;
    (results.len() == 1).then(|| results.remove(0))
}

fn build_shell(
    comp: &mut Component,
    id: BodyId,
    faces: Vec<FaceId>,
    inside: f64,
    outside: f64,
    chain: bool,
) -> Option<Vec<BRepBody>> {
    let entities = if faces.is_empty() {
        vec![ShellInputEntity::Body(id)]
    } else {
        faces
            .into_iter()
            .map(|face| ShellInputEntity::Face { body: id, face })
            .collect()
    };
    let mut input = ShellFeatures::create_input(Some(entities), chain).ok()?;
    if inside > 0. {
        input
            .set_inside_thickness(Some(ValueInput::Real(inside)))
            .ok()?;
    }
    if outside > 0. {
        input
            .set_outside_thickness(Some(ValueInput::Real(outside)))
            .ok()?;
    }
    let fid = add_shell(comp, &input).ok()?;
    let out = compute_shell(comp, fid).ok()?;
    Some(
        out.bodies
            .into_iter()
            .map(|b| body_of(b.topology))
            .collect(),
    )
}

/// A copy of a body moved by a 4×4 row-major transform.
pub(crate) fn transformed(body: &BRepBody, matrix: &[f64; 16]) -> Option<BRepBody> {
    let mut copy = copy_body(body)?;
    let m = Matrix4::from_rows([
        [matrix[0], matrix[1], matrix[2], matrix[3]],
        [matrix[4], matrix[5], matrix[6], matrix[7]],
        [matrix[8], matrix[9], matrix[10], matrix[11]],
        [matrix[12], matrix[13], matrix[14], matrix[15]],
    ]);
    copy.set_is_transient(true);
    TemporaryBRepManager::get()
        .transform(Some(&mut copy), Some(m))
        .ok()?;
    Some(copy)
}

/// The row-major transform that scales by `factor` about `origin`.
#[must_use]
pub fn scale_matrix(origin: [f64; 3], factor: f64) -> [f64; 16] {
    let t = |c: f64| c - c * factor;
    [
        factor,
        0.0,
        0.0,
        t(origin[0]),
        0.0,
        factor,
        0.0,
        t(origin[1]),
        0.0,
        0.0,
        factor,
        t(origin[2]),
        0.0,
        0.0,
        0.0,
        1.0,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;
    #[test]
    fn revolve_half_ellipse() {
        use crate::geometry::ProfileSpan;
        for minor in [1., 0.5] {
            let arc = if minor == 1. {
                ProfileSpan::Arc {
                    center: [3., 0.],
                    radius: 1.,
                    normal_up: true,
                    reference: [1., 0.],
                    from: 0.,
                    to: PI,
                }
            } else {
                ProfileSpan::EllipticalArc {
                    center: [3., 0.],
                    major: [1., 0.],
                    major_radius: 1.,
                    minor_radius: minor,
                    normal_up: true,
                    from: 0.,
                    to: PI,
                }
            };
            let profile = SketchProfile {
                outer: ProfileLoop::Spans(vec![arc, ProfileSpan::Line { start: [2., 0.] }]),
                voids: vec![],
            };
            for angle in [PI, -PI, 2. * PI] {
                let body = revolve_body(
                    &SketchPlane::XY,
                    &profile,
                    [0.; 3],
                    [0., 1., 0.],
                    angle,
                    None,
                )
                .unwrap();
                assert_eq!(body.faces().len(), if angle == 2. * PI { 2 } else { 4 });
                assert!(body.validate().is_empty(), "{:?}", body.validate());
                let volume = body.volume(1e-6).unwrap();
                let expected = 0.5 * PI * minor * 3. * angle.abs();
                assert!((volume - expected).abs() < 1e-6, "{volume} vs {expected}");
            }

            let hollow = SketchProfile {
                outer: ProfileLoop::Circle {
                    center: [3., 0.],
                    radius: 2.,
                },
                voids: vec![profile.outer],
            };
            for angle in [PI, 2. * PI] {
                let body = revolve_body(
                    &SketchPlane::XY,
                    &hollow,
                    [0.; 3],
                    [0., 1., 0.],
                    angle,
                    None,
                )
                .unwrap();
                assert!(body.validate().is_empty(), "{:?}", body.validate());
                let volume = body.volume(1e-6).unwrap();
                let expected = PI * (4. - 0.5 * minor) * 3. * angle;
                assert!((volume - expected).abs() < 1e-6, "{volume} vs {expected}");
            }
        }
    }

    #[test]
    fn revolved_voids_cut_caps_or_make_separate_shells() {
        for outer_circle in [false, true] {
            for inner_circle in [false, true] {
                let shape = |circle, r: f64| {
                    if circle {
                        ProfileLoop::Circle {
                            center: [4., 0.],
                            radius: r,
                        }
                    } else {
                        ProfileLoop::Polygon(vec![
                            [4. - r, -r],
                            [4. + r, -r],
                            [4. + r, r],
                            [4. - r, r],
                        ])
                    }
                };
                let profile = SketchProfile {
                    outer: shape(outer_circle, 2.),
                    voids: vec![shape(inner_circle, 1.)],
                };
                for angle in [PI, 2. * PI] {
                    let body = revolve_body(
                        &SketchPlane::XY,
                        &profile,
                        [0.; 3],
                        [0., 1., 0.],
                        angle,
                        None,
                    )
                    .unwrap();
                    let area = if outer_circle { 4. * PI } else { 16. }
                        - if inner_circle { PI } else { 4. };
                    let volume = body.volume(1e-6).unwrap();
                    assert!(
                        (volume - 4. * angle * area).abs() < 1e-6,
                        "{outer_circle} {inner_circle} {angle} {volume}"
                    );
                    assert!(body.validate().is_empty(), "{:?}", body.validate());
                    assert_eq!(
                        body.topology().parts().shells.len(),
                        if angle == PI { 1 } else { 2 }
                    );
                    if angle == PI {
                        assert_eq!(
                            body.faces()
                                .iter()
                                .filter(|&&f| body.face(f).unwrap().loops.len() == 2
                                    && matches!(
                                        body.face(f).unwrap().surface,
                                        cw_geom::Surface::Plane(_)
                                    ))
                                .count(),
                            2
                        );
                    }
                }
            }
        }
    }
}

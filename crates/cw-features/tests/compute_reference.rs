//! Compute results of the body-editing families, checked against the
//! reference product's results for the same fixtures: the box spans
//! [−2, 2] × [−2, 2] × [0, 2] cm unless a test says otherwise; volumes are
//! cm³ and areas cm².

use cw_brep::{BRepBody, OrientedBoundingBox3D, TemporaryBRepManager};
use cw_features::Component;
use cw_features::body_ops::{BodyMeasure, measure};
use cw_math::{Point3, Vector3};
use cw_topology::BodyId;

/// The reference values are measured to the kernel's resolution.
const TOL: f64 = 1e-9;

fn block(lo: [f64; 3], hi: [f64; 3]) -> BRepBody {
    let center = Point3::new(
        0.5 * (lo[0] + hi[0]),
        0.5 * (lo[1] + hi[1]),
        0.5 * (lo[2] + hi[2]),
    );
    let obb = OrientedBoundingBox3D::create(
        center,
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        hi[0] - lo[0],
        hi[1] - lo[1],
        hi[2] - lo[2],
    )
    .unwrap();
    TemporaryBRepManager::get().create_box(&obb).unwrap()
}

fn std_box() -> BRepBody {
    block([-2.0, -2.0, 0.0], [2.0, 2.0, 2.0])
}

fn cylinder(cx: f64, cy: f64, r: f64, z0: f64, z1: f64) -> BRepBody {
    TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::new(cx, cy, z0), r, Point3::new(cx, cy, z1), r)
        .unwrap()
}

/// The registered bodies of a component, measured, in id order.
fn bodies(comp: &Component) -> Vec<(BodyId, BodyMeasure)> {
    comp.resolved_body_geometries()
        .into_iter()
        .map(|(id, b)| (id, measure(b).unwrap()))
        .collect()
}

/// Checks one measured body against the reference (solid flag, volume,
/// area, faces, edges, vertices).
#[track_caller]
fn check(m: &BodyMeasure, solid: bool, volume: f64, area: f64, counts: [usize; 3]) {
    assert_eq!(m.is_solid, solid, "solid flag of {m:?}");
    assert!(
        (m.volume - volume).abs() < TOL * volume.abs().max(1.0),
        "volume of {m:?}, want {volume}"
    );
    assert!(
        (m.area - area).abs() < TOL * area.abs().max(1.0),
        "area of {m:?}, want {area}"
    );
    assert_eq!([m.faces, m.edges, m.vertices], counts, "counts of {m:?}");
}

// ---------------------------------------------------------------------------
// Combine
// ---------------------------------------------------------------------------

mod combine {
    use super::*;
    use cw_features::add_combine;
    use cw_features::combine::CombineFeatures;
    use cw_features::error::FeatureErrorCode;
    use cw_features::extrude::FeatureOperations;

    fn tools(kind: &str) -> Vec<BRepBody> {
        match kind {
            "box" => vec![block([0.0, -1.0, 0.0], [4.0, 1.0, 1.0])],
            "cyl" => vec![cylinder(0.0, 0.0, 1.0, 0.0, 3.0)],
            "disjoint" => vec![block([5.0, -1.0, 0.0], [7.0, 1.0, 1.0])],
            "same" => vec![std_box()],
            "touch" => vec![block([2.0, -1.0, 0.0], [4.0, 1.0, 1.0])],
            "two" => vec![
                block([0.0, -1.0, 0.0], [4.0, 1.0, 1.0]),
                block([-4.0, -1.0, 1.0], [0.0, 1.0, 2.0]),
            ],
            _ => unreachable!(),
        }
    }

    /// Runs one combine of the box with the tools of `kind`; the measured
    /// bodies left, or the add error code.
    fn run(
        op: FeatureOperations,
        keep: bool,
        kind: &str,
        new_component: bool,
    ) -> Result<(Component, Vec<(BodyId, BodyMeasure)>), FeatureErrorCode> {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), std_box());
        let mut ids = Vec::new();
        for (i, t) in tools(kind).into_iter().enumerate() {
            let id = BodyId::new(i as u32 + 1);
            comp.register_body_geometry(id, t);
            ids.push(id);
        }
        let mut input = CombineFeatures::create_input(BodyId::new(0), ids);
        input.set_operation(op).unwrap();
        input.set_is_keep_tool_bodies(keep);
        input.set_is_new_component(new_component);
        match add_combine(&mut comp, &mut input) {
            Ok(Some(id)) => {
                assert!(comp.computed(id).is_some());
                let measured = bodies(&comp);
                Ok((comp, measured))
            }
            Ok(None) => unreachable!("a parametric combine creates a feature"),
            Err(e) => Err(e.code()),
        }
    }

    const J: FeatureOperations = FeatureOperations::JoinFeatureOperation;
    const C: FeatureOperations = FeatureOperations::CutFeatureOperation;
    const I: FeatureOperations = FeatureOperations::IntersectFeatureOperation;
    const CYL_JOIN_V: f64 = 35.141_592_653_589_925;
    const CYL_CUT_V: f64 = 25.716_814_692_820_144;
    const CYL_AREA: f64 = 70.283_185_307_179_58;

    #[test]
    fn join_keeps_one_body_and_consumes_or_keeps_the_tool() {
        let (_, b) = run(J, false, "box", false).unwrap();
        assert_eq!(b.len(), 1);
        check(&b[0].1, true, 36.0, 76.0, [10, 24, 16]);
        let (_, b) = run(J, true, "box", false).unwrap();
        assert_eq!(b.len(), 2);
        check(&b[0].1, true, 36.0, 76.0, [10, 24, 16]);
        check(&b[1].1, true, 8.0, 28.0, [6, 12, 8]);
    }

    #[test]
    fn join_variants() {
        let (_, b) = run(J, false, "cyl", false).unwrap();
        check(&b[0].1, true, CYL_JOIN_V, CYL_AREA, [8, 14, 10]);
        // Disjoint tools leave the pieces as separate bodies, the target's
        // piece first.
        let (_, b) = run(J, false, "disjoint", false).unwrap();
        assert_eq!(b.len(), 2);
        assert_eq!(b[0].0, BodyId::new(0));
        check(&b[0].1, true, 32.0, 64.0, [6, 12, 8]);
        assert_eq!(
            b[1].0,
            BodyId::new(2),
            "a fresh id, never the consumed tool's"
        );
        check(&b[1].1, true, 4.0, 16.0, [6, 12, 8]);
        let (_, b) = run(J, false, "same", false).unwrap();
        check(&b[0].1, true, 32.0, 64.0, [6, 12, 8]);
        let (_, b) = run(J, false, "touch", false).unwrap();
        check(&b[0].1, true, 36.0, 76.0, [10, 24, 16]);
        let (_, b) = run(J, false, "two", false).unwrap();
        assert_eq!(b.len(), 1);
        check(&b[0].1, true, 40.0, 88.0, [14, 36, 24]);
    }

    #[test]
    fn cut_variants() {
        let (_, b) = run(C, false, "box", false).unwrap();
        check(&b[0].1, true, 28.0, 68.0, [10, 24, 16]);
        let (_, b) = run(C, true, "box", false).unwrap();
        check(&b[0].1, true, 28.0, 68.0, [10, 24, 16]);
        check(&b[1].1, true, 8.0, 28.0, [6, 12, 8]);
        let (_, b) = run(C, false, "cyl", false).unwrap();
        check(&b[0].1, true, CYL_CUT_V, CYL_AREA, [7, 14, 10]);
        let (_, b) = run(C, false, "disjoint", false).unwrap();
        check(&b[0].1, true, 32.0, 64.0, [6, 12, 8]);
        assert_eq!(
            run(C, false, "same", false).unwrap_err(),
            FeatureErrorCode::BadApiCallError
        );
        let (_, b) = run(C, false, "touch", false).unwrap();
        check(&b[0].1, true, 32.0, 64.0, [6, 12, 8]);
        let (_, b) = run(C, false, "two", false).unwrap();
        check(&b[0].1, true, 24.0, 72.0, [14, 35, 22]);
    }

    #[test]
    fn intersect_variants() {
        let (_, b) = run(I, false, "box", false).unwrap();
        assert_eq!(b.len(), 1);
        check(&b[0].1, true, 4.0, 16.0, [6, 12, 8]);
        let (_, b) = run(I, true, "box", false).unwrap();
        check(&b[1].1, true, 8.0, 28.0, [6, 12, 8]);
        let (_, b) = run(I, false, "cyl", false).unwrap();
        check(
            &b[0].1,
            true,
            2.0 * std::f64::consts::PI,
            6.0 * std::f64::consts::PI,
            [3, 2, 2],
        );
        assert_eq!(
            run(I, false, "disjoint", false).unwrap_err(),
            FeatureErrorCode::BadApiCallError
        );
        let (_, b) = run(I, false, "same", false).unwrap();
        check(&b[0].1, true, 32.0, 64.0, [6, 12, 8]);
        assert_eq!(
            run(I, false, "touch", false).unwrap_err(),
            FeatureErrorCode::BadApiCallError
        );
        // Several tools: the target meets their union.
        let (_, b) = run(I, false, "two", false).unwrap();
        check(&b[0].1, true, 8.0, 32.0, [12, 23, 14]);
    }

    #[test]
    fn a_new_component_takes_the_result_and_the_target_stays() {
        let (comp, b) = run(J, false, "box", true).unwrap();
        assert_eq!(b.len(), 2);
        check(&b[0].1, true, 32.0, 64.0, [6, 12, 8]);
        check(&b[1].1, true, 36.0, 76.0, [10, 24, 16]);
        let id = CombineFeatures::new(&comp).item(0).unwrap().unwrap().id();
        let (_, placed) = comp.new_component_result(id).unwrap();
        assert_eq!(placed, &[b[1].0]);
    }
}

// ---------------------------------------------------------------------------
// Split body
// ---------------------------------------------------------------------------

mod split_body {
    use super::*;
    use cw_features::add_split_body;
    use cw_features::error::FeatureErrorCode;
    use cw_features::extent::PlaneId;
    use cw_features::split::{SplitBodyFeatures, SplitTool, SplitToolSource};
    use cw_geom::Plane;

    type Piece = (BodyId, BodyMeasure, (Point3, Point3));

    fn run(comp: &mut Component, tool: SplitTool) -> Result<Vec<Piece>, FeatureErrorCode> {
        let mut input = SplitBodyFeatures::create_input(
            vec![BodyId::new(0)],
            SplitToolSource::Entity(tool),
            true,
        );
        match add_split_body(comp, &mut input) {
            Ok(id) => {
                assert!(comp.computed(id).is_some());
                Ok(comp
                    .resolved_body_geometries()
                    .into_iter()
                    .map(|(id, b)| (id, measure(b).unwrap(), cw_features::body_ops::extent(b)))
                    .collect())
            }
            Err(e) => Err(e.code()),
        }
    }

    fn with_plane(origin: Point3, normal: Vector3) -> Result<Vec<Piece>, FeatureErrorCode> {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), std_box());
        comp.register_plane_geometry(PlaneId::new(1), Plane::create(origin, normal).unwrap());
        run(&mut comp, SplitTool::ConstructionPlane(PlaneId::new(1)))
    }

    #[test]
    fn a_plane_leaves_the_piece_behind_it_in_the_split_body() {
        // The YZ plane (normal +X): the x < 0 half keeps the body.
        let b = with_plane(Point3::ORIGIN, Vector3::new(1.0, 0.0, 0.0)).unwrap();
        assert_eq!(b.len(), 2);
        check(&b[0].1, true, 16.0, 40.0, [6, 12, 8]);
        check(&b[1].1, true, 16.0, 40.0, [6, 12, 8]);
        assert!(
            b[0].2.1.x.abs() < 1e-12 && b[0].2.0.x == -2.0,
            "the x < 0 half"
        );
        // The XZ plane offset to y = 1: the y < 1 part keeps the body.
        let b = with_plane(Point3::new(0.0, 1.0, 0.0), Vector3::new(0.0, 1.0, 0.0)).unwrap();
        check(&b[0].1, true, 24.0, 52.0, [6, 12, 8]);
        check(&b[1].1, true, 8.0, 28.0, [6, 12, 8]);
        // The plane through the X axis turned 30° from XY.
        let a = 30f64.to_radians();
        let b = with_plane(Point3::ORIGIN, Vector3::new(0.0, -a.sin(), a.cos())).unwrap();
        check(
            &b[0].1,
            true,
            4.618_802_153_517_006,
            24.165_807_537_309_52,
            [5, 9, 6],
        );
        check(
            &b[1].1,
            true,
            27.381_197_846_482_994,
            58.309_401_076_758_5,
            [7, 15, 10],
        );
        // A plane that misses the body does not split it (code 3).
        assert_eq!(
            with_plane(Point3::new(0.0, 0.0, 5.0), Vector3::new(0.0, 0.0, 1.0)).unwrap_err(),
            FeatureErrorCode::BadApiCallError
        );
    }

    /// A sketch line across the box (x from −4 to 4 on the XY sketch): the
    /// positive-Y half keeps the body.
    #[test]
    fn a_sketch_line_splits_along_the_sketch_normal() {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), std_box());
        let line = cw_geom::Line3D::create(Point3::new(-4.0, 0.0, 0.0), Point3::new(4.0, 0.0, 0.0))
            .unwrap();
        let curve = comp.add_sketch_curve(cw_geom::Curve3D::Line(line));
        comp.register_sketch_curve_normal(curve, Vector3::new(0.0, 0.0, 1.0));
        let b = run(&mut comp, SplitTool::SketchCurve(curve)).unwrap();
        assert_eq!(b.len(), 2);
        check(&b[0].1, true, 16.0, 40.0, [6, 12, 8]);
        assert!(b[0].2.0.y.abs() < 1e-12, "the y > 0 half first");
    }

    #[test]
    fn a_solid_tool_keeps_the_inside_piece_and_stays() {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), std_box());
        comp.register_body_geometry(BodyId::new(1), cylinder(0.0, 0.0, 1.0, 0.0, 3.0));
        let b = run(&mut comp, SplitTool::BRepBody(BodyId::new(1))).unwrap();
        assert_eq!(b.len(), 3);
        let pi = std::f64::consts::PI;
        assert_eq!(b[0].0, BodyId::new(0));
        check(&b[0].1, true, 2.0 * pi, 6.0 * pi, [3, 2, 2]);
        assert_eq!(b[1].0, BodyId::new(1));
        check(&b[1].1, true, 3.0 * pi, 8.0 * pi, [3, 2, 2]);
        assert_eq!(b[2].0, BodyId::new(2));
        check(&b[2].1, true, 32.0 - 2.0 * pi, 64.0 + 2.0 * pi, [7, 14, 10]);
    }
}

// ---------------------------------------------------------------------------
// Mirror
// ---------------------------------------------------------------------------

mod split_face {
    use super::*;
    use cw_features::add_split_face;
    use cw_features::body_ops::face_outer_polyline;
    use cw_features::extent::PlaneId;
    use cw_features::split::{SplitFaceFeatures, SplitTool, SplitToolSource};
    use cw_geom::Plane;
    use cw_topology::FaceId;

    /// The top of the box split by the YZ plane: one body of 7 faces, 15
    /// edges and 10 vertices, the same volume and area; the top's two halves
    /// are 8 cm² each, the half behind the plane (x < 0) keeping the face.
    #[test]
    fn the_top_splits_along_the_yz_plane() {
        let body = std_box();
        let top: FaceId = body
            .faces()
            .into_iter()
            .find(|f| face_outer_polyline(&body, *f).is_some_and(|p| p.iter().all(|q| q.z == 2.0)))
            .unwrap();
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), body);
        comp.register_plane_geometry(
            PlaneId::new(1),
            Plane::create(Point3::ORIGIN, Vector3::new(1.0, 0.0, 0.0)).unwrap(),
        );
        let mut input = SplitFaceFeatures::create_input(
            vec![top],
            SplitToolSource::Entity(SplitTool::ConstructionPlane(PlaneId::new(1))),
            true,
        );
        let id = add_split_face(&mut comp, &mut input).unwrap();
        assert!(comp.computed(id).is_some());
        assert_eq!(comp.result_bodies(id), &[BodyId::new(0)]);
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, true, 32.0, 64.0, [7, 15, 10]);
        let split = comp.body_geometry(BodyId::new(0)).unwrap();
        let halves: Vec<FaceId> = split
            .faces()
            .into_iter()
            .filter(|f| {
                face_outer_polyline(split, *f).is_some_and(|p| p.iter().all(|q| q.z == 2.0))
            })
            .collect();
        assert_eq!(halves.len(), 2);
        for h in &halves {
            let area = split.face_evaluator(*h).unwrap();
            use cw_math::eval::SurfaceEvaluator;
            assert!((area.area().unwrap() - 8.0).abs() < TOL);
        }
        let kept = face_outer_polyline(split, top).unwrap();
        assert!(kept.iter().all(|q| q.x <= 1e-12));
    }
}

mod mirror {
    use super::*;
    use cw_features::extent::PlaneId;
    use cw_features::extrude::{ExtrudeFeatures, FeatureOperations, ProfileGeometry, ProfileShape};
    use cw_features::feature::FeatureHealthState;
    use cw_features::{MirrorEntity, MirrorFeatures, MirrorPlane, ValueInput, add_mirror};
    use cw_geom::Plane;
    use cw_topology::FaceId;

    fn yz(comp: &mut Component) -> MirrorPlane {
        comp.register_plane_geometry(
            PlaneId::new(1),
            Plane::create(Point3::ORIGIN, Vector3::new(1.0, 0.0, 0.0)).unwrap(),
        );
        MirrorPlane::ConstructionPlane(PlaneId::new(1))
    }

    fn mirror_bodies(
        source: BRepBody,
        plane: impl FnOnce(&mut Component) -> MirrorPlane,
        combine: bool,
    ) -> (Component, cw_features::FeatureId) {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), source);
        let plane = plane(&mut comp);
        let mut input =
            MirrorFeatures::create_input(vec![MirrorEntity::BRepBody(BodyId::new(0))], plane);
        input.set_is_combine(combine);
        let id = add_mirror(&mut comp, &input).unwrap();
        assert!(comp.computed(id).is_some());
        (comp, id)
    }

    #[test]
    fn one_face_of_a_box_has_nothing_to_mirror() {
        let body = block([0.0; 3], [2.0; 3]);
        let top = super::rectangular_pattern::face_where(&body, |q| q.z == 2.0);
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), body);
        let plane = yz(&mut comp);
        let input = MirrorFeatures::create_input(vec![MirrorEntity::BRepFace(top)], plane);
        let err = add_mirror(&mut comp, &input).unwrap_err();
        assert_eq!(
            err.code(),
            cw_features::error::FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            err.message(),
            format!("Mirror1{}", super::rectangular_pattern::NO_PASTE)
        );
        assert_eq!(comp.iter_creation_order().count(), 0);
    }

    #[test]
    fn a_body_copy_is_a_new_body_listed_first() {
        let (comp, id) = mirror_bodies(block([1.0, -1.0, 0.0], [3.0, 1.0, 2.0]), yz, false);
        let b = bodies(&comp);
        assert_eq!(b.len(), 2);
        check(&b[0].1, true, 8.0, 24.0, [6, 12, 8]);
        check(&b[1].1, true, 8.0, 24.0, [6, 12, 8]);
        let (lo, hi) = cw_features::body_ops::extent(comp.body_geometry(BodyId::new(1)).unwrap());
        assert_eq!((lo.x, hi.x), (-3.0, -1.0));
        assert_eq!(comp.result_bodies(id), &[BodyId::new(1), BodyId::new(0)]);
        // The copy keeps the source's sense: every face normal points out.
        let copy = comp.body_geometry(BodyId::new(1)).unwrap();
        assert!(copy.validate().is_empty());
    }

    #[test]
    fn combine_joins_a_touching_copy() {
        let (comp, id) = mirror_bodies(block([0.0, -1.0, 0.0], [2.0, 1.0, 2.0]), yz, true);
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, true, 16.0, 40.0, [6, 12, 8]);
        assert_eq!(comp.result_bodies(id), &[BodyId::new(0)]);
    }

    #[test]
    fn combine_keeps_a_separate_copy_apart_with_a_warning() {
        let (comp, id) = mirror_bodies(block([1.0, -1.0, 0.0], [3.0, 1.0, 2.0]), yz, true);
        let b = bodies(&comp);
        assert_eq!(b.len(), 2);
        check(&b[0].1, true, 8.0, 24.0, [6, 12, 8]);
        check(&b[1].1, true, 8.0, 24.0, [6, 12, 8]);
        let f = comp.feature(id).unwrap();
        assert_eq!(
            f.health_state(),
            FeatureHealthState::WarningFeatureHealthState
        );
        assert_eq!(
            f.error_or_warning_message(),
            "Could not join, multiple bodies created.Compute FailedMirror1"
        );
        assert_eq!(comp.result_bodies(id), &[BodyId::new(1), BodyId::new(0)]);
    }

    #[test]
    fn a_face_plane_mirrors_through_the_face() {
        // The box's top face (z = 2) as the plane: the copy spans z 2..4.
        let (comp, _) = mirror_bodies(
            std_box(),
            |c: &mut Component| {
                let top = top_face(c.body_geometry(BodyId::new(0)).unwrap());
                MirrorPlane::BRepFace(top)
            },
            false,
        );
        let b = bodies(&comp);
        assert_eq!(b.len(), 2);
        check(&b[1].1, true, 32.0, 64.0, [6, 12, 8]);
        let (lo, hi) = cw_features::body_ops::extent(comp.body_geometry(BodyId::new(1)).unwrap());
        assert_eq!((lo.z, hi.z), (2.0, 4.0));
    }

    fn top_face(body: &BRepBody) -> FaceId {
        body.faces()
            .into_iter()
            .find(|f| {
                cw_features::body_ops::face_outer_polyline(body, *f)
                    .is_some_and(|p| p.iter().all(|q| q.z == 2.0))
            })
            .unwrap()
    }

    /// The box with the 1 × 1 × 1 pocket [0.5, 1.5] × [−0.5, 0.5] × [1, 2].
    fn pocketed() -> BRepBody {
        cw_features::body_ops::boolean(
            &std_box(),
            &block([0.5, -0.5, 1.0], [1.5, 0.5, 2.0]),
            cw_brep::BooleanType::Difference,
        )
        .unwrap()
        .unwrap()
    }

    #[test]
    fn a_feature_is_replayed_in_the_plane() {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), pocketed());
        let profile = comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::new(0.5, -0.5, 2.0),
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::new(0.5, -0.5, 2.0),
                    Point3::new(1.5, -0.5, 2.0),
                    Point3::new(1.5, 0.5, 2.0),
                    Point3::new(0.5, 0.5, 2.0),
                ],
                closed: true,
            },
        });
        let cut = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(-1.0)),
            FeatureOperations::CutFeatureOperation,
        )
        .unwrap();
        comp.compute_extrude(cut).unwrap();
        let plane = yz(&mut comp);
        let input = MirrorFeatures::create_input(vec![MirrorEntity::Feature(cut)], plane);
        let id = add_mirror(&mut comp, &input).unwrap();
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, true, 30.0, 72.0, [16, 36, 24]);
        assert_eq!(comp.result_bodies(id), &[BodyId::new(0)]);
    }

    #[test]
    fn faces_are_replayed_in_the_plane() {
        let mut comp = Component::new();
        let body = pocketed();
        let pocket: Vec<FaceId> = body
            .faces()
            .into_iter()
            .filter(|f| {
                cw_features::body_ops::face_outer_polyline(&body, *f).is_some_and(|p| {
                    p.iter().all(|q| {
                        (0.5..=1.5).contains(&q.x)
                            && (-0.5..=0.5).contains(&q.y)
                            && (1.0..=2.0).contains(&q.z)
                    })
                })
            })
            .collect();
        assert_eq!(pocket.len(), 5);
        comp.register_body_geometry(BodyId::new(0), body);
        let plane = yz(&mut comp);
        let input = MirrorFeatures::create_input(
            pocket.into_iter().map(MirrorEntity::BRepFace).collect(),
            plane,
        );
        add_mirror(&mut comp, &input).unwrap();
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, true, 30.0, 72.0, [16, 36, 24]);
    }
}

// ---------------------------------------------------------------------------
// Rectangular pattern
// ---------------------------------------------------------------------------

mod rectangular_pattern {
    use super::*;
    use cw_features::extrude::{ExtrudeFeatures, FeatureOperations, ProfileGeometry, ProfileShape};
    use cw_features::sweep::ConstructionAxisId;
    use cw_features::{
        PatternDistanceType, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatures, ValueInput, add_rectangular_pattern,
    };
    use cw_geom::InfiniteLine3D;
    use cw_topology::FaceId;

    const S: PatternDistanceType = PatternDistanceType::SpacingPatternDistanceType;
    const E: PatternDistanceType = PatternDistanceType::ExtentPatternDistanceType;

    fn axes(comp: &mut Component) -> (RectangularDirectionEntity, RectangularDirectionEntity) {
        let x = ConstructionAxisId::new(1);
        let y = ConstructionAxisId::new(2);
        comp.register_axis_geometry(
            x,
            InfiniteLine3D::create(Point3::ORIGIN, Vector3::new(1.0, 0.0, 0.0)).unwrap(),
        );
        comp.register_axis_geometry(
            y,
            InfiniteLine3D::create(Point3::ORIGIN, Vector3::new(0.0, 1.0, 0.0)).unwrap(),
        );
        (
            RectangularDirectionEntity::ConstructionAxis(x),
            RectangularDirectionEntity::ConstructionAxis(y),
        )
    }

    fn run(
        comp: &mut Component,
        entities: Vec<RectangularPatternEntity>,
        one: (f64, f64),
        two: (f64, f64),
        kind: PatternDistanceType,
    ) -> cw_features::FeatureId {
        let (x, y) = axes(comp);
        let mut input = RectangularPatternFeatures::create_input(
            entities,
            x,
            ValueInput::Real(one.0),
            ValueInput::Real(one.1),
            kind,
        )
        .unwrap();
        input.set_direction_two(
            Some(y),
            Some(ValueInput::Real(two.0)),
            Some(ValueInput::Real(two.1)),
        );
        let id = add_rectangular_pattern(comp, &input).unwrap();
        assert!(comp.computed(id).is_some());
        id
    }

    /// The unit cube pattern: the lower corner of every body, in id order.
    fn cube_corners(
        one: (f64, f64),
        two: (f64, f64),
        kind: PatternDistanceType,
    ) -> (Vec<[f64; 3]>, Vec<BodyId>) {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), block([0.0; 3], [1.0; 3]));
        let id = run(
            &mut comp,
            vec![RectangularPatternEntity::BRepBody(BodyId::new(0))],
            one,
            two,
            kind,
        );
        let corners = bodies(&comp)
            .into_iter()
            .map(|(b, m)| {
                check(&m, true, 1.0, 6.0, [6, 12, 8]);
                let (lo, _) = cw_features::body_ops::extent(comp.body_geometry(b).unwrap());
                [lo.x, lo.y, lo.z]
            })
            .collect();
        (corners, comp.result_bodies(id).to_vec())
    }

    #[test]
    fn body_copies_land_on_the_grid() {
        let (c, result) = cube_corners((3.0, 2.0), (2.0, 3.0), S);
        assert_eq!(
            c,
            vec![
                [0.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [4.0, 0.0, 0.0],
                [0.0, 3.0, 0.0],
                [2.0, 3.0, 0.0],
                [4.0, 3.0, 0.0],
            ]
        );
        // The new bodies first, the source last.
        let mut want: Vec<BodyId> = (1..6).map(BodyId::new).collect();
        want.push(BodyId::new(0));
        assert_eq!(result, want);
        let (c, _) = cube_corners((3.0, 4.0), (1.0, 0.0), E);
        assert_eq!(c, vec![[0.0; 3], [2.0, 0.0, 0.0], [4.0, 0.0, 0.0]]);
        let (c, _) = cube_corners((2.0, -3.0), (1.0, 0.0), S);
        assert_eq!(c, vec![[0.0; 3], [-3.0, 0.0, 0.0]]);
        // Overlapping copies stay separate bodies.
        let (c, _) = cube_corners((3.0, 0.5), (1.0, 0.0), S);
        assert_eq!(c, vec![[0.0; 3], [0.5, 0.0, 0.0], [1.0, 0.0, 0.0]]);
    }

    /// A symmetric pattern of the unit cube: the elements (id, name,
    /// translation x, y) and the lower corners of the bodies in id order.
    #[allow(clippy::type_complexity)]
    fn symmetric(
        one: (f64, f64),
        two: (f64, f64),
        sym_two: bool,
        kind: PatternDistanceType,
    ) -> (Vec<(u64, String, f64, f64)>, Vec<[f64; 2]>) {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), block([0.0; 3], [1.0; 3]));
        let (x, y) = axes(&mut comp);
        let mut input = RectangularPatternFeatures::create_input(
            vec![RectangularPatternEntity::BRepBody(BodyId::new(0))],
            x,
            ValueInput::Real(one.0),
            ValueInput::Real(one.1),
            kind,
        )
        .unwrap();
        input.set_direction_two(
            Some(y),
            Some(ValueInput::Real(two.0)),
            Some(ValueInput::Real(two.1)),
        );
        input.set_is_symmetric_in_direction_one(true);
        input.set_is_symmetric_in_direction_two(sym_two);
        let id = add_rectangular_pattern(&mut comp, &input).unwrap();
        let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.feature().unwrap().id(), id);
        let elements = feature
            .pattern_elements()
            .unwrap()
            .iter()
            .map(|e| {
                let m = e.transform().unwrap();
                let t = m.translation();
                (e.id(), e.name().to_owned(), t.x, t.y)
            })
            .collect();
        let corners = bodies(&comp)
            .into_iter()
            .map(|(b, m)| {
                check(&m, true, 1.0, 6.0, [6, 12, 8]);
                let (lo, _) = cw_features::body_ops::extent(comp.body_geometry(b).unwrap());
                [lo.x, lo.y]
            })
            .collect();
        (elements, corners)
    }

    fn named(list: &[(u64, &str, f64, f64)]) -> Vec<(u64, String, f64, f64)> {
        list.iter()
            .map(|(i, n, x, y)| (*i, (*n).to_owned(), *x, *y))
            .collect()
    }

    #[test]
    fn symmetric_spacing_runs_both_ways() {
        let (e, c) = symmetric((4.0, 2.0), (1.0, 0.0), false, S);
        assert_eq!(
            e,
            named(&[
                (0, "Occurrence7", -2.0, 0.0),
                (1, "Occurrence2", 0.0, 0.0),
                (2, "Occurrence4", 2.0, 0.0),
                (3, "Occurrence11", 4.0, 0.0),
            ])
        );
        // The source keeps Body1; the copies follow the element order.
        assert_eq!(c, vec![[0.0, 0.0], [-2.0, 0.0], [2.0, 0.0], [4.0, 0.0]]);
        let (e, c) = symmetric((5.0, 2.0), (1.0, 0.0), false, S);
        assert_eq!(
            e,
            named(&[
                (0, "Occurrence16", -4.0, 0.0),
                (1, "Occurrence7", -2.0, 0.0),
                (2, "Occurrence2", 0.0, 0.0),
                (3, "Occurrence4", 2.0, 0.0),
                (4, "Occurrence11", 4.0, 0.0),
            ])
        );
        assert_eq!(
            c,
            vec![[0.0, 0.0], [-4.0, 0.0], [-2.0, 0.0], [2.0, 0.0], [4.0, 0.0]]
        );
        let (e, c) = symmetric((2.0, 2.0), (1.0, 0.0), false, S);
        assert_eq!(
            e,
            named(&[(0, "Occurrence2", 0.0, 0.0), (1, "Occurrence4", 2.0, 0.0)])
        );
        assert_eq!(c, vec![[0.0, 0.0], [2.0, 0.0]]);
    }

    #[test]
    fn symmetric_extent_spans_the_longer_side() {
        let (e, c) = symmetric((3.0, 4.0), (1.0, 0.0), false, E);
        assert_eq!(
            e,
            named(&[
                (0, "Occurrence7", -4.0, 0.0),
                (1, "Occurrence2", 0.0, 0.0),
                (2, "Occurrence4", 4.0, 0.0),
            ])
        );
        assert_eq!(c, vec![[0.0, 0.0], [-4.0, 0.0], [4.0, 0.0]]);
        let (e, c) = symmetric((4.0, 6.0), (1.0, 0.0), false, E);
        assert_eq!(
            e,
            named(&[
                (0, "Occurrence7", -3.0, 0.0),
                (1, "Occurrence2", 0.0, 0.0),
                (2, "Occurrence4", 3.0, 0.0),
                (3, "Occurrence11", 6.0, 0.0),
            ])
        );
        assert_eq!(c, vec![[0.0, 0.0], [-3.0, 0.0], [3.0, 0.0], [6.0, 0.0]]);
    }

    #[test]
    fn symmetric_in_both_directions() {
        let (e, c) = symmetric((3.0, 2.0), (3.0, 3.0), true, S);
        assert_eq!(
            e,
            named(&[
                (0, "Occurrence14", -2.0, -3.0),
                (1, "Occurrence5", 0.0, -3.0),
                (2, "Occurrence9", 2.0, -3.0),
                (3, "Occurrence7", -2.0, 0.0),
                (4, "Occurrence2", 0.0, 0.0),
                (5, "Occurrence4", 2.0, 0.0),
                (6, "Occurrence10", -2.0, 3.0),
                (7, "Occurrence3", 0.0, 3.0),
                (8, "Occurrence6", 2.0, 3.0),
            ])
        );
        assert_eq!(
            c,
            vec![
                [0.0, 0.0],
                [-2.0, -3.0],
                [0.0, -3.0],
                [2.0, -3.0],
                [-2.0, 0.0],
                [2.0, 0.0],
                [-2.0, 3.0],
                [0.0, 3.0],
                [2.0, 3.0],
            ]
        );
    }

    /// The box with the 0.5 × 0.5 × 1 pocket at [−1.75, −1.25]² × [1, 2].
    fn pocketed() -> BRepBody {
        cw_features::body_ops::boolean(
            &std_box(),
            &block([-1.75, -1.75, 1.0], [-1.25, -1.25, 2.0]),
            cw_brep::BooleanType::Difference,
        )
        .unwrap()
        .unwrap()
    }

    #[test]
    fn a_feature_is_replayed_at_every_element() {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), pocketed());
        let (a, b) = (-1.75, -1.25);
        let profile = comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::new(a, a, 2.0),
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::new(a, a, 2.0),
                    Point3::new(b, a, 2.0),
                    Point3::new(b, b, 2.0),
                    Point3::new(a, b, 2.0),
                ],
                closed: true,
            },
        });
        let cut = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(-1.0)),
            FeatureOperations::CutFeatureOperation,
        )
        .unwrap();
        comp.compute_extrude(cut).unwrap();
        let id = run(
            &mut comp,
            vec![RectangularPatternEntity::Feature(cut)],
            (3.0, 1.0),
            (2.0, 2.0),
            S,
        );
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, true, 30.5, 76.0, [36, 84, 56]);
        assert_eq!(comp.result_bodies(id), &[BodyId::new(0)]);
    }

    #[test]
    fn faces_are_replayed_at_every_element() {
        let mut comp = Component::new();
        let body = pocketed();
        let pocket: Vec<FaceId> = body
            .faces()
            .into_iter()
            .filter(|f| {
                cw_features::body_ops::face_outer_polyline(&body, *f).is_some_and(|p| {
                    p.iter().all(|q| {
                        (-1.75..=-1.25).contains(&q.x)
                            && (-1.75..=-1.25).contains(&q.y)
                            && (1.0..=2.0).contains(&q.z)
                    })
                })
            })
            .collect();
        assert_eq!(pocket.len(), 5);
        comp.register_body_geometry(BodyId::new(0), body);
        run(
            &mut comp,
            pocket
                .into_iter()
                .map(RectangularPatternEntity::BRepFace)
                .collect(),
            (3.0, 1.0),
            (2.0, 2.0),
            S,
        );
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, true, 30.5, 76.0, [36, 84, 56]);
    }

    /// The text of a face pattern that encloses nothing to paste.
    pub(super) const NO_PASTE: &str = " / Compute Failed // ASM_PATTERN_FEATURES_NO_PASTE_INT_EDGES - \
        \u{20} No pattern instances could be intersected with the original body.\n    Try \
        adjusting the pattern settings, or changing the selections.";

    /// The face of `body` whose every outline point satisfies `on`.
    pub(super) fn face_where(body: &BRepBody, on: impl Fn(&Point3) -> bool) -> FaceId {
        let found: Vec<FaceId> = body
            .faces()
            .into_iter()
            .filter(|f| {
                cw_features::body_ops::face_outer_polyline(body, *f)
                    .is_some_and(|p| p.iter().all(&on))
            })
            .collect();
        assert_eq!(found.len(), 1);
        found[0]
    }

    /// A pattern of faces that enclose no volume fails with nothing made.
    #[track_caller]
    fn fails_with_nothing_to_paste(body: BRepBody, face: FaceId) {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), body.clone());
        let (x, y) = axes(&mut comp);
        let mut input = RectangularPatternFeatures::create_input(
            vec![RectangularPatternEntity::BRepFace(face)],
            x,
            ValueInput::Real(3.0),
            ValueInput::Real(1.0),
            S,
        )
        .unwrap();
        input.set_direction_two(
            Some(y),
            Some(ValueInput::Real(1.0)),
            Some(ValueInput::Real(0.0)),
        );
        let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
        assert_eq!(
            err.code(),
            cw_features::error::FeatureErrorCode::BadApiCallError
        );
        assert_eq!(err.message(), format!("R-Pattern1{NO_PASTE}"));
        assert_eq!(comp.iter_creation_order().count(), 0);
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        assert_eq!(b[0].1, measure(&body).unwrap());
    }

    #[test]
    fn one_face_of_a_box_has_nothing_to_paste() {
        let body = block([0.0; 3], [2.0; 3]);
        let top = face_where(&body, |q| q.z == 2.0);
        fails_with_nothing_to_paste(body.clone(), top);
        let side = face_where(&body, |q| q.x == 2.0);
        fails_with_nothing_to_paste(body, side);
    }

    #[test]
    fn the_floor_of_a_pocket_alone_has_nothing_to_paste() {
        let body = pocketed();
        let floor = face_where(&body, |q| {
            q.z == 1.0 && (-1.75..=-1.25).contains(&q.x) && (-1.75..=-1.25).contains(&q.y)
        });
        fails_with_nothing_to_paste(body, floor);
    }

    /// The std box with the 0.5 × 0.5 × 0.5 boss joined on its top at
    /// [−1.75, −1.25]², and the boss feature.
    fn bossed(comp: &mut Component) -> cw_features::FeatureId {
        // The extrude compute settles the boss tool; the body carries it
        // joined.
        let joined = cw_features::body_ops::boolean(
            &std_box(),
            &block([-1.75, -1.75, 2.0], [-1.25, -1.25, 2.5]),
            cw_brep::BooleanType::Union,
        )
        .unwrap()
        .unwrap();
        comp.register_body_geometry(BodyId::new(0), joined);
        let (a, b) = (-1.75, -1.25);
        let profile = comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::new(a, a, 2.0),
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::new(a, a, 2.0),
                    Point3::new(b, a, 2.0),
                    Point3::new(b, b, 2.0),
                    Point3::new(a, b, 2.0),
                ],
                closed: true,
            },
        });
        let boss = ExtrudeFeatures::add_simple(
            comp,
            Some(profile),
            Some(ValueInput::Real(0.5)),
            FeatureOperations::JoinFeatureOperation,
        )
        .unwrap();
        comp.compute_extrude(boss).unwrap();
        boss
    }

    #[test]
    fn a_boss_feature_is_joined_at_every_element() {
        let mut comp = Component::new();
        let boss = bossed(&mut comp);
        let id = run(
            &mut comp,
            vec![RectangularPatternEntity::Feature(boss)],
            (3.0, 1.0),
            (1.0, 0.0),
            S,
        );
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, true, 32.375, 67.0, [21, 48, 32]);
        assert_eq!(comp.result_bodies(id), &[BodyId::new(0)]);
    }

    #[test]
    fn boss_faces_are_joined_at_every_element() {
        let mut comp = Component::new();
        bossed(&mut comp);
        let body = comp.body_geometry(BodyId::new(0)).unwrap().clone();
        let faces: Vec<FaceId> = body
            .faces()
            .into_iter()
            .filter(|f| {
                cw_features::body_ops::face_outer_polyline(&body, *f).is_some_and(|p| {
                    p.iter().all(|q| {
                        (-1.75..=-1.25).contains(&q.x)
                            && (-1.75..=-1.25).contains(&q.y)
                            && (2.0..=2.5).contains(&q.z)
                    })
                })
            })
            .collect();
        assert_eq!(faces.len(), 5);
        run(
            &mut comp,
            faces
                .into_iter()
                .map(RectangularPatternEntity::BRepFace)
                .collect(),
            (3.0, 1.0),
            (1.0, 0.0),
            S,
        );
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, true, 32.375, 67.0, [21, 48, 32]);
    }

    #[test]
    fn a_new_body_feature_makes_new_bodies() {
        let mut comp = Component::new();
        // The extrude compute settles the cube tool; its body is registered.
        comp.register_body_geometry(BodyId::new(0), block([0.0; 3], [1.0; 3]));
        let profile = comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(1.0, 0.0, 0.0),
                    Point3::new(1.0, 1.0, 0.0),
                    Point3::new(0.0, 1.0, 0.0),
                ],
                closed: true,
            },
        });
        let cube = ExtrudeFeatures::add_simple(
            &mut comp,
            Some(profile),
            Some(ValueInput::Real(1.0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        comp.compute_extrude(cube).unwrap();
        let first = bodies(&comp);
        assert_eq!(first.len(), 1);
        let source = first[0].0;
        let id = run(
            &mut comp,
            vec![RectangularPatternEntity::Feature(cube)],
            (3.0, 2.0),
            (1.0, 0.0),
            S,
        );
        let b = bodies(&comp);
        assert_eq!(b.len(), 3);
        let mut corners = Vec::new();
        for (body, m) in &b {
            check(m, true, 1.0, 6.0, [6, 12, 8]);
            corners.push(
                cw_features::body_ops::extent(comp.body_geometry(*body).unwrap())
                    .0
                    .x,
            );
        }
        assert_eq!(corners, vec![0.0, 2.0, 4.0]);
        let result = comp.result_bodies(id);
        assert_eq!(result.len(), 2);
        assert!(!result.contains(&source));
    }
}

// ---------------------------------------------------------------------------
// Delete face
// ---------------------------------------------------------------------------

mod delete_face {
    use super::*;
    use cw_brep::BooleanType;
    use cw_features::add_delete_face;
    use cw_features::body_ops::{boolean, face_outer_polyline};
    use cw_features::error::FeatureErrorCode;
    use cw_topology::FaceId;

    fn faces_where(body: &BRepBody, keep: impl Fn(&Point3) -> bool) -> Vec<FaceId> {
        body.faces()
            .into_iter()
            .filter(|f| face_outer_polyline(body, *f).is_some_and(|p| p.iter().all(&keep)))
            .collect()
    }

    fn delete(
        body: BRepBody,
        faces: Vec<FaceId>,
    ) -> Result<BodyMeasure, cw_features::FeatureError> {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), body);
        let id = add_delete_face(&mut comp, faces)?.unwrap();
        assert!(comp.computed(id).is_some());
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        Ok(b[0].1)
    }

    /// The healed box: the reference reads the plain 4 × 4 × 2 box back.
    #[track_caller]
    fn plain_box(m: &BodyMeasure) {
        check(m, true, 32.0, 64.0, [6, 12, 8]);
    }

    #[test]
    fn a_chamfer_heals_by_extending_its_neighbours() {
        // The 0.5 chamfer on the edge x = 2, z = 2.
        let n = Vector3::new(1.0, 0.0, 1.0) * std::f64::consts::FRAC_1_SQRT_2;
        let p0 = Point3::new(1.75, 0.0, 1.75);
        let obb = OrientedBoundingBox3D::create(
            p0 + n * 1.0,
            n,
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            10.0,
            10.0,
        )
        .unwrap();
        let wedge = TemporaryBRepManager::get().create_box(&obb).unwrap();
        let body = boolean(&std_box(), &wedge, BooleanType::Difference)
            .unwrap()
            .unwrap();
        let chamfer = faces_where(&body, |q| (q.x + q.z - 3.5).abs() < 1e-9);
        assert_eq!(chamfer.len(), 1);
        plain_box(&delete(body, chamfer).unwrap());
    }

    #[test]
    fn a_pocket_is_filled() {
        let body = boolean(
            &std_box(),
            &block([-1.0, -1.0, 1.0], [1.0, 1.0, 2.0]),
            BooleanType::Difference,
        )
        .unwrap()
        .unwrap();
        let pocket = faces_where(&body, |q| {
            q.x.abs() <= 1.0 && q.y.abs() <= 1.0 && (1.0..=2.0).contains(&q.z)
        });
        assert_eq!(pocket.len(), 5);
        plain_box(&delete(body, pocket).unwrap());
    }

    #[test]
    fn a_boss_is_removed() {
        let body = boolean(
            &std_box(),
            &block([-1.0, -1.0, 2.0], [1.0, 1.0, 3.0]),
            BooleanType::Union,
        )
        .unwrap()
        .unwrap();
        let boss = faces_where(&body, |q| {
            q.x.abs() <= 1.0 && q.y.abs() <= 1.0 && (2.0..=3.0).contains(&q.z)
        });
        assert_eq!(boss.len(), 5);
        plain_box(&delete(body, boss).unwrap());
    }

    #[test]
    fn a_through_hole_is_filled() {
        let body = boolean(
            &std_box(),
            &cylinder(0.0, 0.0, 0.5, 0.0, 2.0),
            BooleanType::Difference,
        )
        .unwrap()
        .unwrap();
        let hole: Vec<FaceId> = body
            .faces()
            .into_iter()
            .filter(|f| {
                matches!(
                    body.face(*f).unwrap().surface,
                    cw_geom::Surface::Cylinder(_)
                )
            })
            .collect();
        assert_eq!(hole.len(), 1);
        plain_box(&delete(body, hole).unwrap());
    }

    #[test]
    fn the_top_of_a_box_cannot_heal() {
        let body = std_box();
        let top = faces_where(&body, |q| q.z == 2.0);
        let err = delete(body, top).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            err.message(),
            "DeleteFace1 / Compute Failed // DELETE_FACES_FAILED_TO_FILL_GAP - Cannot delete \
             individual faces. To delete the whole body, please use the Browser or Selection \
             Filters."
        );
    }
}

// ---------------------------------------------------------------------------
// Surface utilities
// ---------------------------------------------------------------------------

mod surface_utilities {
    use super::*;
    use cw_features::body_ops::{extent, face_outer_polyline};
    use cw_features::{UnstitchEntity, add_surface_delete_face, add_unstitch};
    use cw_topology::FaceId;

    /// The face of the box whose every outline point satisfies `on`.
    fn face_where(body: &BRepBody, on: impl Fn(&Point3) -> bool) -> FaceId {
        let found: Vec<FaceId> = body
            .faces()
            .into_iter()
            .filter(|f| face_outer_polyline(body, *f).is_some_and(|p| p.iter().all(&on)))
            .collect();
        assert_eq!(found.len(), 1);
        found[0]
    }

    fn top(body: &BRepBody) -> FaceId {
        face_where(body, |q| q.z == 2.0)
    }

    fn box_component() -> (Component, BRepBody) {
        let body = std_box();
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), body.clone());
        (comp, body)
    }

    /// The extents of the registered bodies, rounded, in id order.
    fn extents(comp: &Component) -> Vec<[[f64; 3]; 2]> {
        comp.resolved_body_geometries()
            .into_iter()
            .map(|(_, b)| {
                let (lo, hi) = extent(b);
                [[lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z]].map(|p| p.map(|c| (c * 1e9).round() / 1e9))
            })
            .collect()
    }

    #[test]
    fn surface_delete_of_the_top_leaves_an_open_box() {
        let (mut comp, body) = box_component();
        add_surface_delete_face(&mut comp, vec![top(&body)])
            .unwrap()
            .unwrap();
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        assert_eq!(b[0].0, BodyId::new(0));
        check(&b[0].1, false, 0.0, 48.0, [5, 12, 8]);
    }

    #[test]
    fn surface_delete_of_the_top_and_a_side() {
        let (mut comp, body) = box_component();
        let side = face_where(&body, |q| q.x == 2.0);
        add_surface_delete_face(&mut comp, vec![top(&body), side])
            .unwrap()
            .unwrap();
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, false, 0.0, 40.0, [4, 11, 8]);
    }

    #[test]
    fn unstitching_the_top_makes_it_a_body() {
        let (mut comp, body) = box_component();
        add_unstitch(&mut comp, vec![UnstitchEntity::Face(top(&body))], false).unwrap();
        let b = bodies(&comp);
        assert_eq!(b.len(), 2);
        assert_eq!(b[0].0, BodyId::new(0));
        check(&b[0].1, false, 0.0, 48.0, [5, 12, 8]);
        check(&b[1].1, false, 0.0, 16.0, [1, 4, 4]);
        assert_eq!(extents(&comp)[1], [[-2.0, -2.0, 2.0], [2.0, 2.0, 2.0]]);
    }

    /// Every face becomes its own sheet, in the box's face order, and the
    /// box itself goes: by all faces, by the body, or by a chained face.
    #[track_caller]
    fn all_six(comp: &Component, body: &BRepBody) {
        let b = bodies(comp);
        assert_eq!(b.len(), 6);
        assert!(b.iter().all(|(id, _)| *id != BodyId::new(0)));
        for (_, m) in &b {
            assert!(!m.is_solid);
            assert_eq!([m.faces, m.edges, m.vertices], [1, 4, 4]);
        }
        let want: Vec<[[f64; 3]; 2]> = body
            .faces()
            .into_iter()
            .map(|f| {
                let one = cw_features::body_ops::keep_faces(body, &[f], true);
                let (lo, hi) = extent(&one);
                [[lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z]]
            })
            .collect();
        assert_eq!(extents(comp), want);
        let mut areas: Vec<f64> = b.iter().map(|(_, m)| m.area).collect();
        areas.sort_by(f64::total_cmp);
        assert_eq!(areas, [8.0, 8.0, 8.0, 8.0, 16.0, 16.0]);
    }

    #[test]
    fn unstitching_every_face() {
        let (mut comp, body) = box_component();
        let faces = body.faces().into_iter().map(UnstitchEntity::Face).collect();
        add_unstitch(&mut comp, faces, false).unwrap();
        all_six(&comp, &body);
    }

    #[test]
    fn unstitching_the_body() {
        let (mut comp, body) = box_component();
        add_unstitch(&mut comp, vec![UnstitchEntity::Body(BodyId::new(0))], false).unwrap();
        all_six(&comp, &body);
    }

    #[test]
    fn stitching_the_unstitched_box_gives_the_solid_back() {
        use cw_features::extrude::FeatureOperations;
        use cw_features::{StitchFeatures, ValueInput, add_stitch};
        let (mut comp, _) = box_component();
        add_unstitch(&mut comp, vec![UnstitchEntity::Body(BodyId::new(0))], false).unwrap();
        let sheets: Vec<BodyId> = bodies(&comp).into_iter().map(|(id, _)| id).collect();
        let input = StitchFeatures::create_input(
            sheets,
            ValueInput::Real(0.01),
            FeatureOperations::NewBodyFeatureOperation,
        );
        add_stitch(&mut comp, &input).unwrap().unwrap();
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        // The sixth unstitched sheet was Body7; the stitch makes Body8.
        assert_eq!(b[0].0, BodyId::new(7));
        check(&b[0].1, true, 32.0, 64.0, [6, 12, 8]);
        assert_eq!(extents(&comp)[0], [[-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]]);
    }

    fn patch(shape: cw_features::extrude::ProfileShape) -> Component {
        use cw_features::extrude::{FeatureOperations, ProfileGeometry};
        use cw_features::{PatchBoundaryCurve, PatchFeatures, add_patch};
        let mut comp = Component::new();
        let profile = comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::new(0.0, 0.0, 0.0),
            shape,
        });
        let input = PatchFeatures::new(&comp)
            .create_input(
                PatchBoundaryCurve::Profile(profile),
                FeatureOperations::NewBodyFeatureOperation,
            )
            .unwrap();
        add_patch(&mut comp, &input).unwrap();
        comp
    }

    fn square() -> cw_features::extrude::ProfileShape {
        cw_features::extrude::ProfileShape::Polygon {
            points: vec![
                Point3::new(-2.0, -2.0, 0.0),
                Point3::new(2.0, -2.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                Point3::new(-2.0, 2.0, 0.0),
            ],
            closed: true,
        }
    }

    /// The normal of the one face of a sheet at its centre, and whether the
    /// face runs against its surface.
    fn sheet_normal(body: &BRepBody) -> (Vector3, bool) {
        use cw_math::eval::SurfaceEvaluator;
        let f = body.faces()[0];
        let eval = body.face_evaluator(f).unwrap();
        let r = eval.parametric_range();
        let mid = cw_math::Point2::new(0.5 * (r.min.x + r.max.x), 0.5 * (r.min.y + r.max.y));
        (
            eval.normal_at_parameter(mid).unwrap(),
            body.is_param_reversed(f),
        )
    }

    #[test]
    fn a_square_patch() {
        let comp = patch(square());
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, false, 0.0, 16.0, [1, 4, 4]);
        assert_eq!(extents(&comp)[0], [[-2.0, -2.0, 0.0], [2.0, 2.0, 0.0]]);
        let (n, reversed) = sheet_normal(comp.resolved_body_geometries()[0].1);
        assert!((n - Vector3::new(0.0, 0.0, 1.0)).length() < TOL);
        assert!(!reversed);
    }

    #[test]
    fn a_circle_patch() {
        let comp = patch(cw_features::extrude::ProfileShape::Circle {
            center: Point3::new(0.0, 0.0, 0.0),
            radius: 1.0,
        });
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, false, 0.0, std::f64::consts::PI, [1, 1, 1]);
        assert_eq!(extents(&comp)[0], [[-1.0, -1.0, 0.0], [1.0, 1.0, 0.0]]);
    }

    #[test]
    fn reverse_normal_turns_the_patch_over() {
        use cw_features::add_reverse_normal;
        let mut comp = patch(square());
        let id = comp.resolved_body_geometries()[0].0;
        add_reverse_normal(&mut comp, Some(vec![id]))
            .unwrap()
            .unwrap();
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        assert_eq!(b[0].0, id);
        check(&b[0].1, false, 0.0, 16.0, [1, 4, 4]);
        let body = comp.resolved_body_geometries()[0].1;
        let (n, reversed) = sheet_normal(body);
        assert!((n - Vector3::new(0.0, 0.0, -1.0)).length() < TOL);
        assert!(reversed);
        // The surface itself keeps its normal.
        let cw_geom::Surface::Plane(plane) = &body.face(body.faces()[0]).unwrap().surface else {
            panic!("the patch is planar");
        };
        assert!((plane.normal() - Vector3::new(0.0, 0.0, 1.0)).length() < TOL);
    }

    #[test]
    fn remove_takes_the_body_away() {
        use cw_features::{RemoveItem, add_remove};
        let (mut comp, _) = box_component();
        comp.register_body_geometry(BodyId::new(1), block([5.0, -1.0, 0.0], [7.0, 1.0, 1.0]));
        add_remove(&mut comp, Some(RemoveItem::Body(BodyId::new(1)))).unwrap();
        let b = bodies(&comp);
        assert_eq!(b.len(), 1);
        assert_eq!(b[0].0, BodyId::new(0));
        check(&b[0].1, true, 32.0, 64.0, [6, 12, 8]);
    }

    #[test]
    fn unstitching_a_chained_face() {
        let (mut comp, body) = box_component();
        add_unstitch(&mut comp, vec![UnstitchEntity::Face(top(&body))], true).unwrap();
        all_six(&comp, &body);
    }
}

// ---------------------------------------------------------------------------
// Direct edits
// ---------------------------------------------------------------------------

mod direct_edits {
    use super::*;
    use cw_features::body_ops::face_outer_polyline;
    use cw_features::{OffsetFacesFeatures, ValueInput, add_offset_faces};
    use cw_topology::FaceId;

    fn face_where(body: &BRepBody, on: impl Fn(&Point3) -> bool) -> FaceId {
        let found: Vec<FaceId> = body
            .faces()
            .into_iter()
            .filter(|f| face_outer_polyline(body, *f).is_some_and(|p| p.iter().all(&on)))
            .collect();
        assert_eq!(found.len(), 1);
        found[0]
    }

    fn extent_of(comp: &Component) -> [[f64; 3]; 2] {
        let (lo, hi) = cw_features::body_ops::extent(comp.resolved_body_geometries()[0].1);
        [[lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z]].map(|p| p.map(|c| (c * 1e9).round() / 1e9))
    }

    fn offset(
        body: BRepBody,
        faces: impl Fn(&BRepBody) -> Vec<FaceId>,
        d: f64,
    ) -> Result<Component, cw_features::FeatureError> {
        let mut comp = Component::new();
        let faces = faces(&body);
        comp.register_body_geometry(BodyId::new(0), body);
        let input = OffsetFacesFeatures::create_input(faces, ValueInput::Real(d)).unwrap();
        add_offset_faces(&mut comp, &input)?.unwrap();
        Ok(comp)
    }

    #[test]
    fn offset_faces_moves_the_top_up() {
        let comp = offset(std_box(), |b| vec![face_where(b, |q| q.z == 2.0)], 1.0).unwrap();
        let b = bodies(&comp);
        check(&b[0].1, true, 48.0, 80.0, [6, 12, 8]);
        assert_eq!(extent_of(&comp), [[-2.0, -2.0, 0.0], [2.0, 2.0, 3.0]]);
    }

    #[test]
    fn offset_faces_moves_a_side_in() {
        let comp = offset(std_box(), |b| vec![face_where(b, |q| q.x == 2.0)], -0.5).unwrap();
        let b = bodies(&comp);
        check(&b[0].1, true, 28.0, 58.0, [6, 12, 8]);
        assert_eq!(extent_of(&comp), [[-2.0, -2.0, 0.0], [1.5, 2.0, 2.0]]);
    }

    #[test]
    fn offset_faces_moves_the_top_and_a_side() {
        let comp = offset(
            std_box(),
            |b| vec![face_where(b, |q| q.z == 2.0), face_where(b, |q| q.x == 2.0)],
            0.5,
        )
        .unwrap();
        let b = bodies(&comp);
        check(&b[0].1, true, 45.0, 78.5, [6, 12, 8]);
        assert_eq!(extent_of(&comp), [[-2.0, -2.0, 0.0], [2.5, 2.0, 2.5]]);
    }

    #[test]
    fn offset_faces_raises_a_pocket_floor() {
        let pocketed = cw_features::body_ops::boolean(
            &std_box(),
            &block([-1.0, -1.0, 1.0], [1.0, 1.0, 2.0]),
            cw_brep::BooleanType::Difference,
        )
        .unwrap()
        .unwrap();
        let comp = offset(
            pocketed,
            |b| {
                vec![face_where(b, |q| {
                    q.z == 1.0 && q.x.abs() <= 1.0 && q.y.abs() <= 1.0
                })]
            },
            0.5,
        )
        .unwrap();
        let b = bodies(&comp);
        check(&b[0].1, true, 30.0, 68.0, [11, 24, 16]);
    }

    fn replace(target: impl FnOnce(&mut Component) -> cw_features::ReplaceFaceTarget) -> Component {
        use cw_features::{ReplaceFaceFeatures, add_replace_face};
        let mut comp = Component::new();
        let body = std_box();
        let top = face_where(&body, |q| q.z == 2.0);
        comp.register_body_geometry(BodyId::new(0), body);
        let target = target(&mut comp);
        let input = ReplaceFaceFeatures::create_input(vec![top], false, target);
        add_replace_face(&mut comp, &input).unwrap();
        comp
    }

    fn plane_at(
        comp: &mut Component,
        origin: Point3,
        normal: Vector3,
    ) -> cw_features::ReplaceFaceTarget {
        use cw_features::extent::PlaneId;
        comp.register_plane_geometry(
            PlaneId::new(7),
            cw_geom::Plane::create(origin, normal).unwrap(),
        );
        cw_features::ReplaceFaceTarget::ConstructionPlane(PlaneId::new(7))
    }

    #[test]
    fn replace_face_with_a_plane_above_or_below() {
        let up = Vector3::new(0.0, 0.0, 1.0);
        let comp = replace(|c| plane_at(c, Point3::new(0.0, 0.0, 3.0), up));
        check(&bodies(&comp)[0].1, true, 48.0, 80.0, [6, 12, 8]);
        assert_eq!(extent_of(&comp), [[-2.0, -2.0, 0.0], [2.0, 2.0, 3.0]]);
        let comp = replace(|c| plane_at(c, Point3::new(0.0, 0.0, 1.0), up));
        check(&bodies(&comp)[0].1, true, 16.0, 48.0, [6, 12, 8]);
        assert_eq!(extent_of(&comp), [[-2.0, -2.0, 0.0], [2.0, 2.0, 1.0]]);
    }

    #[test]
    fn replace_face_with_a_tilted_plane() {
        // The XY plane turned 10° about the Y axis, offset 2 along its normal.
        let a = 10f64.to_radians();
        let n = Vector3::new(a.sin(), 0.0, a.cos());
        let comp = replace(|c| plane_at(c, Point3::ORIGIN + n * 2.0, n));
        let b = bodies(&comp);
        let m = &b[0].1;
        assert!((m.volume - 32.493_651_580_343_86).abs() < 1e-9, "{m:?}");
        assert!((m.area - 64.740_477_370_515_78).abs() < 1e-9, "{m:?}");
        assert_eq!([m.faces, m.edges, m.vertices], [6, 12, 8]);
        let (_, hi) = cw_features::body_ops::extent(comp.resolved_body_geometries()[0].1);
        assert!((hi.z - 2.383_507_185_188_421).abs() < 1e-9);
    }

    #[test]
    fn replace_face_with_a_surface_body() {
        let comp = replace(|c| {
            // The 10 × 10 sheet at z = 3, kept as the bottom of a slab so its
            // face handle differs from the box top's.
            let slab = block([-5.0, -5.0, 3.0], [5.0, 5.0, 4.0]);
            let bottom = face_where(&slab, |q| q.z == 3.0);
            let sheet = cw_features::body_ops::keep_faces(&slab, &[bottom], true);
            c.register_body_geometry(BodyId::new(1), sheet);
            cw_features::ReplaceFaceTarget::SurfaceBody(BodyId::new(1))
        });
        let b = bodies(&comp);
        assert_eq!(b.len(), 2);
        check(&b[0].1, true, 48.0, 80.0, [6, 12, 8]);
        check(&b[1].1, false, 0.0, 100.0, [1, 4, 4]);
    }

    #[test]
    fn offset_faces_through_the_body_fails() {
        let err = offset(std_box(), |b| vec![face_where(b, |q| q.z == 2.0)], -3.0).unwrap_err();
        assert_eq!(
            err.code(),
            cw_features::error::FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            err.message(),
            "OffsetFaces1 / Compute Failed // ASM_RBI_NO_LUMP_LEFT -   The operation does not \
             cause a meaningful shape change.\n    Try adjusting the values or changing the \
             input geometry."
        );
    }
}

// ---------------------------------------------------------------------------
// Move
// ---------------------------------------------------------------------------

mod moves {
    use super::*;
    use cw_features::sweep::ConstructionAxisId;
    use cw_features::{
        MoveEntity, MoveFeature, MoveFeatures, MoveLinearEntity, MoveTransform, ValueInput,
        add_move,
    };

    fn extent_of(comp: &Component) -> [[f64; 3]; 2] {
        let (lo, hi) = cw_features::body_ops::extent(comp.resolved_body_geometries()[0].1);
        [[lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z]].map(|p| p.map(|c| (c * 1e9).round() / 1e9))
    }

    fn translated() -> (Component, cw_features::FeatureId) {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), std_box());
        let mut input = MoveFeatures::new(&comp)
            .create_input2(vec![MoveEntity::BRepBody(BodyId::new(0))])
            .unwrap();
        input.define_as_translate_xyz(
            ValueInput::Real(1.0),
            ValueInput::Real(0.0),
            ValueInput::Real(0.5),
            true,
        );
        let id = add_move(&mut comp, &input).unwrap();
        (comp, id)
    }

    #[test]
    fn a_body_is_translated() {
        let (comp, _) = translated();
        check(&bodies(&comp)[0].1, true, 32.0, 64.0, [6, 12, 8]);
        assert_eq!(extent_of(&comp), [[-1.0, -2.0, 0.5], [3.0, 2.0, 2.5]]);
    }

    #[test]
    fn a_redefined_move_starts_from_the_body_it_read() {
        let (mut comp, id) = translated();
        comp.roll_to(id).unwrap();
        MoveFeature::redefine_as_translate_xyz(
            &mut comp,
            id,
            ValueInput::Real(1.0),
            ValueInput::Real(0.0),
            ValueInput::Real(0.5),
            true,
        )
        .unwrap();
        assert_eq!(extent_of(&comp), [[-1.0, -2.0, 0.5], [3.0, 2.0, 2.5]]);
    }

    #[test]
    fn a_body_is_rotated() {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), std_box());
        let z = ConstructionAxisId::new(3);
        comp.register_axis_geometry(
            z,
            cw_geom::InfiniteLine3D::create(Point3::ORIGIN, Vector3::new(0.0, 0.0, 1.0)).unwrap(),
        );
        let mut input = MoveFeatures::new(&comp)
            .create_input2(vec![MoveEntity::BRepBody(BodyId::new(0))])
            .unwrap();
        input.define_as_rotate(
            MoveLinearEntity::ConstructionAxis(z),
            ValueInput::Real(std::f64::consts::FRAC_PI_4),
        );
        add_move(&mut comp, &input).unwrap();
        check(&bodies(&comp)[0].1, true, 32.0, 64.0, [6, 12, 8]);
        let r = 2.0 * std::f64::consts::SQRT_2;
        let r = (r * 1e9).round() / 1e9;
        assert_eq!(extent_of(&comp), [[-r, -r, 0.0], [r, r, 2.0]]);
    }

    #[test]
    fn faces_of_a_parametric_design_make_no_move() {
        let mut comp = Component::new();
        let body = std_box();
        let top = body.faces()[0];
        comp.register_body_geometry(BodyId::new(0), body);
        let mut input = MoveFeatures::new(&comp)
            .create_input2(vec![MoveEntity::BRepFace(top)])
            .unwrap();
        input.define_as_translate_xyz(
            ValueInput::Real(1.0),
            ValueInput::Real(0.0),
            ValueInput::Real(0.5),
            true,
        );
        let err = add_move(&mut comp, &input).unwrap_err();
        assert_eq!(
            err.code(),
            cw_features::error::FeatureErrorCode::InternalValidationError
        );
        assert_eq!(extent_of(&comp), [[-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]]);
    }

    #[test]
    fn faces_of_a_direct_design_are_tweaked() {
        let mut comp = Component::new_direct();
        let body = std_box();
        let top = body.faces()[0];
        comp.register_body_geometry(BodyId::new(0), body);
        let mut input = MoveFeatures::new(&comp)
            .create_input2(vec![MoveEntity::BRepFace(top)])
            .unwrap();
        input
            .set_transform(MoveTransform::translation(0.0, 0.0, 0.5))
            .unwrap();
        let _ = add_move(&mut comp, &input);
        check(&bodies(&comp)[0].1, true, 40.0, 72.0, [6, 12, 8]);
        assert_eq!(extent_of(&comp), [[-2.0, -2.0, 0.0], [2.0, 2.0, 2.5]]);
    }
}

// ---------------------------------------------------------------------------
// Thicken and surface offset
// ---------------------------------------------------------------------------

mod thicken_and_offset {
    use super::*;
    use cw_features::body_ops::{extent, face_outer_polyline, keep_faces};
    use cw_features::extrude::{FeatureOperations, ProfileGeometry, ProfileShape};
    use cw_features::{FeatureErrorCode, FeatureId};
    use cw_features::{
        OffsetFeatures, PatchBoundaryCurve, PatchFeatures, ThickenFeatures, ValueInput, add_offset,
        add_patch, add_thicken,
    };
    use cw_topology::FaceId;

    /// A square patch `[-h, h]²` at z = 0 with its normal up; returns its
    /// body id.
    fn add_square_patch(comp: &mut Component, h: f64) -> BodyId {
        let before: Vec<BodyId> = comp
            .resolved_body_geometries()
            .iter()
            .map(|(id, _)| *id)
            .collect();
        let profile = comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::new(-h, -h, 0.0),
                    Point3::new(h, -h, 0.0),
                    Point3::new(h, h, 0.0),
                    Point3::new(-h, h, 0.0),
                ],
                closed: true,
            },
        });
        let input = PatchFeatures::new(comp)
            .create_input(
                PatchBoundaryCurve::Profile(profile),
                FeatureOperations::NewBodyFeatureOperation,
            )
            .unwrap();
        add_patch(comp, &input).unwrap();
        comp.resolved_body_geometries()
            .iter()
            .map(|(id, _)| *id)
            .find(|id| !before.contains(id))
            .unwrap()
    }

    fn only_face(comp: &Component, body: BodyId) -> FaceId {
        comp.body_geometry(body).unwrap().faces()[0]
    }

    fn thicken(
        comp: &mut Component,
        faces: Vec<FaceId>,
        t: f64,
        symmetric: bool,
        op: FeatureOperations,
    ) -> Result<FeatureId, cw_features::FeatureError> {
        let input = ThickenFeatures::create_input(faces, ValueInput::Real(t), symmetric, op, true);
        add_thicken(comp, &input)
    }

    fn rounded_extent(b: &BRepBody) -> [[f64; 3]; 2] {
        let (lo, hi) = extent(b);
        [[lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z]].map(|p| p.map(|c| (c * 1e9).round() / 1e9))
    }

    /// Thickens the 4 × 4 patch: the new solid first in the result, the
    /// sheet after it, and the solid's extent.
    fn patch_slab(t: f64, symmetric: bool) -> [[f64; 3]; 2] {
        let mut comp = Component::new();
        let sheet = add_square_patch(&mut comp, 2.0);
        let face = only_face(&comp, sheet);
        let id = thicken(
            &mut comp,
            vec![face],
            t,
            symmetric,
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        let result = comp.result_bodies(id).to_vec();
        assert_eq!(result.len(), 2);
        assert_eq!(result[1], sheet);
        check(
            &measure(comp.body_geometry(sheet).unwrap()).unwrap(),
            false,
            0.0,
            16.0,
            [1, 4, 4],
        );
        let solid = comp.body_geometry(result[0]).unwrap();
        let m = measure(solid).unwrap();
        let h = if symmetric { 4.0 * t.abs() } else { t.abs() };
        check(&m, true, 16.0 * h, 32.0 + 16.0 * h, [6, 12, 8]);
        rounded_extent(solid)
    }

    #[test]
    fn a_patch_thickens_along_its_normal() {
        assert_eq!(patch_slab(0.5, false), [[-2.0, -2.0, 0.0], [2.0, 2.0, 0.5]]);
        assert_eq!(
            patch_slab(-0.5, false),
            [[-2.0, -2.0, -0.5], [2.0, 2.0, 0.0]]
        );
    }

    #[test]
    fn a_symmetric_thicken_goes_twice_the_thickness_each_way() {
        assert_eq!(patch_slab(0.5, true), [[-2.0, -2.0, -1.0], [2.0, 2.0, 1.0]]);
    }

    #[test]
    fn a_zero_thickness_fails() {
        let mut comp = Component::new();
        let sheet = add_square_patch(&mut comp, 2.0);
        let face = only_face(&comp, sheet);
        let err = thicken(
            &mut comp,
            vec![face],
            0.0,
            false,
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), "invalid input thickness");
    }

    #[test]
    fn a_face_of_a_solid_cannot_be_thickened() {
        let mut comp = Component::new();
        let body = std_box();
        let top = body
            .faces()
            .into_iter()
            .find(|f| face_outer_polyline(&body, *f).is_some_and(|p| p.iter().all(|q| q.z == 2.0)))
            .unwrap();
        comp.register_body_geometry(BodyId::new(0), body);
        for op in [
            FeatureOperations::NewBodyFeatureOperation,
            FeatureOperations::JoinFeatureOperation,
        ] {
            let err = thicken(&mut comp, vec![top], 0.5, false, op).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(err.message(), "input face cannot be from solid body");
        }
    }

    #[test]
    fn a_cylindrical_sheet_thickens_outward() {
        let mut comp = Component::new();
        let solid = cylinder(0.0, 0.0, 1.0, 0.0, 2.0);
        let side = solid
            .faces()
            .into_iter()
            .find(|f| {
                matches!(
                    solid.face(*f).unwrap().surface,
                    cw_geom::Surface::Cylinder(_)
                )
            })
            .unwrap();
        let sheet = keep_faces(&solid, &[side], true);
        check(
            &measure(&sheet).unwrap(),
            false,
            0.0,
            4.0 * std::f64::consts::PI,
            [1, 2, 2],
        );
        let face = sheet.faces()[0];
        comp.register_body_geometry(BodyId::new(0), sheet);
        let id = thicken(
            &mut comp,
            vec![face],
            0.25,
            false,
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        let result = comp.result_bodies(id).to_vec();
        assert_eq!(result.len(), 2);
        assert_eq!(result[1], BodyId::new(0));
        let tube = comp.body_geometry(result[0]).unwrap();
        check(
            &measure(tube).unwrap(),
            true,
            3.534291735288668,
            31.808625617596658,
            [4, 4, 4],
        );
        assert_eq!(
            rounded_extent(tube),
            [[-1.25, -1.25, 0.0], [1.25, 1.25, 2.0]]
        );
    }

    /// A 2 × 2 sheet at z = 0 with its normal up, whose face handle no box
    /// face shares (face handles are per body; a bare handle names a face
    /// only when one body holds it): the floor of a pocket, kept as a sheet
    /// and moved down.
    fn unique_square_sheet() -> BRepBody {
        use cw_brep::BooleanType;
        use cw_features::body_ops::{boolean, transformed};
        let pocketed = boolean(
            &std_box(),
            &block([-1.0, -1.0, 1.0], [1.0, 1.0, 2.0]),
            BooleanType::Difference,
        )
        .unwrap()
        .unwrap();
        let floor = pocketed
            .faces()
            .into_iter()
            .find(|f| {
                face_outer_polyline(&pocketed, *f).is_some_and(|p| {
                    p.iter()
                        .all(|q| q.z == 1.0 && q.x.abs() <= 1.0 && q.y.abs() <= 1.0)
                })
            })
            .unwrap();
        assert!(floor.index() >= 6);
        let sheet = keep_faces(&pocketed, &[floor], true);
        transformed(
            &sheet,
            cw_math::Matrix4::from_translation(Vector3::new(0.0, 0.0, -1.0)),
        )
        .unwrap()
    }

    #[test]
    fn a_thickened_patch_joins_the_box_it_touches() {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), std_box());
        let sheet_body = unique_square_sheet();
        let face = sheet_body.faces()[0];
        let sheet = BodyId::new(1);
        comp.register_body_geometry(sheet, sheet_body);
        let id = thicken(
            &mut comp,
            vec![face],
            -0.5,
            false,
            FeatureOperations::JoinFeatureOperation,
        )
        .unwrap();
        assert_eq!(comp.result_bodies(id), &[BodyId::new(0), sheet]);
        let b = bodies(&comp);
        assert_eq!(b.len(), 2);
        check(&b[0].1, true, 34.0, 68.0, [11, 24, 16]);
        assert_eq!(
            rounded_extent(comp.body_geometry(BodyId::new(0)).unwrap()),
            [[-2.0, -2.0, -0.5], [2.0, 2.0, 2.0]]
        );
        check(&b[1].1, false, 0.0, 4.0, [1, 4, 4]);
    }

    /// Offsets faces of the box chosen by `pick`; returns the offset sheet.
    fn offset_box(pick: impl Fn(&[Point3]) -> bool, d: f64) -> (Component, FeatureId) {
        let mut comp = Component::new();
        let body = std_box();
        let faces: Vec<FaceId> = body
            .faces()
            .into_iter()
            .filter(|f| face_outer_polyline(&body, *f).is_some_and(|p| pick(&p)))
            .collect();
        comp.register_body_geometry(BodyId::new(0), body);
        let input = OffsetFeatures::create_input(
            faces,
            ValueInput::Real(d),
            FeatureOperations::NewBodyFeatureOperation,
            false,
        );
        let id = add_offset(&mut comp, &input).unwrap();
        (comp, id)
    }

    #[test]
    fn the_top_offsets_to_a_square_sheet() {
        for (d, z) in [(1.0, 3.0), (-1.0, 1.0)] {
            let (comp, id) = offset_box(|p| p.iter().all(|q| q.z == 2.0), d);
            assert_eq!(comp.result_bodies(id), &[BodyId::new(0), BodyId::new(1)]);
            let b = bodies(&comp);
            check(&b[0].1, true, 32.0, 64.0, [6, 12, 8]);
            check(&b[1].1, false, 0.0, 16.0, [1, 4, 4]);
            assert_eq!(
                rounded_extent(comp.body_geometry(BodyId::new(1)).unwrap()),
                [[-2.0, -2.0, z], [2.0, 2.0, z]]
            );
        }
    }

    #[test]
    fn every_face_offsets_to_a_closed_sheet() {
        let (comp, id) = offset_box(|_| true, 0.5);
        assert_eq!(comp.result_bodies(id), &[BodyId::new(0), BodyId::new(1)]);
        let b = bodies(&comp);
        check(&b[1].1, false, 0.0, 110.0, [6, 12, 8]);
        assert_eq!(
            rounded_extent(comp.body_geometry(BodyId::new(1)).unwrap()),
            [[-2.5, -2.5, -0.5], [2.5, 2.5, 2.5]]
        );
    }
}

// ---------------------------------------------------------------------------
// Draft
// ---------------------------------------------------------------------------

mod draft {
    use super::*;
    use cw_features::body_ops::face_outer_polyline;
    use cw_features::extent::PlaneId;
    use cw_features::{DraftFeatures, DraftPlane, ValueInput, add_draft};
    use cw_topology::FaceId;

    fn face_where(body: &BRepBody, on: impl Fn(&Point3) -> bool) -> FaceId {
        let found: Vec<FaceId> = body
            .faces()
            .into_iter()
            .filter(|f| face_outer_polyline(body, *f).is_some_and(|p| p.iter().all(&on)))
            .collect();
        assert_eq!(found.len(), 1);
        found[0]
    }

    fn extent_of(comp: &Component) -> [[f64; 3]; 2] {
        let (lo, hi) = cw_features::body_ops::extent(comp.resolved_body_geometries()[0].1);
        [[lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z]]
    }

    #[track_caller]
    fn check_extent(comp: &Component, want: [[f64; 3]; 2]) {
        let got = extent_of(comp);
        for k in 0..2 {
            for i in 0..3 {
                assert!(
                    (got[k][i] - want[k][i]).abs() < 1e-9,
                    "extent {got:?}, want {want:?}"
                );
            }
        }
    }

    #[track_caller]
    fn check_com(comp: &Component, want: [f64; 3]) {
        let body = comp.resolved_body_geometries()[0].1;
        let c = body.mass_properties(1e-12).unwrap().centroid;
        for (got, want) in [c.x, c.y, c.z].into_iter().zip(want) {
            assert!(
                (got - want).abs() < 1e-9,
                "centre of mass {c:?}, want {want}"
            );
        }
    }

    enum Pull {
        Bottom,
        Top,
        AtHeight(f64),
    }

    enum Angles {
        None,
        One(bool, &'static str),
        Two(&'static str, &'static str),
    }

    fn run(sides: &[[f64; 3]], pull: Pull, angles: Angles, flip: bool) -> Component {
        let mut comp = Component::new();
        let body = std_box();
        let faces: Vec<FaceId> = sides
            .iter()
            .map(|n| {
                face_where(&body, |q| {
                    (q.x * n[0] + q.y * n[1] + q.z * n[2] - 2.0).abs() < 1e-12
                })
            })
            .collect();
        let plane = match pull {
            Pull::Bottom => DraftPlane::BRepFace(face_where(&body, |q| q.z == 0.0)),
            Pull::Top => DraftPlane::BRepFace(face_where(&body, |q| q.z == 2.0)),
            Pull::AtHeight(z) => {
                comp.register_plane_geometry(
                    PlaneId::new(3),
                    cw_geom::Plane::create(Point3::new(0.0, 0.0, z), Vector3::new(0.0, 0.0, 1.0))
                        .unwrap(),
                );
                DraftPlane::ConstructionPlane(PlaneId::new(3))
            }
        };
        comp.register_body_geometry(BodyId::new(0), body);
        let mut input = DraftFeatures::create_input(faces, plane, false);
        match angles {
            Angles::None => {}
            Angles::One(sym, a) => {
                input
                    .set_single_angle(sym, Some(ValueInput::Expression(a.into())))
                    .unwrap();
            }
            Angles::Two(a, b) => {
                input
                    .set_two_angles(
                        Some(ValueInput::Expression(a.into())),
                        Some(ValueInput::Expression(b.into())),
                    )
                    .unwrap();
            }
        }
        input.set_is_direction_flipped(flip);
        add_draft(&mut comp, &input).unwrap();
        comp
    }

    const SIDES: [[f64; 3]; 4] = [
        [1.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0],
    ];
    const PLUS_X: [[f64; 3]; 1] = [[1.0, 0.0, 0.0]];

    #[test]
    fn parting_edge_direction_and_hinge() {
        use cw_features::{
            DraftPartingCurve, FeatureErrorCode, MovingPartingLineDirections as Direction,
        };
        let body = std_box();
        let bottom = face_where(&body, |p| p.z == 0.);
        let top = face_where(&body, |p| p.z == 2.);
        let sides: Vec<_> = body
            .faces()
            .into_iter()
            .filter(|f| *f != bottom && *f != top)
            .collect();
        let edges: Vec<_> = body
            .topology()
            .loop_edges(body.face(bottom).unwrap().loops[0])
            .into_iter()
            .map(DraftPartingCurve::BRepEdge)
            .collect();
        let angle = Some(ValueInput::Expression("5 deg".into()));
        let template = DraftFeatures::create_input(sides, DraftPlane::BRepFace(bottom), false);
        for (direction, chained) in [
            (Direction::BothAnglesMovingPartingLineDirection, false),
            (Direction::AngleAboveMovingPartingLineDirection, false),
            (Direction::AngleBelowMovingPartingLineDirection, false),
            (Direction::BothAnglesMovingPartingLineDirection, true),
        ] {
            let mut c = Component::new();
            c.register_body_geometry(BodyId::new(0), body.clone());
            let mut input = template.clone();
            input
                .set_moving_parting_line_draft_feature_type(
                    if chained {
                        vec![edges[0]]
                    } else {
                        edges.clone()
                    },
                    chained,
                    direction,
                    angle.clone(),
                    vec![],
                )
                .unwrap();
            add_draft(&mut c, &input).unwrap();
            if direction == Direction::AngleAboveMovingPartingLineDirection {
                check(&bodies(&c)[0].1, true, 32., 64., [6, 12, 8]);
            } else {
                check(
                    &bodies(&c)[0].1,
                    true,
                    34.88128273944879,
                    68.44950599026515,
                    [6, 12, 8],
                );
                check_com(&c, [0., 0., 0.9720757068618]);
                let w = 2.174977327051848;
                check_extent(&c, [[-w, -w, 0.], [w, w, 2.]]);
            }
        }
        let mut c = Component::new();
        c.register_body_geometry(BodyId::new(0), body);
        let mut input = template;
        input
            .set_fixed_parting_line_draft_feature_type(Some(edges), false)
            .unwrap();
        input.set_single_angle(false, angle).unwrap();
        assert_eq!(
            add_draft(&mut c, &input).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        let sketch = c.add_sketch_curve(cw_geom::Curve3D::Line(
            cw_geom::Line3D::create(Point3::new(-2., -2., 1.), Point3::new(2., -2., 1.)).unwrap(),
        ));
        input
            .set_fixed_parting_line_draft_feature_type(
                Some(vec![DraftPartingCurve::SketchCurve(sketch)]),
                false,
            )
            .unwrap();
        assert_eq!(
            add_draft(&mut c, &input).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        check(&bodies(&c)[0].1, true, 32., 64., [6, 12, 8]);
        assert_eq!(DraftFeatures::new(&c).count(), 0);
    }

    #[test]
    fn the_sides_lean_out_from_the_bottom() {
        let comp = run(&SIDES, Pull::Bottom, Angles::One(false, "5 deg"), false);
        let b = bodies(&comp);
        check(
            &b[0].1,
            true,
            34.88128273944879,
            68.44950599026517,
            [6, 12, 8],
        );
        let w = 2.174977327051848;
        check_extent(&comp, [[-w, -w, 0.0], [w, w, 2.0]]);
        check_com(&comp, [0.0, 0.0, 1.0279242931382]);
    }

    #[test]
    fn a_flipped_draft_leans_the_sides_in() {
        let comp = run(&SIDES, Pull::Bottom, Angles::One(false, "5 deg"), true);
        let b = bodies(&comp);
        check(
            &b[0].1,
            true,
            29.282008273789664,
            60.03990013236675,
            [6, 12, 8],
        );
        check_extent(&comp, [[-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]]);
        check_com(&comp, [0.0, 0.0, 0.9695243014314576]);
    }

    #[test]
    fn a_face_drafts_from_the_top() {
        let comp = run(&PLUS_X, Pull::Top, Angles::One(false, "10 deg"), false);
        let b = bodies(&comp);
        check(
            &b[0].1,
            true,
            33.41061584566772,
            66.23933666358754,
            [6, 12, 8],
        );
        check_extent(&comp, [[-2.0, -2.0, 0.0], [2.35265396141693, 2.0, 2.0]]);
        check_com(&comp, [0.08940426182117726, 0.0, 0.9859264706744334]);
    }

    #[test]
    fn a_face_drafts_from_a_construction_plane() {
        let comp = run(
            &PLUS_X,
            Pull::AtHeight(0.0),
            Angles::One(false, "10 deg"),
            false,
        );
        let b = bodies(&comp);
        check(
            &b[0].1,
            true,
            30.58938415433228,
            62.00748912658438,
            [6, 12, 8],
        );
        check_extent(&comp, [[-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]]);
        check_com(&comp, [-0.08680828363855617, 0.0, 0.984628481583123]);
    }

    #[test]
    fn a_symmetric_draft_splits_the_face_at_the_plane() {
        let comp = run(
            &PLUS_X,
            Pull::AtHeight(1.0),
            Angles::One(true, "10 deg"),
            false,
        );
        let b = bodies(&comp);
        check(
            &b[0].1,
            true,
            31.294692077166136,
            62.36014308800131,
            [7, 15, 10],
        );
        check_extent(&comp, [[-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]]);
        check_com(&comp, [-0.043750579282176946, 0.0, 1.0]);
    }

    #[test]
    fn two_angles_split_the_face_at_the_plane() {
        let comp = run(
            &PLUS_X,
            Pull::AtHeight(1.0),
            Angles::Two("10 deg", "5 deg"),
            false,
        );
        let b = bodies(&comp);
        check(
            &b[0].1,
            true,
            31.472368711531217,
            62.757907576544426,
            [7, 15, 10],
        );
        check_extent(&comp, [[-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]]);
        check_com(&comp, [-0.03270908118776286, 0.0, 0.9962363465342435]);
    }

    #[test]
    fn a_negative_angle_leans_the_other_way() {
        let comp = run(&PLUS_X, Pull::Bottom, Angles::One(false, "-5 deg"), false);
        let b = bodies(&comp);
        check(
            &b[0].1,
            true,
            31.300090691792608,
            62.980694738035695,
            [6, 12, 8],
        );
        check_extent(&comp, [[-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]]);
        check_com(&comp, [-0.0434182723777703, 0.0, 0.9925462483469106]);
    }

    #[test]
    fn no_angle_leaves_the_body() {
        let comp = run(&PLUS_X, Pull::Bottom, Angles::None, false);
        let b = bodies(&comp);
        check(&b[0].1, true, 32.0, 64.0, [6, 12, 8]);
        check_extent(&comp, [[-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]]);
    }

    #[test]
    fn flipping_the_feature_recomputes_it() {
        use cw_features::DraftFeature;
        let mut comp = run(&SIDES, Pull::Bottom, Angles::One(false, "5 deg"), false);
        let id = DraftFeatures::new(&comp).item(0).unwrap().id();
        comp.roll_to(id).unwrap();
        DraftFeature::set_is_direction_flipped(&mut comp, id, true).unwrap();
        let b = bodies(&comp);
        check(
            &b[0].1,
            true,
            29.282008273789664,
            60.03990013236675,
            [6, 12, 8],
        );
        check_com(&comp, [0.0, 0.0, 0.9695243014314576]);
    }

    #[test]
    fn an_angle_parameter_edit_recomputes_the_draft() {
        let mut comp = run(
            &PLUS_X,
            Pull::AtHeight(1.0),
            Angles::One(true, "10 deg"),
            false,
        );
        let id = DraftFeatures::new(&comp).item(0).unwrap().id();
        let angle_two = comp.feature(id).unwrap().parameters()[1];
        let units = comp.document_units().clone();
        comp.set_parameter_expression(angle_two, "5 deg", &units)
            .unwrap();
        let b = bodies(&comp);
        check(
            &b[0].1,
            true,
            31.472368711531217,
            62.757907576544426,
            [7, 15, 10],
        );
        check_com(&comp, [-0.03270908118776286, 0.0, 0.9962363465342435]);
    }
}

// ---------------------------------------------------------------------------
// Extend
// ---------------------------------------------------------------------------

mod extend {
    use super::*;
    use cw_features::extrude::FeatureOperations;
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_features::{
        ExtendFeatures, PatchBoundaryCurve, PatchFeatures, SurfaceExtendTypes, ValueInput,
        add_extend, add_patch,
    };
    use cw_topology::EdgeId;

    /// The square patch [−2, 2]² at z = 0, normal +z.
    fn patch() -> (Component, BodyId) {
        let mut comp = Component::new();
        let h = 2.0;
        let profile = comp.add_profile(ProfileGeometry {
            normal: Vector3::new(0.0, 0.0, 1.0),
            origin: Point3::ORIGIN,
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::new(-h, -h, 0.0),
                    Point3::new(h, -h, 0.0),
                    Point3::new(h, h, 0.0),
                    Point3::new(-h, h, 0.0),
                ],
                closed: true,
            },
        });
        let input = PatchFeatures::new(&comp)
            .create_input(
                PatchBoundaryCurve::Profile(profile),
                FeatureOperations::NewBodyFeatureOperation,
            )
            .unwrap();
        add_patch(&mut comp, &input).unwrap();
        let id = comp.resolved_body_geometries()[0].0;
        (comp, id)
    }

    /// The edge of the patch along x = 2.
    fn right_edge(comp: &Component, body: BodyId) -> EdgeId {
        let b = comp.body_geometry(body).unwrap();
        let topo = b.topology();
        b.edges()
            .into_iter()
            .find(|e| {
                let edge = topo.edge(*e).unwrap();
                [edge.start, edge.end]
                    .iter()
                    .all(|v| (topo.vertex(*v).unwrap().point.x - 2.0).abs() < 1e-12)
            })
            .unwrap()
    }

    fn extend(kind: SurfaceExtendTypes, d: f64, all: bool, chain: bool) -> Component {
        let (mut comp, body) = patch();
        let edges = if all {
            comp.body_geometry(body).unwrap().edges()
        } else {
            vec![right_edge(&comp, body)]
        };
        let mut input = ExtendFeatures::create_input(edges, ValueInput::Real(d), kind);
        input.set_is_chaining_enabled(chain);
        add_extend(&mut comp, &input).unwrap();
        comp
    }

    #[track_caller]
    fn check_sheet(comp: &Component, area: f64, counts: [usize; 3], extent: [[f64; 3]; 2]) {
        let b = bodies(comp);
        assert_eq!(b.len(), 1);
        check(&b[0].1, false, 0.0, area, counts);
        let (lo, hi) = cw_features::body_ops::extent(comp.resolved_body_geometries()[0].1);
        let got = [[lo.x, lo.y, lo.z], [hi.x, hi.y, hi.z]];
        for k in 0..2 {
            for i in 0..3 {
                assert!((got[k][i] - extent[k][i]).abs() < 1e-9, "extent {got:?}");
            }
        }
    }

    use SurfaceExtendTypes::{
        NaturalSurfaceExtendType as Natural, PerpendicularSurfaceExtendType as Perpendicular,
        TangentSurfaceExtendType as Tangent,
    };

    #[test]
    fn natural_grows_the_face() {
        let comp = extend(Natural, 1.0, false, false);
        check_sheet(&comp, 20.0, [1, 4, 4], [[-2.0, -2.0, 0.0], [3.0, 2.0, 0.0]]);
    }

    #[test]
    fn natural_with_chaining_stops_at_the_corners() {
        let comp = extend(Natural, 1.0, false, true);
        check_sheet(&comp, 20.0, [1, 4, 4], [[-2.0, -2.0, 0.0], [3.0, 2.0, 0.0]]);
    }

    #[test]
    fn natural_on_every_edge_keeps_sharp_corners() {
        let comp = extend(Natural, 1.0, true, false);
        check_sheet(
            &comp,
            36.00000000000002,
            [1, 4, 4],
            [[-3.0, -3.0, 0.0], [3.0, 3.0, 0.0]],
        );
    }

    #[test]
    fn tangent_adds_a_face() {
        let comp = extend(Tangent, 1.0, false, false);
        check_sheet(&comp, 20.0, [2, 7, 6], [[-2.0, -2.0, 0.0], [3.0, 2.0, 0.0]]);
    }

    #[test]
    fn tangent_on_every_edge_rounds_the_corners() {
        let comp = extend(Tangent, 1.0, true, false);
        check_sheet(
            &comp,
            35.142111833961195,
            [2, 12, 12],
            [[-3.0, -3.0, 0.0], [3.0, 3.0, 0.0]],
        );
    }

    /// The 2 x 3 x 4 box centred on the origin with its top face (z = 2)
    /// removed, and its rim edges: y = -1.5, x = 1, y = 1.5, x = -1.
    fn open_box() -> (Component, BodyId, Vec<EdgeId>) {
        let obb = cw_brep::OrientedBoundingBox3D::create(
            Point3::ORIGIN,
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            3.0,
            4.0,
        )
        .unwrap();
        let mut body = cw_brep::TemporaryBRepManager::get()
            .create_box(&obb)
            .unwrap();
        let top = body
            .faces()
            .into_iter()
            .find(|f| {
                let slot = body.face_slot(*f).unwrap();
                let topo = body.topology();
                topo.face_loops(slot).iter().all(|l| {
                    topo.loop_coedges(*l).iter().all(|c| {
                        let e = topo.edge(topo.coedge(*c).unwrap().edge).unwrap();
                        topo.vertex(e.start).unwrap().point.z == 2.0
                            && topo.vertex(e.end).unwrap().point.z == 2.0
                    })
                })
            })
            .unwrap();
        body.remove_faces(&[top]);
        let rim_at = |want: &dyn Fn(Point3) -> bool| -> EdgeId {
            let topo = body.topology();
            body.edges()
                .into_iter()
                .find(|e| {
                    let edge = topo.edge(*e).unwrap();
                    [edge.start, edge.end].iter().all(|v| {
                        let p = topo.vertex(*v).unwrap().point;
                        p.z == 2.0 && want(p)
                    })
                })
                .unwrap()
        };
        let rim = vec![
            rim_at(&|p| p.y == -1.5),
            rim_at(&|p| p.x == 1.0),
            rim_at(&|p| p.y == 1.5),
            rim_at(&|p| p.x == -1.0),
        ];
        let mut comp = Component::new();
        let id = BodyId::new(1);
        comp.register_body_geometry(id, body);
        (comp, id, rim)
    }

    fn extend_box(
        ks: &[usize],
        d: f64,
        kind: SurfaceExtendTypes,
        chain: bool,
    ) -> Result<Component, cw_features::FeatureError> {
        let (mut comp, _, rim) = open_box();
        let edges = ks.iter().map(|k| rim[*k]).collect();
        let mut input = ExtendFeatures::create_input(edges, ValueInput::Real(d), kind);
        input.set_is_chaining_enabled(chain);
        add_extend(&mut comp, &input).map(|_| comp)
    }

    #[test]
    fn natural_on_one_rim_edge_of_an_open_box_keeps_the_shared_corners() {
        for chain in [false, true] {
            let comp = extend_box(&[0], 0.3, Natural, chain).unwrap();
            check_sheet(
                &comp,
                46.6,
                [5, 14, 10],
                [[-1.0, -1.5, -2.0], [1.0, 1.5, 2.3]],
            );
        }
        // A plane continued tangentially is the same plane.
        let comp = extend_box(&[0], 0.3, Tangent, true).unwrap();
        check_sheet(
            &comp,
            46.6,
            [5, 14, 10],
            [[-1.0, -1.5, -2.0], [1.0, 1.5, 2.3]],
        );
    }

    #[test]
    fn natural_on_the_whole_rim_of_an_open_box_moves_the_corners() {
        let comp = extend_box(&[0, 1, 2, 3], 0.3, Natural, false).unwrap();
        check_sheet(
            &comp,
            49.0,
            [5, 12, 8],
            [[-1.0, -1.5, -2.0], [1.0, 1.5, 2.3]],
        );
    }

    #[test]
    fn perpendicular_into_an_open_box_mitres_the_corner() {
        let comp = extend_box(&[0, 1], -0.3, Perpendicular, true).unwrap();
        check_sheet(
            &comp,
            47.41,
            [6, 16, 11],
            [[-1.0, -1.5, -2.0], [1.0, 1.5, 2.0]],
        );
    }

    #[test]
    fn perpendicular_out_of_an_open_box_rounds_the_corner() {
        let comp = extend_box(&[0, 1], 0.3, Perpendicular, true).unwrap();
        check_sheet(
            &comp,
            47.57066988241563,
            [6, 17, 12],
            [[-1.0, -1.8, -2.0], [1.3, 1.5, 2.0]],
        );
    }

    #[test]
    fn open_box_extends_the_reference_refuses() {
        // A natural extend inward, and a tangent extend of two rim edges that
        // do not meet, fail with code 3.
        let err = extend_box(&[0], -0.3, Natural, true).unwrap_err();
        assert_eq!(err.code(), cw_features::FeatureErrorCode::BadApiCallError);
        let err = extend_box(&[0, 2], 0.3, Tangent, true).unwrap_err();
        assert_eq!(err.code(), cw_features::FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn perpendicular_follows_the_normal_by_the_signed_distance() {
        let comp = extend(Perpendicular, 1.0, false, false);
        check_sheet(&comp, 20.0, [2, 7, 6], [[-2.0, -2.0, 0.0], [2.0, 2.0, 1.0]]);
        let comp = extend(Perpendicular, -1.0, false, false);
        check_sheet(
            &comp,
            20.0,
            [2, 7, 6],
            [[-2.0, -2.0, -1.0], [2.0, 2.0, 0.0]],
        );
    }
}

mod path_pattern {
    use super::*;
    use cw_features::{
        Path, PathEntity, PathPatternEntity, PathPatternFeature, PathPatternFeatureInput,
        PathPatternFeatures, PatternDistanceType, ValueInput, add_path_pattern,
    };
    use cw_geom::{Arc3D, Curve3D, Line3D};

    fn line(a: Point3, b: Point3) -> Curve3D {
        Curve3D::Line(Line3D::create(a, b).unwrap())
    }

    fn fixture(curves: Vec<Curve3D>, count: f64) -> (Component, PathPatternFeatureInput) {
        let mut c = Component::new();
        c.register_body_geometry(BodyId::new(0), block([-0.5, -0.5, 0.], [0.5, 0.5, 1.]));
        let path = Path::from_entities(
            curves
                .into_iter()
                .map(|curve| PathEntity::SketchCurve(c.add_sketch_curve(curve)))
                .collect(),
        );
        let input = PathPatternFeatures::create_input(
            &c,
            vec![PathPatternEntity::BRepBody(BodyId::new(0))],
            path,
            ValueInput::Real(count),
            ValueInput::Real(2.),
            PatternDistanceType::SpacingPatternDistanceType,
        )
        .unwrap();
        (c, input)
    }

    #[track_caller]
    fn centers(c: &Component, xy: &[[f64; 2]]) {
        let geometry = c.resolved_body_geometries();
        assert_eq!(geometry.len(), xy.len());
        for ((_, b), [x, y]) in geometry.into_iter().zip(xy) {
            let p = b.bounding_box().center();
            assert!(
                (p - Point3::new(*x, *y, 0.5)).length() < TOL,
                "{p:?} expected {x} {y}"
            );
            check(&measure(b).unwrap(), true, 1., 6., [6, 12, 8]);
        }
    }

    #[test]
    fn symmetric_copies_rebuild_after_suppression_flip_and_parameter_edits() {
        let (mut c, mut input) = fixture(vec![line(Point3::ORIGIN, Point3::new(10., 0., 0.))], 4.);
        input.set_start_point(0.5).unwrap();
        input.set_is_symmetric(true);
        let id = add_path_pattern(&mut c, &input).unwrap();
        centers(&c, &[[0., 0.], [3., 0.], [-3., 0.], [6., 0.]]);
        c.roll_to(id).unwrap();
        PathPatternFeature::set_element_suppressed(&mut c, id, 1, true).unwrap();
        PathPatternFeature::set_is_flip_direction(&mut c, id, true).unwrap();
        centers(&c, &[[0., 0.], [3., 0.], [-6., 0.]]);
        let params = c.path_pattern_state(id).unwrap().param_ids().to_vec();
        let units = c.document_units().clone();
        c.set_parameter_expression(params[0], "3", &units).unwrap();
        c.set_parameter_expression(params[1], "4 cm", &units)
            .unwrap();
        centers(&c, &[[0., 0.], [1., 0.]]);
    }

    #[test]
    fn extent_traverses_a_reversed_second_segment() {
        let corner = Point3::new(4., 0., 0.);
        let (mut c, mut input) = fixture(
            vec![
                line(Point3::ORIGIN, corner),
                line(Point3::new(4., 4., 0.), corner),
            ],
            3.,
        );
        input.set_distance(&c, ValueInput::Real(8.)).unwrap();
        input
            .set_pattern_distance_type(PatternDistanceType::ExtentPatternDistanceType)
            .unwrap();
        add_path_pattern(&mut c, &input).unwrap();
        centers(&c, &[[0., 0.], [4., 0.], [4., 4.]]);
    }

    #[test]
    fn arc_copies_use_the_original_frame_and_extend_along_the_tangent() {
        let arc = Arc3D::create_by_center(
            Point3::new(0., 5., 0.),
            Vector3::Z,
            -Vector3::Y,
            5.,
            0.,
            std::f64::consts::FRAC_PI_2,
        )
        .unwrap();
        let (mut c, mut input) = fixture(vec![Curve3D::Arc(arc)], 3.);
        input.set_is_orientation_along_path(true);
        input.set_start_point(0.5).unwrap();
        let id = add_path_pattern(&mut c, &input).unwrap();
        centers(
            &c,
            &[
                [0., 0.],
                [-1.588442194389, -1.069771064082],
                [-3.462527317318, -1.463933069458],
            ],
        );
        let elements = || {
            PathPatternFeatures::new(&c)
                .item(0)
                .unwrap()
                .pattern_elements()
                .unwrap()
        };
        let first = elements().item(1).unwrap().transform().unwrap();
        assert_eq!(Some(first), elements().by_id(1).unwrap().transform());
        assert!(
            (first.transform_vector(Vector3::Y)
                - Vector3::new(-0.389418342309, 0.921060994003, 0.))
            .length()
                < TOL
        );
        c.roll_to(id).unwrap();
        PathPatternFeature::set_start_point(&mut c, id, 0.).unwrap();
        PathPatternFeature::set_is_symmetric(&mut c, id, true).unwrap();
        centers(&c, &[[0., 0.], [-2., 0.], [1.947091711543, 0.394695029986]]);
        let first = PathPatternFeatures::new(&c)
            .item(0)
            .unwrap()
            .pattern_elements()
            .unwrap()
            .iter()
            .nth(1)
            .unwrap()
            .transform()
            .unwrap();
        assert!(
            (first.transform_vector(Vector3::Y) - Vector3::new(2., 5., 0.).normalized()).length()
                < TOL
        );
    }
}

mod pipe_compute {
    use super::*;
    use cw_features::{
        Path, PathEntity, PipeFeature, PipeFeatures, ValueInput, add_pipe,
        extrude::FeatureOperations,
    };
    use cw_geom::{Arc3D, Circle3D, Curve3D, Line3D};
    use std::f64::consts::{FRAC_PI_2, PI};
    fn pipe(curve: Curve3D, portion: f64) -> Component {
        let mut c = Component::new();
        let path = Path::from_entities(vec![PathEntity::SketchCurve(c.add_sketch_curve(curve))]);
        let mut input =
            PipeFeatures::create_input(path, FeatureOperations::NewBodyFeatureOperation);
        input.set_distance_one(ValueInput::Real(portion)).unwrap();
        add_pipe(&mut c, &mut input).unwrap();
        c
    }
    // Analytical checks for unit side lengths and 0.1 cm walls.
    fn polygon_pipe(
        curve: Curve3D,
        kind: cw_features::PipeSectionTypes,
        hollow: bool,
    ) -> BodyMeasure {
        let mut c = Component::new();
        let path = Path::from_entities(vec![PathEntity::SketchCurve(c.add_sketch_curve(curve))]);
        let mut input =
            PipeFeatures::create_input(path, FeatureOperations::NewBodyFeatureOperation);
        input.set_section_type(kind);
        input.set_is_hollow(hollow);
        add_pipe(&mut c, &mut input).unwrap();
        bodies(&c)[0].1
    }
    #[test]
    fn polygon_walls() {
        use cw_features::PipeSectionTypes::{Square, Triangular};
        let line = Curve3D::Line(Line3D::create(Point3::ORIGIN, Point3::new(5., 0., 0.)).unwrap());
        check(
            &polygon_pipe(line.clone(), Square, false),
            true,
            5.,
            22.,
            [6, 12, 8],
        );
        check(
            &polygon_pipe(line.clone(), Square, true),
            true,
            1.8,
            36.72,
            [10, 24, 16],
        );
        let h = 3f64.sqrt();
        check(
            &polygon_pipe(line.clone(), Triangular, false),
            true,
            5. * h / 4.,
            15. + h / 2.,
            [5, 9, 6],
        );
        let side = 1. - 0.2 * h;
        let area = h * (1. - side * side) / 4.;
        check(
            &polygon_pipe(line, Triangular, true),
            true,
            5. * area,
            15. * (1. + side) + 2. * area,
            [8, 18, 12],
        );
    }

    #[test]
    fn circular_chain_merges_matching_surfaces_and_wraps_trim_distances() {
        let mut c = Component::new();
        let path = Path::from_entities_closed(
            (0..4)
                .map(|i| {
                    let start = f64::from(i) * FRAC_PI_2;
                    let arc = Arc3D::create_by_center(
                        Point3::ORIGIN,
                        Vector3::Z,
                        Vector3::X,
                        4.,
                        start,
                        start + FRAC_PI_2,
                    )
                    .unwrap();
                    PathEntity::SketchCurve(c.add_sketch_curve(Curve3D::Arc(arc)))
                })
                .collect(),
            true,
        );
        let mut input =
            PipeFeatures::create_input(path.clone(), FeatureOperations::NewBodyFeatureOperation);
        add_pipe(&mut c, &mut input).unwrap();
        check(
            &bodies(&c)[0].1,
            true,
            2. * PI * PI,
            8. * PI * PI,
            [1, 0, 0],
        );
        let mut half = PipeFeatures::create_input(path, FeatureOperations::NewBodyFeatureOperation);
        half.set_distance_one(ValueInput::Real(0.25)).unwrap();
        half.set_distance_two(ValueInput::Real(0.25)).unwrap();
        add_pipe(&mut c, &mut half).unwrap();
        check(
            &bodies(&c)[1].1,
            true,
            PI * PI,
            4. * PI * PI + 0.5 * PI,
            [3, 2, 2],
        );
    }

    #[test]
    fn tangent_elbow_shares_rims_and_trims_inside_the_turn() {
        let mut comp = Component::new();
        let origin = Point3::new(0., -3., 0.);
        let start = Curve3D::Line(Line3D::create(Point3::ORIGIN, origin).unwrap());
        let bend = Curve3D::Arc(
            Arc3D::create_by_center(
                Point3::new(4., -3., 0.),
                Vector3::Z,
                -Vector3::X,
                4.,
                0.,
                FRAC_PI_2,
            )
            .unwrap(),
        );
        let tail = Curve3D::Line(
            Line3D::create(Point3::new(7., -7., 0.), Point3::new(4., -7., 0.)).unwrap(),
        );
        let curves = [start, bend, tail];
        let path = Path::from_entities(
            curves
                .iter()
                .cloned()
                .map(|c| PathEntity::SketchCurve(comp.add_sketch_curve(c)))
                .collect(),
        );
        let mut input =
            PipeFeatures::create_input(path, FeatureOperations::NewBodyFeatureOperation);
        let id = add_pipe(&mut comp, &mut input).unwrap();
        let length = 6. + 2. * PI;
        check(
            &bodies(&comp)[0].1,
            true,
            0.25 * PI * length,
            PI * (length + 0.5),
            [5, 4, 4],
        );
        comp.roll_to(id).unwrap();
        PipeFeature::set_is_hollow(&mut comp, id, true).unwrap();
        check(
            &bodies(&comp)[0].1,
            true,
            0.09 * PI * length,
            PI * (1.8 * length + 0.18),
            [8, 8, 8],
        );
        let mut part = Component::new();
        let path = Path::from_entities(
            curves
                .into_iter()
                .map(|curve| PathEntity::SketchCurve(part.add_sketch_curve(curve)))
                .collect(),
        );
        let mut half = PipeFeatures::create_input(path, FeatureOperations::NewBodyFeatureOperation);
        half.set_distance_one(ValueInput::Real(0.5)).unwrap();
        add_pipe(&mut part, &mut half).unwrap();
        check(
            &bodies(&part)[0].1,
            true,
            0.125 * PI * length,
            PI * (length * 0.5 + 0.5),
            [4, 3, 3],
        );
    }

    #[test]
    fn hollow_square_miter() {
        let mut c = Component::new();
        let elbow = Point3::new(0., 0., 3.);
        let path = Path::from_entities(
            [(Point3::ORIGIN, elbow), (elbow, Point3::new(3., 0., 3.))]
                .into_iter()
                .map(|(a, b)| {
                    PathEntity::SketchCurve(
                        c.add_sketch_curve(Curve3D::Line(Line3D::create(a, b).unwrap())),
                    )
                })
                .collect(),
        );
        let mut input =
            PipeFeatures::create_input(path, FeatureOperations::NewBodyFeatureOperation);
        input.set_section_type(cw_features::PipeSectionTypes::Square);
        input.set_is_hollow(true);
        add_pipe(&mut c, &mut input).unwrap();
        check(
            &bodies(&c)[0].1,
            true,
            6. * 0.36,
            7.2 * 6. + 0.72,
            [14, 36, 24],
        );
    }

    #[test]
    fn polygon_bends() {
        use cw_features::PipeSectionTypes::{Square, Triangular};
        let arc = Curve3D::Arc(
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 5., 0., FRAC_PI_2)
                .unwrap(),
        );
        let length = 5. * FRAC_PI_2;
        check(
            &polygon_pipe(arc.clone(), Square, true),
            true,
            length * 0.36,
            7.2 * length + 0.72,
            [10, 24, 16],
        );
        let area = 3f64.sqrt() / 4.;
        check(
            &polygon_pipe(arc, Triangular, false),
            true,
            length * area,
            3. * length + 2. * area,
            [5, 9, 6],
        );
        let circle =
            Curve3D::Circle(Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 5.).unwrap());
        check(
            &polygon_pipe(circle, Square, false),
            true,
            10. * PI,
            40. * PI,
            [4, 4, 4],
        );
    }

    #[test]
    fn line_and_hollow() {
        let line = Curve3D::Line(Line3D::create(Point3::ORIGIN, Point3::new(5., 0., 0.)).unwrap());
        let mut c = pipe(line.clone(), 1.);
        check(&bodies(&c)[0].1, true, 1.25 * PI, 5.5 * PI, [3, 2, 2]);
        let id = PipeFeatures::new(&c).item(0).unwrap().id();
        c.roll_to(id).unwrap();
        PipeFeature::set_is_hollow(&mut c, id, true).unwrap();
        let results = bodies(&c);
        assert_eq!(results.len(), 1);
        check(&results[0].1, true, 0.45 * PI, 9.18 * PI, [4, 4, 4]);
        check(
            &bodies(&pipe(line, 0.5))[0].1,
            true,
            0.625 * PI,
            3. * PI,
            [3, 2, 2],
        );
    }

    #[test]
    fn arc() {
        let arc =
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 5., 0., FRAC_PI_2)
                .unwrap();
        check(
            &bodies(&pipe(Curve3D::Arc(arc), 1.))[0].1,
            true,
            0.625 * PI * PI,
            2.5 * PI * PI + 0.5 * PI,
            [3, 2, 2],
        );
    }

    #[test]
    fn full_circle() {
        let circle = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 5.).unwrap();
        check(
            &bodies(&pipe(Curve3D::Circle(circle), 1.))[0].1,
            true,
            2.5 * PI * PI,
            10. * PI * PI,
            [1, 0, 0],
        );
    }
}

mod sweep_compute {
    use super::*;
    use cw_features::extrude::{FeatureOperations, ProfileGeometry, ProfileShape};
    use cw_features::{Path, PathEntity, SweepFeatures, SweepProfile, add_sweep};
    use cw_geom::{Arc3D, Curve3D, Line3D};

    fn sweep(curves: Vec<Curve3D>) -> Component {
        let mut c = Component::new();
        let path = Path::from_entities(
            curves
                .into_iter()
                .map(|curve| PathEntity::SketchCurve(c.add_sketch_curve(curve)))
                .collect(),
        );
        let profile = c.add_profile(ProfileGeometry {
            normal: Vector3::Z,
            origin: Point3::ORIGIN,
            shape: ProfileShape::Polygon {
                points: [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)]
                    .map(|(x, y)| Point3::new(x, y, 0.))
                    .to_vec(),
                closed: true,
            },
        });
        let mut input = SweepFeatures::create_input(
            SweepProfile::Profile(profile),
            path,
            FeatureOperations::NewBodyFeatureOperation,
        );
        add_sweep(&mut c, &mut input).unwrap();
        c
    }
    #[test]
    fn circular_sweep_follows_a_tangent_path_and_refuses_a_disconnected_chain() {
        let mut c = Component::new();
        let path = Path::from_entities(
            [
                Curve3D::Line(Line3D::create(Point3::ORIGIN, Point3::new(0., 0., 2.)).unwrap()),
                Curve3D::Arc(
                    Arc3D::create_by_center(
                        Point3::new(4., 0., 2.),
                        Vector3::Y,
                        -Vector3::X,
                        4.,
                        0.,
                        std::f64::consts::FRAC_PI_2,
                    )
                    .unwrap(),
                ),
            ]
            .into_iter()
            .map(|g| PathEntity::SketchCurve(c.add_sketch_curve(g)))
            .collect(),
        );
        let id = c.add_profile(ProfileGeometry {
            normal: Vector3::Z,
            origin: Point3::ORIGIN,
            shape: ProfileShape::Circle {
                center: Point3::ORIGIN,
                radius: 0.5,
            },
        });
        let mut input = SweepFeatures::create_input(
            SweepProfile::Profile(id),
            path,
            FeatureOperations::NewBodyFeatureOperation,
        );
        add_sweep(&mut c, &mut input).unwrap();
        let length = 2. + std::f64::consts::TAU;
        let pi = std::f64::consts::PI;
        check(
            &bodies(&c)[0].1,
            true,
            0.25 * pi * length,
            pi * (length + 0.5),
            [4, 3, 3],
        );
        let disconnected = sweep(vec![
            Curve3D::Line(Line3D::create(Point3::ORIGIN, Point3::new(0., 0., 2.)).unwrap()),
            Curve3D::Line(
                Line3D::create(Point3::new(0., 0., 3.), Point3::new(0., 0., 5.)).unwrap(),
            ),
        ]);
        assert!(bodies(&disconnected).is_empty());
    }

    #[test]
    fn guide_rail_edits() {
        use cw_features::{SweepExtentTypes, SweepFeature, SweepProfileScalingOptions as Scaling};
        let line = Curve3D::Line(
            Line3D::create(Point3::new(0., 0., -2.), Point3::new(0., 0., 3.)).unwrap(),
        );
        let mut c = sweep(vec![line]);
        let id = SweepFeatures::new(&c).item(0).unwrap().id();
        let rail = Curve3D::Line(
            Line3D::create(Point3::new(0.75, 0., 1.5), Point3::new(0.25, 0., -1.5)).unwrap(),
        );
        let guide = Path::from_entities(vec![PathEntity::SketchCurve(c.add_sketch_curve(rail))]);
        c.roll_to(id).unwrap();
        SweepFeature::set_guide_rail(&mut c, id, Some(guide)).unwrap();
        let volume = |c: &Component| bodies(c)[0].1.volume;
        assert!((volume(&c) - 2.375).abs() < TOL);
        SweepFeature::set_extent(&mut c, id, SweepExtentTypes::FullExtents).unwrap();
        assert!((volume(&c) - 4.75).abs() < TOL);
        SweepFeature::set_profile_scaling(&mut c, id, Scaling::Stretch).unwrap();
        assert!((volume(&c) - 3.75).abs() < TOL);
        SweepFeature::set_is_direction_flipped(&mut c, id, false).unwrap();
        assert!((volume(&c) - 1.5).abs() < TOL);
        SweepFeature::set_profile_scaling(&mut c, id, Scaling::NoScaling).unwrap();
        check(&bodies(&c)[0].1, true, 2., 10., [6, 12, 8]);
    }
    #[test]
    fn twist_carries_an_offset_circle_along_a_helix() {
        use cw_math::eval::CurveEvaluator;
        use std::f64::consts::PI;
        let mut c = Component::new();
        let line = Curve3D::Line(Line3D::create(Point3::ORIGIN, Point3::new(0., 0., 3.)).unwrap());
        let path = Path::from_entities(vec![PathEntity::SketchCurve(c.add_sketch_curve(line))]);
        let center = Point3::new(1., 0., 0.);
        let profile = c.add_profile(ProfileGeometry {
            normal: Vector3::Z,
            origin: center,
            shape: ProfileShape::Circle {
                center,
                radius: 0.5,
            },
        });
        let mut input = SweepFeatures::create_input(
            SweepProfile::Profile(profile),
            path,
            FeatureOperations::NewBodyFeatureOperation,
        );
        input.set_twist_angle(cw_features::ValueInput::Real(PI));
        add_sweep(&mut c, &mut input).unwrap();
        let body = c.resolved_body_geometries()[0].1;
        let seam = body
            .topology()
            .parts()
            .edges
            .iter()
            .find_map(|e| e.curve.as_ref().filter(|v| matches!(v, Curve3D::Nurbs(_))))
            .unwrap();
        let start = seam.evaluate(0., 0).unwrap().point;
        for t in [0.25, 0.5, 1.] {
            let p = seam.evaluate(t, 0).unwrap().point;
            let expected = Point3::new((PI * t).cos(), (PI * t).sin(), 3. * t) + (start - center);
            assert!((p - expected).length() < 1e-8);
        }
        let m = bodies(&c)[0].1;
        assert!(m.is_solid && (m.volume - 0.75 * PI).abs() < 1e-6, "{m:?}");
    }

    #[test]
    fn twisted_square() {
        let line = Curve3D::Line(Line3D::create(Point3::ORIGIN, Point3::new(0., 0., 3.)).unwrap());
        let mut c = sweep(vec![line]);
        let id = SweepFeatures::new(&c).item(0).unwrap().id();
        let twist = c.sweep_state(id).unwrap().twist_angle();
        let units = c.document_units().clone();
        c.set_parameter_expression(twist, "90 deg", &units).unwrap();
        use cw_math::eval::CurveEvaluator;
        let body = c.resolved_body_geometries()[0].1;
        let mut corners = 0;
        for edge in &body.topology().parts().edges {
            if let Some(curve @ Curve3D::Nurbs(_)) = &edge.curve {
                let a = curve.evaluate(0., 0).unwrap().point;
                let mid = curve.evaluate(0.5, 0).unwrap().point;
                let end = curve.evaluate(1., 0).unwrap().point;
                let k = std::f64::consts::FRAC_1_SQRT_2;
                assert!((mid - Point3::new((a.x - a.y) * k, (a.x + a.y) * k, 1.5)).length() < 1e-9);
                assert!((end - Point3::new(-a.y, a.x, 3.)).length() < 1e-9);
                corners += 1;
            }
        }
        assert_eq!(corners, 4);
        let m = bodies(&c)[0].1;
        assert_eq!([m.faces, m.edges, m.vertices], [6, 12, 8]);
        assert!(m.is_solid && (m.volume - 3.).abs() < 1e-6, "{m:?}");
        let k = std::f64::consts::FRAC_PI_2 / 3.;
        let area = 2. + 6. * ((1. + k * k * 0.25).sqrt() + 2. * (0.5 * k).asinh() / k);
        assert!((m.area - area).abs() < area * 1e-4, "{m:?} {area}");
    }
    #[test]
    fn tapered_sections() {
        use std::f64::consts::PI;
        let line = Curve3D::Line(Line3D::create(Point3::ORIGIN, Point3::new(0., 0., 3.)).unwrap());
        let mut c = sweep(vec![line.clone()]);
        let id = SweepFeatures::new(&c).item(0).unwrap().id();
        let taper = c.sweep_state(id).unwrap().taper_angle();
        let units = c.document_units().clone();
        c.set_parameter_expression(taper, &format!("{} rad", (1f64 / 6.).atan()), &units)
            .unwrap();
        let slant = 3f64.hypot(0.5);
        check(&bodies(&c)[0].1, true, 7., 5. + 6. * slant, [6, 12, 8]);

        let mut c = Component::new();
        let path = Path::from_entities(vec![PathEntity::SketchCurve(c.add_sketch_curve(line))]);
        let profile = c.add_profile(ProfileGeometry {
            normal: Vector3::Z,
            origin: Point3::ORIGIN,
            shape: ProfileShape::Circle {
                center: Point3::ORIGIN,
                radius: 1.,
            },
        });
        let mut input = SweepFeatures::create_input(
            SweepProfile::Profile(profile),
            path,
            FeatureOperations::NewBodyFeatureOperation,
        );
        input.set_taper_angle(cw_features::ValueInput::Real(-(1f64 / 6.).atan()));
        add_sweep(&mut c, &mut input).unwrap();
        check(
            &bodies(&c)[0].1,
            true,
            1.75 * PI,
            (1.25 + 1.5 * slant) * PI,
            [3, 2, 2],
        );
    }

    #[test]
    fn square_along_line_and_corner() {
        let turn = Point3::new(0., 0., 3.);
        let up = Curve3D::Line(Line3D::create(Point3::ORIGIN, turn).unwrap());
        let mut c = sweep(vec![up.clone()]);
        check(&bodies(&c)[0].1, true, 3., 14., [6, 12, 8]);
        let sweep_feature = SweepFeatures::new(&c).item(0).unwrap();
        assert_eq!(sweep_feature.start_faces().len(), 1);
        assert_eq!(sweep_feature.end_faces().len(), 1);
        assert_eq!(sweep_feature.side_faces().len(), 4);
        let id = sweep_feature.id();
        let param = c.sweep_state(id).unwrap().along_distance();
        let units = c.document_units().clone();
        c.set_parameter_expression(param, "0.5", &units).unwrap();
        let results = bodies(&c);
        assert_eq!(results.len(), 1);
        check(&results[0].1, true, 1.5, 8., [6, 12, 8]);
        let right = Curve3D::Line(Line3D::create(turn, Point3::new(3., 0., 3.)).unwrap());
        check(
            &bodies(&sweep(vec![up, right]))[0].1,
            true,
            6.,
            26.,
            [8, 18, 12],
        );
    }
    #[test]
    fn square_along_arc() {
        let arc = Arc3D::create_by_center(
            Point3::new(5., 0., 0.),
            -Vector3::Y,
            -Vector3::X,
            5.,
            0.,
            std::f64::consts::FRAC_PI_2,
        )
        .unwrap();
        check(
            &bodies(&sweep(vec![Curve3D::Arc(arc)]))[0].1,
            true,
            7.853981633974,
            33.415926535898,
            [6, 12, 8],
        );
    }
}

mod loft_compute {
    use super::*;
    use cw_features::extrude::{FeatureOperations, ProfileGeometry, ProfileShape};
    use cw_features::loft::{LoftFeatures, LoftSectionEntity};
    use std::f64::consts::PI;

    fn loft(profiles: Vec<ProfileGeometry>, solid: bool, apex: bool) -> Component {
        let mut c = Component::new();
        let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
        input.set_is_solid(solid).unwrap();
        for g in profiles {
            input
                .loft_sections
                .add(LoftSectionEntity::Profile(c.add_profile(g)))
                .unwrap();
        }
        if apex {
            let p = c.add_sketch_point(Point3::new(0., 0., 2.));
            input
                .loft_sections
                .add(LoftSectionEntity::SketchPoint(p))
                .unwrap();
        }
        LoftFeatures::add(&mut c, &input).unwrap();
        let f = LoftFeatures::new(&c).item(0).unwrap();
        assert_eq!(f.start_face().is_some(), solid);
        assert_eq!(f.end_face().is_some(), solid && !apex);
        assert_eq!(
            f.side_faces().len() + usize::from(solid) + usize::from(solid && !apex),
            c.resolved_body_geometries()[0].1.faces().len()
        );
        c
    }

    fn square(z: f64, offset: f64, r: f64) -> ProfileGeometry {
        let origin = Point3::new(offset, offset, z);
        let points = [(-r, -r), (r, -r), (r, r), (-r, r)]
            .map(|(x, y)| origin + Vector3::new(x, y, 0.))
            .to_vec();
        ProfileGeometry {
            origin,
            normal: Vector3::Z,
            shape: ProfileShape::Polygon {
                points,
                closed: true,
            },
        }
    }
    fn circle(z: f64, radius: f64) -> ProfileGeometry {
        let center = Point3::new(0., 0., z);
        ProfileGeometry {
            origin: center,
            normal: Vector3::Z,
            shape: ProfileShape::Circle { center, radius },
        }
    }

    #[test]
    fn loft_path_sections() {
        use cw_features::loft::{Path, PathEntity};
        use cw_geom::{Circle3D, Curve3D, Line3D};
        for kind in ["ring", "open", "circle"] {
            let mut c = Component::new();
            let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
            input.set_is_solid(kind != "open").unwrap();
            for (z, r) in [(0., 2.), (2., 1.)] {
                let p = |x, y| Point3::new(x, y, z);
                let line = |a, b| Curve3D::Line(Line3D::create(a, b).unwrap());
                let section = match kind {
                    "ring" => {
                        let points = [p(-r, -r), p(r, -r), p(r, r), p(-r, r)];
                        let entities = (0..4)
                            .map(|i| {
                                let a = points[i];
                                let b = points[(i + 1) % 4];
                                let edge = if i % 2 == 0 { line(a, b) } else { line(b, a) };
                                PathEntity::SketchCurve(c.add_sketch_curve(edge))
                            })
                            .collect();
                        LoftSectionEntity::Path(Path::from_entities(entities))
                    }
                    "circle" => {
                        LoftSectionEntity::SketchCurve(c.add_sketch_curve(Curve3D::Circle(
                            Circle3D::create_by_center(p(0., 0.), Vector3::Z, r).unwrap(),
                        )))
                    }
                    _ => LoftSectionEntity::SketchCurve(c.add_sketch_curve(if z == 0. {
                        line(p(-r, 0.), p(r, 0.))
                    } else {
                        line(p(r, 0.), p(-r, 0.))
                    })),
                };
                input.loft_sections.add(section).unwrap();
            }
            LoftFeatures::add(&mut c, &input).unwrap();
            let body = &bodies(&c)[0].1;
            match kind {
                "ring" => check(body, true, 56. / 3., 46.832815729997, [6, 12, 8]),
                "circle" => check(
                    body,
                    true,
                    14. * PI / 3.,
                    PI * (5. + 3. * 5f64.sqrt()),
                    [3, 2, 2],
                ),
                _ => check(body, false, 0., 6., [1, 4, 4]),
            }
        }
    }

    #[test]
    fn tapered_and_offset_square_sections() {
        for (offset, solid, area) in [
            (0., true, 46.832815729997),
            (1., true, 48.970562748477),
            (0., false, 26.832815729997),
        ] {
            let c = loft(
                vec![square(0., 0., 2.), square(2., offset, 1.)],
                solid,
                false,
            );
            check(
                &bodies(&c)[0].1,
                solid,
                if solid { 56. / 3. } else { 0. },
                area,
                [if solid { 6 } else { 4 }, 12, 8],
            );
        }
    }
    #[test]
    fn equal_tapered_and_pointed_circles() {
        let c = loft(vec![circle(0., 1.), circle(2., 1.)], true, false);
        check(&bodies(&c)[0].1, true, 2. * PI, 6. * PI, [3, 2, 2]);
        let c = loft(vec![circle(0., 2.), circle(2., 1.)], true, false);
        check(
            &bodies(&c)[0].1,
            true,
            14. * PI / 3.,
            PI * (5. + 3. * 5f64.sqrt()),
            [3, 2, 2],
        );
        let c = loft(vec![circle(0., 1.)], true, true);
        check(
            &bodies(&c)[0].1,
            true,
            2. * PI / 3.,
            PI * (1. + 5f64.sqrt()),
            [2, 2, 2],
        );
    }

    // Spline face areas use adaptive boundary quadrature. Its requested
    // accuracy is 0.01, while the volume integrator runs at higher precision.
    #[track_caller]
    fn check_patch(m: &BodyMeasure, volume: f64, area: f64, counts: [usize; 3]) {
        assert!(m.is_solid);
        assert!((m.volume - volume).abs() < TOL * volume, "{m:?}");
        assert!((m.area - area).abs() < 1e-4 * area, "{m:?}");
        assert_eq!([m.faces, m.edges, m.vertices], counts);
    }

    #[test]
    fn a_circle_lofts_to_an_offset_apex() {
        let center = Point3::new(-1., 0., 0.);
        let base = ProfileGeometry {
            origin: center,
            normal: Vector3::Z,
            shape: ProfileShape::Circle { center, radius: 1. },
        };
        let c = loft(vec![base], true, true);
        // Integrate half the slant height normal to the base tangent over the rim.
        check_patch(
            &bodies(&c)[0].1,
            2. * PI / 3.,
            10.446659717745549,
            [3, 4, 3],
        );
    }

    #[test]
    fn offset_parallel_circles_preserve_section_area() {
        for sign in [-1., 1.] {
            let center = Point3::new(1., 0., 2. * sign);
            let top = ProfileGeometry {
                origin: center,
                normal: -Vector3::Z,
                shape: ProfileShape::Circle { center, radius: 1. },
            };
            let c = loft(vec![circle(0., 1.), top], true, false);
            // Side area is the integral of sqrt(4 + cos(t)^2) over a full turn.
            check_patch(&bodies(&c)[0].1, 2. * PI, 19.60151975031029, [3, 3, 2]);
        }
    }

    #[test]
    fn round_loft_follows_the_offset_middle_circle() {
        let center = Point3::new(1., 0., 1.);
        let middle = ProfileGeometry {
            origin: center,
            normal: Vector3::Z,
            shape: ProfileShape::Circle { center, radius: 1. },
        };
        let c = loft(vec![circle(0., 1.), middle, circle(2., 1.)], true, false);
        // x(t)=4t(1-t), z(t)=2t. Integrate hypot(2, x'(t) cos(theta)).
        check_patch(&bodies(&c)[0].1, 2. * PI, 22.064524864724408, [3, 3, 2]);
    }

    #[test]
    fn three_round_sections() {
        let c = loft(
            vec![circle(0., 1.), circle(1., 2.), circle(2., 1.)],
            true,
            false,
        );
        check_patch(
            &bodies(&c)[0].1,
            18.011797880582,
            35.833614330708,
            [3, 3, 2],
        );
    }

    #[test]
    fn three_square_sections() {
        let c = loft(
            vec![square(0., 0., 1.), square(1., 0., 2.), square(2., 0., 1.)],
            true,
            false,
        );
        check_patch(
            &bodies(&c)[0].1,
            22.933333333333,
            45.624773783694,
            [6, 12, 8],
        );
    }

    #[test]
    fn circle_to_inscribed_triangle() {
        let h = 3f64.sqrt() / 2.;
        let tri = ProfileGeometry {
            origin: Point3::new(0., 0., 2.),
            normal: Vector3::Z,
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::new(1., 0., 2.),
                    Point3::new(-0.5, h, 2.),
                    Point3::new(-0.5, -h, 2.),
                ],
                closed: true,
            },
        };
        let c = loft(vec![circle(0., 1.), tri], true, false);
        // Integrate the rulings from angle 2 pi u / 3 to chord fraction u.
        check_patch(
            &bodies(&c)[0].1,
            4.3928149940021,
            15.762109736126726,
            [5, 9, 6],
        );
    }

    #[test]
    fn round_to_square() {
        let c = loft(vec![circle(0., 1.), square(2., 0., 1.)], true, false);
        check_patch(
            &bodies(&c)[0].1,
            7.161905278812,
            21.233303212714,
            [6, 12, 8],
        );
    }
    #[test]
    fn pointed_polygon_sections() {
        for solid in [false, true] {
            for start in [false, true] {
                let mut c = Component::new();
                let mut input =
                    LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
                input.set_is_solid(solid).unwrap();
                let base = LoftSectionEntity::Profile(c.add_profile(square(0., 0., 1.)));
                let apex =
                    LoftSectionEntity::SketchPoint(c.add_sketch_point(Point3::new(0., 0., -2.)));
                for section in if start { [base, apex] } else { [apex, base] } {
                    input.loft_sections.add(section).unwrap();
                }
                LoftFeatures::add(&mut c, &input).unwrap();
                let f = LoftFeatures::new(&c).item(0).unwrap();
                assert_eq!(f.start_face().is_some(), solid && start);
                assert_eq!(f.end_face().is_some(), solid && !start);
                assert_eq!(f.side_faces().len(), 4);
                check(
                    &bodies(&c)[0].1,
                    solid,
                    if solid { 8. / 3. } else { 0. },
                    4. * 5f64.sqrt() + if solid { 4. } else { 0. },
                    [if solid { 5 } else { 4 }, 8, 5],
                );
            }
        }
    }

    #[test]
    fn guides_select_matching_vertices() {
        use cw_features::loft::LoftRailEntity;
        use cw_geom::{Curve3D, Line3D};
        for reverse in [false, true] {
            let mut c = Component::new();
            let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
            for z in [0., 2.] {
                let id = c.add_profile(square(z, 0., 1.));
                input
                    .loft_sections
                    .add(LoftSectionEntity::Profile(id))
                    .unwrap();
            }
            for s in [-1., 1.] {
                let a = Point3::new(s, s, 0.);
                let b = Point3::new(-s, s, 2.);
                let guide = if reverse {
                    Line3D::create(b, a)
                } else {
                    Line3D::create(a, b)
                }
                .unwrap();
                let id = c.add_sketch_curve(Curve3D::Line(guide));
                input
                    .center_line_or_rails_mut()
                    .add_rail(LoftRailEntity::SketchCurve(id))
                    .unwrap();
            }
            LoftFeatures::add(&mut c, &input).unwrap();
            // Interpolating between a square and its quarter turn scales
            // area by (1-t)^2+t^2. The integrated volume is 2/3 of the box.
            let body = &bodies(&c)[0].1;
            assert!(body.is_solid);
            assert_eq!([body.faces, body.edges, body.vertices], [6, 12, 8]);
            assert!((body.volume - 16. / 3.).abs() < TOL, "{body:?}");
        }
    }

    #[test]
    fn rotated_square() {
        let mut top = square(2., 0., 1.);
        let r = 2f64.sqrt();
        top.shape = ProfileShape::Polygon {
            points: [(r, 0.), (0., r), (-r, 0.), (0., -r)]
                .map(|(x, y)| Point3::new(x, y, 2.))
                .to_vec(),
            closed: true,
        };
        let c = loft(vec![square(0., 0., 1.), top], true, false);
        check_patch(
            &bodies(&c)[0].1,
            7.218951416497,
            23.593997865498,
            [6, 12, 8],
        );
    }
}

mod boundary_fill_compute {
    use super::*;
    use cw_features::add_boundary_fill;
    use cw_features::boundary_fill::{
        BoundaryFillFeature, BoundaryFillFeatureInput, BoundaryFillFeatures, BoundaryFillTool,
    };
    use cw_features::extrude::FeatureOperations;
    use std::f64::consts::PI;

    fn setup(second: BRepBody) -> (Component, BoundaryFillFeatureInput) {
        let mut c = Component::new();
        c.register_body_geometry(BodyId::new(0), std_box());
        c.register_body_geometry(BodyId::new(1), second);
        let tools = (0..2)
            .map(|i| BoundaryFillTool::BRepBody(BodyId::new(i)))
            .collect();
        (
            c,
            BoundaryFillFeatures::create_input(tools, FeatureOperations::NewBodyFeatureOperation),
        )
    }

    #[test]
    fn curved_tools_preserve_cylindrical_walls() {
        let (mut c, mut input) = setup(cylinder(0., 0., 1., 0., 3.));
        let mut cells = input.b_rep_cells(&c);
        assert_eq!(cells.count().unwrap(), 3);
        for (i, v) in [32. - 2. * PI, PI, 2. * PI].into_iter().enumerate() {
            let cell = cells.item(i).unwrap();
            let m = measure(cell.cell_body().unwrap()).unwrap();
            assert!((m.volume - v).abs() < TOL, "{m:?}");
        }
        cells.set_selected(0, true).unwrap();
        let id = add_boundary_fill(&mut c, &mut input).unwrap();
        let result = c.body_geometry(c.result_bodies(id)[0]).unwrap();
        let m = measure(result).unwrap();
        assert_eq!(m.faces, 7);
        assert!((m.volume - (32. - 2. * PI)).abs() < TOL);
    }

    #[test]
    fn overlapping_tools_and_edit() {
        let (mut c, mut input) = setup(block([0., -1., 0.], [4., 1., 1.]));
        input.b_rep_cells(&c).set_selected(0, true).unwrap();
        let id = add_boundary_fill(&mut c, &mut input).unwrap();
        assert_eq!(bodies(&c).len(), 3);
        let m = &bodies(&c)[2].1;
        assert_eq!(m.faces, 10);
        assert!((m.volume - 28.).abs() < TOL);
        c.roll_to(id).unwrap();
        BoundaryFillFeature::set_cell_selected(&mut c, id, 0, false).unwrap();
        BoundaryFillFeature::set_cell_selected(&mut c, id, 2, true).unwrap();
        BoundaryFillFeature::apply_cell_changes(&mut c, id).unwrap();
        BoundaryFillFeature::set_is_remove_tools(&mut c, id, true).unwrap();
        let remaining = bodies(&c);
        assert_eq!(remaining.len(), 1);
        check(&remaining[0].1, true, 4., 16., [6, 12, 8]);
    }

    #[test]
    fn join_all_then_remove_tools() {
        let (mut c, mut input) = setup(block([0., -1., 0.], [4., 1., 1.]));
        input.set_operation(FeatureOperations::JoinFeatureOperation);
        input.set_is_remove_tools(true);
        for i in 0..3 {
            input.b_rep_cells(&c).set_selected(i, true).unwrap();
        }
        let id = add_boundary_fill(&mut c, &mut input).unwrap();
        assert!(c.result_bodies(id).is_empty());
        assert!(bodies(&c).is_empty());
    }
}

mod untrim_compute {
    use super::*;
    use cw_features::body_ops::{boolean, keep_faces};
    use cw_features::{
        UntrimFeature, UntrimFeatures, UntrimLoopTypes as Kind, ValueInput, add_untrim,
    };
    use cw_geom::Surface;
    use std::f64::consts::PI;

    fn holed_sheet() -> BRepBody {
        let cut = boolean(
            &std_box(),
            &cylinder(0., 0., 1., -1., 3.),
            cw_brep::BooleanType::Difference,
        )
        .unwrap()
        .unwrap();
        let face = cut
            .faces()
            .into_iter()
            .find(|id| {
                let f = cut.face(*id).unwrap();
                matches!(f.surface, Surface::Plane(_)) && f.loops.len() == 2
            })
            .unwrap();
        keep_faces(&cut, &[face], true)
    }

    #[test]
    fn internal_external_and_all() {
        for (kind, area, count) in [
            (Kind::AllLoops, 25., 4),
            (Kind::ExternalLoops, 25. - PI, 5),
            (Kind::InternalLoops, 16., 4),
        ] {
            let mut c = Component::new();
            let sheet = holed_sheet();
            let face = sheet.faces()[0];
            c.register_body_geometry(BodyId::new(0), sheet);
            let input = UntrimFeatures::create_input_from_faces(
                &c,
                vec![face],
                kind,
                Some(ValueInput::Real(0.5)),
            )
            .unwrap();
            let id = add_untrim(&mut c, &input).unwrap();
            check(&bodies(&c)[0].1, false, 0., area, [1, count, count]);
            let param = c.untrim_state(id).unwrap().extension_distance();
            let units = c.document_units().clone();
            c.set_parameter_expression(param, "0 cm", &units).unwrap();
            check(
                &bodies(&c)[0].1,
                false,
                0.,
                if count == 4 { 16. } else { 16. - PI },
                [1, count, count],
            );
        }
    }

    #[test]
    fn select_hole_explicitly() {
        let mut c = Component::new();
        let sheet = holed_sheet();
        let face = sheet.faces()[0];
        let hole = sheet
            .loops()
            .into_iter()
            .find(|id| !cw_topology::loops::loop_is_outer(sheet.topology(), *id))
            .unwrap();
        c.register_body_geometry(BodyId::new(0), sheet);
        let input = UntrimFeatures::create_input_from_loops(&c, vec![hole], None).unwrap();
        let id = add_untrim(&mut c, &input).unwrap();
        check(&bodies(&c)[0].1, false, 0., 16., [1, 4, 4]);
        c.roll_to(id).unwrap();
        UntrimFeature::redefine_loops_from_faces(&mut c, id, &[face], Kind::ExternalLoops).unwrap();
        check(&bodies(&c)[0].1, false, 0., 16. - PI, [1, 5, 5]);
    }

    #[test]
    fn cylinder_extends_at_both_ends() {
        let mut c = Component::new();
        let body = cylinder(0., 0., 1., 0., 2.);
        let side = body
            .faces()
            .into_iter()
            .find(|f| matches!(body.face(*f).unwrap().surface, Surface::Cylinder(_)))
            .unwrap();
        c.register_body_geometry(BodyId::new(0), keep_faces(&body, &[side], true));
        let input = UntrimFeatures::create_input_from_faces(
            &c,
            vec![side],
            Kind::AllLoops,
            Some(ValueInput::Real(0.5)),
        )
        .unwrap();
        add_untrim(&mut c, &input).unwrap();
        check(&bodies(&c)[0].1, false, 0., 6. * PI, [1, 2, 2]);
    }
}

#[test]
fn web_extends_to_the_wall_and_changes_direction() {
    use cw_features::{ValueInput, WebFeature, WebFeatures, add_web};
    let mut c = Component::new();
    let target = BodyId::new(0);
    let cavity = block([-1.75, -1.75, 0.25], [1.75, 1.75, 3.]);
    let shell =
        cw_features::body_ops::boolean(&std_box(), &cavity, cw_brep::BooleanType::Difference)
            .unwrap()
            .unwrap();
    c.register_body_geometry(target, shell);
    let line =
        cw_geom::Line3D::create(Point3::new(-1.75, 0., 1.5), Point3::new(1.75, 0., 1.5)).unwrap();
    let curve = c.add_sketch_curve(cw_geom::Curve3D::Line(line));
    c.register_sketch_curve_normal(curve, Vector3::Y);
    let input = WebFeatures::create_input(vec![curve], ValueInput::Real(0.2), target).unwrap();
    let id = add_web(&mut c, &input).unwrap();
    let check_wall = |c: &Component, sign: f64| {
        assert_eq!(c.result_bodies(id), &[target]);
        check(&bodies(c)[0].1, true, 11.7875, 100.05, [15, 36, 24]);
        let b = c.body_geometry(target).unwrap();
        assert!(b.vertices().iter().any(|v| {
            let p = b.vertex(*v).unwrap().point;
            (p.z - 1.6).abs() < TOL && (p.y - sign * 1.75).abs() < TOL
        }));
    };
    check_wall(&c, -1.);
    c.roll_to(id).unwrap();
    WebFeature::set_is_flipped(&mut c, id, true).unwrap();
    check_wall(&c, 1.);
    WebFeature::set_distance_extent(&mut c, id, Some(ValueInput::Real(1.))).unwrap();
    check(&bodies(&c)[0].1, true, 11.2625, 96.5, [15, 36, 24]);
    WebFeature::set_to_next_extent(&mut c, id).unwrap();
    check_wall(&c, 1.);
}

mod emboss_compute {
    use super::*;
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_features::{EmbossFeatures, FeatureId, ValueInput, add_emboss};
    use std::f64::consts::PI;
    fn polygon(points: &[(f64, f64)]) -> ProfileShape {
        ProfileShape::Polygon {
            points: points
                .iter()
                .map(|(x, y)| Point3::new(*x, *y, 0.))
                .collect(),
            closed: true,
        }
    }
    fn raised(shapes: Vec<ProfileShape>, depth: f64, rot: f64, h: f64) -> (Component, FeatureId) {
        let mut c = Component::new();
        let body = std_box();
        let top = body
            .faces()
            .into_iter()
            .find(|f| {
                cw_features::body_ops::face_outer_polyline(&body, *f)
                    .is_some_and(|p| p.iter().all(|q| q.z == 2.))
            })
            .unwrap();
        c.register_body_geometry(BodyId::new(0), body);
        let profiles = shapes
            .into_iter()
            .map(|shape| {
                c.add_profile(ProfileGeometry {
                    normal: Vector3::Z,
                    origin: Point3::ORIGIN,
                    shape,
                })
            })
            .collect();
        let mut input =
            EmbossFeatures::create_input(&c, profiles, vec![top], ValueInput::Real(depth)).unwrap();
        input
            .set_rotation_angle(Some(ValueInput::Real(rot)))
            .unwrap();
        input
            .set_horizontal_distance(Some(ValueInput::Real(h)))
            .unwrap();
        let id = add_emboss(&mut c, &input).unwrap();
        (c, id)
    }
    #[test]
    fn emboss_crosses_a_split_plane_with_selected_or_tangent_faces() {
        use cw_features::body_ops::face_outer_polyline;
        use cw_features::extent::PlaneId;
        use cw_features::split::{SplitFaceFeatures, SplitTool, SplitToolSource};
        use cw_geom::Plane;
        for (chain, both, depth) in [(false, true, 0.2), (true, false, -0.2), (false, false, 0.2)] {
            let mut c = Component::new();
            let body = std_box();
            let tops = |b: &BRepBody| {
                b.faces()
                    .into_iter()
                    .filter(|f| {
                        face_outer_polyline(b, *f).is_some_and(|p| p.iter().all(|q| q.z == 2.))
                    })
                    .collect::<Vec<_>>()
            };
            let top = tops(&body);
            c.register_body_geometry(BodyId::new(0), body);
            c.register_plane_geometry(
                PlaneId::new(1),
                Plane::create(Point3::ORIGIN, Vector3::X).unwrap(),
            );
            let mut split = SplitFaceFeatures::create_input(
                top,
                SplitToolSource::Entity(SplitTool::ConstructionPlane(PlaneId::new(1))),
                true,
            );
            cw_features::add_split_face(&mut c, &mut split).unwrap();
            let mut faces = tops(c.body_geometry(BodyId::new(0)).unwrap());
            assert_eq!(faces.len(), 2);
            if !both {
                faces.truncate(1);
            }
            let profile = c.add_profile(ProfileGeometry {
                normal: Vector3::Z,
                origin: Point3::ORIGIN,
                shape: polygon(&[(-1., -0.5), (1., -0.5), (1., 0.5), (-1., 0.5)]),
            });
            let mut input =
                EmbossFeatures::create_input(&c, vec![profile], faces, ValueInput::Real(depth))
                    .unwrap();
            input.set_is_tangent_chain(chain);
            add_emboss(&mut c, &input).unwrap();
            let m = bodies(&c)[0].1;
            let width = if chain || both { 2. } else { 1. };
            let volume = 32. + width * depth;
            let area = 64. + 2. * (width + 1.) * depth.abs();
            assert!(
                (m.volume - volume).abs() < TOL && (m.area - area).abs() < TOL,
                "chain={chain} {m:?}"
            );
        }
    }

    #[test]
    fn rotated_corner_and_depth_edits() {
        let l = polygon(&[
            (0., 0.),
            (1., 0.),
            (1., 0.25),
            (0.25, 0.25),
            (0.25, 1.),
            (0., 1.),
        ]);
        let (mut c, id) = raised(vec![l], 0.2, PI * 0.5, 0.3);
        check(&bodies(&c)[0].1, true, 32.0875, 64.8, [13, 30, 20]);
        let body = c.body_geometry(BodyId::new(0)).unwrap();
        assert!(
            body.vertices()
                .iter()
                .any(
                    |v| (body.vertex(*v).unwrap().point - Point3::new(1.3, 1., 2.2)).length() < TOL
                )
        );
        let depth = c.feature(id).unwrap().parameters()[0];
        let units = c.document_units().clone();
        c.set_parameter_expression(depth, "0 cm", &units).unwrap();
        check(&bodies(&c)[0].1, true, 32., 64., [6, 12, 8]);
        assert!(!c.feature(id).unwrap().error_or_warning_message().is_empty());
        c.set_parameter_expression(depth, "-0.2 cm", &units)
            .unwrap();
        check(&bodies(&c)[0].1, true, 31.9125, 64.8, [13, 30, 20]);
    }
    #[test]
    fn round_profiles_above_and_below() {
        for depth in [0.2, -0.2] {
            let circle = ProfileShape::Circle {
                center: Point3::new(0.5, 0.5, 0.),
                radius: 0.3,
            };
            let (c, _) = raised(vec![circle], depth, 0., 0.);
            check(
                &bodies(&c)[0].1,
                true,
                32. + depth * 0.09 * PI,
                64. + 0.12 * PI,
                [8, 14, 10],
            );
        }
    }
    #[test]
    fn clipped_multiple_and_through() {
        let rect = polygon(&[(0., 0.), (1., 0.), (1., 0.5), (0., 0.5)]);
        let (c, _) = raised(vec![rect.clone()], 0.2, 0., 1.5);
        check(&bodies(&c)[0].1, true, 32.05, 64.4, [10, 24, 16]);
        let (c, _) = raised(vec![rect.clone()], -3., 0., 0.);
        check(&bodies(&c)[0].1, true, 31., 69., [10, 24, 16]);
        let second = polygon(&[(-1.5, -1.5), (-1., -1.5), (-1., -0.5), (-1.5, -0.5)]);
        let (c, _) = raised(vec![rect, second], 0.2, 0., 0.);
        check(&bodies(&c)[0].1, true, 32.2, 65.2, [16, 36, 24]);
    }
}

#[test]
fn cylindrical_emboss_circle() {
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_features::{EmbossFeatures, ValueInput, add_emboss};
    let mut c = Component::new();
    let body = cylinder(0., 0., 2., 0., 3.);
    let side = body
        .faces()
        .into_iter()
        .find(|f| {
            matches!(
                body.face(*f).unwrap().surface,
                cw_geom::Surface::Cylinder(_)
            )
        })
        .unwrap();
    c.register_body_geometry(BodyId::new(0), body);
    let p = c.add_profile(ProfileGeometry {
        origin: Point3::ORIGIN,
        normal: Vector3::Y,
        shape: ProfileShape::Circle {
            center: Point3::new(0., 0., 1.5),
            radius: 0.4,
        },
    });
    let input =
        EmbossFeatures::create_input(&c, vec![p], vec![side], ValueInput::Real(0.2)).unwrap();
    let id = add_emboss(&mut c, &input).unwrap();
    assert!(
        c.computed(id).is_some(),
        "{}",
        c.feature(id).unwrap().error_or_warning_message()
    );
    let m = bodies(&c)[0].1;
    assert!(m.is_solid);
    assert_eq!([m.faces, m.edges, m.vertices], [5, 5, 4]);
    assert!((m.volume - 37.80466935623976).abs() < 1e-5, "{m:?}");
    assert!(
        (m.area - 63.397440701701555).abs() < 1e-4 * 63.397440701701555,
        "{m:?}"
    );
}

#[test]
fn cylindrical_emboss_preserves_developed_length() {
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_features::{EmbossFeatures, ValueInput, add_emboss};
    use std::f64::consts::{FRAC_PI_2, PI};
    for (depth, h, v, rot) in [
        (0.2, 0., 0., 0.),
        (-0.2, 0., 0., 0.),
        (0.2, 0.5, 0., 0.),
        (0.2, 0., 0.5, 0.),
        (0.2, 0., 0., FRAC_PI_2),
        (0.2, 0., 0., FRAC_PI_2 * 0.5),
    ] {
        let mut c = Component::new();
        let body = cylinder(0., 0., 2., 0., 3.);
        let side = body
            .faces()
            .into_iter()
            .find(|f| {
                matches!(
                    body.face(*f).unwrap().surface,
                    cw_geom::Surface::Cylinder(_)
                )
            })
            .unwrap();
        c.register_body_geometry(BodyId::new(0), body);
        let points = [(-0.5, 1.), (0.5, 1.), (0.5, 2.), (-0.5, 2.)]
            .map(|(x, z)| Point3::new(x, 0., z))
            .to_vec();
        let p = c.add_profile(ProfileGeometry {
            origin: Point3::ORIGIN,
            normal: Vector3::Y,
            shape: ProfileShape::Polygon {
                points,
                closed: true,
            },
        });
        let mut input =
            EmbossFeatures::create_input(&c, vec![p], vec![side], ValueInput::Real(depth)).unwrap();
        input
            .set_horizontal_distance(Some(ValueInput::Real(h)))
            .unwrap();
        input
            .set_vertical_distance(Some(ValueInput::Real(v)))
            .unwrap();
        input
            .set_rotation_angle(Some(ValueInput::Real(rot)))
            .unwrap();
        let id = add_emboss(&mut c, &input).unwrap();
        let f = c.feature(id).unwrap();
        assert!(c.computed(id).is_some(), "{}", f.error_or_warning_message());
        if rot == FRAC_PI_2 * 0.5 {
            let m = bodies(&c)[0].1;
            assert!(m.is_solid);
            assert_eq!([m.faces, m.edges, m.vertices], [8, 14, 10]);
            assert!((m.volume - 37.90911184307913).abs() < 1e-5, "{m:?}");
            assert!(
                (m.area - 63.7521742746186).abs() < 1e-4 * 63.7521742746186,
                "{m:?}"
            );
            continue;
        }
        check(
            &bodies(&c)[0].1,
            true,
            12. * PI + depth + 0.01,
            20. * PI + if depth > 0. { 0.92 } else { 0.68 },
            [8, 14, 10],
        );
        let angle: f64 = (h + 0.5) / 2.;
        let expected = Point3::new(
            (2. + depth) * angle.sin(),
            (2. + depth) * angle.cos(),
            2. - v,
        );
        let b = c.body_geometry(BodyId::new(0)).unwrap();
        assert!(
            b.vertices()
                .iter()
                .any(|v| (b.vertex(*v).unwrap().point - expected).length() < TOL)
        );
    }
}

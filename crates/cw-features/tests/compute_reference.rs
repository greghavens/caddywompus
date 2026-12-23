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

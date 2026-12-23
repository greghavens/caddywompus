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

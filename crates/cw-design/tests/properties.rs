//! Physical and area properties and interference (design-structure.md §14).

mod common;

use common::{close, feature, scratch_dir};
use cw_design::properties::interference::InterferenceEntity;
use cw_design::properties::physical::{CalculationAccuracy, MassInput};
use cw_design::properties::solid::BodySolid;
use cw_design::recompute::{ComputeInput, ComputeOutput, FeatureComputer};
use cw_design::{Design, DesignType, Document, EntryKind};
use cw_features::FeatureClass;

/// Reports the n-th box entry it sees as the n-th cuboid, one body each.
struct Boxes(Vec<([f64; 3], [f64; 3])>, Vec<u64>);

fn boxes(cuboids: &[([f64; 3], [f64; 3])]) -> Box<Boxes> {
    Box::new(Boxes(cuboids.to_vec(), Vec::new()))
}

impl FeatureComputer for Boxes {
    fn compute(&mut self, input: &ComputeInput<'_>) -> ComputeOutput {
        let mut out = ComputeOutput::default();
        if input.kind == EntryKind::Feature(FeatureClass::Box) {
            let e = input.entry.index();
            let n = self.1.iter().position(|x| *x == e).unwrap_or_else(|| {
                self.1.push(e);
                self.1.len() - 1
            });
            let (min, max) = self.0[n % self.0.len()];
            out.bodies = 1;
            out.solids.push(BodySolid::cuboid(min, max));
        }
        out
    }
}

#[test]
fn the_extruded_rectangle_fixture_has_the_measured_mass_properties() {
    let mut d = Design::new_parametric();
    d.set_computer(boxes(&[([1.0, 2.0, 0.0], [3.0, 4.0, 4.0])]));
    feature(&mut d, FeatureClass::Box, &[]);
    let root = d.root_component_key();
    let p = d
        .physical_properties(&[MassInput::Component(root)], CalculationAccuracy::Low)
        .unwrap();
    close(p.mass(), 0.1256);
    close(p.volume(), 16.0);
    let c = p.center_of_mass();
    close(c[0], 2.0);
    close(c[1], 3.0);
    close(c[2], 2.0);
    let (ok, m) = p.xyz_moments_of_inertia();
    assert!(ok);
    // xy, yz, xz in that order.
    close(m[3], -0.7536);
    close(m[4], -0.7536);
    close(m[5], -0.5024);
}

#[test]
fn interference_reports_overlapping_pairs_and_touching_ones_on_request() {
    let mut d = Design::new_parametric();
    d.set_computer(boxes(&[
        ([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]),
        ([1.0, 1.0, 1.0], [3.0, 3.0, 3.0]),
        ([-1.0, 0.0, 0.0], [0.0, 2.0, 2.0]),
    ]));
    for _ in 0..3 {
        feature(&mut d, FeatureClass::Box, &[]);
    }
    let bodies = d.component_bodies(d.root_component_key()).unwrap();
    assert_eq!(bodies.len(), 3);
    let entities: Vec<InterferenceEntity> = bodies
        .iter()
        .map(|b| InterferenceEntity::Body {
            body: *b,
            context: None,
        })
        .collect();
    let mut input = d.create_interference_input(entities).unwrap();
    assert!(!input.are_coincident_faces_included());
    let r = d.analyze_interference(&input).unwrap();
    assert_eq!(r.len(), 1);
    close(r[0].volume, 1.0);
    assert_eq!(
        r[0].entity_one,
        InterferenceEntity::Body {
            body: bodies[0],
            context: None
        }
    );
    // Results start without the create-body flag.
    assert!(!r[0].is_create_body);
    // Fewer than two entities are refused.
    let one = vec![InterferenceEntity::Body {
        body: bodies[0],
        context: None,
    }];
    assert_eq!(
        d.create_interference_input(one).unwrap_err().code().value(),
        3
    );
    assert_eq!(
        d.create_interference_input(Vec::new())
            .unwrap_err()
            .code()
            .value(),
        3
    );
    input.set_are_coincident_faces_included(true);
    let r = d.analyze_interference(&input).unwrap();
    assert_eq!(r.len(), 2);
    assert_eq!(r[1].volume, 0.0);
    assert_eq!(
        r[1].entity_two,
        InterferenceEntity::Body {
            body: bodies[2],
            context: None
        }
    );
}

#[test]
fn the_four_box_fixture_gives_the_measured_pairs_and_appends_the_touching_one() {
    let mut d = Design::new_parametric();
    let at = |x: f64| ([x, 2.0, 0.0], [x + 2.0, 4.0, 4.0]);
    d.set_computer(boxes(&[at(1.0), at(1.0), at(2.0), at(4.0)]));
    for _ in 0..4 {
        feature(&mut d, FeatureClass::Box, &[]);
    }
    let bodies = d.component_bodies(d.root_component_key()).unwrap();
    let entity = |i: usize| InterferenceEntity::Body {
        body: bodies[i],
        context: None,
    };
    let mut input = d
        .create_interference_input((0..4).map(entity).collect())
        .unwrap();
    let pairs = |r: &[cw_design::properties::interference::InterferenceResult]| {
        r.iter()
            .map(|x| {
                let i = (0..4).find(|i| entity(*i) == x.entity_one).unwrap();
                let j = (0..4).find(|j| entity(*j) == x.entity_two).unwrap();
                (i + 1, j + 1, x.volume)
            })
            .collect::<Vec<_>>()
    };
    let r = d.analyze_interference(&input).unwrap();
    assert_eq!(pairs(&r), vec![(1, 2, 16.0), (1, 3, 8.0), (2, 3, 8.0)]);
    input.set_are_coincident_faces_included(true);
    let r = d.analyze_interference(&input).unwrap();
    assert_eq!(
        pairs(&r),
        vec![(1, 2, 16.0), (1, 3, 8.0), (2, 3, 8.0), (3, 4, 0.0)]
    );
}

/// Gives each body of a direct design the cuboid of its position.
struct Cuboids(Vec<([f64; 3], [f64; 3])>);

impl cw_design::properties::physical::SolidSource for Cuboids {
    fn body_solid(&self, design: &Design, body: cw_design::types::BodyKey) -> Option<BodySolid> {
        let bodies = design.component_bodies(design.root_component_key()).ok()?;
        let n = bodies.iter().position(|b| *b == body)?;
        let (min, max) = *self.0.get(n)?;
        Some(BodySolid::cuboid(min, max))
    }
}

#[test]
fn create_bodies_puts_the_solid_results_into_one_new_component() {
    let mut d = Design::new_direct();
    for _ in 0..2 {
        d.add_feature(FeatureClass::Box, &[]).unwrap();
    }
    let bodies = d.component_bodies(d.root_component_key()).unwrap();
    let entities: Vec<InterferenceEntity> = bodies
        .iter()
        .map(|b| InterferenceEntity::Body {
            body: *b,
            context: None,
        })
        .collect();
    let input = d.create_interference_input(entities).unwrap();
    let source = Cuboids(vec![
        ([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]),
        ([1.0, 1.0, 1.0], [3.0, 3.0, 3.0]),
    ]);
    let results = d.analyze_interference_with(&input, &source).unwrap();
    assert_eq!(results.len(), 1);
    // Nothing is flagged by default.
    assert!(
        d.create_interference_bodies(&results, false)
            .unwrap()
            .is_empty()
    );
    let before = d.occurrences().len();
    let made = d.create_interference_bodies(&results, true).unwrap();
    assert_eq!(made.len(), 1);
    assert_eq!(d.occurrences().len(), before + 1);
    let occ = *d.occurrences().last().unwrap();
    let component = d.occurrence_component(occ).unwrap();
    assert_eq!(d.component_name(component).unwrap(), "Intersections1");
    assert_eq!(d.component_bodies(component).unwrap(), made);
    let p = d
        .physical_properties(&[MassInput::Component(component)], CalculationAccuracy::Low)
        .unwrap();
    close(p.volume(), 1.0);
    // One undo step removes it all.
    assert!(d.undo().unwrap());
    assert_eq!(d.occurrences().len(), before);
    // A second call names the next component.
    d.create_interference_bodies(&results, true).unwrap();
    d.create_interference_bodies(&results, true).unwrap();
    let occ = *d.occurrences().last().unwrap();
    let component = d.occurrence_component(occ).unwrap();
    assert_eq!(d.component_name(component).unwrap(), "Intersections2");
    // Parametric designs refuse.
    let mut p = Design::new_parametric();
    assert_eq!(
        p.create_interference_bodies(&results, true)
            .unwrap_err()
            .code()
            .value(),
        3
    );
}

mod area {
    use super::close;
    use cw_design::Design;
    use cw_design::construction::{
        ConstructionEntity, CurveGeometry, FaceRef, PlaneFrame, ProfileRef, SketchCurveRef,
        SurfaceGeometry,
    };

    fn line(a: [f64; 3], b: [f64; 3]) -> CurveGeometry {
        CurveGeometry::Line { start: a, end: b }
    }

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64, z: f64) -> Vec<CurveGeometry> {
        vec![
            line([x0, y0, z], [x1, y0, z]),
            line([x1, y0, z], [x1, y1, z]),
            line([x1, y1, z], [x0, y1, z]),
            line([x0, y1, z], [x0, y0, z]),
        ]
    }

    fn face(boundary: Vec<CurveGeometry>, z: f64) -> ConstructionEntity {
        let plane = PlaneFrame {
            origin: [0.0, 0.0, z],
            ..PlaneFrame::XY
        };
        ConstructionEntity::Face(FaceRef {
            body: None,
            id: 0,
            surface: SurfaceGeometry::Plane(plane),
            reversed: false,
            point_on_face: [0.0, 0.0, z],
            centroid: [0.0, 0.0, z],
            axial_extent: None,
            edge_ids: Vec::new(),
            boundary,
            context: Vec::new(),
        })
    }

    #[test]
    fn a_rectangle_face_gives_world_moments_with_negated_products() {
        let d = Design::new_parametric();
        let f = face(rect(1.0, 0.0, 3.0, 3.0, 0.0), 0.0);
        let p = d.area_properties(Some(&[f]), 3).unwrap();
        assert_eq!(p.accuracy(), 3);
        close(p.area(&d).unwrap(), 6.0);
        close(p.perimeter(&d).unwrap(), 10.0);
        let c = p.centroid(&d).unwrap();
        close(c[0], 2.0);
        close(c[1], 1.5);
        let (ok, m) = p.moments_of_inertia(&d);
        assert!(ok);
        // ∫y² = 18, ∫x² = 26, ∫xy = 18 over x 1…3, y 0…3.
        for (got, want) in m.iter().zip([18.0, 26.0, 44.0, -18.0, 0.0, 0.0]) {
            close(*got, want);
        }
        let (_, mc) = p.centroid_moments_of_inertia(&d);
        // About the centroid: 2 x 3 rectangle, Ixx = 2·27/12, Iyy = 3·8/12, no product.
        for (got, want) in mc.iter().zip([4.5, 2.0, 6.5, 0.0, 0.0, 0.0]) {
            assert!((got - want).abs() < 1e-9, "{mc:?}");
        }
        // The principal moments stay in the frame's order (not sorted) and the polar
        // moment's axis, the normal, is the one left out.
        let (_, principal) = p.principal_moments_of_inertia(&d);
        for (got, want) in principal.iter().zip([4.5, 2.0, 6.5]) {
            assert!((got - want).abs() < 1e-9, "{principal:?}");
        }
        assert!(p.rotation_to_principal(&d).unwrap().abs() < 1e-12);
        let (x, y) = p.principal_axes(&d).unwrap();
        assert!((x[0] - 1.0).abs() < 1e-12 && x[1].abs() < 1e-12, "{x:?}");
        assert!((y[1] - 1.0).abs() < 1e-12 && y[0].abs() < 1e-12, "{y:?}");
        let (_, k) = p.radius_of_gyration(&d);
        close(k[0], (4.5f64 / 6.0).sqrt());
    }

    #[test]
    fn inputs_are_checked_at_every_getter_and_failures_leave_zeros() {
        let d = Design::new_parametric();
        assert_eq!(d.area_properties(None, 0).unwrap_err().code().value(), 3);
        let empty = d.area_properties(Some(&[]), 0).unwrap();
        assert_eq!(empty.area(&d).unwrap_err().code().value(), 2);
        let a = face(rect(0.0, 0.0, 1.0, 1.0, 0.0), 0.0);
        let b = face(rect(0.0, 0.0, 1.0, 1.0, 2.0), 2.0);
        let p = d.area_properties(Some(&[a.clone(), b]), 0).unwrap();
        assert_eq!(p.area(&d).unwrap_err().code().value(), 2);
        assert_eq!(p.moments_of_inertia(&d), (false, [0.0; 6]));
        // Two coplanar faces (even overlapping ones) are summed.
        let p = d.area_properties(Some(&[a.clone(), a]), 0).unwrap();
        close(p.area(&d).unwrap(), 2.0);
        close(p.perimeter(&d).unwrap(), 8.0);
    }

    #[test]
    fn profiles_of_one_sketch_are_measured_in_sketch_coordinates() {
        let mut d = Design::new_parametric();
        let sketch = d.add_sketch(None).unwrap();
        // A sketch whose origin sits at (10, 0, 0), turned so its X is world Y.
        let plane = PlaneFrame {
            origin: [10.0, 0.0, 0.0],
            u_direction: [0.0, 1.0, 0.0],
            v_direction: [-1.0, 0.0, 0.0],
        };
        let curves = rect(10.0 - 2.0, 1.0, 10.0, 4.0, 0.0)
            .into_iter()
            .enumerate()
            .map(|(id, curve)| SketchCurveRef {
                sketch,
                id: id as u32,
                curve,
            })
            .collect();
        let profile = ConstructionEntity::Profile(ProfileRef {
            sketch,
            id: 0,
            plane,
            centroid: [9.0, 2.5, 0.0],
            point_on_profile: [9.0, 2.5, 0.0],
            curves,
        });
        let p = d.area_properties(Some(&[profile]), 0).unwrap();
        close(p.area(&d).unwrap(), 6.0);
        // World (9, 2.5) is sketch x = 2.5, y = 1.
        let c = p.centroid(&d).unwrap();
        close(c[0], 2.5);
        close(c[1], 1.0);
        assert_eq!(c[2], 0.0);
    }
}

#[test]
fn a_cylinder_has_the_exact_volume_from_its_b_rep() {
    let mut d = Design::new_parametric();
    // Height 3 cm, diameter 2 cm.
    feature(&mut d, FeatureClass::Cylinder, &["3 cm", "2 cm"]);
    let root = d.root_component_key();
    let p = d
        .physical_properties(&[MassInput::Component(root)], CalculationAccuracy::VeryHigh)
        .unwrap();
    let volume = std::f64::consts::PI * 3.0;
    assert!(
        (p.volume() - volume).abs() < 1e-6 * volume,
        "{}",
        p.volume()
    );
    let area = 2.0 * std::f64::consts::PI + 2.0 * std::f64::consts::PI * 3.0;
    assert!((p.area() - area).abs() < 1e-6 * area, "{}", p.area());
    let c = p.center_of_mass();
    close(c[2], 1.5);
}

#[test]
fn a_box_and_a_cylinder_interfere_by_the_kernel_intersection() {
    let mut d = Design::new_parametric();
    // A 1 cm cube from the origin and a cylinder of radius 1 cm and height 1 cm on Z:
    // they share a quarter of the cylinder.
    let b = feature(&mut d, FeatureClass::Box, &["1 cm", "1 cm", "1 cm"]);
    let c = feature(&mut d, FeatureClass::Cylinder, &["1 cm", "2 cm"]);
    let entity = |d: &Design, e| InterferenceEntity::Body {
        body: d.feature_bodies(e).unwrap()[0],
        context: None,
    };
    let input = d
        .create_interference_input(vec![entity(&d, b), entity(&d, c)])
        .unwrap();
    let results = d.analyze_interference(&input).unwrap();
    assert_eq!(results.len(), 1);
    let quarter = std::f64::consts::FRAC_PI_4;
    assert!(
        (results[0].volume - quarter).abs() < 1e-4,
        "{}",
        results[0].volume
    );
    assert!(results[0].kernel_body.is_some());
}

#[test]
fn create_bodies_keeps_a_curved_overlap_through_save_and_reopen() {
    let mut d = Design::new_parametric();
    let b = feature(&mut d, FeatureClass::Box, &["1 cm", "1 cm", "1 cm"]);
    let c = feature(&mut d, FeatureClass::Cylinder, &["1 cm", "2 cm"]);
    let entity = |d: &Design, e| InterferenceEntity::Body {
        body: d.feature_bodies(e).unwrap()[0],
        context: None,
    };
    let input = d
        .create_interference_input(vec![entity(&d, b), entity(&d, c)])
        .unwrap();
    let results = d.analyze_interference(&input).unwrap();
    // Bodies are created only in a direct design.
    d.set_design_type(DesignType::Direct).unwrap();
    let created = d.create_interference_bodies(&results, true).unwrap();
    assert_eq!(created.len(), 1);
    let quarter = std::f64::consts::FRAC_PI_4;
    let volume = |d: &Design, body| {
        d.physical_properties(
            &[MassInput::Body {
                body,
                context: None,
            }],
            CalculationAccuracy::VeryHigh,
        )
        .unwrap()
        .volume()
    };
    assert!((volume(&d, created[0]) - quarter).abs() < 1e-4);

    let dir = scratch_dir("curved-overlap");
    let path = dir.join("o.c3d");
    let mut doc = Document::new(d);
    doc.save_as(&path, "s").unwrap();
    drop(doc);
    let doc = Document::open(&path).unwrap();
    let d = doc.design();
    let made = d.all_components();
    let held = made
        .iter()
        .find(|k| d.component_name(**k).unwrap() == "Intersections1")
        .unwrap();
    let body = d.component_bodies(*held).unwrap()[0];
    assert!((volume(d, body) - quarter).abs() < 1e-4);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_box_resting_on_a_cylinder_touches_by_a_contact_sheet() {
    let mut d = Design::new_parametric();
    // A cylinder of radius 1 cm and height 1 cm on Z, and a 1 cm cube in an occurrence
    // raised by 1 cm: the cube's base rests on a quarter of the cylinder's top.
    let c = feature(&mut d, FeatureClass::Cylinder, &["1 cm", "2 cm"]);
    use cw_math::SurfaceEvaluator as _;
    let raised = cw_design::types::translation(0.0, 0.0, 1.0);
    let occ = d.add_new_component(d.root_component_key(), raised).unwrap();
    d.activate_occurrence(occ).unwrap();
    let b = feature(&mut d, FeatureClass::Box, &["1 cm", "1 cm", "1 cm"]);
    let cylinder = InterferenceEntity::Body {
        body: d.feature_bodies(c).unwrap()[0],
        context: None,
    };
    let cube = InterferenceEntity::Body {
        body: d.feature_bodies(b).unwrap()[0],
        context: Some(occ.into()),
    };
    let mut input = d.create_interference_input(vec![cylinder, cube]).unwrap();
    assert!(d.analyze_interference(&input).unwrap().is_empty());
    input.set_are_coincident_faces_included(true);
    let results = d.analyze_interference(&input).unwrap();
    assert_eq!(results.len(), 1);
    assert_eq!(results[0].volume, 0.0);
    let sheet = results[0].kernel_body.as_ref().unwrap();
    let area: f64 = sheet
        .faces()
        .into_iter()
        .map(|f| sheet.face_evaluator(f).unwrap().area().unwrap())
        .sum();
    assert!((area - std::f64::consts::FRAC_PI_4).abs() < 1e-6, "{area}");
}

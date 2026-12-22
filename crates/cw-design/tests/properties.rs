//! Physical and area properties and interference (design-structure.md §14).

mod common;

use common::{close, feature};
use cw_design::properties::physical::{CalculationAccuracy, MassInput};
use cw_design::properties::interference::InterferenceEntity;
use cw_design::properties::solid::BodySolid;
use cw_design::recompute::{ComputeInput, ComputeOutput, FeatureComputer};
use cw_design::{Design, EntryKind};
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
        d.create_interference_input(Vec::new()).unwrap_err().code().value(),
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
    assert!(d.create_interference_bodies(&results, false).unwrap().is_empty());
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

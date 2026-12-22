//! Physical and area properties and interference (design-structure.md §14).

mod common;

use common::{close, feature};
use cw_design::properties::physical::{CalculationAccuracy, MassInput};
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

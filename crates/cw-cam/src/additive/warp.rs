//! Transfer a completed mechanical displacement field to an additive triangle mesh.
use super::{fea::DeckBuilder, support::Mesh};
use cw_math::Point3;

/// Nodal displacement in the same length units and coordinate system as the input.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Displacement {
    /// Undeformed position.
    pub point: Point3,
    /// Mechanical solution vector.
    pub delta: [f64; 3],
}

#[derive(Clone, Copy, Debug)]
struct Options {
    scale: f64,
    neighbors: usize,
    exponent: f64,
    snap: f64,
    fix_z: bool,
    ztol: f64,
}

impl Options {
    fn read(deck: &DeckBuilder) -> Option<Self> {
        let mut o = Self {
            scale: -1.,
            neighbors: 10,
            exponent: 1.,
            snap: 1e-5,
            fix_z: false,
            ztol: 1e-5,
        };
        for c in deck.cards() {
            let value = c.string_value();
            let text = value.trim();
            match c.name().as_str() {
                "*WARP" => o.scale = text.parse().ok()?,
                "*NINT" => o.neighbors = text.parse().ok()?,
                "*EINT" => o.exponent = text.parse().ok()?,
                "*SNAP" => o.snap = text.parse().ok()?,
                "*FIXZ" => o.fix_z = true,
                "*ZTOL" => o.ztol = text.parse().ok()?,
                "*END" => break,
                _ => {}
            }
        }
        (o.neighbors > 0
            && o.scale.is_finite()
            && [o.exponent, o.snap, o.ztol]
                .iter()
                .all(|v| v.is_finite() && *v >= 0.))
        .then_some(o)
    }
    fn interpolate(
        self,
        p: Point3,
        nodes: &[Displacement],
        scratch: &mut Vec<(f64, usize)>,
    ) -> Option<[f64; 3]> {
        scratch.clear();
        for (i, n) in nodes.iter().enumerate() {
            let distance = (p.x - n.point.x)
                .hypot(p.y - n.point.y)
                .hypot(p.z - n.point.z);
            if !distance.is_finite() {
                return None;
            }
            scratch.push((distance, i));
        }
        let count = self.neighbors.min(nodes.len());
        if count < nodes.len() {
            scratch.select_nth_unstable_by(count, |a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            scratch.truncate(count);
        }
        let &(closest, index) = scratch
            .iter()
            .min_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)))?;
        if closest <= self.snap {
            return Some(nodes[index].delta);
        }
        let mut sum = [0.; 3];
        let mut weight = 0.;
        for &(distance, i) in scratch.iter() {
            let w = (closest / distance).powf(self.exponent);
            weight += w;
            for (a, b) in sum.iter_mut().zip(nodes[i].delta) {
                *a += w * b;
            }
        }
        Some(sum.map(|x| x / weight))
    }
}

/// Apply the signed warp factor to a solved displacement field. An absent solution,
/// invalid card or non-finite result leaves the design untouched.
pub fn warp_triangle_mesh(
    deck: &DeckBuilder,
    mesh: &Mesh,
    solution: Option<&[Displacement]>,
    add_to_design: impl FnOnce(Mesh) -> bool,
) -> bool {
    let Some(options) = Options::read(deck) else {
        return false;
    };
    let Some(nodes) = solution else { return false };
    if nodes.is_empty()
        || nodes.iter().any(|n| !n.delta.iter().all(|v| v.is_finite()))
        || mesh.faces.is_empty()
        || mesh.faces.iter().flatten().any(|&i| i >= mesh.nodes.len())
    {
        return false;
    }
    let bottom = mesh.nodes.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let mut output = mesh.clone();
    let mut scratch = Vec::with_capacity(nodes.len());
    for p in &mut output.nodes {
        let Some([x, y, z]) = options.interpolate(*p, nodes, &mut scratch) else {
            return false;
        };
        p.x += options.scale * x;
        p.y += options.scale * y;
        if !options.fix_z || p.z - bottom > options.ztol {
            p.z += options.scale * z
        }
        if !p.as_array().iter().all(|v| v.is_finite()) {
            return false;
        }
    }
    add_to_design(output)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn predicted_and_compensated_mesh() {
        let mesh = Mesh {
            nodes: vec![
                Point3::new(0., 0., 0.),
                Point3::new(2., 0., 0.),
                Point3::new(1., 0., 1.),
            ],
            faces: vec![[0, 1, 2]],
        };
        let solution = [
            Displacement {
                point: mesh.nodes[0],
                delta: [0., 1., 1.],
            },
            Displacement {
                point: mesh.nodes[1],
                delta: [0., 3., 3.],
            },
        ];
        for scale in [-1., 1., 2.] {
            let deck = DeckBuilder::create();
            for (key, value) in [("*FIXZ", String::new()), ("*WARP", scale.to_string())] {
                deck.append(Some(&deck.create_generic_card(key, &value)))
                    .unwrap();
            }
            assert!(!warp_triangle_mesh(&deck, &mesh, None, |_| panic!()));
            assert!(warp_triangle_mesh(
                &deck,
                &mesh,
                Some(&solution),
                |output| {
                    assert_eq!(output.faces, mesh.faces);
                    assert_eq!(output.nodes[1], Point3::new(2., scale * 3., 0.));
                    assert_eq!(
                        output.nodes[2],
                        Point3::new(1., scale * 2., 1. + scale * 2.)
                    );
                    true
                }
            ));
        }
    }
}

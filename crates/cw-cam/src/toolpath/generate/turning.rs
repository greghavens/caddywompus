//! External turning about setup Z. The path records the programmed tool tip
//! in radius coordinates. A step in the profile is a radial feed at fixed Z.
use super::{Builder, GenerationError as Error, GenerationInput, Toolpath, movement, validate};
use crate::{additive::support::Mesh, spun_profile::SpunProfile};
use std::collections::BTreeSet;

type Point = [f64; 2]; // Z, radius

#[derive(Clone, Copy, Debug)]
struct Span(Point, Point);

impl Span {
    fn at(self, z: f64) -> f64 {
        if z == self.0[0] {
            return self.0[1];
        }
        if z == self.1[0] {
            return self.1[1];
        }
        self.0[1] + (self.1[1] - self.0[1]) * ((z - self.0[0]) / (self.1[0] - self.0[0]))
    }
}

// Merge two axial envelopes in linear time. Over each common interval
// the two lines can exchange the outermost position at most once.
fn merge(a: &[Span], b: &[Span]) -> Vec<Span> {
    let mut out = Vec::new();
    let mut z = f64::NEG_INFINITY;
    let (mut left, mut right) = (a, b);
    while let (Some(&x), Some(&y)) = (left.first(), right.first()) {
        let lo = z.max(x.0[0].min(y.0[0]));
        let hi = x.1[0].min(y.1[0]);
        let start = x.0[0].max(y.0[0]);
        if lo < start {
            let line = if lo < x.0[0] { y } else { x };
            let end = hi.min(start);
            out.push(Span([lo, line.at(lo)], [end, line.at(end)]));
        }
        if start < hi {
            let (a0, b0) = (x.at(start), y.at(start));
            let (a1, b1) = (x.at(hi), y.at(hi));
            let low = [start, a0.max(b0)];
            let high = [hi, a1.max(b1)];
            let (d0, d1) = (a0 - b0, a1 - b1);
            if d0 * d1 < 0. {
                let cross = start + (hi - start) * d0 / (d0 - d1);
                if start < cross && cross < hi {
                    let mid = [cross, x.at(cross).max(y.at(cross))];
                    out.push(Span(low, mid));
                    out.push(Span(mid, high));
                } else {
                    out.push(Span(low, high));
                }
            } else {
                out.push(Span(low, high));
            }
        }
        z = hi;
        if x.1[0] == hi {
            left = &left[1..];
        }
        if y.1[0] == hi {
            right = &right[1..];
        }
    }
    for &s in left.iter().chain(right) {
        let lo = s.0[0].max(z);
        out.push(Span([lo, s.at(lo)], s.1));
    }
    out
}

fn envelope(edges: &[Span]) -> Vec<Span> {
    if edges.len() <= 1 {
        return edges.to_vec();
    }
    let (a, b) = edges.split_at(edges.len() / 2);
    merge(&envelope(a), &envelope(b))
}

// The distance to the spindle axis is convex on each triangle slice.
// Its maximum is attained on an edge, and each chord of the turned edge
// bounds its radius from above.
fn profile(meshes: &[Mesh], tolerance: f64, leave: f64) -> Result<Vec<Span>, Error> {
    let mut spun = SpunProfile::new([0.; 3], [0., 0., 1.], tolerance, false, false);
    for mesh in meshes {
        let mut seen = BTreeSet::new();
        for &[a, b, c] in &mesh.faces {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                if !seen.insert((u.min(v), u.max(v))) {
                    continue;
                }
                let point = |k: usize| {
                    let p = mesh.nodes.get(k).ok_or(Error::NoGeometry)?.as_array();
                    if p.iter().any(|v| !v.is_finite() || v.abs() > 1e8) {
                        return Err(Error::NoGeometry);
                    }
                    Ok(p)
                };
                let (p, q) = (point(u)?, point(v)?);
                if p[2] != q[2] {
                    spun.linearize_and_rotate_segment(p, q);
                }
            }
        }
    }
    let edges = spun
        .raw_segments()
        .iter()
        .filter(|e| e.a[0] < e.b[0])
        .map(|e| Span([e.a[0], e.a[1] + leave], [e.b[0], e.b[1] + leave]))
        .collect::<Vec<_>>();
    if edges.is_empty() {
        return Err(Error::NoGeometry);
    }
    Ok(envelope(&edges))
}

/// Face the front of the bar from the outside to the spindle axis.
/// Retract axially into the previous layer before crossing back over stock.
pub(super) fn face(i: &GenerationInput) -> Result<Toolpath, Error> {
    let model = i.model.ok_or(Error::NoGeometry)?;
    let size = i.stock.size();
    let radius = size.x.max(size.y) * 0.5;
    let top = i.top_height.min(i.stock.max.z);
    let bottom = model.max.z.max(i.bottom_height) + i.stock_to_leave;
    if !i.stock_to_leave.is_finite() || i.stock_to_leave < 0. {
        return Err(Error::InvalidParameter("stockToLeave"));
    }
    if !radius.is_finite() || radius <= 0. {
        return Err(Error::InvalidParameter("stock"));
    }
    if i.retract_height <= i.stock.max.z {
        return Err(Error::InvalidParameter("retractHeight"));
    }
    if bottom >= top {
        return Err(Error::EmptyToolpath);
    }
    if (top - bottom) / i.stepdown > 100_000. {
        return Err(Error::InvalidParameter("maximumStepdown"));
    }
    let clear = radius + (i.clearance_height - i.top_height).max(i.tool_diameter / 2.);
    let mut path = Builder::new([clear, 0., i.retract_height], i.tool_axis, i.spindle_speed);
    let mut prev = top;
    for z in super::levels(top, bottom, i.stepdown) {
        path.rapid([clear, 0., z]);
        path.feed([0., 0., z], i.cutting_feed, movement::CUTTING);
        path.feed([0., 0., prev], i.cutting_feed, movement::LEAD_OUT);
        path.rapid([0., 0., i.retract_height]);
        path.rapid([clear, 0., i.retract_height]);
        prev = z;
    }
    Ok(path.tp)
}

pub(crate) fn generate(
    i: &GenerationInput,
    meshes: &[Mesh],
    tolerance: f64,
) -> Result<Toolpath, Error> {
    validate(i)?;
    if !tolerance.is_finite() || tolerance < 1e-7 {
        return Err(Error::InvalidParameter("tolerance"));
    }
    if !i.stock_to_leave.is_finite() || i.stock_to_leave < 0. {
        return Err(Error::InvalidParameter("stockToLeave"));
    }
    let part = profile(meshes, tolerance, i.stock_to_leave)?;
    let (mut min_r, mut max_r) = (f64::INFINITY, 0_f64);
    for &Span(a, b) in &part {
        min_r = min_r.min(a[1]).min(b[1]);
        max_r = max_r.max(a[1]).max(b[1]);
    }
    let size = i.stock.size();
    let stock = (size.x.max(size.y) * 0.5).max(max_r - i.stock_to_leave);
    let front = i.retract_height;
    let back = i.bottom_height.max(part[0].0[0]);
    let end = part.last().unwrap().1[0];
    if end > i.top_height {
        return Err(Error::InvalidParameter("topHeight"));
    }
    if back >= end || front <= i.stock.max.z || front <= end {
        return Err(Error::InvalidParameter("retractHeight"));
    }
    let clear = stock.max(max_r) + (i.clearance_height - i.top_height).max(tolerance);
    let mut path = Builder::new([clear, 0., front], i.tool_axis, i.spindle_speed);
    let finish = i.strategy.name == "turning_profile_finishing";
    let depth = (stock - min_r).max(0.);
    let count = if finish {
        1.
    } else {
        (depth / i.stepdown).ceil()
    };
    if count > 100_000. {
        return Err(Error::InvalidParameter("maximumStepdown"));
    }
    for pass in 1..=count as usize {
        let r = stock - depth * (pass as f64 / count);
        let layer = merge(&part, &[Span([back, r], [end, r])]);
        let mut previous = None;
        for &span in layer.iter().rev() {
            let z0 = span.1[0].min(end);
            let z1 = span.0[0].max(back);
            if z0 <= z1 {
                continue;
            }
            let approach = [span.at(z0), 0., z0];
            if previous.is_none() {
                path.rapid([approach[0], 0., front]);
            }
            if previous != Some(approach) {
                path.feed(approach, i.cutting_feed, movement::CUTTING);
            }
            let target = [span.at(z1), 0., z1];
            path.feed(target, i.cutting_feed, movement::CUTTING);
            previous = Some(target);
            if path.tp.moves.len() > 2_000_000 {
                return Err(Error::InvalidParameter("maximumStepdown"));
            }
        }
        path.feed([clear, 0., back], i.cutting_feed, movement::LEAD_OUT);
        path.rapid([clear, 0., front]);
    }
    if path.tp.moves.is_empty() {
        return Err(Error::EmptyToolpath);
    }
    Ok(path.tp)
}

#[cfg(test)]
mod tests {
    use super::super::tests::input;
    use super::*;
    use cw_math::Point3;

    #[test]
    fn facing_steps_down_to_the_front_face_and_withdraws_before_each_return() {
        let mut i = input("turning_face");
        i.stepdown = 0.08;
        i.stock_to_leave = 0.02;
        let tp = super::super::generate(&i).unwrap();
        let mut prev = tp.start;
        let mut levels = vec![];
        for m in &tp.moves {
            let [x, y, z] = m.target;
            if m.movement == movement::CUTTING {
                assert_eq!([x, y], [0., 0.]);
                assert!(prev[0] > 5. && prev[2] == z);
                levels.push(z);
            } else if x > prev[0] {
                assert_eq!(z, i.retract_height);
            }
            prev = m.target;
        }
        assert_eq!(levels.len(), 3);
        assert!((levels[2] + 0.18).abs() < 1e-10);
        i.retract_height = 0.;
        assert_eq!(
            super::super::generate(&i),
            Err(Error::InvalidParameter("retractHeight"))
        );
    }

    #[test]
    fn intersecting_tapers_keep_the_outer_radius_and_discontinuous_shoulders() {
        let path = envelope(&[
            Span([0., 1.], [2., 3.]),
            Span([0., 3.], [2., 1.]),
            Span([2., 1.], [4., 1.]),
            Span([0.5, 1.], [1.5, 1.]),
        ]);
        let at = |z| {
            path.iter()
                .find(|s| s.0[0] <= z && z < s.1[0])
                .unwrap()
                .at(z)
        };
        assert_eq!([at(0.), at(1.), at(1.5), at(2.)], [3., 2., 2.5, 1.]);
    }

    #[test]
    fn oblique_edge_is_linearized_and_finishing_retains_the_allowance() {
        let mut i = input("turning_profile_finishing");
        i.stock_to_leave = 0.2;
        let mut mesh = Mesh {
            nodes: vec![
                Point3::new(1., -1., -1.),
                Point3::new(1., 1., 0.),
                Point3::new(0., 0., 0.),
            ],
            faces: vec![[0, 1, 2]],
        };
        let tp = generate(&i, std::slice::from_ref(&mesh), 0.001).unwrap();
        let mut middle = false;
        for m in tp.moves.iter().filter(|m| m.movement == movement::CUTTING) {
            let [x, _, z] = m.target;
            let radius = (2. * z + 1.).hypot(1.) + 0.2;
            assert!((x - radius).abs() < 0.001);
            middle |= (z + 0.5).abs() < 0.001;
        }
        assert!(middle);
        mesh.faces[0][2] = 4;
        assert_eq!(generate(&i, &[mesh], 0.001), Err(Error::NoGeometry));
    }
}

//! The revolved shape of a milling tool for stock removal: the cutting part, the shaft and the
//! holder as stacks of cone frusta along the tool axis, measured from the tool tip.

use crate::tool::{ToolGeometry, ToolType};

/// Which part of the tool a frustum belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ToolPart {
    /// The fluted, cutting part.
    Cutter,
    /// The non-cutting shank between the flutes and the holder.
    Shaft,
    /// The holder.
    Holder,
}

/// One cone frustum of the profile: heights above the tip and the radii there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frustum {
    /// The part.
    pub part: ToolPart,
    /// Lower height.
    pub h0: f64,
    /// Upper height (above `h0`).
    pub h1: f64,
    /// Radius at `h0`.
    pub r0: f64,
    /// Radius at `h1`.
    pub r1: f64,
}

/// The tool as frusta from the tip upwards.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ToolProfile {
    /// The frusta, in height order.
    pub frusta: Vec<Frustum>,
}

/// How finely round tool ends are split into frusta (segments per quarter circle).
const ARC_STEPS: usize = 32;

impl ToolProfile {
    /// The profile of a parametric tool. The cutting part ends at the flute length; above it
    /// the shaft runs to the body length (its own sections when given, else the shaft
    /// diameter), and the holder sections stack on top of the body.
    #[must_use]
    pub fn from_geometry(kind: ToolType, g: &ToolGeometry) -> Self {
        let mut p = ToolProfile::default();
        let radius = g.cutter_diameter / 2.0;
        let flute = g.flute_length.max(1e-9);
        let mut points: Vec<(f64, f64)> = Vec::new();
        match kind {
            ToolType::BallEndMill | ToolType::LollipopMill => {
                arc_points(&mut points, radius, radius, flute);
            }
            ToolType::BullNoseEndMill | ToolType::RadiusMill => {
                let rc = g.corner_radius.clamp(0.0, radius);
                points.push((0.0, radius - rc));
                arc_points(&mut points, rc, radius, flute);
            }
            ToolType::Drill
            | ToolType::SpotDrill
            | ToolType::CenterDrill
            | ToolType::CounterSink
            | ToolType::ChamferMill => {
                let half = if kind.angle_is_point_angle() {
                    g.taper_angle / 2.0
                } else {
                    90.0 - g.taper_angle
                };
                let tip = g.tip_diameter / 2.0;
                let t = half.to_radians().tan();
                let h = if t > 1e-12 { (radius - tip) / t } else { 0.0 };
                points.push((0.0, tip));
                points.push((
                    h.min(flute),
                    if h > flute { tip + flute * t } else { radius },
                ));
            }
            _ => {
                let rc = g.corner_radius.clamp(0.0, radius);
                if rc > 0.0 {
                    points.push((0.0, radius - rc));
                    arc_points(&mut points, rc, radius, flute);
                } else {
                    points.push((0.0, radius));
                }
            }
        }
        let top_r = points.last().map_or(radius, |&(_, r)| r);
        if points.last().is_some_and(|&(h, _)| h < flute) {
            let r = if kind == ToolType::TaperedMill {
                top_r
                    + (flute - points.last().map_or(0.0, |q| q.0))
                        * g.taper_angle.to_radians().tan()
            } else {
                top_r
            };
            points.push((flute, r));
        }
        // A flat bottom starts at the axis.
        if points.first().is_some_and(|&(h, r)| h == 0.0 && r > 0.0) {
            points.insert(0, (0.0, 0.0));
        }
        for w in points.windows(2) {
            p.push(ToolPart::Cutter, w[0], w[1]);
        }
        // Shaft.
        let mut h = flute;
        let body = g.body_length.max(flute);
        if g.shaft_sections.is_empty() {
            if body > h {
                let r = (g.shaft_diameter / 2.0).max(0.0);
                p.push(ToolPart::Shaft, (h, r), (body, r));
            }
        } else {
            for s in &g.shaft_sections {
                p.push(
                    ToolPart::Shaft,
                    (h, s.lower_diameter / 2.0),
                    (h + s.height, s.upper_diameter / 2.0),
                );
                h += s.height;
            }
        }
        // Holder.
        let mut h = body;
        for s in &g.holder_sections {
            p.push(
                ToolPart::Holder,
                (h, s.lower_diameter / 2.0),
                (h + s.height, s.upper_diameter / 2.0),
            );
            h += s.height;
        }
        p
    }

    fn push(&mut self, part: ToolPart, a: (f64, f64), b: (f64, f64)) {
        if b.0 - a.0 <= 1e-12 {
            return;
        }
        self.frusta.push(Frustum {
            part,
            h0: a.0,
            h1: b.0,
            r0: a.1.max(0.0),
            r1: b.1.max(0.0),
        });
    }

    /// The largest radius of the given parts.
    #[must_use]
    pub fn max_radius(&self, parts: &[ToolPart]) -> f64 {
        self.frusta
            .iter()
            .filter(|f| parts.contains(&f.part))
            .map(|f| f.r0.max(f.r1))
            .fold(0.0, f64::max)
    }

    /// The top height of the given parts.
    #[must_use]
    pub fn height(&self, parts: &[ToolPart]) -> f64 {
        self.frusta
            .iter()
            .filter(|f| parts.contains(&f.part))
            .map(|f| f.h1)
            .fold(0.0, f64::max)
    }

    /// The volume of the given parts.
    #[must_use]
    pub fn volume(&self, parts: &[ToolPart]) -> f64 {
        self.frusta
            .iter()
            .filter(|f| parts.contains(&f.part))
            .map(|f| {
                std::f64::consts::PI * (f.h1 - f.h0) * (f.r0 * f.r0 + f.r0 * f.r1 + f.r1 * f.r1)
                    / 3.0
            })
            .sum()
    }
}

/// Points of a quarter circle of radius `rc` whose lowest point is on the axis plane at
/// radius `radius - rc`, from the bottom to the side, stopping at height `limit`.
fn arc_points(points: &mut Vec<(f64, f64)>, rc: f64, radius: f64, limit: f64) {
    let cx = radius - rc;
    for i in 0..=ARC_STEPS {
        let a = std::f64::consts::FRAC_PI_2 * i as f64 / ARC_STEPS as f64;
        let h = rc - rc * a.cos();
        let r = cx + rc * a.sin();
        if h > limit {
            break;
        }
        if points.last() != Some(&(h, r)) {
            points.push((h, r));
        }
    }
}

/// The heights along a line `origin + s * dir` (|dir| = 1) inside a revolved frustum placed with
/// its tip at `tip` and its axis along `axis` (unit), as at most one interval of `s`.
#[must_use]
pub fn line_frustum(
    origin: [f64; 3],
    dir: [f64; 3],
    tip: [f64; 3],
    axis: [f64; 3],
    f: &Frustum,
) -> Option<(f64, f64)> {
    let w = [origin[0] - tip[0], origin[1] - tip[1], origin[2] - tip[2]];
    let wa = dot(w, axis);
    let da = dot(dir, axis);
    let k = (f.r1 - f.r0) / (f.h1 - f.h0);
    // Radius at s: rb + s * rk.
    let rb = f.r0 + (wa - f.h0) * k;
    let rk = da * k;
    let wd = dot(w, dir);
    let ww = dot(w, w);
    // |w + s d|^2 - (wa + s da)^2 - (rb + s rk)^2 <= 0
    let a = 1.0 - da * da - rk * rk;
    let b = 2.0 * (wd - wa * da - rb * rk);
    let c = ww - wa * wa - rb * rb;
    // Height range.
    let (mut lo, mut hi) = if da.abs() < 1e-15 {
        if wa < f.h0 || wa > f.h1 {
            return None;
        }
        (f64::NEG_INFINITY, f64::INFINITY)
    } else {
        let s0 = (f.h0 - wa) / da;
        let s1 = (f.h1 - wa) / da;
        (s0.min(s1), s0.max(s1))
    };
    // The radius must not be negative there (the cone's mirror image).
    if rk.abs() > 1e-15 {
        let s = -rb / rk;
        if rk > 0.0 {
            lo = lo.max(s);
        } else {
            hi = hi.min(s);
        }
    } else if rb < 0.0 {
        return None;
    }
    let mut best: Option<(f64, f64)> = None;
    for (q0, q1) in quadratic_nonpositive(a, b, c) {
        let l = lo.max(q0);
        let h = hi.min(q1);
        if l < h {
            best = Some(best.map_or((l, h), |(bl, bh)| (bl.min(l), bh.max(h))));
        }
    }
    best
}

/// The parts of the line where `a s^2 + b s + c <= 0` (one or two intervals, possibly
/// unbounded).
fn quadratic_nonpositive(a: f64, b: f64, c: f64) -> Vec<(f64, f64)> {
    const EPS: f64 = 1e-14;
    const INF: f64 = f64::INFINITY;
    if a.abs() < EPS {
        if b.abs() < EPS {
            return if c <= 0.0 {
                vec![(-INF, INF)]
            } else {
                Vec::new()
            };
        }
        let s = -c / b;
        return vec![if b > 0.0 { (-INF, s) } else { (s, INF) }];
    }
    let disc = b * b - 4.0 * a * c;
    if disc < 0.0 {
        return if a > 0.0 {
            Vec::new()
        } else {
            vec![(-INF, INF)]
        };
    }
    let r = disc.sqrt();
    let s0 = (-b - r) / (2.0 * a);
    let s1 = (-b + r) / (2.0 * a);
    let (lo, hi) = (s0.min(s1), s0.max(s1));
    if a > 0.0 {
        vec![(lo, hi)]
    } else {
        vec![(-INF, lo), (hi, INF)]
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(d: f64) -> ToolProfile {
        ToolProfile::from_geometry(
            ToolType::FlatEndMill,
            &ToolGeometry {
                cutter_diameter: d,
                flute_length: 2.0,
                body_length: 3.0,
                shaft_diameter: d,
                ..ToolGeometry::default()
            },
        )
    }

    #[test]
    fn flat_mill_volume_is_a_cylinder() {
        let p = flat(1.0);
        let v = p.volume(&[ToolPart::Cutter]);
        assert!((v - std::f64::consts::PI * 0.25 * 2.0).abs() < 1e-12);
        assert_eq!(p.height(&[ToolPart::Shaft]), 3.0);
    }

    #[test]
    fn ball_end_volume() {
        let p = ToolProfile::from_geometry(
            ToolType::BallEndMill,
            &ToolGeometry {
                cutter_diameter: 1.0,
                flute_length: 2.0,
                ..ToolGeometry::default()
            },
        );
        // Half sphere of radius 0.5 plus a cylinder of height 1.5.
        let exact = 2.0 / 3.0 * std::f64::consts::PI * 0.125 + std::f64::consts::PI * 0.25 * 1.5;
        let v = p.volume(&[ToolPart::Cutter]);
        assert!((v - exact).abs() / exact < 2e-3, "{v} {exact}");
    }

    #[test]
    fn vertical_line_through_vertical_and_tilted_tools() {
        let p = flat(1.0);
        let f = p
            .frusta
            .iter()
            .find(|f| f.part == ToolPart::Cutter && f.r0 > 0.0)
            .unwrap();
        let s = line_frustum(
            [0.2, 0.0, -10.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 1.0],
            f,
        )
        .unwrap();
        assert!((s.0 - 11.0).abs() < 1e-12 && (s.1 - 13.0).abs() < 1e-12);
        assert!(
            line_frustum(
                [0.6, 0.0, -10.0],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                f
            )
            .is_none()
        );
        // Horizontal tool along X: a vertical line at x = 1 crosses the cylinder of radius 0.5.
        let s = line_frustum(
            [1.0, 0.0, -10.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            f,
        )
        .unwrap();
        assert!((s.0 - 9.5).abs() < 1e-12 && (s.1 - 10.5).abs() < 1e-12);
        // A cone (drill point) along Z.
        let d = ToolProfile::from_geometry(
            ToolType::Drill,
            &ToolGeometry {
                cutter_diameter: 1.0,
                taper_angle: 90.0,
                flute_length: 2.0,
                ..ToolGeometry::default()
            },
        );
        let cone = d.frusta[0];
        assert!((cone.h1 - 0.5).abs() < 1e-12);
        let s = line_frustum(
            [0.25, 0.0, -10.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            &cone,
        )
        .unwrap();
        assert!(
            (s.0 - 10.25).abs() < 1e-12 && (s.1 - 10.5).abs() < 1e-12,
            "{s:?}"
        );
    }
}

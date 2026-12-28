//! Hole milling in the XY plane. Resolve each wall separately: a selection
//! can contain several diameters, and cutter compensation depends on each one.
use super::{Contour, GenerationError as Error, GenerationInput, Toolpath, expand_cycle};
use crate::toolpath::cycle::{Cycle, CycleParameters, CyclePoint, kind};

/// Fit a circle through three well-separated samples in a local frame. A
/// vertex average would bias the centre toward more finely tessellated arcs.
pub(super) fn circle(c: &Contour) -> Option<([f64; 2], f64)> {
    if !c.closed || c.points.len() < 6 {
        return None;
    }
    let a = c.points[0];
    let relative = |p: &cw_math::Point3| [p.x - a.x, p.y - a.y];
    let norm2 = |[x, y]: [f64; 2]| x * x + y * y;
    let b = c
        .points
        .iter()
        .map(relative)
        .max_by(|&x, &y| norm2(x).total_cmp(&norm2(y)))?;
    let cross = |[x, y]: [f64; 2]| b[0] * y - b[1] * x;
    let d = c
        .points
        .iter()
        .map(relative)
        .max_by(|&x, &y| cross(x).abs().total_cmp(&cross(y).abs()))?;
    let det = 2. * cross(d);
    if det.abs() <= 1e-9 * norm2(b) {
        return None;
    }
    let x = (norm2(b) * d[1] - norm2(d) * b[1]) / det;
    let y = (norm2(d) * b[0] - norm2(b) * d[0]) / det;
    let radius = x.hypot(y);
    let center = [a.x + x, a.y + y];
    if !radius.is_finite() || radius <= 1e-7 {
        return None;
    }
    let mut sweep = 0.;
    let mut previous = [-x, -y];
    for p in c.points.iter().skip(1).chain(std::iter::once(&a)) {
        let (u, v) = (p.x - center[0], p.y - center[1]);
        if !((u.hypot(v) - radius).abs() <= 1e-7 + radius * 1e-6 && (p.z - a.z).abs() <= 1e-7) {
            return None;
        }
        let angle = (previous[0] * v - previous[1] * u).atan2(previous[0] * u + previous[1] * v);
        if angle.abs() > std::f64::consts::FRAC_PI_2 + 1e-8 || angle * sweep < -1e-10 {
            return None;
        }
        sweep += angle;
        previous = [u, v];
    }
    ((sweep.abs() - std::f64::consts::TAU).abs() < 1e-6).then_some((center, radius))
}

pub(super) fn mill(i: &GenerationInput) -> Result<Toolpath, Error> {
    if i.contours.is_empty() {
        return Err(Error::NoGeometry);
    }
    let kind = match i.strategy.name {
        "bore" => kind::BORE_MILLING,
        "circular" => kind::CIRCULAR_POCKET_MILLING,
        "thread" => kind::THREAD_MILLING,
        _ => return Err(Error::InvalidParameter("strategy")),
    };
    if !i.plunge_feed.is_finite() || i.plunge_feed <= 0. {
        return Err(Error::InvalidParameter("tool_feedPlunge"));
    }
    if !i.stock_to_leave.is_finite() {
        return Err(Error::InvalidParameter("stockToLeave"));
    }
    if i.top_height <= i.bottom_height {
        return Err(Error::InvalidParameter("bottomHeight"));
    }
    let mut tp = Toolpath {
        start: [0., 0., i.clearance_height],
        spindle_speed: i.spindle_speed,
        ..Toolpath::default()
    };
    for c in &i.contours {
        let ([x, y], radius) = circle(c).ok_or(Error::NoGeometry)?;
        let diameter = 2. * (radius - i.stock_to_leave);
        if !diameter.is_finite() || diameter - i.tool_diameter <= 1e-7 {
            return Err(Error::EmptyToolpath);
        }
        if kind == kind::CIRCULAR_POCKET_MILLING
            && (2. + (diameter - i.tool_diameter) / i.stepover)
                * ((i.top_height - i.bottom_height) / i.stepdown).ceil()
                > 1_000_000.
        {
            return Err(Error::InvalidParameter("stepover"));
        }
        // The expander works in millimetres, with feed already in mm/min.
        let record = Cycle::new(
            CycleParameters {
                kind,
                clearance: Some(i.clearance_height * 10.),
                retract: Some(i.retract_height * 10.),
                stock: Some(i.top_height * 10.),
                depth: (i.top_height - i.bottom_height) * 10.,
                diameter: diameter * 10.,
                tool_diameter: i.tool_diameter * 10.,
                pitch: i.stepdown * 10.,
                incremental_depth: i.stepdown * 10.,
                stepover: i.stepover * 10.,
                steps: 1,
                feed: i.cutting_feed,
                plunge_feed: i.plunge_feed,
                right_hand: true,
                ..CycleParameters::default()
            },
            vec![CyclePoint {
                position: [x * 10., y * 10., i.top_height * 10.],
                axis: None,
                flags: 0,
            }],
        );
        expand_cycle(i, &mut tp, &record, i.strategy.name)?;
    }
    Ok(tp)
}

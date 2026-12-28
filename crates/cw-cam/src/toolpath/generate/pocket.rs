//! Pocket offsets of the complete selected planar region. Nesting controls
//! which loops protect stock, independently of selection order or winding.
use super::{Builder, GenerationError as Error, GenerationInput, Toolpath, closed_ring, levels};
use cw_clipper::clipper::{
    ClipperOffset, EndType, IntPoint, JoinType, Path, Paths, PolyFillType, simplify_polygons,
};

const SCALE: f64 = 1_000_000.;
const ARC_ERROR: f64 = 25.;

fn region(i: &GenerationInput) -> Result<Paths, Error> {
    let mut loops = Vec::new();
    for c in i.contours.iter().filter(|c| c.closed) {
        let mut ring = Path::with_capacity(c.points.len());
        for p in &c.points {
            if ![p.x, p.y].iter().all(|v| v.is_finite() && v.abs() < 1e8) {
                return Err(Error::InvalidParameter("contours"));
            }
            let q = IntPoint::new((p.x * SCALE).round() as i64, (p.y * SCALE).round() as i64);
            if ring.last() != Some(&q) {
                ring.push(q);
            }
        }
        if ring.first() == ring.last() {
            ring.pop();
        }
        if ring.len() < 3 {
            return Err(Error::NoGeometry);
        }
        loops.push(ring);
    }
    if loops.is_empty() {
        return Err(Error::NoGeometry);
    }
    simplify_polygons(&loops, PolyFillType::EvenOdd)
        .map_err(|_| Error::InvalidParameter("contours"))
}

pub(super) fn generate(i: &GenerationInput) -> Result<Toolpath, Error> {
    let radius = i.tool_diameter / 2. + i.stock_to_leave;
    if !radius.is_finite() || radius < 0. || radius >= 1e8 {
        return Err(Error::InvalidParameter("stockToLeave"));
    }
    if !i.stepover.is_finite() || i.stepover * SCALE < 1. {
        return Err(Error::InvalidParameter("stepover"));
    }
    let shape = region(i)?;
    let mut offset = ClipperOffset::new(2., ARC_ERROR);
    offset.add_paths(&shape, JoinType::Round, EndType::ClosedPolygon);
    let mut rings = Vec::new();
    let mut distance = radius;
    loop {
        // Recompute from the original region: short offset edges can disappear,
        // islands can merge with a wall, and narrow necks can disconnect.
        // Leave the chord error on the stock side of a round join.
        let paths = offset
            .execute(-distance * SCALE - ARC_ERROR - 2.)
            .map_err(|_| Error::InvalidParameter("contours"))?;
        if paths.is_empty() {
            break;
        }
        for path in paths {
            if path.len() >= 3 {
                rings.push(
                    path.into_iter()
                        .map(|p| [p.x as f64 / SCALE, p.y as f64 / SCALE])
                        .collect::<Vec<_>>(),
                );
            }
        }
        distance += i.stepover;
        if rings.len() > 100_000 {
            return Err(Error::InvalidParameter("stepover"));
        }
    }
    if rings.is_empty() {
        return Err(Error::EmptyToolpath);
    }
    let mut b = Builder::new([0., 0., i.clearance_height], i.tool_axis, i.spindle_speed);
    for z in levels(i.top_height, i.bottom_height, i.stepdown) {
        for ring in rings.iter().rev() {
            // A straight link across a different offset can cross an island
            // even when both ends are within the centre region.
            closed_ring(&mut b, ring, z, i, true);
        }
        b.rapid([b.pos[0], b.pos[1], i.clearance_height]);
    }
    Ok(b.tp)
}

//! Z-level milling of placed solids. At each depth the protected region
//! is the projection of all material above that plane. A narrow stem under
//! an overhang stays shadowed. A blind pocket stops at its floor.
use super::{
    Builder, GenerationError as Error, GenerationInput, Toolpath, closed_ring, levels, validate,
};
use crate::{additive::support::Mesh, strategy::Family};
use cw_clipper::clipper::{
    ClipType, Clipper, ClipperOffset, EndType, IntPoint, JoinType, Path, Paths, PolyFillType,
    PolyType, area, simplify_polygons,
};
use cw_math::Point3;
const SCALE: f64 = 1_000_000.;
const LIMIT: usize = 2_000_000;
type Triangle = [Point3; 3];

fn grid(v: f64) -> Result<i64, Error> {
    if !v.is_finite() || v.abs() > 1e8 {
        return Err(Error::NoGeometry);
    }
    Ok((SCALE * v).round() as i64)
}

fn projection(triangles: &[Triangle], z: f64) -> Result<Paths, Error> {
    let mut polys = vec![];
    for face in triangles {
        let mut previous = face[2];
        let mut ring = Path::with_capacity(4);
        let mut add = |p: Point3| -> Result<(), Error> {
            ring.push(IntPoint::new(grid(p.x)?, grid(p.y)?));
            Ok(())
        };
        for &p in face {
            if (previous.z > z) != (p.z > z) {
                let t = (z - previous.z) / (p.z - previous.z);
                add(previous + (p - previous) * t)?;
            }
            if p.z > z {
                add(p)?;
            }
            previous = p;
        }
        let a = area(&ring);
        if a != 0. {
            if a < 0. {
                ring.reverse();
            }
            polys.push(ring);
        }
    }
    if polys.is_empty() {
        return Ok(vec![]);
    }
    simplify_polygons(&polys, PolyFillType::NonZero).map_err(|_| Error::InvalidParameter("model"))
}

fn stock_minus(stock: &Paths, shadow: &Paths) -> Result<Paths, Error> {
    let mut c = Clipper::new(0);
    let invalid = |_| Error::InvalidParameter("stock");
    c.add_paths(stock, PolyType::Subject, true)
        .map_err(invalid)?;
    if !shadow.is_empty() {
        c.add_paths(shadow, PolyType::Clip, true).map_err(invalid)?;
    }
    c.execute(
        ClipType::Difference,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    )
    .map_err(invalid)?
    .ok_or(Error::EmptyToolpath)
}

fn offset(paths: &Paths, distance: f64, accuracy: f64) -> Result<Paths, Error> {
    if paths.is_empty() {
        return Ok(Vec::new());
    }
    let mut off = ClipperOffset::new(2., accuracy);
    off.add_paths(paths, JoinType::Round, EndType::ClosedPolygon);
    off.execute(distance * SCALE)
        .map_err(|_| Error::InvalidParameter("tool_diameter"))
}

fn stock_bounds(i: &GenerationInput, r: f64) -> Result<Paths, Error> {
    let (min, max) = (i.stock.min, i.stock.max);
    if min.x >= max.x || min.y >= max.y {
        return Err(Error::InvalidParameter("stock"));
    }
    let (x0, y0, x1, y1) = (
        grid(min.x - r)?,
        grid(min.y - r)?,
        grid(max.x + r)?,
        grid(max.y + r)?,
    );
    Ok(vec![vec![
        IntPoint::new(x0, y0),
        IntPoint::new(x1, y0),
        IntPoint::new(x1, y1),
        IntPoint::new(x0, y1),
    ]])
}

fn mill_rings(
    builder: &mut Builder,
    rings: Paths,
    z: f64,
    i: &GenerationInput,
) -> Result<(), Error> {
    for ring in rings {
        if ring.len() < 3 {
            continue;
        }
        if builder.tp.moves.len().saturating_add(ring.len() + 7) > LIMIT {
            return Err(Error::InvalidParameter("stepover"));
        }
        let path: Vec<_> = ring
            .into_iter()
            .map(|v| [v.x as f64 / SCALE, v.y as f64 / SCALE])
            .collect();
        closed_ring(builder, &path, z, i, true);
        builder.rapid([builder.pos[0], builder.pos[1], i.clearance_height]);
    }
    Ok(())
}

pub(crate) fn generate(
    i: &GenerationInput,
    meshes: &[Mesh],
    tolerance: f64,
) -> Result<Toolpath, Error> {
    validate(i)?;
    if !i.plunge_feed.is_finite() || i.plunge_feed <= 0. {
        return Err(Error::InvalidParameter("tool_feedPlunge"));
    }
    if !tolerance.is_finite() || tolerance <= 0. {
        return Err(Error::InvalidParameter("tolerance"));
    }
    let allowance = i.stock_to_leave;
    let radius = i.tool_diameter / 2.;
    if !allowance.is_finite() || allowance < 0. || allowance + radius >= 1e8 {
        return Err(Error::InvalidParameter("stockToLeave"));
    }
    if (i.top_height - i.bottom_height) / i.stepdown > 100_000. {
        return Err(Error::InvalidParameter("maximumStepdown"));
    }
    let rough = i.strategy.family == Family::Roughing3D;
    if rough && (i.stepover * SCALE < 1. || i.stock.size().length() / i.stepover > 100_000.) {
        return Err(Error::InvalidParameter("stepover"));
    }
    let mut triangles = vec![];
    for mesh in meshes {
        for &[a, b, c] in &mesh.faces {
            let point = |k| mesh.nodes.get(k).copied().ok_or(Error::NoGeometry);
            let tri = [point(a)?, point(b)?, point(c)?];
            for v in tri {
                if v.as_array()
                    .iter()
                    .any(|x| !x.is_finite() || x.abs() >= 1e8)
                {
                    return Err(Error::NoGeometry);
                }
                if v.z + allowance > i.retract_height {
                    return Err(Error::InvalidParameter("retractHeight"));
                }
            }
            triangles.push(tri);
        }
    }
    if triangles.is_empty() {
        return Err(Error::NoGeometry);
    }
    // Round joins inscribe the outside of the tool sweep. Leave enough
    // for tessellation, the chord error of the join and grid rounding.
    let arc_error = (0.25 * tolerance * SCALE).clamp(1., 0.05 * radius * SCALE + 1.);
    let guard = (arc_error + 3.) / SCALE;
    let stock = stock_bounds(i, radius + i.stepover)?;
    let mut b = Builder::new([0., 0., i.clearance_height], i.tool_axis, i.spindle_speed);
    for z in levels(i.top_height, i.bottom_height, i.stepdown) {
        let blocked = projection(&triangles, z - allowance)?;
        if rough {
            // Keep stock boundaries separate from the part. Eroding the
            // entire free region handles through slots, tunnels and islands.
            let open = stock_minus(&stock, &blocked)?;
            let mut rings = vec![];
            let mut distance = radius + allowance + guard;
            loop {
                let paths = offset(&open, -distance, arc_error)?;
                if paths.is_empty() {
                    break;
                }
                rings.extend(paths);
                if rings.len() > 100_000 {
                    return Err(Error::InvalidParameter("stepover"));
                }
                distance += i.stepover;
            }
            rings.reverse();
            mill_rings(&mut b, rings, z, i)?;
        } else {
            let boundary = offset(&blocked, radius + allowance + guard, arc_error)?;
            mill_rings(&mut b, boundary, z, i)?;
        }
    }
    if b.tp.moves.is_empty() {
        return Err(Error::EmptyToolpath);
    }
    Ok(b.tp)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::toolpath::MoveKind;
    fn roof(width: f64, peak: f64, x: f64) -> Mesh {
        let nodes = vec![
            Point3::new(x - width, 0., 0.),
            Point3::new(x + width, 0., 0.),
            Point3::new(x, width, 0.),
            Point3::new(x, 0.5 * width, peak),
        ];
        Mesh {
            nodes,
            faces: vec![[0, 1, 3], [1, 2, 3], [0, 2, 3], [0, 1, 2]],
        }
    }
    #[test]
    fn sloping_faces_grow_with_depth_and_preserve_separate_placements() {
        let mut i = super::super::tests::input("contour3d");
        i.tool_diameter = 0.4;
        i.top_height = 2.;
        i.bottom_height = 0.;
        i.retract_height = 3.;
        i.stepdown = 1.;
        let tp = generate(&i, &[roof(2., 2., 2.), roof(2., 2., 8.)], 0.001).unwrap();
        for z in [1., 0.] {
            let points: Vec<_> = tp
                .moves
                .iter()
                .filter(|m| m.kind == MoveKind::Linear && (m.target[2] - z).abs() < 1e-8)
                .collect();
            let min = points
                .iter()
                .map(|m| m.target[0])
                .fold(f64::INFINITY, f64::min);
            assert!((min - (z - 0.2)).abs() < 0.002, "{min}");
            assert!(
                points
                    .iter()
                    .all(|m| m.target[0] < 4.21 || m.target[0] > 5.79)
            );
            assert!(points.iter().any(|m| m.target[0] > 8.));
        }
        for pair in tp.moves.windows(2) {
            if pair[1].kind == MoveKind::Rapid && pair[0].target[0] != pair[1].target[0] {
                assert_eq!(pair[1].target[2], i.clearance_height);
            }
        }
    }
    #[test]
    fn roughing_tracks_the_stock_and_leaves_a_shoulder_under_an_overhang() {
        let mut i = super::super::tests::input("pocket_clearing");
        i.top_height = 2.;
        i.bottom_height = 0.;
        i.retract_height = 3.;
        i.stepdown = 1.;
        i.stepover = 0.4;
        i.tool_diameter = 0.6;
        let mut mesh = roof(1., 1., 5.);
        mesh.nodes.extend([
            Point3::new(3., 0., 2.),
            Point3::new(7., 0., 2.),
            Point3::new(5., 3., 2.),
        ]);
        mesh.faces.push([4, 5, 6]);
        let tp = generate(&i, &[mesh], 0.001).unwrap();
        let mut far = false;
        for m in &tp.moves {
            if m.kind != MoveKind::Linear {
                continue;
            }
            let [x, y, _] = m.target;
            if x < 1. {
                far = true;
            }
            assert!(!(x > 3. && x < 7. && y > 0. && y < 3. - 1.5 * (x - 5.).abs()));
        }
        assert!(far);
    }
}

//! Solid pours with direct connections. Resolve copper before plotting traces.
use super::*;
use crate::clipper::{
    ClipType, Clipper, ClipperOffset, EndType, IntPoint, JoinType, Paths, PolyFillType, PolyType,
    orientation,
};
use crate::eagle::{plot::excluding, xml::Node};
const SCALE: f64 = 320000.;
fn contour(v: &[Point]) -> Vec<IntPoint> {
    let mut points: Vec<_> = v
        .iter()
        .map(|&(x, y)| IntPoint::new((x * SCALE).round() as i64, (y * SCALE).round() as i64))
        .collect();
    if !orientation(&points) {
        points.reverse()
    }
    points
}
fn offset(v: &[Point], r: f64, closed: bool) -> Result<Paths> {
    let mut offset = ClipperOffset::new(2., 0.002 * SCALE);
    offset.add_path(
        &contour(v),
        JoinType::Round,
        if closed {
            EndType::ClosedPolygon
        } else {
            EndType::OpenRound
        },
    );
    offset.execute(r * SCALE).map_err(err)
}
fn expand(s: &Shape, gap: f64) -> Result<Paths> {
    match s {
        Shape::Path(v, w, fill) => offset(v, gap + w / 2., *fill),
        Shape::Disk(p, r, w) => offset(&[*p], gap + r + w / 2., false),
        Shape::Drill(p, d, _) => offset(&[*p], gap + d / 2., false),
        Shape::Text(p, h, a, t) => {
            let w = h * t.chars().count() as f64;
            let rect = [(0., 0.), (w, 0.), (w, *h), (0., *h)]
                .map(|q| crate::eagle::plot::transform(q, *p, *a, false));
            offset(&rect, gap + h * 0.1, true)
        }
    }
}
fn polygon(e: &E) -> bool {
    matches!(e.name.as_str(), "polygon" | "polygonshape")
}
pub(super) fn resolve(board: &mut E, layer: usize) -> Result<Paths> {
    let mut pours = Vec::new();
    if let Some(signals) = board.child_mut("signals") {
        for signal in signals.elements_mut() {
            let mut owner =
                E::new("signal").with_attr("name", signal.attr("name").unwrap_or_default());
            for c in signal.children_named("contactref") {
                owner.children.push(Node::Element(c.clone()))
            }
            signal.children.retain(|v| {
                if let Node::Element(p) = v
                    && polygon(p)
                    && n(p, "layer") as usize == layer
                {
                    pours.push((owner.clone(), p.clone()));
                    false
                } else {
                    true
                }
            })
        }
    }
    pours.sort_by_key(|(_, p)| n(p, "rank").max(1.) as u32);
    let mut resolved = Paths::new();
    let mut earlier = Vec::new();
    let mut cutouts = Paths::new();
    for (_, p) in &pours {
        if p.attr("pour") == Some("cutout") {
            for (_, s) in flatten(p, p, &E::new("plain").with_child(p.clone())) {
                cutouts.extend(expand(&s, 0.)?)
            }
        }
    }
    for (owner, p) in pours {
        if p.attr("pour") == Some("cutout") {
            continue;
        }
        if p.attr("pour") == Some("hatch") {
            return Err(err("unsupported hatched pour"));
        }
        let mut c = Clipper::new(0);
        let gap = n(&p, "isolate").max(length(board, "mdWireWire", 0.1524));
        let border = length(board, "mdCopperDimension", 0.254);
        let raw = flatten(&p, &p, &E::new("plain").with_child(p.clone()));
        let Some((_, shape)) = raw.first() else {
            return Err(err("empty pour"));
        };
        c.add_paths(&expand(shape, 0.)?, PolyType::Subject, true)
            .map_err(err)?;
        c.add_paths(&cutouts, PolyType::Clip, true).map_err(err)?;
        for (l, s) in excluding(board, board, board, Some(&owner)) {
            let clearance = if l == 20 || l == 46 {
                border
            } else if l == layer || matches!(l, 17 | 18 | 44 | 45) {
                gap
            } else if l == if layer == 1 { 41 } else { 42 } {
                0.
            } else {
                continue;
            };
            c.add_paths(&expand(&s, clearance)?, PolyType::Clip, true)
                .map_err(err)?;
        }
        for prev in &earlier {
            c.add_paths(&expand(prev, gap)?, PolyType::Clip, true)
                .map_err(err)?;
        }
        earlier.push(raw.into_iter().next().unwrap().1);
        let areas = c
            .execute(
                ClipType::Difference,
                PolyFillType::NonZero,
                PolyFillType::NonZero,
            )
            .map_err(err)?
            .ok_or_else(|| err("failed copper isolation"))?;
        resolved.extend(areas)
    }
    Ok(resolved)
}
pub(super) fn draw(writer: &mut Writer<'_>, mut paths: Paths) {
    // Outer rings precede their holes, then any nested islands.
    paths.sort_by(|a, b| {
        crate::clipper::area(b)
            .abs()
            .total_cmp(&crate::clipper::area(a).abs())
    });
    for ring in paths {
        let clear = !orientation(&ring);
        if clear {
            writer.body.push_str("%LPC*%\n")
        }
        let points: Vec<_> = ring
            .iter()
            .map(|p| (p.x as f64 / SCALE, p.y as f64 / SCALE))
            .collect();
        writer.path(&points, 0., true);
        if clear {
            writer.body.push_str("%LPD*%\n")
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn clear_foreign_via_but_join_own() {
        let mut f=EagleFile::parse(r#"<eagle><drawing><board><signals>
 <signal name="A"><polygon layer="1" width="0.1" isolate="0.4"><vertex x="0" y="0"/><vertex x="10" y="0"/><vertex x="10" y="10"/><vertex x="0" y="10"/></polygon><via x="2" y="5" diameter="1" drill="0.4"/></signal>
 <signal name="B"><via x="7" y="5" diameter="1" drill="0.4"/></signal></signals></board></drawing></eagle>"#).unwrap();
        let paths = resolve(f.drawing_mut().unwrap().child_mut("board").unwrap(), 1).unwrap();
        let copper = |x: f64| {
            paths
                .iter()
                .filter(|p| {
                    crate::clipper::point_in_polygon(
                        IntPoint::new((x * SCALE) as i64, (5. * SCALE) as i64),
                        p,
                    ) != 0
                })
                .count()
                == 1
        };
        assert!(copper(2.));
        assert!(!copper(7.8));
        assert!(copper(8.1));
    }
}

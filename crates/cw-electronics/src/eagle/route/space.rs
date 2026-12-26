//! Spatial index of foreign copper, keepouts, holes and the board edge.
//! Every search edge is checked along its full length, including diagonal steps.
use super::*;
use crate::clipper::{IntPoint, point_in_polygon};
use crate::eagle::dotnet::parse_length_mm;
use crate::eagle::plot::{Shape, excluding};
use crate::rtree::RTree;

pub(super) fn rule(board: &E, name: &str) -> f64 {
    board
        .child("designrules")
        .and_then(|r| {
            r.children_named("param")
                .find(|p| p.attr("name") == Some(name))
        })
        .and_then(|p| p.attr("value"))
        .and_then(parse_length_mm)
        .unwrap_or_default()
}

fn bounds(a: Point, b: Point, gap: f64) -> [i32; 4] {
    [
        (a.0.min(b.0) - gap).floor() as i32,
        (a.1.min(b.1) - gap).floor() as i32,
        (a.0.max(b.0) + gap).ceil() as i32,
        (a.1.max(b.1) + gap).ceil() as i32,
    ]
}
fn distance(p: Point, a: Point, b: Point) -> f64 {
    let (x, y) = (b.0 - a.0, b.1 - a.1);
    let t = if a == b {
        0.
    } else {
        (((p.0 - a.0) * x + (p.1 - a.1) * y) / (x * x + y * y)).clamp(0., 1.)
    };
    (p.0 - a.0 - x * t).hypot(p.1 - a.1 - y * t)
}
fn cross(a: Point, b: Point, c: Point) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (c.0 - a.0) * (b.1 - a.1)
}
pub(super) fn separation(a: Point, b: Point, c: Point, d: Point) -> f64 {
    if cross(a, b, c) * cross(a, b, d) < 0. && cross(c, d, a) * cross(c, d, b) < 0. {
        return 0.;
    }
    distance(a, c, d)
        .min(distance(b, c, d))
        .min(distance(c, a, b))
        .min(distance(d, a, b))
}

struct Obstacle {
    mask: u32,
    gap: f64,
    edges: Vec<Point>,
    inside: Vec<IntPoint>,
}
pub(super) struct Space {
    index: RTree<usize>,
    shapes: Vec<Obstacle>,
    holes: Vec<(Point, f64)>,
    outline: Vec<(Point, Point)>,
    hole_gap: f64,
}
const VIA: u32 = 1 << 17;
const BOTH: u32 = (1 << 1) | (1 << 16) | VIA;
fn ip(p: Point) -> IntPoint {
    IntPoint::new((p.0 * SCALE).round() as i64, (p.1 * SCALE).round() as i64)
}
impl Space {
    fn add(&mut self, mask: u32, gap: f64, mut edges: Vec<Point>, filled: bool) {
        if edges.is_empty() {
            return;
        }
        let inside = if filled && edges.len() > 2 {
            if edges.last() != edges.first() {
                edges.push(edges[0])
            }
            edges.iter().copied().map(ip).collect()
        } else {
            vec![]
        };
        let mut lo = edges[0];
        let mut hi = edges[0];
        for &(x, y) in &edges {
            lo = (lo.0.min(x), lo.1.min(y));
            hi = (hi.0.max(x), hi.1.max(y))
        }
        self.index.insert(bounds(lo, hi, gap), self.shapes.len());
        self.shapes.push(Obstacle {
            mask,
            gap,
            edges,
            inside,
        });
    }
    pub fn new(board: &E, signal: &E, clearance: f64) -> Self {
        let mut s = Self {
            index: RTree::new(),
            shapes: vec![],
            holes: vec![],
            outline: vec![],
            hole_gap: rule(board, "mdDrill"),
        };
        let gap = [
            "mdWireWire",
            "mdWirePad",
            "mdWireVia",
            "mdWireSmd",
            "mdSmdVia",
            "mdViaVia",
            "mdPadVia",
        ]
        .into_iter()
        .map(|k| rule(board, k))
        .fold(clearance, f64::max);
        let edge = rule(board, "mdCopperDimension").max(clearance);
        for (layer, shape) in excluding(board, board, board, Some(signal)) {
            let (mask, g) = match layer {
                1 | 16 => ((1 << layer) | VIA, gap),
                2..=15 => (VIA, gap),
                17 | 18 | 44 | 45 => (BOTH, gap),
                20 | 46 => (BOTH, edge),
                41 => ((1 << 1) | VIA, 0.),
                42 => ((1 << 16) | VIA, 0.),
                43 => (VIA, 0.),
                _ => continue,
            };
            match shape {
                Shape::Disk(p, r, w) if layer == 20 || layer == 46 => {
                    let mut v: Vec<_> = (0..128)
                        .map(|i| {
                            let (sn, cs) = (std::f64::consts::TAU * i as f64 / 128.).sin_cos();
                            (p.0 + cs * r, p.1 + sn * r)
                        })
                        .collect();
                    v.push(v[0]);
                    s.outline
                        .extend(v.windows(2).filter(|_| layer == 20).map(|p| (p[0], p[1])));
                    s.add(mask, g + w / 2. + 0.00031 * r, v, false)
                }
                Shape::Disk(p, r, w) => s.add(mask, g + r + w / 2., vec![p], false),
                Shape::Drill(p, d, _) => s.add(mask, g + d / 2., vec![p], false),
                Shape::Path(v, w, fill) => {
                    if layer == 20 {
                        s.outline.extend(v.windows(2).map(|p| (p[0], p[1])))
                    }
                    s.add(mask, g + w / 2., v, fill && layer != 20)
                }
                Shape::Text(p, h, a, t) => {
                    let w = h * t.len() as f64;
                    let rect =
                        [(0., 0.), (w, 0.), (w, h), (0., h)].map(|q| transform(q, p, a, false));
                    s.add(mask, g + h * 0.1, rect.to_vec(), true)
                }
            }
        }
        // A same-net SMD may accept a trace but must not be drilled.
        for contact in signal.children_named("contactref") {
            let Some(item) = named(board, "elements", contact.attr("element")) else {
                continue;
            };
            let Some(land) = named(board, "libraries", item.attr("library"))
                .and_then(|lib| named(lib, "packages", item.attr("package")))
                .and_then(|p| {
                    p.children_named("smd")
                        .find(|l| l.attr("name") == contact.attr("pad"))
                })
            else {
                continue;
            };
            let w = n(land, "dx") / 2.;
            let h = n(land, "dy") / 2.;
            let points = [(-w, -h), (w, -h), (w, h), (-w, h)].map(|q| {
                let local = transform(q, xy(land), rot(land), false);
                transform(local, xy(item), rot(item), mirror(item))
            });
            s.add(VIA, 0., points.to_vec(), true);
        }
        for (_, shape) in crate::eagle::plot::flatten(board, board, board) {
            if let Shape::Drill(p, d, _) = shape {
                s.holes.push((p, d / 2.))
            }
        }
        s
    }
    pub fn inside(&self, p: Point) -> bool {
        self.outline.is_empty()
            || self
                .outline
                .iter()
                .filter(|&&(a, b)| {
                    (a.1 > p.1) != (b.1 > p.1)
                        && p.0 < a.0 + (p.1 - a.1) * (b.0 - a.0) / (b.1 - a.1)
                })
                .count()
                % 2
                == 1
    }
    fn clear(&self, mask: u32, a: Point, b: Point, radius: f64) -> bool {
        for id in self.index.query(&bounds(a, b, radius)) {
            let obs = &self.shapes[id];
            if obs.mask & mask == 0 {
                continue;
            }
            let gap = radius + obs.gap;
            if obs.edges.len() == 1 {
                if distance(obs.edges[0], a, b) < gap - 1e-8 {
                    return false;
                }
            } else if (!obs.inside.is_empty() && point_in_polygon(ip(a), &obs.inside) != 0)
                || obs
                    .edges
                    .windows(2)
                    .any(|q| separation(a, b, q[0], q[1]) < gap - 1e-8)
            {
                return false;
            }
        }
        true
    }
    pub fn wire(&self, layer: u8, a: Point, b: Point, width: f64) -> bool {
        self.clear(1 << layer, a, b, width / 2.)
    }
    pub fn via(&self, p: Point, via: Via) -> bool {
        self.clear(VIA, p, p, via.diameter / 2.)
            && self
                .holes
                .iter()
                .all(|&(q, r)| distance(p, q, q) >= self.hole_gap + r + via.drill / 2.)
    }
}

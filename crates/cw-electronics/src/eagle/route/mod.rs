//! Local board routing in integer drawing units. Only complete routes are
//! appended to the signal. Existing copper is preserved.
mod connect;
mod operations;
pub use operations::{Connection, Fanout, Guide};
mod search;
mod space;
mod tune;
use super::{
    EagleFile,
    number::{UNITS_PER_MM as SCALE, units_to_mm_text},
    plot::{Point, mirror, n, named, rot, transform, xy},
    xml::{Element as E, Node},
};
use crate::error::EcadError;
use space::Space;
type Coord = (i32, i32);
type Result<T> = std::result::Result<T, EcadError>;
fn err(text: &str) -> EcadError {
    EcadError::caller(text)
}
fn units(x: f64) -> i32 {
    (x * SCALE).round() as i32
}
fn mm((x, y): Coord) -> Point {
    (x as f64 / SCALE, y as f64 / SCALE)
}
fn valid((x, y): Coord) -> bool {
    [x, y]
        .iter()
        .all(|n| n.unsigned_abs() <= crate::units::COORD_LIMIT_U as u32)
}

/// Through via dimensions in mm.
#[derive(Debug, Clone, Copy)]
pub struct Via {
    /// Finished drill diameter.
    pub drill: f64,
    /// Outer diameter.
    pub diameter: f64,
}
/// Router parameters in mm.
#[derive(Debug, Clone, Copy)]
pub struct Options {
    /// Trace width.
    pub width: f64,
    /// Minimum space to other signals.
    pub clearance: f64,
    /// Search raster.
    pub grid: f64,
    /// Through vias allowed with these dimensions.
    pub via: Option<Via>,
}
impl Options {
    fn check(&self, board: &E) -> Result<()> {
        let valid = |d: f64| d.is_finite() && (1..=crate::units::WIDTH_LIMIT_U).contains(&units(d));
        if !valid(self.width)
            || !valid(self.grid)
            || !self.clearance.is_finite()
            || self.clearance < 0.
            || self.width < space::rule(board, "msWidth")
        {
            return Err(err("invalid width, clearance or grid"));
        }
        if let Some(v) = self.via
            && (!valid(v.drill)
                || !valid(v.diameter)
                || units(v.diameter) <= units(v.drill)
                || v.drill < space::rule(board, "msDrill"))
        {
            return Err(err("invalid via dimensions"));
        }
        Ok(())
    }
}
/// A contact on a placed package.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Contact<'a> {
    /// Reference designator.
    pub element: &'a str,
    /// Land name.
    pub pad: &'a str,
}
#[derive(Debug, Clone, Copy)]
struct Pin {
    at: Coord,
    layers: [u8; 2],
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Vertex {
    at: Coord,
    layer: u8,
}

fn pin(board: &E, signal: &E, c: Contact<'_>) -> Result<Pin> {
    if !signal
        .children_named("contactref")
        .any(|r| r.attr("element") == Some(c.element) && r.attr("pad") == Some(c.pad))
    {
        return Err(err("contact is not on the requested signal"));
    }
    let item = named(board, "elements", Some(c.element)).ok_or_else(|| err("unknown element"))?;
    let pad = named(board, "libraries", item.attr("library"))
        .and_then(|l| named(l, "packages", item.attr("package")))
        .and_then(|p| {
            p.elements()
                .find(|a| matches!(a.name.as_str(), "smd" | "pad") && a.attr("name") == Some(c.pad))
        })
        .ok_or_else(|| err("missing package contact"))?;
    let (x, y) = transform(xy(pad), xy(item), rot(item), mirror(item));
    let at = (units(x), units(y));
    if !valid(at) {
        return Err(err("pin coordinates out of range"));
    }
    let layers = if pad.name == "pad" {
        [1, 16]
    } else {
        let l = n(pad, "layer") as u8;
        if !matches!(l, 1 | 16) {
            return Err(err("expected exterior SMD"));
        }
        [if mirror(item) { 17 - l } else { l }, 0]
    };
    Ok(Pin { at, layers })
}
fn wire(a: Coord, b: Coord, layer: u8, width: f64) -> E {
    E::new("wire")
        .with_attr("x1", units_to_mm_text(a.0))
        .with_attr("y1", units_to_mm_text(a.1))
        .with_attr("x2", units_to_mm_text(b.0))
        .with_attr("y2", units_to_mm_text(b.1))
        .with_attr("width", units_to_mm_text(units(width)))
        .with_attr("layer", layer.to_string())
}
fn hole(p: Coord, v: Via) -> E {
    E::new("via")
        .with_attr("x", units_to_mm_text(p.0))
        .with_attr("y", units_to_mm_text(p.1))
        .with_attr("extent", "1-16")
        .with_attr("drill", units_to_mm_text(units(v.drill)))
        .with_attr("diameter", units_to_mm_text(units(v.diameter)))
}
fn write_path(signal: &mut E, path: &[Vertex], opt: &Options) -> Result<usize> {
    let mut added = vec![];
    let mut holes = Vec::new();
    for pair in path.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if a.layer != b.layer {
            let v = opt.via.ok_or_else(|| err("via not permitted"))?;
            if holes
                .iter()
                .any(|p| space::separation(*p, *p, mm(a.at), mm(a.at)) < v.diameter + opt.clearance)
            {
                return Err(err("route requires overlapping vias"));
            }
            holes.push(mm(a.at));
            added.push(Node::Element(hole(a.at, v)))
        } else if a.at != b.at {
            added.push(Node::Element(wire(a.at, b.at, a.layer, opt.width)))
        }
    }
    let count = added.len();
    signal.children.extend(added);
    Ok(count)
}
impl EagleFile {
    /// Route one connection between named contacts on the same signal.
    /// Returns the number of new wires and vias.
    pub fn quick_route(
        &mut self,
        name: &str,
        from: Contact<'_>,
        to: Contact<'_>,
        opt: Options,
    ) -> Result<usize> {
        self.route_by_path(name, from, to, &[], opt)
    }

    /// Connect two contacts through ordered, layer-specific guide points.
    pub fn route_by_path(
        &mut self,
        name: &str,
        from: Contact<'_>,
        to: Contact<'_>,
        guides: &[Guide],
        opt: Options,
    ) -> Result<usize> {
        let board = self.board().ok_or_else(|| err("expected a board"))?;
        opt.check(board)?;
        let signal = named(board, "signals", Some(name)).ok_or_else(|| err("unknown signal"))?;
        let (start, end) = (pin(board, signal, from)?, pin(board, signal, to)?);
        if from == to || connect::Graph::new(board, signal).joined(start, end) {
            return Ok(0);
        }
        let space = Space::new(board, signal, opt.clearance);
        let mut previous = start;
        let mut path = vec![];
        for pin in guides
            .iter()
            .map(Guide::pin)
            .chain(std::iter::once(Ok(end)))
        {
            let target = pin?;
            let mut leg = search::search(previous, target, &space, &opt)?;
            if !path.is_empty() {
                leg.remove(0);
            }
            path.extend(leg);
            previous = target;
        }
        let target = self
            .drawing_mut()
            .unwrap()
            .path_mut(&["board", "signals"])
            .unwrap()
            .elements_mut()
            .find(|s| s.attr("name") == Some(name))
            .unwrap();
        let count = write_path(target, &path, &opt)?;
        target.children.retain(|node| {
            if let Node::Element(w) = node
                && w.name == "wire"
                && w.attr("layer") == Some("19")
            {
                let [a, b] = connect::ends(w);
                return !(a == start.at && b == end.at || b == start.at && a == end.at);
            }
            true
        });
        Ok(count)
    }
}

impl EagleFile {
    /// Connect the remaining contact groups of a signal, trying shorter
    /// connections first. All edits are discarded if a group is unreachable.
    pub fn quick_route_signal(&mut self, name: &str, opt: Options) -> Result<usize> {
        let board = self.board().ok_or_else(|| err("expected a board"))?;
        opt.check(board)?;
        let net = named(board, "signals", Some(name)).ok_or_else(|| err("unknown signal"))?;
        let contacts = net
            .children_named("contactref")
            .map(|r| Contact {
                element: r.attr("element").unwrap_or_default(),
                pad: r.attr("pad").unwrap_or_default(),
            })
            .collect::<Vec<_>>();
        let pins = contacts
            .iter()
            .map(|&c| pin(board, net, c))
            .collect::<Result<Vec<_>>>()?;
        if pins.len() < 2 {
            return Ok(0);
        }
        let mut work = self.clone();
        let mut count = 0;
        loop {
            let board = work.board().unwrap();
            let net = named(board, "signals", Some(name)).unwrap();
            let graph = connect::Graph::new(board, net);
            let connected: Vec<_> = pins.iter().map(|&p| graph.joined(pins[0], p)).collect();
            if connected.iter().all(|b| *b) {
                break;
            }
            let mut candidates = vec![];
            for (i, a) in pins.iter().enumerate().filter(|(i, _)| connected[*i]) {
                let mut nearest = None;
                for (k, b) in pins.iter().enumerate().filter(|(i, _)| !connected[*i]) {
                    let dx = i64::from(a.at.0 - b.at.0);
                    let dy = i64::from(a.at.1 - b.at.1);
                    let key = (dx * dx + dy * dy, i, k);
                    if nearest.is_none_or(|p| key < p) {
                        nearest = Some(key)
                    }
                }
                candidates.extend(nearest)
            }
            candidates.sort_unstable();
            let mut added = false;
            for (_, i, k) in candidates {
                if let Ok(n) = work.quick_route(name, contacts[i], contacts[k], opt)
                    && n > 0
                {
                    count += n;
                    added = true;
                    break;
                }
            }
            if !added {
                return Err(err("unreachable signal contact"));
            }
        }
        if count > 0 {
            *self = work
        }
        Ok(count)
    }
}
#[cfg(test)]
mod tests;

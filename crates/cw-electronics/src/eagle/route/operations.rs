use super::*;

/// Point in board millimetres on one of the outside copper layers.
#[derive(Clone, Copy, Debug)]
pub struct Guide {
    /// Horizontal coordinate.
    pub x: f64,
    /// Vertical coordinate.
    pub y: f64,
    /// Copper layer 1 or 16.
    pub layer: u8,
}
impl Guide {
    pub(super) fn pin(&self) -> Result<Pin> {
        let at = (units(self.x), units(self.y));
        if !self.x.is_finite() || !self.y.is_finite() || !valid(at) || !matches!(self.layer, 1 | 16)
        {
            return Err(err("invalid route guide"));
        }
        Ok(Pin {
            at,
            layers: [self.layer, 0],
        })
    }
}
/// Escape pattern for surface mount lands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fanout {
    /// Prefer an axis-aligned escape away from the component centre.
    Rectangle,
    /// Prefer an outward diagonal.
    Butterfly,
}

fn directions(p: Point, origin: Point, style: Fanout) -> [Coord; 8] {
    let dx = p.0 - origin.0;
    let dy = p.1 - origin.1;
    let x = if dx < 0. { -1 } else { 1 };
    let y = if dy < 0. { -1 } else { 1 };
    let (a, b) = if dx.abs() >= dy.abs() {
        ((x, 0), (0, y))
    } else {
        ((0, y), (x, 0))
    };
    let mut dirs = [
        a,
        (x, y),
        b,
        (a.0 - b.0, a.1 - b.1),
        (b.0 - a.0, b.1 - a.1),
        (-b.0, -b.1),
        (-x, -y),
        (-a.0, -a.1),
    ];
    if style == Fanout::Butterfly {
        dirs.swap(0, 1)
    }
    dirs
}

impl EagleFile {
    /// Apply a set of guided connections atomically. Each later route sees
    /// the copper and vias introduced by earlier connections.
    pub fn route_group(&mut self, routes: &[Connection<'_>], opt: Options) -> Result<usize> {
        let mut copy = self.clone();
        let mut added = 0;
        for r in routes {
            added += copy.route_by_path(r.signal, r.from, r.to, r.guides, opt)?
        }
        *self = copy;
        Ok(added)
    }
    /// Escape the selected component's connected SMDs to through vias.
    /// Skip lands already connected to a via or plated pin. No partial edits
    /// are made when a remaining land has no clear escape within the limit.
    pub fn fanout(&mut self, part: &str, style: Fanout, limit: f64, opt: Options) -> Result<usize> {
        let board = self.board().ok_or_else(|| err("expected board"))?;
        opt.check(board)?;
        let via = opt
            .via
            .ok_or_else(|| err("fanout requires via dimensions"))?;
        if !limit.is_finite() || limit < opt.grid || limit / opt.grid > 10000. {
            return Err(err("invalid breakout distance"));
        }
        let origin =
            xy(named(board, "elements", Some(part)).ok_or_else(|| err("missing component"))?);
        let mut tasks = Vec::new();
        for net in board
            .child("signals")
            .into_iter()
            .flat_map(|s| s.children_named("signal"))
        {
            for r in net
                .children_named("contactref")
                .filter(|r| r.attr("element") == Some(part))
            {
                let p = pin(
                    board,
                    net,
                    Contact {
                        element: part,
                        pad: r.attr("pad").unwrap_or_default(),
                    },
                )?;
                if p.layers[1] == 0 {
                    tasks.push((net.attr("name").ok_or_else(|| err("unnamed signal"))?, p))
                }
            }
        }
        let mut copy = self.clone();
        let mut count = 0;
        for (name, start) in tasks {
            let board = copy.board().unwrap();
            let net = named(board, "signals", Some(name)).unwrap();
            let graph = connect::Graph::new(board, net);
            if graph.joined(
                start,
                Pin {
                    at: start.at,
                    layers: [17 - start.layers[0], 0],
                },
            ) || net.children_named("via").any(|v| {
                graph.joined(
                    start,
                    Pin {
                        at: (units(n(v, "x")), units(n(v, "y"))),
                        layers: [1, 16],
                    },
                )
            }) {
                continue;
            }
            let space = Space::new(board, net, opt.clearance);
            let p = mm(start.at);
            if !space.inside(p) {
                return Err(err("contact outside board"));
            }
            let mut landing = None;
            'search: for (dx, dy) in directions(p, origin, style) {
                for i in 1..=(limit / opt.grid) as i32 {
                    let d = i as f64 * opt.grid;
                    let q = (units(p.0 + dx as f64 * d), units(p.1 + dy as f64 * d));
                    if !valid(q) || space::separation(p, p, mm(q), mm(q)) > limit + 1e-9 {
                        break;
                    }
                    if !space.wire(start.layers[0], p, mm(q), opt.width) {
                        break;
                    }
                    if space.via(mm(q), via) {
                        landing = Some(q);
                        break 'search;
                    }
                }
            }
            let q = landing.ok_or_else(|| err("no clear breakout"))?;
            let signal = copy
                .drawing_mut()
                .unwrap()
                .path_mut(&["board", "signals"])
                .unwrap()
                .elements_mut()
                .find(|e| e.attr("name") == Some(name))
                .unwrap();
            signal
                .children
                .push(Node::Element(wire(start.at, q, start.layers[0], opt.width)));
            signal.children.push(Node::Element(hole(q, via)));
            count += 1;
        }
        if count > 0 {
            *self = copy
        }
        Ok(count)
    }
}

/// One directed route in a group.
#[derive(Debug, Clone, Copy)]
pub struct Connection<'a> {
    /// Signal being connected.
    pub signal: &'a str,
    /// Starting land.
    pub from: Contact<'a>,
    /// Destination land.
    pub to: Contact<'a>,
    /// Ordered intermediate points.
    pub guides: &'a [Guide],
}

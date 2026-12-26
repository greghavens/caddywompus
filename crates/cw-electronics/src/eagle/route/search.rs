//! A* over the two outside copper layers. Grid positions are relative
//! to the start pin, with exact off-grid finishes through a 45-degree bend.
use super::*;
use std::{
    cmp::Reverse,
    collections::{BinaryHeap, HashMap},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
struct State {
    point: Coord,
    layer: u8,
}
fn cost((x, y): Coord, (u, v): Coord) -> i64 {
    let a = (x as i64 - u as i64).abs();
    let b = (y as i64 - v as i64).abs();
    1000 * a.max(b) + 414 * a.min(b)
}
fn finish(start: State, goal: Pin, space: &Space, width: f64) -> Option<Vec<State>> {
    if !goal.layers.contains(&start.layer) {
        return None;
    }
    let (x, y) = start.point;
    let (dx, dy) = (goal.at.0 - x, goal.at.1 - y);
    let d = dx.abs().min(dy.abs());
    let (a, b) = (d * dx.signum(), d * dy.signum());
    for corner in [(x + a, y + b), (goal.at.0 - a, goal.at.1 - b)] {
        if space.wire(start.layer, mm(start.point), mm(corner), width)
            && space.wire(start.layer, mm(corner), mm(goal.at), width)
        {
            return Some(
                [corner, goal.at]
                    .into_iter()
                    .map(|point| State {
                        point,
                        layer: start.layer,
                    })
                    .collect(),
            );
        }
    }
    None
}
const STEPS: [Coord; 8] = [
    (1, 0),
    (0, 1),
    (-1, 0),
    (0, -1),
    (1, 1),
    (-1, 1),
    (-1, -1),
    (1, -1),
];
fn compress(nodes: Vec<State>) -> Vec<Vertex> {
    let mut path: Vec<Vertex> = vec![];
    for node in nodes {
        let v = Vertex {
            at: node.point,
            layer: node.layer,
        };
        if path.last() == Some(&v) {
            continue;
        }
        if let [.., a, b] = path.as_slice()
            && a.layer == v.layer
            && b.layer == v.layer
            && direction(a.at, b.at) == direction(b.at, v.at)
        {
            path.pop();
        }
        path.push(v)
    }
    path
}
fn direction(a: Coord, b: Coord) -> Coord {
    ((b.0 - a.0).signum(), (b.1 - a.1).signum())
}
pub(super) fn search(start: Pin, goal: Pin, space: &Space, opt: &Options) -> Result<Vec<Vertex>> {
    if !space.inside(mm(start.at)) || !space.inside(mm(goal.at)) {
        return Err(err("pin outside board outline"));
    }
    let step = units(opt.grid);
    let mut queue = BinaryHeap::new();
    let mut paths = HashMap::new();
    for layer in start.layers {
        if layer == 0 {
            continue;
        }
        let s = State {
            point: start.at,
            layer,
        };
        if space.wire(layer, mm(start.at), mm(start.at), opt.width) {
            paths.insert(s, (0i64, s));
            queue.push(Reverse((cost(s.point, goal.at), 0i64, s)));
        }
    }
    if opt.via.is_none()
        && !start
            .layers
            .iter()
            .any(|l| *l != 0 && goal.layers.contains(l))
    {
        return Err(err("pins require a layer change"));
    }
    let mut expanded = 0;
    while let Some(Reverse((_, g, s))) = queue.pop() {
        let (best, parent) = paths[&s];
        if best != g {
            continue;
        }
        expanded += 1;
        if expanded > 200_000 {
            return Err(err("route search limit exceeded"));
        }
        let (x, y) = s.point;
        if (s == parent || cost(s.point, goal.at) <= step as i64 * 3000)
            && let Some(tail) = finish(s, goal, space, opt.width)
        {
            let mut nodes = vec![s];
            let mut node = s;
            while paths[&node].1 != node {
                node = paths[&node].1;
                nodes.push(node)
            }
            nodes.reverse();
            nodes.extend(tail);
            return Ok(compress(nodes));
        }
        let mut visit = |target: State, delta: i64| {
            let next = g + delta;
            if paths.get(&target).is_some_and(|(prev, _)| *prev <= next) {
                return;
            }
            if s.layer == target.layer
                && !space.wire(s.layer, mm(s.point), mm(target.point), opt.width)
            {
                return;
            }
            paths.insert(target, (next, s));
            queue.push(Reverse((next + cost(target.point, goal.at), next, target)))
        };
        for (dx, dy) in STEPS {
            let q = (x + dx * step, y + dy * step);
            if !valid(q) {
                continue;
            }
            let turn = if parent.layer == s.layer
                && parent != s
                && direction(parent.point, s.point) != (dx, dy)
            {
                step as i64 * 300
            } else {
                0
            };
            visit(
                State {
                    point: q,
                    layer: s.layer,
                },
                cost(s.point, q) + turn,
            )
        }
        if let Some(via) = opt.via
            && space.via(mm(s.point), via)
        {
            visit(
                State {
                    point: s.point,
                    layer: 17 - s.layer,
                },
                i64::from(units(via.diameter)) * 6000,
            )
        }
    }
    Err(err("no clear path"))
}

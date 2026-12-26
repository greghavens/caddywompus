//! Connectivity of signal wire endpoints and plated layer transitions.
use super::*;
use std::collections::{BTreeMap, BTreeSet};
type Key = (Coord, u8);
#[derive(Default)]
pub(super) struct Graph {
    edges: BTreeMap<Key, Vec<Key>>,
}
pub(super) fn ends(w: &E) -> [Coord; 2] {
    [
        (units(n(w, "x1")), units(n(w, "y1"))),
        (units(n(w, "x2")), units(n(w, "y2"))),
    ]
}
impl Graph {
    pub fn new(board: &E, signal: &E) -> Self {
        let mut g = Self::default();
        for e in signal.elements() {
            match e.name.as_str() {
                "wire" => {
                    let l = n(e, "layer") as u8;
                    if (1..=16).contains(&l) {
                        let [a, b] = ends(e);
                        g.link((a, l), (b, l))
                    }
                }
                "via" => {
                    let at = (units(n(e, "x")), units(n(e, "y")));
                    if let Some((a, b)) = e.attr("extent").unwrap_or("1-16").split_once('-')
                        && let (Ok(i), Ok(j)) = (a.parse::<u8>(), b.parse::<u8>())
                    {
                        for k in i..j.min(16) {
                            g.link((at, k), (at, k + 1))
                        }
                    }
                }
                "contactref" => {
                    if let Ok(p) = pin(
                        board,
                        signal,
                        Contact {
                            element: e.attr("element").unwrap_or_default(),
                            pad: e.attr("pad").unwrap_or_default(),
                        },
                    ) && p.layers[1] != 0
                    {
                        for k in 1..16 {
                            g.link((p.at, k), (p.at, k + 1))
                        }
                    }
                }
                _ => (),
            }
        }
        g
    }
    fn link(&mut self, a: Key, b: Key) {
        self.edges.entry(a).or_default().push(b);
        self.edges.entry(b).or_default().push(a);
    }
    pub fn joined(&self, a: Pin, b: Pin) -> bool {
        let mut todo: Vec<Key> = a
            .layers
            .into_iter()
            .filter(|l| *l != 0)
            .map(|l| (a.at, l))
            .collect();
        let mut seen = BTreeSet::new();
        while let Some(k) = todo.pop() {
            if k.0 == b.at && b.layers.contains(&k.1) {
                return true;
            }
            if seen.insert(k)
                && let Some(next) = self.edges.get(&k)
            {
                todo.extend(next)
            }
        }
        false
    }
}

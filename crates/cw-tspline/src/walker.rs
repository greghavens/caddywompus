//! The walker of the knot-vector walk: a position on the surface's link
//! structure and a heading.
//!
//! A walker stands either at a vertex ([`AT_VERTEX`] parameter) or inside
//! an edge, `param` along its link from the link's origin. Its heading is
//! a link and a turn:
//!
//! * turn 0 heads along the link;
//! * turns 1 and 3 head into the virtual ring position just after or just
//!   before the link (a T-junction into a face, or the outside of a
//!   border);
//! * turn 2 has no heading (the walk is stuck), and turn [`NO_TURN`] marks
//!   a position not yet headed.
//!
//! The mode chooses which side a heading is approached from when it lands
//! on a virtual position: 0 either, 1 and 2 one side each.

use crate::tsm::{TsmSurface, VertexDirection};

/// The parameter of a walker standing at a vertex.
pub(crate) const AT_VERTEX: f64 = -1.0;

/// The turn of a walker that has no heading yet.
pub(crate) const NO_TURN: u8 = 4;

/// The turn that heads from a vertex in parameter direction `d` relative
/// to the vertex's own direction `(d − own) mod 4`.
const TURN_OF_OFFSET: [u8; 4] = [0, 3, 2, 1];

/// The turn an edge walker keeps when it is headed by turn 2 or 3: it
/// reverses onto the opposite link.
const REVERSED_TURN: [u8; 4] = [2, 3, 0, 1];

/// A walker.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Walker {
    /// Whether the walker stands anywhere.
    pub valid: bool,
    /// The approach mode (0, 1 or 2).
    pub mode: u8,
    /// The heading link, `-1` for none.
    pub link: i32,
    /// [`AT_VERTEX`], or the distance along the link from its origin.
    pub param: f64,
    /// The turn.
    pub turn: u8,
    /// Whether the walk can go on past the next step.
    pub more: bool,
    /// The value of the last step.
    pub value: f64,
    /// Whether the cached neighbourhood is current.
    pub normalized: bool,
}

/// The link structure a walker moves on.
pub(crate) struct Links<'s> {
    surface: &'s TsmSurface,
}

impl<'s> Links<'s> {
    pub(crate) fn new(surface: &'s TsmSurface) -> Self {
        Links { surface }
    }

    pub(crate) fn surface(&self) -> &'s TsmSurface {
        self.surface
    }

    pub(crate) fn cells(&self, link: i32) -> [i32; 7] {
        self.surface.links[link as usize].expect("live link")
    }

    pub(crate) fn prev(&self, link: i32) -> i32 {
        self.cells(link)[0]
    }

    pub(crate) fn next(&self, link: i32) -> i32 {
        self.cells(link)[1]
    }

    pub(crate) fn opp(&self, link: i32) -> i32 {
        self.cells(link)[2]
    }

    pub(crate) fn vertex(&self, link: i32) -> i32 {
        self.cells(link)[3]
    }

    pub(crate) fn face(&self, link: i32) -> i32 {
        self.cells(link)[4]
    }

    pub(crate) fn edge(&self, link: i32) -> i32 {
        self.cells(link)[5]
    }

    pub(crate) fn turn_flags(&self, link: i32) -> i32 {
        self.cells(link)[6] & 3
    }

    /// A link's edge interval.
    pub(crate) fn interval(&self, link: i32) -> f64 {
        usize::try_from(self.edge(link))
            .ok()
            .and_then(|e| self.surface.edges.get(e).copied().flatten())
            .map_or(0.0, |(_, interval)| interval)
    }

    /// A vertex's orienting link and direction.
    pub(crate) fn vertex_record(&self, vertex: i32) -> (i32, VertexDirection) {
        usize::try_from(vertex)
            .ok()
            .and_then(|v| self.surface.vertices.get(v).copied().flatten())
            .unwrap_or((-1, VertexDirection::Invalid))
    }

    /// The number of ring positions of a vertex: each link leaving it and
    /// the virtual positions after it.
    pub(crate) fn positions(&self, vertex: i32) -> i32 {
        let (first, _) = self.vertex_record(vertex);
        if first < 0 {
            return 0;
        }
        let mut count = 0;
        let mut link = first;
        for _ in 0..self.surface.links.len() {
            count += 1 + self.turn_flags(link);
            link = self.opp(self.prev(link));
            if link == first {
                break;
            }
        }
        count
    }

    /// Whether a vertex has four ring positions and a parameter direction.
    pub(crate) fn is_regular(&self, vertex: i32) -> bool {
        self.positions(vertex) == 4 && self.vertex_record(vertex).1 != VertexDirection::Invalid
    }

    /// The link of `link`'s edge that leaves `vertex`, `-1` for none.
    pub(crate) fn edge_link_from(&self, link: i32, vertex: i32) -> i32 {
        if self.vertex(link) == vertex {
            link
        } else if self.vertex(self.opp(link)) == vertex {
            self.opp(link)
        } else {
            -1
        }
    }
}

impl Walker {
    /// A walker that stands nowhere.
    pub(crate) fn invalid() -> Self {
        Walker {
            valid: false,
            mode: 0,
            link: -1,
            param: 0.0,
            turn: NO_TURN,
            more: true,
            value: 0.0,
            normalized: false,
        }
    }

    /// A walker at a vertex, heading in parameter direction `direction`
    /// (0 north, 1 east, 2 south, 3 west) relative to the vertex.
    pub(crate) fn at_vertex(links: &Links<'_>, vertex: i32, mode: u8, direction: u8) -> Self {
        let mut w = Walker {
            valid: true,
            mode,
            ..Walker::invalid()
        };
        let (orienting, own) = links.vertex_record(vertex);
        if own == VertexDirection::Invalid {
            w.valid = false;
            return w;
        }
        w.stand_at(links, vertex);
        let own = links.vertex_record(links.vertex(w.link)).1 as u8;
        let offset = (i32::from(direction) - i32::from(own) + 4).rem_euclid(4) as usize;
        w.set_heading(links, orienting, TURN_OF_OFFSET[offset]);
        w
    }

    /// Puts the walker at a vertex, on its orienting link, without a
    /// heading.
    pub(crate) fn stand_at(&mut self, links: &Links<'_>, vertex: i32) {
        self.link = links.vertex_record(vertex).0;
        self.param = AT_VERTEX;
        self.turn = NO_TURN;
    }

    fn invalidate(&mut self) {
        self.link = -1;
        self.turn = NO_TURN;
        self.valid = false;
        self.normalized = false;
    }

    /// Heads the walker `turn` ring positions round from `link`.
    pub(crate) fn set_heading(&mut self, links: &Links<'_>, link: i32, turn: u8) {
        self.normalized = false;
        let mut link = link;
        if self.valid && self.param == AT_VERTEX {
            let here = links.vertex(self.link);
            if links.vertex(link) != here {
                link = links.edge_link_from(link, here);
            }
        }
        if link == -1 {
            return;
        }
        self.more = true;
        if !self.valid || self.param != AT_VERTEX {
            if turn <= 1 {
                if links.vertex(link) != links.vertex(self.link) {
                    self.param = links.interval(link) - self.param;
                }
                self.link = link;
                self.turn = turn;
                if turn == 1 {
                    self.more = links.face(self.link) != -1;
                }
            } else {
                if links.vertex(links.opp(link)) != links.vertex(self.link) {
                    self.param = links.interval(link) - self.param;
                }
                self.link = links.opp(link);
                self.turn = REVERSED_TURN[usize::from(turn & 3)];
                if self.turn == 1 {
                    self.more = links.face(self.link) != -1;
                }
            }
            return;
        }
        let here = links.vertex(self.link);
        if links.vertex_record(here).1 == VertexDirection::Invalid {
            self.turn = 2;
            self.more = false;
            return;
        }
        let (ccw, mut remaining) = match turn {
            0 => {
                self.link = link;
                self.turn = 0;
                return;
            }
            1 => {
                let back = self.mode == 1;
                (!back, if back { 3 } else { 1 })
            }
            3 => {
                let back = self.mode == 2;
                (back, if back { 3 } else { 1 })
            }
            2 => {
                let origin = links.vertex(link);
                if self.mode == 1 || (self.mode == 0 && links.is_regular(origin)) {
                    (false, 2)
                } else if self.mode == 2 {
                    (true, 2)
                } else {
                    self.link = link;
                    self.turn = 2;
                    self.more = false;
                    return;
                }
            }
            _ => {
                self.invalidate();
                return;
            }
        };
        let mut current = link;
        let mut following;
        loop {
            let flags;
            if ccw {
                flags = links.turn_flags(current);
                following = links.opp(links.prev(current));
            } else {
                following = links.next(links.opp(current));
                flags = links.turn_flags(following);
            }
            remaining -= 1 + flags;
            if flags != 0 {
                if remaining == -1 {
                    if flags == 1 {
                        if ccw {
                            self.more = links.face(current) != -1;
                            self.link = current;
                            self.turn = 1;
                            return;
                        }
                        self.more = links.face(following) != -1;
                        if self.more && self.mode != 1 {
                            self.link = following;
                            self.turn = 1;
                        } else {
                            self.link = current;
                            self.turn = 3;
                        }
                        return;
                    }
                    if flags != 2 {
                        return;
                    }
                    let turn = if self.mode == 0 {
                        self.link = following;
                        u8::from(ccw) * 2 + 1
                    } else {
                        self.link = current;
                        2
                    };
                    self.finish_virtual(links, turn, ccw, current, following);
                    return;
                }
                if remaining == -2 {
                    self.link = current;
                    let turn = u8::from(!ccw) * 2 + 1;
                    self.finish_virtual(links, turn, ccw, current, following);
                    return;
                }
            }
            current = following;
            if remaining <= 0 {
                break;
            }
        }
        self.link = following;
        self.turn = 0;
    }

    fn finish_virtual(
        &mut self,
        links: &Links<'_>,
        turn: u8,
        ccw: bool,
        current: i32,
        following: i32,
    ) {
        self.turn = turn;
        let face_link = if ccw { current } else { following };
        self.more = links.face(face_link) != -1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::creation::{PlaneInput, build_plane_cage};
    use crate::tsm::encode_cage;
    use cw_math::{Point3, Vector3};

    fn plane(n: u32) -> TsmSurface {
        let mut input = PlaneInput::new(
            Some(Point3::ORIGIN),
            Some(Vector3::X),
            Some(Vector3::Y),
            f64::from(n),
            f64::from(n),
        )
        .unwrap();
        input.x_face_count = n;
        input.y_face_count = n;
        encode_cage(&build_plane_cage(&input), &TsmSurface::new())
    }

    /// At an interior vertex the four directions head along four links.
    #[test]
    fn interior_vertex_headings() {
        let s = plane(3);
        let links = Links::new(&s);
        let v = (0..s.vertices.len() as i32)
            .find(|&v| {
                links.positions(v) == 4 && {
                    let (first, _) = links.vertex_record(v);
                    let mut l = first;
                    let mut all_faces = true;
                    for _ in 0..4 {
                        all_faces &= links.face(l) != -1 && links.turn_flags(l) == 0;
                        l = links.opp(links.prev(l));
                    }
                    all_faces
                }
            })
            .expect("an interior vertex");
        let heads: Vec<_> = (0..4).map(|d| Walker::at_vertex(&links, v, 0, d)).collect();
        for w in &heads {
            assert!(w.valid && w.turn == 0 && w.param == AT_VERTEX);
            assert_eq!(links.vertex(w.link), v);
        }
        let mut ids: Vec<_> = heads.iter().map(|w| w.link).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), 4);
    }

    /// At a border vertex one direction heads into the outside.
    #[test]
    fn border_vertex_heading_outwards() {
        let s = plane(3);
        let links = Links::new(&s);
        let v = (0..s.vertices.len() as i32)
            .find(|&v| {
                let (first, _) = links.vertex_record(v);
                let mut l = first;
                let mut n = 0;
                for _ in 0..8 {
                    n += 1;
                    l = links.opp(links.prev(l));
                    if l == first {
                        break;
                    }
                }
                n == 3 && links.positions(v) == 4
            })
            .expect("a border vertex");
        let turns: Vec<_> = (0..4)
            .map(|d| Walker::at_vertex(&links, v, 0, d).turn)
            .collect();
        assert_eq!(turns.iter().filter(|&&t| t == 0).count(), 3);
        assert_eq!(turns.iter().filter(|&&t| t == 1 || t == 3).count(), 1);
    }
}

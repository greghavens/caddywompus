//! Integer polygon clipping and offsetting.
//!
//! A Rust port of Angus Johnson's Clipper library, version 6.4.2 (an
//! extension of Bala Vatti's clipping algorithm), with open-path ("lines")
//! support enabled. The port keeps the library's arithmetic, event order and
//! tie-breaking, so its output matches the C++ library point for point:
//!
//! * coordinates are `i64`; full-range products use 128-bit arithmetic;
//! * rounding is half away from zero, then truncation, as in the C++ code;
//! * the local-minima and intersection lists are sorted with
//!   [`crate::stdsort`], whose tie order is documented there.
//!
//! Pointers in the C++ code are indices into arenas here; nothing is freed
//! during an execution, so index identity is pointer identity.
//!
//! Original copyright and licence (Boost Software License 1.0), which
//! applies to this port as a derivative work:
//!
//! Copyright Angus Johnson 2010-2017.
//!
//! Boost Software License - Version 1.0 - August 17th, 2003
//!
//! Permission is hereby granted, free of charge, to any person or
//! organization obtaining a copy of the software and accompanying
//! documentation covered by this license (the "Software") to use, reproduce,
//! display, distribute, execute, and transmit the Software, and to prepare
//! derivative works of the Software, and to permit third-parties to whom the
//! Software is furnished to do so, all subject to the following:
//!
//! The copyright notices in the Software and this entire statement, including
//! the above license grant, this restriction and the following disclaimer,
//! must be included in all copies of the Software, in whole or in part, and
//! all derivative works of the Software, unless such copies or derivative
//! works are solely in the form of machine-executable object code generated
//! by a source language processor.
//!
//! THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
//! IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
//! FITNESS FOR A PARTICULAR PURPOSE, TITLE AND NON-INFRINGEMENT. IN NO EVENT
//! SHALL THE COPYRIGHT HOLDERS OR ANYONE DISTRIBUTING THE SOFTWARE BE LIABLE
//! FOR ANY DAMAGES OR OTHER LIABILITY, WHETHER IN CONTRACT, TORT OR
//! OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE
//! USE OR OTHER DEALINGS IN THE SOFTWARE.

#![allow(clippy::too_many_lines)]
// The port keeps the C++ control flow branch for branch, so that its
// behaviour can be checked against the library line by line.
#![allow(
    clippy::needless_late_init,
    clippy::if_same_then_else,
    clippy::needless_range_loop,
    clippy::manual_clamp
)]

use std::collections::BinaryHeap;

/// Clipper coordinate.
pub type CInt = i64;

const LO_RANGE: CInt = 0x3FFF_FFFF;
const HI_RANGE: CInt = 0x3FFF_FFFF_FFFF_FFFF;

/// An integer point.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct IntPoint {
    /// X coordinate.
    pub x: CInt,
    /// Y coordinate.
    pub y: CInt,
}

impl IntPoint {
    /// Builds a point.
    pub const fn new(x: CInt, y: CInt) -> Self {
        Self { x, y }
    }
}

/// A polygon or polyline.
pub type Path = Vec<IntPoint>;
/// A set of paths.
pub type Paths = Vec<Path>;

/// Boolean operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClipType {
    /// Intersection.
    Intersection,
    /// Union.
    Union,
    /// Difference (subject minus clip).
    Difference,
    /// Exclusive or.
    Xor,
}

/// Role of an added path.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum PolyType {
    /// Subject path.
    #[default]
    Subject,
    /// Clip path.
    Clip,
}

/// Filling rule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PolyFillType {
    /// Even-odd.
    EvenOdd,
    /// Non-zero.
    NonZero,
    /// Positive winding.
    Positive,
    /// Negative winding.
    Negative,
}

/// Corner style for offsetting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JoinType {
    /// Squared corners.
    Square,
    /// Rounded corners.
    Round,
    /// Mitred corners.
    Miter,
}

/// End style for offsetting.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EndType {
    /// Closed polygon.
    ClosedPolygon,
    /// Closed line (both sides offset).
    ClosedLine,
    /// Open path, butt ends.
    OpenButt,
    /// Open path, square ends.
    OpenSquare,
    /// Open path, round ends.
    OpenRound,
}

/// Errors raised where the C++ library throws.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClipperError(pub &'static str);

impl std::fmt::Display for ClipperError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.0)
    }
}

impl std::error::Error for ClipperError {}

/// Bounding rectangle.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct IntRect {
    /// Left.
    pub left: CInt,
    /// Top (smallest y).
    pub top: CInt,
    /// Right.
    pub right: CInt,
    /// Bottom (largest y).
    pub bottom: CInt,
}

const NIL: usize = usize::MAX;
const HORIZONTAL: f64 = -1.0e40;
const UNASSIGNED: i32 = -1;
const SKIP: i32 = -2;
const ES_LEFT: u8 = 1;
const ES_RIGHT: u8 = 2;

/// Rounds half away from zero, then truncates, as the C++ `Round`.
#[inline]
pub fn round(val: f64) -> CInt {
    if val < 0.0 {
        (val - 0.5) as CInt
    } else {
        (val + 0.5) as CInt
    }
}

#[derive(Clone, Copy, Debug)]
struct TEdge {
    bot: IntPoint,
    curr: IntPoint,
    top: IntPoint,
    dx: f64,
    poly_typ: PolyType,
    side: u8,
    wind_delta: i32,
    wind_cnt: i32,
    wind_cnt2: i32,
    out_idx: i32,
    next: usize,
    prev: usize,
    next_in_lml: usize,
    next_in_ael: usize,
    prev_in_ael: usize,
    next_in_sel: usize,
    prev_in_sel: usize,
}

impl Default for TEdge {
    fn default() -> Self {
        Self {
            bot: IntPoint::default(),
            curr: IntPoint::default(),
            top: IntPoint::default(),
            dx: 0.0,
            poly_typ: PolyType::Subject,
            side: 0,
            wind_delta: 0,
            wind_cnt: 0,
            wind_cnt2: 0,
            out_idx: 0,
            next: NIL,
            prev: NIL,
            next_in_lml: NIL,
            next_in_ael: NIL,
            prev_in_ael: NIL,
            next_in_sel: NIL,
            prev_in_sel: NIL,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct IntersectNode {
    edge1: usize,
    edge2: usize,
    pt: IntPoint,
}

#[derive(Clone, Copy, Debug)]
struct LocalMinimum {
    y: CInt,
    left_bound: usize,
    right_bound: usize,
}

#[derive(Clone, Copy, Debug)]
struct OutRec {
    idx: i32,
    is_hole: bool,
    is_open: bool,
    first_left: usize,
    poly_nd: usize,
    pts: usize,
    bottom_pt: usize,
}

#[derive(Clone, Copy, Debug)]
struct OutPt {
    idx: i32,
    pt: IntPoint,
    next: usize,
    prev: usize,
}

#[derive(Clone, Copy, Debug)]
struct Join {
    out_pt1: usize,
    out_pt2: usize,
    off_pt: IntPoint,
}

/// A node of a [`PolyTree`].
#[derive(Clone, Debug, Default)]
pub struct PolyNode {
    /// The node's contour.
    pub contour: Path,
    /// Child node indices into [`PolyTree::nodes`].
    pub childs: Vec<usize>,
    /// Parent node index (`None` for the root).
    pub parent: Option<usize>,
    index: usize,
    is_open: bool,
}

impl PolyNode {
    /// True when the node is an open path.
    pub fn is_open(&self) -> bool {
        self.is_open
    }
}

/// Nested result of a clip. Node 0 is the root.
#[derive(Clone, Debug)]
pub struct PolyTree {
    /// All nodes; index 0 is the root, which has no contour.
    pub nodes: Vec<PolyNode>,
}

impl Default for PolyTree {
    fn default() -> Self {
        Self {
            nodes: vec![PolyNode::default()],
        }
    }
}

impl PolyTree {
    /// Removes every node but the root.
    pub fn clear(&mut self) {
        self.nodes.clear();
        self.nodes.push(PolyNode::default());
    }

    fn add_child(&mut self, parent: usize, child: usize) {
        let cnt = self.nodes[parent].childs.len();
        self.nodes[parent].childs.push(child);
        self.nodes[child].parent = Some(parent);
        self.nodes[child].index = cnt;
    }

    /// True when node `n` is a hole (odd depth below the root counts as
    /// outer, as in the C++ `IsHole`).
    pub fn is_hole(&self, n: usize) -> bool {
        let mut result = true;
        let mut node = self.nodes[n].parent;
        while let Some(p) = node {
            result = !result;
            node = self.nodes[p].parent;
        }
        result
    }

    /// The node after `n` in depth-first order.
    pub fn get_next(&self, n: usize) -> Option<usize> {
        if let Some(&c) = self.nodes[n].childs.first() {
            Some(c)
        } else {
            self.get_next_sibling_up(n)
        }
    }

    fn get_next_sibling_up(&self, n: usize) -> Option<usize> {
        let p = self.nodes[n].parent?;
        let idx = self.nodes[n].index;
        if idx == self.nodes[p].childs.len() - 1 {
            self.get_next_sibling_up(p)
        } else {
            Some(self.nodes[p].childs[idx + 1])
        }
    }
}

// ---------------------------------------------------------------------------
// Free geometry helpers
// ---------------------------------------------------------------------------

/// True when the polygon's signed area is not negative.
pub fn orientation(poly: &Path) -> bool {
    area(poly) >= 0.0
}

/// Signed area of a polygon (positive for counter-clockwise with y up).
pub fn area(poly: &Path) -> f64 {
    let size = poly.len();
    if size < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    let mut j = size - 1;
    for i in 0..size {
        a += (poly[j].x as f64 + poly[i].x as f64) * (poly[j].y as f64 - poly[i].y as f64);
        j = i;
    }
    -a * 0.5
}

/// Point in polygon: 0 outside, 1 inside, -1 on the boundary.
pub fn point_in_polygon(pt: IntPoint, path: &Path) -> i32 {
    let mut result = 0;
    let cnt = path.len();
    if cnt < 3 {
        return 0;
    }
    let mut ip = path[0];
    for i in 1..=cnt {
        let ip_next = if i == cnt { path[0] } else { path[i] };
        if let Some(r) = pip_step(pt, ip, ip_next, &mut result) {
            return r;
        }
        ip = ip_next;
    }
    result
}

#[inline]
fn pip_step(pt: IntPoint, ip: IntPoint, ip_next: IntPoint, result: &mut i32) -> Option<i32> {
    if ip_next.y == pt.y
        && ((ip_next.x == pt.x) || (ip.y == pt.y && ((ip_next.x > pt.x) == (ip.x < pt.x))))
    {
        return Some(-1);
    }
    if (ip.y < pt.y) != (ip_next.y < pt.y) {
        if ip.x >= pt.x {
            if ip_next.x > pt.x {
                *result = 1 - *result;
            } else {
                let d = (ip.x - pt.x) as f64 * (ip_next.y - pt.y) as f64
                    - (ip_next.x - pt.x) as f64 * (ip.y - pt.y) as f64;
                if d == 0.0 {
                    return Some(-1);
                }
                if (d > 0.0) == (ip_next.y > ip.y) {
                    *result = 1 - *result;
                }
            }
        } else if ip_next.x > pt.x {
            let d = (ip.x - pt.x) as f64 * (ip_next.y - pt.y) as f64
                - (ip_next.x - pt.x) as f64 * (ip.y - pt.y) as f64;
            if d == 0.0 {
                return Some(-1);
            }
            if (d > 0.0) == (ip_next.y > ip.y) {
                *result = 1 - *result;
            }
        }
    }
    None
}

#[inline]
fn mul128(a: CInt, b: CInt) -> i128 {
    a as i128 * b as i128
}

fn slopes_equal3(pt1: IntPoint, pt2: IntPoint, pt3: IntPoint, full: bool) -> bool {
    if full {
        mul128(pt1.y - pt2.y, pt2.x - pt3.x) == mul128(pt1.x - pt2.x, pt2.y - pt3.y)
    } else {
        (pt1.y - pt2.y).wrapping_mul(pt2.x - pt3.x) == (pt1.x - pt2.x).wrapping_mul(pt2.y - pt3.y)
    }
}

fn slopes_equal4(pt1: IntPoint, pt2: IntPoint, pt3: IntPoint, pt4: IntPoint, full: bool) -> bool {
    if full {
        mul128(pt1.y - pt2.y, pt3.x - pt4.x) == mul128(pt1.x - pt2.x, pt3.y - pt4.y)
    } else {
        (pt1.y - pt2.y).wrapping_mul(pt3.x - pt4.x) == (pt1.x - pt2.x).wrapping_mul(pt3.y - pt4.y)
    }
}

#[inline]
fn get_dx(pt1: IntPoint, pt2: IntPoint) -> f64 {
    if pt1.y == pt2.y {
        HORIZONTAL
    } else {
        (pt2.x - pt1.x) as f64 / (pt2.y - pt1.y) as f64
    }
}

fn pt2_is_between_pt1_and_pt3(pt1: IntPoint, pt2: IntPoint, pt3: IntPoint) -> bool {
    if pt1 == pt3 || pt1 == pt2 || pt3 == pt2 {
        false
    } else if pt1.x != pt3.x {
        (pt2.x > pt1.x) == (pt2.x < pt3.x)
    } else {
        (pt2.y > pt1.y) == (pt2.y < pt3.y)
    }
}

fn horz_segments_overlap(
    mut seg1a: CInt,
    mut seg1b: CInt,
    mut seg2a: CInt,
    mut seg2b: CInt,
) -> bool {
    if seg1a > seg1b {
        std::mem::swap(&mut seg1a, &mut seg1b);
    }
    if seg2a > seg2b {
        std::mem::swap(&mut seg2a, &mut seg2b);
    }
    (seg1a < seg2b) && (seg2a < seg1b)
}

fn range_test(pt: IntPoint, use_full_range: &mut bool) -> Result<(), ClipperError> {
    if *use_full_range {
        if pt.x > HI_RANGE || pt.y > HI_RANGE || -pt.x > HI_RANGE || -pt.y > HI_RANGE {
            return Err(ClipperError("Coordinate outside allowed range"));
        }
    } else if pt.x > LO_RANGE || pt.y > LO_RANGE || -pt.x > LO_RANGE || -pt.y > LO_RANGE {
        *use_full_range = true;
        return range_test(pt, use_full_range);
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// The clipper
// ---------------------------------------------------------------------------

/// Polygon clipper (the C++ `ClipperBase` and `Clipper` together).
#[derive(Clone, Debug)]
pub struct Clipper {
    e: Vec<TEdge>,
    minima: Vec<LocalMinimum>,
    current_lm: usize,
    use_full_range: bool,
    preserve_collinear: bool,
    has_open_paths: bool,
    outs: Vec<OutRec>,
    op: Vec<OutPt>,
    active_edges: usize,
    scanbeam: BinaryHeap<CInt>,
    joins: Vec<Join>,
    ghost_joins: Vec<Join>,
    intersect_list: Vec<IntersectNode>,
    clip_type: ClipType,
    maxima: Vec<CInt>,
    sorted_edges: usize,
    execute_locked: bool,
    clip_fill_type: PolyFillType,
    subj_fill_type: PolyFillType,
    reverse_output: bool,
    using_poly_tree: bool,
    strict_simple: bool,
}

/// `Clipper` init option: reverse the orientation of results.
pub const IO_REVERSE_SOLUTION: u32 = 1;
/// `Clipper` init option: strictly simple results.
pub const IO_STRICTLY_SIMPLE: u32 = 2;
/// `Clipper` init option: keep collinear vertices.
pub const IO_PRESERVE_COLLINEAR: u32 = 4;

type Fail = Result<(), ()>;

impl Default for Clipper {
    fn default() -> Self {
        Self::new(0)
    }
}

impl Clipper {
    /// A clipper with the given `IO_*` options.
    pub fn new(init_options: u32) -> Self {
        Self {
            e: Vec::new(),
            minima: Vec::new(),
            current_lm: 0,
            use_full_range: false,
            preserve_collinear: init_options & IO_PRESERVE_COLLINEAR != 0,
            has_open_paths: false,
            outs: Vec::new(),
            op: Vec::new(),
            active_edges: NIL,
            scanbeam: BinaryHeap::new(),
            joins: Vec::new(),
            ghost_joins: Vec::new(),
            intersect_list: Vec::new(),
            clip_type: ClipType::Intersection,
            maxima: Vec::new(),
            sorted_edges: NIL,
            execute_locked: false,
            clip_fill_type: PolyFillType::EvenOdd,
            subj_fill_type: PolyFillType::EvenOdd,
            reverse_output: init_options & IO_REVERSE_SOLUTION != 0,
            using_poly_tree: false,
            strict_simple: init_options & IO_STRICTLY_SIMPLE != 0,
        }
    }

    /// Keep collinear vertices.
    pub fn set_preserve_collinear(&mut self, v: bool) {
        self.preserve_collinear = v;
    }
    /// Reverse result orientation.
    pub fn set_reverse_solution(&mut self, v: bool) {
        self.reverse_output = v;
    }
    /// Produce strictly simple polygons.
    pub fn set_strictly_simple(&mut self, v: bool) {
        self.strict_simple = v;
    }

    #[inline]
    fn is_horizontal(&self, e: usize) -> bool {
        self.e[e].dx == HORIZONTAL
    }

    #[inline]
    fn top_x(&self, e: usize, current_y: CInt) -> CInt {
        top_x(&self.e[e], current_y)
    }

    fn set_dx(e: &mut TEdge) {
        let dy = e.top.y - e.bot.y;
        e.dx = if dy == 0 {
            HORIZONTAL
        } else {
            (e.top.x - e.bot.x) as f64 / dy as f64
        };
    }

    fn init_edge(&mut self, e: usize, e_next: usize, e_prev: usize, pt: IntPoint) {
        self.e[e] = TEdge {
            next: e_next,
            prev: e_prev,
            curr: pt,
            out_idx: UNASSIGNED,
            ..TEdge::default()
        };
    }

    fn init_edge2(&mut self, e: usize, pt: PolyType) {
        let next_curr = self.e[self.e[e].next].curr;
        let ed = &mut self.e[e];
        if ed.curr.y >= next_curr.y {
            ed.bot = ed.curr;
            ed.top = next_curr;
        } else {
            ed.top = ed.curr;
            ed.bot = next_curr;
        }
        Self::set_dx(ed);
        ed.poly_typ = pt;
    }

    fn remove_edge(&mut self, e: usize) -> usize {
        let (p, n) = (self.e[e].prev, self.e[e].next);
        self.e[p].next = n;
        self.e[n].prev = p;
        self.e[e].prev = NIL;
        n
    }

    fn reverse_horizontal(&mut self, e: usize) {
        let ed = &mut self.e[e];
        std::mem::swap(&mut ed.top.x, &mut ed.bot.x);
    }

    fn find_next_loc_min(&self, mut e: usize) -> usize {
        loop {
            while self.e[e].bot != self.e[self.e[e].prev].bot || self.e[e].curr == self.e[e].top {
                e = self.e[e].next;
            }
            if !self.is_horizontal(e) && !self.is_horizontal(self.e[e].prev) {
                break;
            }
            while self.is_horizontal(self.e[e].prev) {
                e = self.e[e].prev;
            }
            let e2 = e;
            while self.is_horizontal(e) {
                e = self.e[e].next;
            }
            if self.e[e].top.y == self.e[self.e[e].prev].bot.y {
                continue;
            }
            if self.e[self.e[e2].prev].bot.x < self.e[e].bot.x {
                e = e2;
            }
            break;
        }
        e
    }

    fn process_bound(&mut self, mut e: usize, next_is_forward: bool) -> usize {
        let mut result = e;
        if self.e[e].out_idx == SKIP {
            if next_is_forward {
                while self.e[e].top.y == self.e[self.e[e].next].bot.y {
                    e = self.e[e].next;
                }
                while e != result && self.is_horizontal(e) {
                    e = self.e[e].prev;
                }
            } else {
                while self.e[e].top.y == self.e[self.e[e].prev].bot.y {
                    e = self.e[e].prev;
                }
                while e != result && self.is_horizontal(e) {
                    e = self.e[e].next;
                }
            }
            if e == result {
                result = if next_is_forward {
                    self.e[e].next
                } else {
                    self.e[e].prev
                };
            } else {
                e = if next_is_forward {
                    self.e[result].next
                } else {
                    self.e[result].prev
                };
                let loc_min = LocalMinimum {
                    y: self.e[e].bot.y,
                    left_bound: NIL,
                    right_bound: e,
                };
                self.e[e].wind_delta = 0;
                result = self.process_bound(e, next_is_forward);
                self.minima.push(loc_min);
            }
            return result;
        }

        if self.is_horizontal(e) {
            let e_start = if next_is_forward {
                self.e[e].prev
            } else {
                self.e[e].next
            };
            if self.is_horizontal(e_start) {
                if self.e[e_start].bot.x != self.e[e].bot.x
                    && self.e[e_start].top.x != self.e[e].bot.x
                {
                    self.reverse_horizontal(e);
                }
            } else if self.e[e_start].bot.x != self.e[e].bot.x {
                self.reverse_horizontal(e);
            }
        }

        let e_start = e;
        if next_is_forward {
            while self.e[result].top.y == self.e[self.e[result].next].bot.y
                && self.e[self.e[result].next].out_idx != SKIP
            {
                result = self.e[result].next;
            }
            if self.is_horizontal(result) && self.e[self.e[result].next].out_idx != SKIP {
                let mut horz = result;
                while self.is_horizontal(self.e[horz].prev) {
                    horz = self.e[horz].prev;
                }
                if self.e[self.e[horz].prev].top.x > self.e[self.e[result].next].top.x {
                    result = self.e[horz].prev;
                }
            }
            while e != result {
                self.e[e].next_in_lml = self.e[e].next;
                if self.is_horizontal(e)
                    && e != e_start
                    && self.e[e].bot.x != self.e[self.e[e].prev].top.x
                {
                    self.reverse_horizontal(e);
                }
                e = self.e[e].next;
            }
            if self.is_horizontal(e)
                && e != e_start
                && self.e[e].bot.x != self.e[self.e[e].prev].top.x
            {
                self.reverse_horizontal(e);
            }
            result = self.e[result].next;
        } else {
            while self.e[result].top.y == self.e[self.e[result].prev].bot.y
                && self.e[self.e[result].prev].out_idx != SKIP
            {
                result = self.e[result].prev;
            }
            if self.is_horizontal(result) && self.e[self.e[result].prev].out_idx != SKIP {
                let mut horz = result;
                while self.is_horizontal(self.e[horz].next) {
                    horz = self.e[horz].next;
                }
                let hn = self.e[self.e[horz].next].top.x;
                let rp = self.e[self.e[result].prev].top.x;
                if hn >= rp {
                    result = self.e[horz].next;
                }
            }
            while e != result {
                self.e[e].next_in_lml = self.e[e].prev;
                if self.is_horizontal(e)
                    && e != e_start
                    && self.e[e].bot.x != self.e[self.e[e].next].top.x
                {
                    self.reverse_horizontal(e);
                }
                e = self.e[e].prev;
            }
            if self.is_horizontal(e)
                && e != e_start
                && self.e[e].bot.x != self.e[self.e[e].next].top.x
            {
                self.reverse_horizontal(e);
            }
            result = self.e[result].prev;
        }
        result
    }

    /// Adds a path; returns `Ok(false)` when it has too few distinct
    /// vertices to contribute.
    pub fn add_path(
        &mut self,
        pg: &Path,
        poly_typ: PolyType,
        closed: bool,
    ) -> Result<bool, ClipperError> {
        if !closed && poly_typ == PolyType::Clip {
            return Err(ClipperError("AddPath: Open paths must be subject."));
        }
        let mut high_i = pg.len() as isize - 1;
        if closed {
            while high_i > 0 && pg[high_i as usize] == pg[0] {
                high_i -= 1;
            }
        }
        while high_i > 0 && pg[high_i as usize] == pg[high_i as usize - 1] {
            high_i -= 1;
        }
        if (closed && high_i < 2) || (!closed && high_i < 1) {
            return Ok(false);
        }
        let high_i = high_i as usize;
        let base = self.e.len();
        self.e.resize(base + high_i + 1, TEdge::default());
        let ed = |i: usize| base + i;

        let r = (|| -> Result<(), ClipperError> {
            self.e[ed(1)].curr = pg[1];
            range_test(pg[0], &mut self.use_full_range)?;
            range_test(pg[high_i], &mut self.use_full_range)?;
            self.init_edge(ed(0), ed(1), ed(high_i), pg[0]);
            self.init_edge(ed(high_i), ed(0), ed(high_i - 1), pg[high_i]);
            let mut i = high_i - 1;
            while i >= 1 {
                range_test(pg[i], &mut self.use_full_range)?;
                self.init_edge(ed(i), ed(i + 1), ed(i - 1), pg[i]);
                i -= 1;
            }
            Ok(())
        })();
        if let Err(err) = r {
            self.e.truncate(base);
            return Err(err);
        }

        let mut e_start = ed(0);
        let mut e = e_start;
        let mut e_loop_stop = e_start;
        loop {
            if self.e[e].curr == self.e[self.e[e].next].curr
                && (closed || self.e[e].next != e_start)
            {
                if e == self.e[e].next {
                    break;
                }
                if e == e_start {
                    e_start = self.e[e].next;
                }
                e = self.remove_edge(e);
                e_loop_stop = e;
                continue;
            }
            if self.e[e].prev == self.e[e].next {
                break;
            } else if closed
                && slopes_equal3(
                    self.e[self.e[e].prev].curr,
                    self.e[e].curr,
                    self.e[self.e[e].next].curr,
                    self.use_full_range,
                )
                && (!self.preserve_collinear
                    || !pt2_is_between_pt1_and_pt3(
                        self.e[self.e[e].prev].curr,
                        self.e[e].curr,
                        self.e[self.e[e].next].curr,
                    ))
            {
                if e == e_start {
                    e_start = self.e[e].next;
                }
                e = self.remove_edge(e);
                e = self.e[e].prev;
                e_loop_stop = e;
                continue;
            }
            e = self.e[e].next;
            if e == e_loop_stop || (!closed && self.e[e].next == e_start) {
                break;
            }
        }

        if (!closed && e == self.e[e].next) || (closed && self.e[e].prev == self.e[e].next) {
            self.e.truncate(base);
            return Ok(false);
        }

        if !closed {
            self.has_open_paths = true;
            let p = self.e[e_start].prev;
            self.e[p].out_idx = SKIP;
        }

        let mut is_flat = true;
        e = e_start;
        loop {
            self.init_edge2(e, poly_typ);
            e = self.e[e].next;
            if is_flat && self.e[e].curr.y != self.e[e_start].curr.y {
                is_flat = false;
            }
            if e == e_start {
                break;
            }
        }

        if is_flat {
            if closed {
                self.e.truncate(base);
                return Ok(false);
            }
            let p = self.e[e].prev;
            self.e[p].out_idx = SKIP;
            let loc_min = LocalMinimum {
                y: self.e[e].bot.y,
                left_bound: NIL,
                right_bound: e,
            };
            self.e[e].side = ES_RIGHT;
            self.e[e].wind_delta = 0;
            loop {
                if self.e[e].bot.x != self.e[self.e[e].prev].top.x {
                    self.reverse_horizontal(e);
                }
                if self.e[self.e[e].next].out_idx == SKIP {
                    break;
                }
                self.e[e].next_in_lml = self.e[e].next;
                e = self.e[e].next;
            }
            self.minima.push(loc_min);
            return Ok(true);
        }

        let mut e_min = NIL;
        if self.e[self.e[e].prev].bot == self.e[self.e[e].prev].top {
            e = self.e[e].next;
        }
        loop {
            e = self.find_next_loc_min(e);
            if e == e_min {
                break;
            } else if e_min == NIL {
                e_min = e;
            }
            let mut loc_min = LocalMinimum {
                y: self.e[e].bot.y,
                left_bound: NIL,
                right_bound: NIL,
            };
            let left_bound_is_forward;
            if self.e[e].dx < self.e[self.e[e].prev].dx {
                loc_min.left_bound = self.e[e].prev;
                loc_min.right_bound = e;
                left_bound_is_forward = false;
            } else {
                loc_min.left_bound = e;
                loc_min.right_bound = self.e[e].prev;
                left_bound_is_forward = true;
            }
            let (lb, rb) = (loc_min.left_bound, loc_min.right_bound);
            if !closed {
                self.e[lb].wind_delta = 0;
            } else if self.e[lb].next == rb {
                self.e[lb].wind_delta = -1;
            } else {
                self.e[lb].wind_delta = 1;
            }
            self.e[rb].wind_delta = -self.e[lb].wind_delta;

            e = self.process_bound(lb, left_bound_is_forward);
            if self.e[e].out_idx == SKIP {
                e = self.process_bound(e, left_bound_is_forward);
            }
            let mut e2 = self.process_bound(rb, !left_bound_is_forward);
            if self.e[e2].out_idx == SKIP {
                e2 = self.process_bound(e2, !left_bound_is_forward);
            }
            if self.e[lb].out_idx == SKIP {
                loc_min.left_bound = NIL;
            } else if self.e[rb].out_idx == SKIP {
                loc_min.right_bound = NIL;
            }
            self.minima.push(loc_min);
            if !left_bound_is_forward {
                e = e2;
            }
        }
        Ok(true)
    }

    /// Adds several paths; true when any was added.
    pub fn add_paths(
        &mut self,
        ppg: &Paths,
        poly_typ: PolyType,
        closed: bool,
    ) -> Result<bool, ClipperError> {
        let mut result = false;
        for p in ppg {
            if self.add_path(p, poly_typ, closed)? {
                result = true;
            }
        }
        Ok(result)
    }

    /// Removes every added path.
    pub fn clear(&mut self) {
        self.minima.clear();
        self.current_lm = 0;
        self.e.clear();
        self.use_full_range = false;
        self.has_open_paths = false;
    }

    fn reset(&mut self) {
        self.current_lm = 0;
        if self.minima.is_empty() {
            return;
        }
        crate::stdsort::sort_by(&mut self.minima, |a, b| b.y < a.y);
        self.scanbeam = BinaryHeap::new();
        for i in 0..self.minima.len() {
            let lm = self.minima[i];
            self.scanbeam.push(lm.y);
            for (e, side) in [(lm.left_bound, ES_LEFT), (lm.right_bound, ES_RIGHT)] {
                if e != NIL {
                    self.e[e].curr = self.e[e].bot;
                    self.e[e].side = side;
                    self.e[e].out_idx = UNASSIGNED;
                }
            }
        }
        self.active_edges = NIL;
        self.current_lm = 0;
    }

    fn pop_local_minima(&mut self, y: CInt) -> Option<LocalMinimum> {
        if self.current_lm == self.minima.len() || self.minima[self.current_lm].y != y {
            return None;
        }
        let lm = self.minima[self.current_lm];
        self.current_lm += 1;
        Some(lm)
    }

    fn local_minima_pending(&self) -> bool {
        self.current_lm != self.minima.len()
    }

    /// Bounds of every added path.
    pub fn get_bounds(&self) -> IntRect {
        let mut result = IntRect::default();
        let Some(first) = self.minima.first() else {
            return result;
        };
        let lb0 = first.left_bound;
        result.left = self.e[lb0].bot.x;
        result.top = self.e[lb0].bot.y;
        result.right = self.e[lb0].bot.x;
        result.bottom = self.e[lb0].bot.y;
        for lm in &self.minima {
            result.bottom = result.bottom.max(self.e[lm.left_bound].bot.y);
            let mut e = lm.left_bound;
            loop {
                let bottom_e = e;
                while self.e[e].next_in_lml != NIL {
                    if self.e[e].bot.x < result.left {
                        result.left = self.e[e].bot.x;
                    }
                    if self.e[e].bot.x > result.right {
                        result.right = self.e[e].bot.x;
                    }
                    e = self.e[e].next_in_lml;
                }
                result.left = result.left.min(self.e[e].bot.x);
                result.right = result.right.max(self.e[e].bot.x);
                result.left = result.left.min(self.e[e].top.x);
                result.right = result.right.max(self.e[e].top.x);
                result.top = result.top.min(self.e[e].top.y);
                if bottom_e == lm.left_bound {
                    e = lm.right_bound;
                } else {
                    break;
                }
            }
        }
        result
    }

    fn pop_scanbeam(&mut self) -> Option<CInt> {
        let y = self.scanbeam.pop()?;
        while self.scanbeam.peek() == Some(&y) {
            self.scanbeam.pop();
        }
        Some(y)
    }

    fn delete_from_ael(&mut self, e: usize) {
        let ael_prev = self.e[e].prev_in_ael;
        let ael_next = self.e[e].next_in_ael;
        if ael_prev == NIL && ael_next == NIL && e != self.active_edges {
            return;
        }
        if ael_prev != NIL {
            self.e[ael_prev].next_in_ael = ael_next;
        } else {
            self.active_edges = ael_next;
        }
        if ael_next != NIL {
            self.e[ael_next].prev_in_ael = ael_prev;
        }
        self.e[e].next_in_ael = NIL;
        self.e[e].prev_in_ael = NIL;
    }

    fn create_out_rec(&mut self) -> usize {
        let idx = self.outs.len();
        self.outs.push(OutRec {
            idx: idx as i32,
            is_hole: false,
            is_open: false,
            first_left: NIL,
            poly_nd: NIL,
            pts: NIL,
            bottom_pt: NIL,
        });
        idx
    }

    fn new_out_pt(&mut self, idx: i32, pt: IntPoint) -> usize {
        let n = self.op.len();
        self.op.push(OutPt {
            idx,
            pt,
            next: n,
            prev: n,
        });
        n
    }

    fn swap_positions_in_ael(&mut self, edge1: usize, edge2: usize) {
        if self.e[edge1].next_in_ael == self.e[edge1].prev_in_ael
            || self.e[edge2].next_in_ael == self.e[edge2].prev_in_ael
        {
            return;
        }
        if self.e[edge1].next_in_ael == edge2 {
            let next = self.e[edge2].next_in_ael;
            if next != NIL {
                self.e[next].prev_in_ael = edge1;
            }
            let prev = self.e[edge1].prev_in_ael;
            if prev != NIL {
                self.e[prev].next_in_ael = edge2;
            }
            self.e[edge2].prev_in_ael = prev;
            self.e[edge2].next_in_ael = edge1;
            self.e[edge1].prev_in_ael = edge2;
            self.e[edge1].next_in_ael = next;
        } else if self.e[edge2].next_in_ael == edge1 {
            let next = self.e[edge1].next_in_ael;
            if next != NIL {
                self.e[next].prev_in_ael = edge2;
            }
            let prev = self.e[edge2].prev_in_ael;
            if prev != NIL {
                self.e[prev].next_in_ael = edge1;
            }
            self.e[edge1].prev_in_ael = prev;
            self.e[edge1].next_in_ael = edge2;
            self.e[edge2].prev_in_ael = edge1;
            self.e[edge2].next_in_ael = next;
        } else {
            let next = self.e[edge1].next_in_ael;
            let prev = self.e[edge1].prev_in_ael;
            self.e[edge1].next_in_ael = self.e[edge2].next_in_ael;
            if self.e[edge1].next_in_ael != NIL {
                let n = self.e[edge1].next_in_ael;
                self.e[n].prev_in_ael = edge1;
            }
            self.e[edge1].prev_in_ael = self.e[edge2].prev_in_ael;
            if self.e[edge1].prev_in_ael != NIL {
                let p = self.e[edge1].prev_in_ael;
                self.e[p].next_in_ael = edge1;
            }
            self.e[edge2].next_in_ael = next;
            if next != NIL {
                self.e[next].prev_in_ael = edge2;
            }
            self.e[edge2].prev_in_ael = prev;
            if prev != NIL {
                self.e[prev].next_in_ael = edge2;
            }
        }
        if self.e[edge1].prev_in_ael == NIL {
            self.active_edges = edge1;
        } else if self.e[edge2].prev_in_ael == NIL {
            self.active_edges = edge2;
        }
    }

    fn update_edge_into_ael(&mut self, e: &mut usize) -> Fail {
        let cur = *e;
        let nl = self.e[cur].next_in_lml;
        if nl == NIL {
            return Err(());
        }
        self.e[nl].out_idx = self.e[cur].out_idx;
        let ael_prev = self.e[cur].prev_in_ael;
        let ael_next = self.e[cur].next_in_ael;
        if ael_prev != NIL {
            self.e[ael_prev].next_in_ael = nl;
        } else {
            self.active_edges = nl;
        }
        if ael_next != NIL {
            self.e[ael_next].prev_in_ael = nl;
        }
        self.e[nl].side = self.e[cur].side;
        self.e[nl].wind_delta = self.e[cur].wind_delta;
        self.e[nl].wind_cnt = self.e[cur].wind_cnt;
        self.e[nl].wind_cnt2 = self.e[cur].wind_cnt2;
        *e = nl;
        self.e[nl].curr = self.e[nl].bot;
        self.e[nl].prev_in_ael = ael_prev;
        self.e[nl].next_in_ael = ael_next;
        if !self.is_horizontal(nl) {
            self.scanbeam.push(self.e[nl].top.y);
        }
        Ok(())
    }

    /// Runs a clip into flat paths. Fails on open paths (use
    /// [`Clipper::execute_tree`]).
    pub fn execute(
        &mut self,
        clip_type: ClipType,
        subj_fill_type: PolyFillType,
        clip_fill_type: PolyFillType,
    ) -> Result<Option<Paths>, ClipperError> {
        if self.execute_locked {
            return Ok(None);
        }
        if self.has_open_paths {
            return Err(ClipperError(
                "Error: PolyTree struct is needed for open path clipping.",
            ));
        }
        self.execute_locked = true;
        self.subj_fill_type = subj_fill_type;
        self.clip_fill_type = clip_fill_type;
        self.clip_type = clip_type;
        self.using_poly_tree = false;
        let succeeded = self.execute_internal();
        let result = if succeeded {
            Some(self.build_result())
        } else {
            None
        };
        self.dispose_all_out_recs();
        self.execute_locked = false;
        Ok(result)
    }

    /// Runs a clip into a [`PolyTree`] (needed for open paths).
    pub fn execute_tree(
        &mut self,
        clip_type: ClipType,
        subj_fill_type: PolyFillType,
        clip_fill_type: PolyFillType,
    ) -> Option<PolyTree> {
        if self.execute_locked {
            return None;
        }
        self.execute_locked = true;
        self.subj_fill_type = subj_fill_type;
        self.clip_fill_type = clip_fill_type;
        self.clip_type = clip_type;
        self.using_poly_tree = true;
        let succeeded = self.execute_internal();
        let result = if succeeded {
            Some(self.build_result2())
        } else {
            None
        };
        self.dispose_all_out_recs();
        self.execute_locked = false;
        result
    }

    fn dispose_all_out_recs(&mut self) {
        self.outs.clear();
        self.op.clear();
    }

    fn fix_hole_linkage(&mut self, outrec: usize) {
        let fl = self.outs[outrec].first_left;
        if fl == NIL
            || (self.outs[outrec].is_hole != self.outs[fl].is_hole && self.outs[fl].pts != NIL)
        {
            return;
        }
        let mut orfl = fl;
        while orfl != NIL
            && (self.outs[orfl].is_hole == self.outs[outrec].is_hole || self.outs[orfl].pts == NIL)
        {
            orfl = self.outs[orfl].first_left;
        }
        self.outs[outrec].first_left = orfl;
    }

    fn execute_internal(&mut self) -> bool {
        // A failure inside the scan (a C++ exception) counts as "not
        // succeeded".
        let succeeded = self.execute_scan().unwrap_or(false);
        if succeeded {
            for i in 0..self.outs.len() {
                let o = self.outs[i];
                if o.pts == NIL || o.is_open {
                    continue;
                }
                if (o.is_hole ^ self.reverse_output) == (self.area_outrec(i) > 0.0) {
                    self.reverse_poly_pt_links(o.pts);
                }
            }
            if !self.joins.is_empty() {
                self.join_common_edges();
            }
            for i in 0..self.outs.len() {
                if self.outs[i].pts == NIL {
                    continue;
                }
                if self.outs[i].is_open {
                    self.fixup_out_polyline(i);
                } else {
                    self.fixup_out_polygon(i);
                }
            }
            if self.strict_simple {
                self.do_simple_polygons();
            }
        }
        self.joins.clear();
        self.ghost_joins.clear();
        succeeded
    }

    /// The scan-beam loop of `ExecuteInternal` (its `try` block).
    fn execute_scan(&mut self) -> Result<bool, ()> {
        self.reset();
        self.maxima.clear();
        self.sorted_edges = NIL;
        let Some(mut bot_y) = self.pop_scanbeam() else {
            return Ok(false);
        };
        self.insert_local_minima_into_ael(bot_y)?;
        loop {
            let top_y = match self.pop_scanbeam() {
                Some(y) => y,
                None => {
                    if !self.local_minima_pending() {
                        break;
                    }
                    // `PopScanbeam` failed: the C++ code then uses an
                    // unassigned `topY`; it only happens with pending local
                    // minima, whose Y the scanbeam always holds, so this
                    // branch cannot be reached.
                    break;
                }
            };
            self.process_horizontals()?;
            self.ghost_joins.clear();
            if !self.process_intersections(top_y)? {
                return Ok(false);
            }
            self.process_edges_at_top_of_scanbeam(top_y)?;
            bot_y = top_y;
            self.insert_local_minima_into_ael(bot_y)?;
        }
        Ok(true)
    }

    fn is_even_odd_fill_type(&self, e: usize) -> bool {
        if self.e[e].poly_typ == PolyType::Subject {
            self.subj_fill_type == PolyFillType::EvenOdd
        } else {
            self.clip_fill_type == PolyFillType::EvenOdd
        }
    }

    fn is_even_odd_alt_fill_type(&self, e: usize) -> bool {
        if self.e[e].poly_typ == PolyType::Subject {
            self.clip_fill_type == PolyFillType::EvenOdd
        } else {
            self.subj_fill_type == PolyFillType::EvenOdd
        }
    }

    fn set_winding_count(&mut self, edge: usize) {
        let mut e = self.e[edge].prev_in_ael;
        while e != NIL && (self.e[e].poly_typ != self.e[edge].poly_typ || self.e[e].wind_delta == 0)
        {
            e = self.e[e].prev_in_ael;
        }
        if e == NIL {
            if self.e[edge].wind_delta == 0 {
                let pft = if self.e[edge].poly_typ == PolyType::Subject {
                    self.subj_fill_type
                } else {
                    self.clip_fill_type
                };
                self.e[edge].wind_cnt = if pft == PolyFillType::Negative { -1 } else { 1 };
            } else {
                self.e[edge].wind_cnt = self.e[edge].wind_delta;
            }
            self.e[edge].wind_cnt2 = 0;
            e = self.active_edges;
        } else if self.e[edge].wind_delta == 0 && self.clip_type != ClipType::Union {
            self.e[edge].wind_cnt = 1;
            self.e[edge].wind_cnt2 = self.e[e].wind_cnt2;
            e = self.e[e].next_in_ael;
        } else if self.is_even_odd_fill_type(edge) {
            if self.e[edge].wind_delta == 0 {
                let mut inside = true;
                let mut e2 = self.e[e].prev_in_ael;
                while e2 != NIL {
                    if self.e[e2].poly_typ == self.e[e].poly_typ && self.e[e2].wind_delta != 0 {
                        inside = !inside;
                    }
                    e2 = self.e[e2].prev_in_ael;
                }
                self.e[edge].wind_cnt = if inside { 0 } else { 1 };
            } else {
                self.e[edge].wind_cnt = self.e[edge].wind_delta;
            }
            self.e[edge].wind_cnt2 = self.e[e].wind_cnt2;
            e = self.e[e].next_in_ael;
        } else {
            let (ewc, ewd) = (self.e[e].wind_cnt, self.e[e].wind_delta);
            let edwd = self.e[edge].wind_delta;
            if ewc * ewd < 0 {
                if ewc.abs() > 1 {
                    self.e[edge].wind_cnt = if ewd * edwd < 0 { ewc } else { ewc + edwd };
                } else {
                    self.e[edge].wind_cnt = if edwd == 0 { 1 } else { edwd };
                }
            } else if edwd == 0 {
                self.e[edge].wind_cnt = if ewc < 0 { ewc - 1 } else { ewc + 1 };
            } else if ewd * edwd < 0 {
                self.e[edge].wind_cnt = ewc;
            } else {
                self.e[edge].wind_cnt = ewc + edwd;
            }
            self.e[edge].wind_cnt2 = self.e[e].wind_cnt2;
            e = self.e[e].next_in_ael;
        }

        if self.is_even_odd_alt_fill_type(edge) {
            while e != edge {
                if self.e[e].wind_delta != 0 {
                    self.e[edge].wind_cnt2 = if self.e[edge].wind_cnt2 == 0 { 1 } else { 0 };
                }
                e = self.e[e].next_in_ael;
            }
        } else {
            while e != edge {
                self.e[edge].wind_cnt2 += self.e[e].wind_delta;
                e = self.e[e].next_in_ael;
            }
        }
    }

    fn fill_types(&self, e: usize) -> (PolyFillType, PolyFillType) {
        if self.e[e].poly_typ == PolyType::Subject {
            (self.subj_fill_type, self.clip_fill_type)
        } else {
            (self.clip_fill_type, self.subj_fill_type)
        }
    }

    fn is_contributing(&self, edge: usize) -> bool {
        let (pft, pft2) = self.fill_types(edge);
        let ed = &self.e[edge];
        match pft {
            PolyFillType::EvenOdd => {
                if ed.wind_delta == 0 && ed.wind_cnt != 1 {
                    return false;
                }
            }
            PolyFillType::NonZero => {
                if ed.wind_cnt.abs() != 1 {
                    return false;
                }
            }
            PolyFillType::Positive => {
                if ed.wind_cnt != 1 {
                    return false;
                }
            }
            PolyFillType::Negative => {
                if ed.wind_cnt != -1 {
                    return false;
                }
            }
        }
        let outside = |w2: i32| match pft2 {
            PolyFillType::EvenOdd | PolyFillType::NonZero => w2 == 0,
            PolyFillType::Positive => w2 <= 0,
            PolyFillType::Negative => w2 >= 0,
        };
        let inside = |w2: i32| match pft2 {
            PolyFillType::EvenOdd | PolyFillType::NonZero => w2 != 0,
            PolyFillType::Positive => w2 > 0,
            PolyFillType::Negative => w2 < 0,
        };
        match self.clip_type {
            ClipType::Intersection => inside(ed.wind_cnt2),
            ClipType::Union => outside(ed.wind_cnt2),
            ClipType::Difference => {
                if ed.poly_typ == PolyType::Subject {
                    outside(ed.wind_cnt2)
                } else {
                    inside(ed.wind_cnt2)
                }
            }
            ClipType::Xor => {
                if ed.wind_delta == 0 {
                    outside(ed.wind_cnt2)
                } else {
                    true
                }
            }
        }
    }

    fn add_local_min_poly(&mut self, e1: usize, e2: usize, pt: IntPoint) -> usize {
        let result;
        let e;
        let prev_e;
        if self.is_horizontal(e2) || self.e[e1].dx > self.e[e2].dx {
            result = self.add_out_pt(e1, pt);
            self.e[e2].out_idx = self.e[e1].out_idx;
            self.e[e1].side = ES_LEFT;
            self.e[e2].side = ES_RIGHT;
            e = e1;
            prev_e = if self.e[e].prev_in_ael == e2 {
                self.e[e2].prev_in_ael
            } else {
                self.e[e].prev_in_ael
            };
        } else {
            result = self.add_out_pt(e2, pt);
            self.e[e1].out_idx = self.e[e2].out_idx;
            self.e[e1].side = ES_RIGHT;
            self.e[e2].side = ES_LEFT;
            e = e2;
            prev_e = if self.e[e].prev_in_ael == e1 {
                self.e[e1].prev_in_ael
            } else {
                self.e[e].prev_in_ael
            };
        }
        if prev_e != NIL
            && self.e[prev_e].out_idx >= 0
            && self.e[prev_e].top.y < pt.y
            && self.e[e].top.y < pt.y
        {
            let x_prev = self.top_x(prev_e, pt.y);
            let x_e = self.top_x(e, pt.y);
            if x_prev == x_e
                && self.e[e].wind_delta != 0
                && self.e[prev_e].wind_delta != 0
                && slopes_equal4(
                    IntPoint::new(x_prev, pt.y),
                    self.e[prev_e].top,
                    IntPoint::new(x_e, pt.y),
                    self.e[e].top,
                    self.use_full_range,
                )
            {
                let out_pt = self.add_out_pt(prev_e, pt);
                let top = self.e[e].top;
                self.add_join(result, out_pt, top);
            }
        }
        result
    }

    fn add_local_max_poly(&mut self, e1: usize, e2: usize, pt: IntPoint) {
        self.add_out_pt(e1, pt);
        if self.e[e2].wind_delta == 0 {
            self.add_out_pt(e2, pt);
        }
        if self.e[e1].out_idx == self.e[e2].out_idx {
            self.e[e1].out_idx = UNASSIGNED;
            self.e[e2].out_idx = UNASSIGNED;
        } else if self.e[e1].out_idx < self.e[e2].out_idx {
            self.append_polygon(e1, e2);
        } else {
            self.append_polygon(e2, e1);
        }
    }

    fn add_edge_to_sel(&mut self, edge: usize) {
        if self.sorted_edges == NIL {
            self.sorted_edges = edge;
            self.e[edge].prev_in_sel = NIL;
            self.e[edge].next_in_sel = NIL;
        } else {
            self.e[edge].next_in_sel = self.sorted_edges;
            self.e[edge].prev_in_sel = NIL;
            let s = self.sorted_edges;
            self.e[s].prev_in_sel = edge;
            self.sorted_edges = edge;
        }
    }

    fn pop_edge_from_sel(&mut self) -> Option<usize> {
        if self.sorted_edges == NIL {
            return None;
        }
        let edge = self.sorted_edges;
        self.delete_from_sel(edge);
        Some(edge)
    }

    fn copy_ael_to_sel(&mut self) {
        let mut e = self.active_edges;
        self.sorted_edges = e;
        while e != NIL {
            self.e[e].prev_in_sel = self.e[e].prev_in_ael;
            self.e[e].next_in_sel = self.e[e].next_in_ael;
            e = self.e[e].next_in_ael;
        }
    }

    fn add_join(&mut self, op1: usize, op2: usize, off_pt: IntPoint) {
        self.joins.push(Join {
            out_pt1: op1,
            out_pt2: op2,
            off_pt,
        });
    }

    fn add_ghost_join(&mut self, op: usize, off_pt: IntPoint) {
        self.ghost_joins.push(Join {
            out_pt1: op,
            out_pt2: NIL,
            off_pt,
        });
    }

    fn insert_local_minima_into_ael(&mut self, bot_y: CInt) -> Fail {
        while let Some(lm) = self.pop_local_minima(bot_y) {
            let lb = lm.left_bound;
            let rb = lm.right_bound;
            let mut op1 = NIL;
            if lb == NIL {
                self.insert_edge_into_ael(rb, NIL);
                self.set_winding_count(rb);
                if self.is_contributing(rb) {
                    let b = self.e[rb].bot;
                    op1 = self.add_out_pt(rb, b);
                }
            } else if rb == NIL {
                self.insert_edge_into_ael(lb, NIL);
                self.set_winding_count(lb);
                if self.is_contributing(lb) {
                    let b = self.e[lb].bot;
                    op1 = self.add_out_pt(lb, b);
                }
                self.scanbeam.push(self.e[lb].top.y);
            } else {
                self.insert_edge_into_ael(lb, NIL);
                self.insert_edge_into_ael(rb, lb);
                self.set_winding_count(lb);
                self.e[rb].wind_cnt = self.e[lb].wind_cnt;
                self.e[rb].wind_cnt2 = self.e[lb].wind_cnt2;
                if self.is_contributing(lb) {
                    let b = self.e[lb].bot;
                    op1 = self.add_local_min_poly(lb, rb, b);
                }
                self.scanbeam.push(self.e[lb].top.y);
            }

            if rb != NIL {
                if self.is_horizontal(rb) {
                    self.add_edge_to_sel(rb);
                    let nl = self.e[rb].next_in_lml;
                    if nl != NIL {
                        self.scanbeam.push(self.e[nl].top.y);
                    }
                } else {
                    self.scanbeam.push(self.e[rb].top.y);
                }
            }

            if lb == NIL || rb == NIL {
                continue;
            }

            if op1 != NIL
                && self.is_horizontal(rb)
                && !self.ghost_joins.is_empty()
                && self.e[rb].wind_delta != 0
            {
                for i in 0..self.ghost_joins.len() {
                    let jr = self.ghost_joins[i];
                    if horz_segments_overlap(
                        self.op[jr.out_pt1].pt.x,
                        jr.off_pt.x,
                        self.e[rb].bot.x,
                        self.e[rb].top.x,
                    ) {
                        self.add_join(jr.out_pt1, op1, jr.off_pt);
                    }
                }
            }

            let lbp = self.e[lb].prev_in_ael;
            if self.e[lb].out_idx >= 0
                && lbp != NIL
                && self.e[lbp].curr.x == self.e[lb].bot.x
                && self.e[lbp].out_idx >= 0
                && slopes_equal4(
                    self.e[lbp].bot,
                    self.e[lbp].top,
                    self.e[lb].curr,
                    self.e[lb].top,
                    self.use_full_range,
                )
                && self.e[lb].wind_delta != 0
                && self.e[lbp].wind_delta != 0
            {
                let b = self.e[lb].bot;
                let op2 = self.add_out_pt(lbp, b);
                let t = self.e[lb].top;
                self.add_join(op1, op2, t);
            }

            if self.e[lb].next_in_ael != rb {
                let rbp = self.e[rb].prev_in_ael;
                if self.e[rb].out_idx >= 0
                    && self.e[rbp].out_idx >= 0
                    && slopes_equal4(
                        self.e[rbp].curr,
                        self.e[rbp].top,
                        self.e[rb].curr,
                        self.e[rb].top,
                        self.use_full_range,
                    )
                    && self.e[rb].wind_delta != 0
                    && self.e[rbp].wind_delta != 0
                {
                    let b = self.e[rb].bot;
                    let op2 = self.add_out_pt(rbp, b);
                    let t = self.e[rb].top;
                    self.add_join(op1, op2, t);
                }
                let mut e = self.e[lb].next_in_ael;
                if e != NIL {
                    while e != rb {
                        let c = self.e[lb].curr;
                        self.intersect_edges(rb, e, c);
                        e = self.e[e].next_in_ael;
                    }
                }
            }
        }
        Ok(())
    }

    fn delete_from_sel(&mut self, e: usize) {
        let sel_prev = self.e[e].prev_in_sel;
        let sel_next = self.e[e].next_in_sel;
        if sel_prev == NIL && sel_next == NIL && e != self.sorted_edges {
            return;
        }
        if sel_prev != NIL {
            self.e[sel_prev].next_in_sel = sel_next;
        } else {
            self.sorted_edges = sel_next;
        }
        if sel_next != NIL {
            self.e[sel_next].prev_in_sel = sel_prev;
        }
        self.e[e].next_in_sel = NIL;
        self.e[e].prev_in_sel = NIL;
    }

    fn intersect_edges(&mut self, e1: usize, e2: usize, pt: IntPoint) {
        let e1_contributing = self.e[e1].out_idx >= 0;
        let e2_contributing = self.e[e2].out_idx >= 0;

        let (w1, w2) = (self.e[e1].wind_delta, self.e[e2].wind_delta);
        if w1 == 0 || w2 == 0 {
            if w1 == 0 && w2 == 0 {
                return;
            } else if self.e[e1].poly_typ == self.e[e2].poly_typ
                && w1 != w2
                && self.clip_type == ClipType::Union
            {
                if w1 == 0 {
                    if e2_contributing {
                        self.add_out_pt(e1, pt);
                        if e1_contributing {
                            self.e[e1].out_idx = UNASSIGNED;
                        }
                    }
                } else if e1_contributing {
                    self.add_out_pt(e2, pt);
                    if e2_contributing {
                        self.e[e2].out_idx = UNASSIGNED;
                    }
                }
            } else if self.e[e1].poly_typ != self.e[e2].poly_typ {
                if w1 == 0
                    && self.e[e2].wind_cnt.abs() == 1
                    && (self.clip_type != ClipType::Union || self.e[e2].wind_cnt2 == 0)
                {
                    self.add_out_pt(e1, pt);
                    if e1_contributing {
                        self.e[e1].out_idx = UNASSIGNED;
                    }
                } else if w2 == 0
                    && self.e[e1].wind_cnt.abs() == 1
                    && (self.clip_type != ClipType::Union || self.e[e1].wind_cnt2 == 0)
                {
                    self.add_out_pt(e2, pt);
                    if e2_contributing {
                        self.e[e2].out_idx = UNASSIGNED;
                    }
                }
            }
            return;
        }

        if self.e[e1].poly_typ == self.e[e2].poly_typ {
            if self.is_even_odd_fill_type(e1) {
                let old = self.e[e1].wind_cnt;
                self.e[e1].wind_cnt = self.e[e2].wind_cnt;
                self.e[e2].wind_cnt = old;
            } else {
                if self.e[e1].wind_cnt + self.e[e2].wind_delta == 0 {
                    self.e[e1].wind_cnt = -self.e[e1].wind_cnt;
                } else {
                    self.e[e1].wind_cnt += self.e[e2].wind_delta;
                }
                if self.e[e2].wind_cnt - self.e[e1].wind_delta == 0 {
                    self.e[e2].wind_cnt = -self.e[e2].wind_cnt;
                } else {
                    self.e[e2].wind_cnt -= self.e[e1].wind_delta;
                }
            }
        } else {
            if !self.is_even_odd_fill_type(e2) {
                self.e[e1].wind_cnt2 += self.e[e2].wind_delta;
            } else {
                self.e[e1].wind_cnt2 = if self.e[e1].wind_cnt2 == 0 { 1 } else { 0 };
            }
            if !self.is_even_odd_fill_type(e1) {
                self.e[e2].wind_cnt2 -= self.e[e1].wind_delta;
            } else {
                self.e[e2].wind_cnt2 = if self.e[e2].wind_cnt2 == 0 { 1 } else { 0 };
            }
        }

        let (e1_fill, e1_fill2) = self.fill_types(e1);
        let (e2_fill, e2_fill2) = self.fill_types(e2);
        let wc = |ft: PolyFillType, w: i32| -> i64 {
            match ft {
                PolyFillType::Positive => w as i64,
                PolyFillType::Negative => -(w as i64),
                _ => (w as i64).abs(),
            }
        };
        let e1_wc = wc(e1_fill, self.e[e1].wind_cnt);
        let e2_wc = wc(e2_fill, self.e[e2].wind_cnt);

        if e1_contributing && e2_contributing {
            if (e1_wc != 0 && e1_wc != 1)
                || (e2_wc != 0 && e2_wc != 1)
                || (self.e[e1].poly_typ != self.e[e2].poly_typ && self.clip_type != ClipType::Xor)
            {
                self.add_local_max_poly(e1, e2, pt);
            } else {
                self.add_out_pt(e1, pt);
                self.add_out_pt(e2, pt);
                self.swap_sides(e1, e2);
                self.swap_poly_indexes(e1, e2);
            }
        } else if e1_contributing {
            if e2_wc == 0 || e2_wc == 1 {
                self.add_out_pt(e1, pt);
                self.swap_sides(e1, e2);
                self.swap_poly_indexes(e1, e2);
            }
        } else if e2_contributing {
            if e1_wc == 0 || e1_wc == 1 {
                self.add_out_pt(e2, pt);
                self.swap_sides(e1, e2);
                self.swap_poly_indexes(e1, e2);
            }
        } else if (e1_wc == 0 || e1_wc == 1) && (e2_wc == 0 || e2_wc == 1) {
            let e1_wc2 = wc(e1_fill2, self.e[e1].wind_cnt2);
            let e2_wc2 = wc(e2_fill2, self.e[e2].wind_cnt2);
            if self.e[e1].poly_typ != self.e[e2].poly_typ {
                self.add_local_min_poly(e1, e2, pt);
            } else if e1_wc == 1 && e2_wc == 1 {
                match self.clip_type {
                    ClipType::Intersection => {
                        if e1_wc2 > 0 && e2_wc2 > 0 {
                            self.add_local_min_poly(e1, e2, pt);
                        }
                    }
                    ClipType::Union => {
                        if e1_wc2 <= 0 && e2_wc2 <= 0 {
                            self.add_local_min_poly(e1, e2, pt);
                        }
                    }
                    ClipType::Difference => {
                        let pt1 = self.e[e1].poly_typ;
                        if (pt1 == PolyType::Clip && e1_wc2 > 0 && e2_wc2 > 0)
                            || (pt1 == PolyType::Subject && e1_wc2 <= 0 && e2_wc2 <= 0)
                        {
                            self.add_local_min_poly(e1, e2, pt);
                        }
                    }
                    ClipType::Xor => {
                        self.add_local_min_poly(e1, e2, pt);
                    }
                }
            } else {
                self.swap_sides(e1, e2);
            }
        }
    }

    fn swap_sides(&mut self, e1: usize, e2: usize) {
        let s = self.e[e1].side;
        self.e[e1].side = self.e[e2].side;
        self.e[e2].side = s;
    }

    fn swap_poly_indexes(&mut self, e1: usize, e2: usize) {
        let o = self.e[e1].out_idx;
        self.e[e1].out_idx = self.e[e2].out_idx;
        self.e[e2].out_idx = o;
    }

    fn set_hole_state(&mut self, e: usize, outrec: usize) {
        let mut e2 = self.e[e].prev_in_ael;
        let mut e_tmp = NIL;
        while e2 != NIL {
            if self.e[e2].out_idx >= 0 && self.e[e2].wind_delta != 0 {
                if e_tmp == NIL {
                    e_tmp = e2;
                } else if self.e[e_tmp].out_idx == self.e[e2].out_idx {
                    e_tmp = NIL;
                }
            }
            e2 = self.e[e2].prev_in_ael;
        }
        if e_tmp == NIL {
            self.outs[outrec].first_left = NIL;
            self.outs[outrec].is_hole = false;
        } else {
            let fl = self.e[e_tmp].out_idx as usize;
            self.outs[outrec].first_left = fl;
            self.outs[outrec].is_hole = !self.outs[fl].is_hole;
        }
    }

    fn get_lowermost_rec(&mut self, out_rec1: usize, out_rec2: usize) -> usize {
        if self.outs[out_rec1].bottom_pt == NIL {
            self.outs[out_rec1].bottom_pt = self.get_bottom_pt(self.outs[out_rec1].pts);
        }
        if self.outs[out_rec2].bottom_pt == NIL {
            self.outs[out_rec2].bottom_pt = self.get_bottom_pt(self.outs[out_rec2].pts);
        }
        let op1 = self.outs[out_rec1].bottom_pt;
        let op2 = self.outs[out_rec2].bottom_pt;
        let (p1, p2) = (self.op[op1].pt, self.op[op2].pt);
        if p1.y > p2.y {
            out_rec1
        } else if p1.y < p2.y {
            out_rec2
        } else if p1.x < p2.x {
            out_rec1
        } else if p1.x > p2.x {
            out_rec2
        } else if self.op[op1].next == op1 {
            out_rec2
        } else if self.op[op2].next == op2 {
            out_rec1
        } else if self.first_is_bottom_pt(op1, op2) {
            out_rec1
        } else {
            out_rec2
        }
    }

    fn out_rec1_right_of_out_rec2(&self, mut out_rec1: usize, out_rec2: usize) -> bool {
        loop {
            out_rec1 = self.outs[out_rec1].first_left;
            if out_rec1 == out_rec2 {
                return true;
            }
            if out_rec1 == NIL {
                return false;
            }
        }
    }

    fn get_out_rec(&self, idx: i32) -> usize {
        let mut outrec = idx as usize;
        while outrec != self.outs[outrec].idx as usize {
            outrec = self.outs[outrec].idx as usize;
        }
        outrec
    }

    fn append_polygon(&mut self, e1: usize, e2: usize) {
        let out_rec1 = self.e[e1].out_idx as usize;
        let out_rec2 = self.e[e2].out_idx as usize;
        let hole_state_rec = if self.out_rec1_right_of_out_rec2(out_rec1, out_rec2) {
            out_rec2
        } else if self.out_rec1_right_of_out_rec2(out_rec2, out_rec1) {
            out_rec1
        } else {
            self.get_lowermost_rec(out_rec1, out_rec2)
        };

        let p1_lft = self.outs[out_rec1].pts;
        let p1_rt = self.op[p1_lft].prev;
        let p2_lft = self.outs[out_rec2].pts;
        let p2_rt = self.op[p2_lft].prev;

        if self.e[e1].side == ES_LEFT {
            if self.e[e2].side == ES_LEFT {
                self.reverse_poly_pt_links(p2_lft);
                self.op[p2_lft].next = p1_lft;
                self.op[p1_lft].prev = p2_lft;
                self.op[p1_rt].next = p2_rt;
                self.op[p2_rt].prev = p1_rt;
                self.outs[out_rec1].pts = p2_rt;
            } else {
                self.op[p2_rt].next = p1_lft;
                self.op[p1_lft].prev = p2_rt;
                self.op[p2_lft].prev = p1_rt;
                self.op[p1_rt].next = p2_lft;
                self.outs[out_rec1].pts = p2_lft;
            }
        } else if self.e[e2].side == ES_RIGHT {
            self.reverse_poly_pt_links(p2_lft);
            self.op[p1_rt].next = p2_rt;
            self.op[p2_rt].prev = p1_rt;
            self.op[p2_lft].next = p1_lft;
            self.op[p1_lft].prev = p2_lft;
        } else {
            self.op[p1_rt].next = p2_lft;
            self.op[p2_lft].prev = p1_rt;
            self.op[p1_lft].prev = p2_rt;
            self.op[p2_rt].next = p1_lft;
        }

        self.outs[out_rec1].bottom_pt = NIL;
        if hole_state_rec == out_rec2 {
            if self.outs[out_rec2].first_left != out_rec1 {
                self.outs[out_rec1].first_left = self.outs[out_rec2].first_left;
            }
            self.outs[out_rec1].is_hole = self.outs[out_rec2].is_hole;
        }
        self.outs[out_rec2].pts = NIL;
        self.outs[out_rec2].bottom_pt = NIL;
        self.outs[out_rec2].first_left = out_rec1;

        let ok_idx = self.e[e1].out_idx;
        let obsolete_idx = self.e[e2].out_idx;
        self.e[e1].out_idx = UNASSIGNED;
        self.e[e2].out_idx = UNASSIGNED;

        let mut e = self.active_edges;
        while e != NIL {
            if self.e[e].out_idx == obsolete_idx {
                self.e[e].out_idx = ok_idx;
                self.e[e].side = self.e[e1].side;
                break;
            }
            e = self.e[e].next_in_ael;
        }
        self.outs[out_rec2].idx = self.outs[out_rec1].idx;
    }

    fn add_out_pt(&mut self, e: usize, pt: IntPoint) -> usize {
        if self.e[e].out_idx < 0 {
            let out_rec = self.create_out_rec();
            self.outs[out_rec].is_open = self.e[e].wind_delta == 0;
            let idx = self.outs[out_rec].idx;
            let new_op = self.new_out_pt(idx, pt);
            self.outs[out_rec].pts = new_op;
            if !self.outs[out_rec].is_open {
                self.set_hole_state(e, out_rec);
            }
            self.e[e].out_idx = idx;
            new_op
        } else {
            let out_rec = self.e[e].out_idx as usize;
            let op = self.outs[out_rec].pts;
            let to_front = self.e[e].side == ES_LEFT;
            if to_front && pt == self.op[op].pt {
                return op;
            } else if !to_front && pt == self.op[self.op[op].prev].pt {
                return self.op[op].prev;
            }
            let idx = self.outs[out_rec].idx;
            let new_op = self.new_out_pt(idx, pt);
            let op_prev = self.op[op].prev;
            self.op[new_op].next = op;
            self.op[new_op].prev = op_prev;
            self.op[op_prev].next = new_op;
            self.op[op].prev = new_op;
            if to_front {
                self.outs[out_rec].pts = new_op;
            }
            new_op
        }
    }

    fn get_last_out_pt(&self, e: usize) -> usize {
        let out_rec = self.e[e].out_idx as usize;
        if self.e[e].side == ES_LEFT {
            self.outs[out_rec].pts
        } else {
            self.op[self.outs[out_rec].pts].prev
        }
    }

    fn process_horizontals(&mut self) -> Fail {
        while let Some(horz_edge) = self.pop_edge_from_sel() {
            self.process_horizontal(horz_edge)?;
        }
        Ok(())
    }

    fn get_maxima_pair(&self, e: usize) -> usize {
        let (n, p) = (self.e[e].next, self.e[e].prev);
        if self.e[n].top == self.e[e].top && self.e[n].next_in_lml == NIL {
            n
        } else if self.e[p].top == self.e[e].top && self.e[p].next_in_lml == NIL {
            p
        } else {
            NIL
        }
    }

    fn get_maxima_pair_ex(&self, e: usize) -> usize {
        let result = self.get_maxima_pair(e);
        if result != NIL
            && (self.e[result].out_idx == SKIP
                || (self.e[result].next_in_ael == self.e[result].prev_in_ael
                    && !self.is_horizontal(result)))
        {
            return NIL;
        }
        result
    }

    fn swap_positions_in_sel(&mut self, edge1: usize, edge2: usize) {
        if self.e[edge1].next_in_sel == NIL && self.e[edge1].prev_in_sel == NIL {
            return;
        }
        if self.e[edge2].next_in_sel == NIL && self.e[edge2].prev_in_sel == NIL {
            return;
        }
        if self.e[edge1].next_in_sel == edge2 {
            let next = self.e[edge2].next_in_sel;
            if next != NIL {
                self.e[next].prev_in_sel = edge1;
            }
            let prev = self.e[edge1].prev_in_sel;
            if prev != NIL {
                self.e[prev].next_in_sel = edge2;
            }
            self.e[edge2].prev_in_sel = prev;
            self.e[edge2].next_in_sel = edge1;
            self.e[edge1].prev_in_sel = edge2;
            self.e[edge1].next_in_sel = next;
        } else if self.e[edge2].next_in_sel == edge1 {
            let next = self.e[edge1].next_in_sel;
            if next != NIL {
                self.e[next].prev_in_sel = edge2;
            }
            let prev = self.e[edge2].prev_in_sel;
            if prev != NIL {
                self.e[prev].next_in_sel = edge1;
            }
            self.e[edge1].prev_in_sel = prev;
            self.e[edge1].next_in_sel = edge2;
            self.e[edge2].prev_in_sel = edge1;
            self.e[edge2].next_in_sel = next;
        } else {
            let next = self.e[edge1].next_in_sel;
            let prev = self.e[edge1].prev_in_sel;
            self.e[edge1].next_in_sel = self.e[edge2].next_in_sel;
            let n1 = self.e[edge1].next_in_sel;
            if n1 != NIL {
                self.e[n1].prev_in_sel = edge1;
            }
            self.e[edge1].prev_in_sel = self.e[edge2].prev_in_sel;
            let p1 = self.e[edge1].prev_in_sel;
            if p1 != NIL {
                self.e[p1].next_in_sel = edge1;
            }
            self.e[edge2].next_in_sel = next;
            if next != NIL {
                self.e[next].prev_in_sel = edge2;
            }
            self.e[edge2].prev_in_sel = prev;
            if prev != NIL {
                self.e[prev].next_in_sel = edge2;
            }
        }
        if self.e[edge1].prev_in_sel == NIL {
            self.sorted_edges = edge1;
        } else if self.e[edge2].prev_in_sel == NIL {
            self.sorted_edges = edge2;
        }
    }

    #[inline]
    fn get_next_in_ael(&self, e: usize, left_to_right: bool) -> usize {
        if left_to_right {
            self.e[e].next_in_ael
        } else {
            self.e[e].prev_in_ael
        }
    }

    /// (left_to_right, left, right)
    fn get_horz_direction(&self, e: usize) -> (bool, CInt, CInt) {
        let ed = &self.e[e];
        if ed.bot.x < ed.top.x {
            (true, ed.bot.x, ed.top.x)
        } else {
            (false, ed.top.x, ed.bot.x)
        }
    }

    fn process_horizontal(&mut self, mut horz_edge: usize) -> Fail {
        let is_open = self.e[horz_edge].wind_delta == 0;
        let (mut dir_l2r, mut horz_left, mut horz_right) = self.get_horz_direction(horz_edge);

        let mut e_last_horz = horz_edge;
        let mut e_max_pair = NIL;
        while self.e[e_last_horz].next_in_lml != NIL
            && self.is_horizontal(self.e[e_last_horz].next_in_lml)
        {
            e_last_horz = self.e[e_last_horz].next_in_lml;
        }
        if self.e[e_last_horz].next_in_lml == NIL {
            e_max_pair = self.get_maxima_pair(e_last_horz);
        }

        // Forward iterator index into `maxima` (len = end) and reverse
        // iterator (-1 = rend). Only the one for the starting direction is
        // positioned. When a later horizontal in the same bound runs the
        // other way, the C++ code reads an iterator it never initialised and
        // crashes (strictly-simple clips only); here that iterator starts at
        // its end, so no maxima are added along that horizontal.
        let mut max_it: usize = self.maxima.len();
        let mut max_rit: isize = -1;
        if !self.maxima.is_empty() {
            if dir_l2r {
                max_it = 0;
                while max_it != self.maxima.len() && self.maxima[max_it] <= self.e[horz_edge].bot.x
                {
                    max_it += 1;
                }
                if max_it != self.maxima.len() && self.maxima[max_it] >= self.e[e_last_horz].top.x {
                    max_it = self.maxima.len();
                }
            } else {
                max_rit = self.maxima.len() as isize - 1;
                while max_rit != -1 && self.maxima[max_rit as usize] > self.e[horz_edge].bot.x {
                    max_rit -= 1;
                }
                if max_rit != -1 && self.maxima[max_rit as usize] <= self.e[e_last_horz].top.x {
                    max_rit = -1;
                }
            }
        }

        let mut op1 = NIL;
        loop {
            let is_last_horz = horz_edge == e_last_horz;
            let mut e = self.get_next_in_ael(horz_edge, dir_l2r);
            while e != NIL {
                if !self.maxima.is_empty() {
                    if dir_l2r {
                        while max_it != self.maxima.len() && self.maxima[max_it] < self.e[e].curr.x
                        {
                            if self.e[horz_edge].out_idx >= 0 && !is_open {
                                let p = IntPoint::new(self.maxima[max_it], self.e[horz_edge].bot.y);
                                self.add_out_pt(horz_edge, p);
                            }
                            max_it += 1;
                        }
                    } else {
                        while max_rit != -1 && self.maxima[max_rit as usize] > self.e[e].curr.x {
                            if self.e[horz_edge].out_idx >= 0 && !is_open {
                                let p = IntPoint::new(
                                    self.maxima[max_rit as usize],
                                    self.e[horz_edge].bot.y,
                                );
                                self.add_out_pt(horz_edge, p);
                            }
                            max_rit -= 1;
                        }
                    }
                }

                if (dir_l2r && self.e[e].curr.x > horz_right)
                    || (!dir_l2r && self.e[e].curr.x < horz_left)
                {
                    break;
                }

                let hnl = self.e[horz_edge].next_in_lml;
                if self.e[e].curr.x == self.e[horz_edge].top.x
                    && hnl != NIL
                    && self.e[e].dx < self.e[hnl].dx
                {
                    break;
                }

                if self.e[horz_edge].out_idx >= 0 && !is_open {
                    let c = self.e[e].curr;
                    op1 = self.add_out_pt(horz_edge, c);
                    let mut e_next_horz = self.sorted_edges;
                    while e_next_horz != NIL {
                        if self.e[e_next_horz].out_idx >= 0
                            && horz_segments_overlap(
                                self.e[horz_edge].bot.x,
                                self.e[horz_edge].top.x,
                                self.e[e_next_horz].bot.x,
                                self.e[e_next_horz].top.x,
                            )
                        {
                            let op2 = self.get_last_out_pt(e_next_horz);
                            let t = self.e[e_next_horz].top;
                            self.add_join(op2, op1, t);
                        }
                        e_next_horz = self.e[e_next_horz].next_in_sel;
                    }
                    let b = self.e[horz_edge].bot;
                    self.add_ghost_join(op1, b);
                }

                if e == e_max_pair && is_last_horz {
                    if self.e[horz_edge].out_idx >= 0 {
                        let t = self.e[horz_edge].top;
                        self.add_local_max_poly(horz_edge, e_max_pair, t);
                    }
                    self.delete_from_ael(horz_edge);
                    self.delete_from_ael(e_max_pair);
                    return Ok(());
                }

                let pt = IntPoint::new(self.e[e].curr.x, self.e[horz_edge].curr.y);
                if dir_l2r {
                    self.intersect_edges(horz_edge, e, pt);
                } else {
                    self.intersect_edges(e, horz_edge, pt);
                }
                let e_next = self.get_next_in_ael(e, dir_l2r);
                self.swap_positions_in_ael(horz_edge, e);
                e = e_next;
            }

            let hnl = self.e[horz_edge].next_in_lml;
            if hnl == NIL || !self.is_horizontal(hnl) {
                break;
            }
            self.update_edge_into_ael(&mut horz_edge)?;
            if self.e[horz_edge].out_idx >= 0 {
                let b = self.e[horz_edge].bot;
                self.add_out_pt(horz_edge, b);
            }
            (dir_l2r, horz_left, horz_right) = self.get_horz_direction(horz_edge);
        }

        if self.e[horz_edge].out_idx >= 0 && op1 == NIL {
            op1 = self.get_last_out_pt(horz_edge);
            let mut e_next_horz = self.sorted_edges;
            while e_next_horz != NIL {
                if self.e[e_next_horz].out_idx >= 0
                    && horz_segments_overlap(
                        self.e[horz_edge].bot.x,
                        self.e[horz_edge].top.x,
                        self.e[e_next_horz].bot.x,
                        self.e[e_next_horz].top.x,
                    )
                {
                    let op2 = self.get_last_out_pt(e_next_horz);
                    let t = self.e[e_next_horz].top;
                    self.add_join(op2, op1, t);
                }
                e_next_horz = self.e[e_next_horz].next_in_sel;
            }
            let t = self.e[horz_edge].top;
            self.add_ghost_join(op1, t);
        }

        if self.e[horz_edge].next_in_lml != NIL {
            if self.e[horz_edge].out_idx >= 0 {
                let t = self.e[horz_edge].top;
                op1 = self.add_out_pt(horz_edge, t);
                self.update_edge_into_ael(&mut horz_edge)?;
                if self.e[horz_edge].wind_delta == 0 {
                    return Ok(());
                }
                let e_prev = self.e[horz_edge].prev_in_ael;
                let e_next = self.e[horz_edge].next_in_ael;
                let hb = self.e[horz_edge].bot;
                if e_prev != NIL
                    && self.e[e_prev].curr.x == hb.x
                    && self.e[e_prev].curr.y == hb.y
                    && self.e[e_prev].wind_delta != 0
                    && self.e[e_prev].out_idx >= 0
                    && self.e[e_prev].curr.y > self.e[e_prev].top.y
                    && self.slopes_equal_edges(horz_edge, e_prev)
                {
                    let op2 = self.add_out_pt(e_prev, hb);
                    let t = self.e[horz_edge].top;
                    self.add_join(op1, op2, t);
                } else if e_next != NIL
                    && self.e[e_next].curr.x == hb.x
                    && self.e[e_next].curr.y == hb.y
                    && self.e[e_next].wind_delta != 0
                    && self.e[e_next].out_idx >= 0
                    && self.e[e_next].curr.y > self.e[e_next].top.y
                    && self.slopes_equal_edges(horz_edge, e_next)
                {
                    let op2 = self.add_out_pt(e_next, hb);
                    let t = self.e[horz_edge].top;
                    self.add_join(op1, op2, t);
                }
            } else {
                self.update_edge_into_ael(&mut horz_edge)?;
            }
        } else {
            if self.e[horz_edge].out_idx >= 0 {
                let t = self.e[horz_edge].top;
                self.add_out_pt(horz_edge, t);
            }
            self.delete_from_ael(horz_edge);
        }
        Ok(())
    }

    fn slopes_equal_edges(&self, e1: usize, e2: usize) -> bool {
        let (a, b) = (&self.e[e1], &self.e[e2]);
        if self.use_full_range {
            mul128(a.top.y - a.bot.y, b.top.x - b.bot.x)
                == mul128(a.top.x - a.bot.x, b.top.y - b.bot.y)
        } else {
            (a.top.y - a.bot.y).wrapping_mul(b.top.x - b.bot.x)
                == (a.top.x - a.bot.x).wrapping_mul(b.top.y - b.bot.y)
        }
    }

    /// `Ok(false)` when the intersections cannot be ordered (the C++ code
    /// returns false), `Err` where it throws.
    fn process_intersections(&mut self, top_y: CInt) -> Result<bool, ()> {
        if self.active_edges == NIL {
            return Ok(true);
        }
        self.build_intersect_list(top_y);
        let il_size = self.intersect_list.len();
        if il_size == 0 {
            return Ok(true);
        }
        if il_size == 1 || self.fixup_intersection_order() {
            self.process_intersect_list();
        } else {
            // The C++ code returns here without clearing the sorted-edge
            // list or the intersection list.
            return Ok(false);
        }
        self.sorted_edges = NIL;
        Ok(true)
    }

    fn build_intersect_list(&mut self, top_y: CInt) {
        if self.active_edges == NIL {
            return;
        }
        let mut e = self.active_edges;
        self.sorted_edges = e;
        while e != NIL {
            self.e[e].prev_in_sel = self.e[e].prev_in_ael;
            self.e[e].next_in_sel = self.e[e].next_in_ael;
            self.e[e].curr.x = self.top_x(e, top_y);
            e = self.e[e].next_in_ael;
        }

        loop {
            let mut is_modified = false;
            e = self.sorted_edges;
            while self.e[e].next_in_sel != NIL {
                let e_next = self.e[e].next_in_sel;
                if self.e[e].curr.x > self.e[e_next].curr.x {
                    let mut pt = intersect_point(&self.e[e], &self.e[e_next]);
                    if pt.y < top_y {
                        pt = IntPoint::new(self.top_x(e, top_y), top_y);
                    }
                    self.intersect_list.push(IntersectNode {
                        edge1: e,
                        edge2: e_next,
                        pt,
                    });
                    self.swap_positions_in_sel(e, e_next);
                    is_modified = true;
                } else {
                    e = e_next;
                }
            }
            let p = self.e[e].prev_in_sel;
            if p != NIL {
                self.e[p].next_in_sel = NIL;
            } else {
                break;
            }
            if !is_modified {
                break;
            }
        }
        self.sorted_edges = NIL;
    }

    fn process_intersect_list(&mut self) {
        for i in 0..self.intersect_list.len() {
            let n = self.intersect_list[i];
            self.intersect_edges(n.edge1, n.edge2, n.pt);
            self.swap_positions_in_ael(n.edge1, n.edge2);
        }
        self.intersect_list.clear();
    }

    fn edges_adjacent(&self, n: &IntersectNode) -> bool {
        self.e[n.edge1].next_in_sel == n.edge2 || self.e[n.edge1].prev_in_sel == n.edge2
    }

    fn fixup_intersection_order(&mut self) -> bool {
        self.copy_ael_to_sel();
        crate::stdsort::sort_by(&mut self.intersect_list, |a, b| b.pt.y < a.pt.y);
        let cnt = self.intersect_list.len();
        for i in 0..cnt {
            if !self.edges_adjacent(&self.intersect_list[i]) {
                let mut j = i + 1;
                while j < cnt && !self.edges_adjacent(&self.intersect_list[j]) {
                    j += 1;
                }
                if j == cnt {
                    return false;
                }
                self.intersect_list.swap(i, j);
            }
            let n = self.intersect_list[i];
            self.swap_positions_in_sel(n.edge1, n.edge2);
        }
        true
    }

    fn do_maxima(&mut self, e: usize) -> Fail {
        let e_max_pair = self.get_maxima_pair_ex(e);
        if e_max_pair == NIL {
            if self.e[e].out_idx >= 0 {
                let t = self.e[e].top;
                self.add_out_pt(e, t);
            }
            self.delete_from_ael(e);
            return Ok(());
        }

        let mut e_next = self.e[e].next_in_ael;
        while e_next != NIL && e_next != e_max_pair {
            let t = self.e[e].top;
            self.intersect_edges(e, e_next, t);
            self.swap_positions_in_ael(e, e_next);
            e_next = self.e[e].next_in_ael;
        }

        if self.e[e].out_idx == UNASSIGNED && self.e[e_max_pair].out_idx == UNASSIGNED {
            self.delete_from_ael(e);
            self.delete_from_ael(e_max_pair);
        } else if self.e[e].out_idx >= 0 && self.e[e_max_pair].out_idx >= 0 {
            let t = self.e[e].top;
            self.add_local_max_poly(e, e_max_pair, t);
            self.delete_from_ael(e);
            self.delete_from_ael(e_max_pair);
        } else if self.e[e].wind_delta == 0 {
            let t = self.e[e].top;
            if self.e[e].out_idx >= 0 {
                self.add_out_pt(e, t);
                self.e[e].out_idx = UNASSIGNED;
            }
            self.delete_from_ael(e);
            if self.e[e_max_pair].out_idx >= 0 {
                self.add_out_pt(e_max_pair, t);
                self.e[e_max_pair].out_idx = UNASSIGNED;
            }
            self.delete_from_ael(e_max_pair);
        } else {
            return Err(());
        }
        Ok(())
    }

    fn is_maxima(&self, e: usize, y: CInt) -> bool {
        e != NIL && self.e[e].top.y == y && self.e[e].next_in_lml == NIL
    }

    fn is_intermediate(&self, e: usize, y: CInt) -> bool {
        self.e[e].top.y == y && self.e[e].next_in_lml != NIL
    }

    fn process_edges_at_top_of_scanbeam(&mut self, top_y: CInt) -> Fail {
        let mut e = self.active_edges;
        while e != NIL {
            let mut is_maxima_edge = self.is_maxima(e, top_y);
            if is_maxima_edge {
                let e_max_pair = self.get_maxima_pair_ex(e);
                is_maxima_edge = e_max_pair == NIL || !self.is_horizontal(e_max_pair);
            }
            if is_maxima_edge {
                if self.strict_simple {
                    self.maxima.push(self.e[e].top.x);
                }
                let e_prev = self.e[e].prev_in_ael;
                self.do_maxima(e)?;
                e = if e_prev == NIL {
                    self.active_edges
                } else {
                    self.e[e_prev].next_in_ael
                };
            } else {
                if self.is_intermediate(e, top_y) && self.is_horizontal(self.e[e].next_in_lml) {
                    self.update_edge_into_ael(&mut e)?;
                    if self.e[e].out_idx >= 0 {
                        let b = self.e[e].bot;
                        self.add_out_pt(e, b);
                    }
                    self.add_edge_to_sel(e);
                } else {
                    self.e[e].curr.x = self.top_x(e, top_y);
                    self.e[e].curr.y = top_y;
                }

                if self.strict_simple {
                    let e_prev = self.e[e].prev_in_ael;
                    if self.e[e].out_idx >= 0
                        && self.e[e].wind_delta != 0
                        && e_prev != NIL
                        && self.e[e_prev].out_idx >= 0
                        && self.e[e_prev].curr.x == self.e[e].curr.x
                        && self.e[e_prev].wind_delta != 0
                    {
                        let pt = self.e[e].curr;
                        let op = self.add_out_pt(e_prev, pt);
                        let op2 = self.add_out_pt(e, pt);
                        self.add_join(op, op2, pt);
                    }
                }
                e = self.e[e].next_in_ael;
            }
        }

        self.maxima.sort();
        self.process_horizontals()?;
        self.maxima.clear();

        e = self.active_edges;
        while e != NIL {
            if self.is_intermediate(e, top_y) {
                let mut op = NIL;
                if self.e[e].out_idx >= 0 {
                    let t = self.e[e].top;
                    op = self.add_out_pt(e, t);
                }
                self.update_edge_into_ael(&mut e)?;

                let e_prev = self.e[e].prev_in_ael;
                let e_next = self.e[e].next_in_ael;
                let eb = self.e[e].bot;
                if e_prev != NIL
                    && self.e[e_prev].curr.x == eb.x
                    && self.e[e_prev].curr.y == eb.y
                    && op != NIL
                    && self.e[e_prev].out_idx >= 0
                    && self.e[e_prev].curr.y > self.e[e_prev].top.y
                    && slopes_equal4(
                        self.e[e].curr,
                        self.e[e].top,
                        self.e[e_prev].curr,
                        self.e[e_prev].top,
                        self.use_full_range,
                    )
                    && self.e[e].wind_delta != 0
                    && self.e[e_prev].wind_delta != 0
                {
                    let op2 = self.add_out_pt(e_prev, eb);
                    let t = self.e[e].top;
                    self.add_join(op, op2, t);
                } else if e_next != NIL
                    && self.e[e_next].curr.x == eb.x
                    && self.e[e_next].curr.y == eb.y
                    && op != NIL
                    && self.e[e_next].out_idx >= 0
                    && self.e[e_next].curr.y > self.e[e_next].top.y
                    && slopes_equal4(
                        self.e[e].curr,
                        self.e[e].top,
                        self.e[e_next].curr,
                        self.e[e_next].top,
                        self.use_full_range,
                    )
                    && self.e[e].wind_delta != 0
                    && self.e[e_next].wind_delta != 0
                {
                    let op2 = self.add_out_pt(e_next, eb);
                    let t = self.e[e].top;
                    self.add_join(op, op2, t);
                }
            }
            e = self.e[e].next_in_ael;
        }
        Ok(())
    }

    fn fixup_out_polyline(&mut self, outrec: usize) {
        let mut pp = self.outs[outrec].pts;
        let mut last_pp = self.op[pp].prev;
        while pp != last_pp {
            pp = self.op[pp].next;
            if self.op[pp].pt == self.op[self.op[pp].prev].pt {
                if pp == last_pp {
                    last_pp = self.op[pp].prev;
                }
                let tmp_pp = self.op[pp].prev;
                let n = self.op[pp].next;
                self.op[tmp_pp].next = n;
                self.op[n].prev = tmp_pp;
                pp = tmp_pp;
            }
        }
        if pp == self.op[pp].prev {
            self.outs[outrec].pts = NIL;
        }
    }

    fn fixup_out_polygon(&mut self, outrec: usize) {
        let mut last_ok = NIL;
        self.outs[outrec].bottom_pt = NIL;
        let mut pp = self.outs[outrec].pts;
        let preserve_col = self.preserve_collinear || self.strict_simple;
        loop {
            let (prev, next) = (self.op[pp].prev, self.op[pp].next);
            if prev == pp || prev == next {
                self.outs[outrec].pts = NIL;
                return;
            }
            let (pp_pt, prev_pt, next_pt) = (self.op[pp].pt, self.op[prev].pt, self.op[next].pt);
            if pp_pt == next_pt
                || pp_pt == prev_pt
                || (slopes_equal3(prev_pt, pp_pt, next_pt, self.use_full_range)
                    && (!preserve_col || !pt2_is_between_pt1_and_pt3(prev_pt, pp_pt, next_pt)))
            {
                last_ok = NIL;
                self.op[prev].next = next;
                self.op[next].prev = prev;
                pp = prev;
            } else if pp == last_ok {
                break;
            } else {
                if last_ok == NIL {
                    last_ok = pp;
                }
                pp = self.op[pp].next;
            }
        }
        self.outs[outrec].pts = pp;
    }

    fn point_count(&self, pts: usize) -> usize {
        if pts == NIL {
            return 0;
        }
        let mut result = 0;
        let mut p = pts;
        loop {
            result += 1;
            p = self.op[p].next;
            if p == pts {
                break;
            }
        }
        result
    }

    fn build_result(&self) -> Paths {
        let mut polys = Vec::with_capacity(self.outs.len());
        for o in &self.outs {
            if o.pts == NIL {
                continue;
            }
            let mut p = self.op[o.pts].prev;
            let cnt = self.point_count(p);
            if cnt < 2 {
                continue;
            }
            let mut pg = Vec::with_capacity(cnt);
            for _ in 0..cnt {
                pg.push(self.op[p].pt);
                p = self.op[p].prev;
            }
            polys.push(pg);
        }
        polys
    }

    fn build_result2(&mut self) -> PolyTree {
        let mut tree = PolyTree::default();
        for i in 0..self.outs.len() {
            let cnt = self.point_count(self.outs[i].pts);
            let is_open = self.outs[i].is_open;
            if (is_open && cnt < 2) || (!is_open && cnt < 3) {
                continue;
            }
            self.fix_hole_linkage(i);
            let pn = tree.nodes.len();
            let mut contour = Vec::with_capacity(cnt);
            let mut op = self.op[self.outs[i].pts].prev;
            for _ in 0..cnt {
                contour.push(self.op[op].pt);
                op = self.op[op].prev;
            }
            tree.nodes.push(PolyNode {
                contour,
                ..PolyNode::default()
            });
            self.outs[i].poly_nd = pn;
        }
        for i in 0..self.outs.len() {
            let pn = self.outs[i].poly_nd;
            if pn == NIL {
                continue;
            }
            let fl = self.outs[i].first_left;
            if self.outs[i].is_open {
                tree.nodes[pn].is_open = true;
                tree.add_child(0, pn);
            } else if fl != NIL && self.outs[fl].poly_nd != NIL {
                let parent = self.outs[fl].poly_nd;
                tree.add_child(parent, pn);
            } else {
                tree.add_child(0, pn);
            }
        }
        tree
    }

    fn insert_edge_into_ael(&mut self, edge: usize, mut start_edge: usize) {
        if self.active_edges == NIL {
            self.e[edge].prev_in_ael = NIL;
            self.e[edge].next_in_ael = NIL;
            self.active_edges = edge;
        } else if start_edge == NIL
            && e2_inserts_before_e1(&self.e[self.active_edges], &self.e[edge])
        {
            self.e[edge].prev_in_ael = NIL;
            self.e[edge].next_in_ael = self.active_edges;
            let a = self.active_edges;
            self.e[a].prev_in_ael = edge;
            self.active_edges = edge;
        } else {
            if start_edge == NIL {
                start_edge = self.active_edges;
            }
            while self.e[start_edge].next_in_ael != NIL
                && !e2_inserts_before_e1(&self.e[self.e[start_edge].next_in_ael], &self.e[edge])
            {
                start_edge = self.e[start_edge].next_in_ael;
            }
            let sn = self.e[start_edge].next_in_ael;
            self.e[edge].next_in_ael = sn;
            if sn != NIL {
                self.e[sn].prev_in_ael = edge;
            }
            self.e[edge].prev_in_ael = start_edge;
            self.e[start_edge].next_in_ael = edge;
        }
    }

    fn dup_out_pt(&mut self, out_pt: usize, insert_after: bool) -> usize {
        let (pt, idx) = (self.op[out_pt].pt, self.op[out_pt].idx);
        let result = self.new_out_pt(idx, pt);
        if insert_after {
            let n = self.op[out_pt].next;
            self.op[result].next = n;
            self.op[result].prev = out_pt;
            self.op[n].prev = result;
            self.op[out_pt].next = result;
        } else {
            let p = self.op[out_pt].prev;
            self.op[result].prev = p;
            self.op[result].next = out_pt;
            self.op[p].next = result;
            self.op[out_pt].prev = result;
        }
        result
    }

    /// Walks `op` along a horizontal run and duplicates it at `pt`, as one
    /// half of the C++ `JoinHorz`; returns (op, opb).
    fn join_horz_side(
        &mut self,
        mut op: usize,
        l2r: bool,
        pt: IntPoint,
        discard_left: bool,
    ) -> (usize, usize) {
        let mut opb;
        if l2r {
            while self.op[self.op[op].next].pt.x <= pt.x
                && self.op[self.op[op].next].pt.x >= self.op[op].pt.x
                && self.op[self.op[op].next].pt.y == pt.y
            {
                op = self.op[op].next;
            }
            if discard_left && self.op[op].pt.x != pt.x {
                op = self.op[op].next;
            }
            opb = self.dup_out_pt(op, !discard_left);
            if self.op[opb].pt != pt {
                op = opb;
                self.op[op].pt = pt;
                opb = self.dup_out_pt(op, !discard_left);
            }
        } else {
            while self.op[self.op[op].next].pt.x >= pt.x
                && self.op[self.op[op].next].pt.x <= self.op[op].pt.x
                && self.op[self.op[op].next].pt.y == pt.y
            {
                op = self.op[op].next;
            }
            if !discard_left && self.op[op].pt.x != pt.x {
                op = self.op[op].next;
            }
            opb = self.dup_out_pt(op, discard_left);
            if self.op[opb].pt != pt {
                op = opb;
                self.op[op].pt = pt;
                opb = self.dup_out_pt(op, discard_left);
            }
        }
        (op, opb)
    }

    fn join_horz(
        &mut self,
        op1: usize,
        op1b: usize,
        op2: usize,
        op2b: usize,
        pt: IntPoint,
        discard_left: bool,
    ) -> bool {
        let dir1_l2r = self.op[op1].pt.x <= self.op[op1b].pt.x;
        let dir2_l2r = self.op[op2].pt.x <= self.op[op2b].pt.x;
        if dir1_l2r == dir2_l2r {
            return false;
        }
        let (op1, op1b) = self.join_horz_side(op1, dir1_l2r, pt, discard_left);
        let (op2, op2b) = self.join_horz_side(op2, dir2_l2r, pt, discard_left);
        if dir1_l2r == discard_left {
            self.op[op1].prev = op2;
            self.op[op2].next = op1;
            self.op[op1b].next = op2b;
            self.op[op2b].prev = op1b;
        } else {
            self.op[op1].next = op2;
            self.op[op2].prev = op1;
            self.op[op1b].prev = op2b;
            self.op[op2b].next = op1b;
        }
        true
    }

    /// Splices `op1`/`op2` with duplicates as both non-horizontal branches
    /// of `JoinPoints` do; updates the join and returns true.
    fn join_splice(&mut self, j: usize, op1: usize, op2: usize, reverse1: bool) -> bool {
        if reverse1 {
            let op1b = self.dup_out_pt(op1, false);
            let op2b = self.dup_out_pt(op2, true);
            self.op[op1].prev = op2;
            self.op[op2].next = op1;
            self.op[op1b].next = op2b;
            self.op[op2b].prev = op1b;
            self.joins[j].out_pt1 = op1;
            self.joins[j].out_pt2 = op1b;
        } else {
            let op1b = self.dup_out_pt(op1, true);
            let op2b = self.dup_out_pt(op2, false);
            self.op[op1].next = op2;
            self.op[op2].prev = op1;
            self.op[op1b].prev = op2b;
            self.op[op2b].next = op1b;
            self.joins[j].out_pt1 = op1;
            self.joins[j].out_pt2 = op1b;
        }
        true
    }

    fn join_points(&mut self, j: usize, out_rec1: usize, out_rec2: usize) -> bool {
        let jn = self.joins[j];
        let mut op1 = jn.out_pt1;
        let mut op2 = jn.out_pt2;
        let off = jn.off_pt;
        let is_horizontal = self.op[op1].pt.y == off.y;

        if is_horizontal && off == self.op[op1].pt && off == self.op[op2].pt {
            if out_rec1 != out_rec2 {
                return false;
            }
            let mut op1b = self.op[op1].next;
            while op1b != op1 && self.op[op1b].pt == off {
                op1b = self.op[op1b].next;
            }
            let reverse1 = self.op[op1b].pt.y > off.y;
            let mut op2b = self.op[op2].next;
            while op2b != op2 && self.op[op2b].pt == off {
                op2b = self.op[op2b].next;
            }
            let reverse2 = self.op[op2b].pt.y > off.y;
            if reverse1 == reverse2 {
                return false;
            }
            self.join_splice(j, op1, op2, reverse1)
        } else if is_horizontal {
            let mut op1b = op1;
            while self.op[self.op[op1].prev].pt.y == self.op[op1].pt.y
                && self.op[op1].prev != op1b
                && self.op[op1].prev != op2
            {
                op1 = self.op[op1].prev;
            }
            while self.op[self.op[op1b].next].pt.y == self.op[op1b].pt.y
                && self.op[op1b].next != op1
                && self.op[op1b].next != op2
            {
                op1b = self.op[op1b].next;
            }
            if self.op[op1b].next == op1 || self.op[op1b].next == op2 {
                return false;
            }
            let mut op2b = op2;
            while self.op[self.op[op2].prev].pt.y == self.op[op2].pt.y
                && self.op[op2].prev != op2b
                && self.op[op2].prev != op1b
            {
                op2 = self.op[op2].prev;
            }
            while self.op[self.op[op2b].next].pt.y == self.op[op2b].pt.y
                && self.op[op2b].next != op2
                && self.op[op2b].next != op1
            {
                op2b = self.op[op2b].next;
            }
            if self.op[op2b].next == op2 || self.op[op2b].next == op1 {
                return false;
            }
            let (p1, p1b, p2, p2b) = (
                self.op[op1].pt,
                self.op[op1b].pt,
                self.op[op2].pt,
                self.op[op2b].pt,
            );
            let Some((left, right)) = get_overlap(p1.x, p1b.x, p2.x, p2b.x) else {
                return false;
            };
            let (pt, discard_left_side) = if p1.x >= left && p1.x <= right {
                (p1, p1.x > p1b.x)
            } else if p2.x >= left && p2.x <= right {
                (p2, p2.x > p2b.x)
            } else if p1b.x >= left && p1b.x <= right {
                (p1b, p1b.x > p1.x)
            } else {
                (p2b, p2b.x > p2.x)
            };
            self.joins[j].out_pt1 = op1;
            self.joins[j].out_pt2 = op2;
            self.join_horz(op1, op1b, op2, op2b, pt, discard_left_side)
        } else {
            let full = self.use_full_range;
            let mut op1b = self.op[op1].next;
            while self.op[op1b].pt == self.op[op1].pt && op1b != op1 {
                op1b = self.op[op1b].next;
            }
            let reverse1 = self.op[op1b].pt.y > self.op[op1].pt.y
                || !slopes_equal3(self.op[op1].pt, self.op[op1b].pt, off, full);
            if reverse1 {
                op1b = self.op[op1].prev;
                while self.op[op1b].pt == self.op[op1].pt && op1b != op1 {
                    op1b = self.op[op1b].prev;
                }
                if self.op[op1b].pt.y > self.op[op1].pt.y
                    || !slopes_equal3(self.op[op1].pt, self.op[op1b].pt, off, full)
                {
                    return false;
                }
            }
            let mut op2b = self.op[op2].next;
            while self.op[op2b].pt == self.op[op2].pt && op2b != op2 {
                op2b = self.op[op2b].next;
            }
            let reverse2 = self.op[op2b].pt.y > self.op[op2].pt.y
                || !slopes_equal3(self.op[op2].pt, self.op[op2b].pt, off, full);
            if reverse2 {
                op2b = self.op[op2].prev;
                while self.op[op2b].pt == self.op[op2].pt && op2b != op2 {
                    op2b = self.op[op2b].prev;
                }
                if self.op[op2b].pt.y > self.op[op2].pt.y
                    || !slopes_equal3(self.op[op2].pt, self.op[op2b].pt, off, full)
                {
                    return false;
                }
            }
            if op1b == op1
                || op2b == op2
                || op1b == op2b
                || (out_rec1 == out_rec2 && reverse1 == reverse2)
            {
                return false;
            }
            self.join_splice(j, op1, op2, reverse1)
        }
    }

    fn parse_first_left(&self, mut first_left: usize) -> usize {
        while first_left != NIL && self.outs[first_left].pts == NIL {
            first_left = self.outs[first_left].first_left;
        }
        first_left
    }

    fn fixup_first_lefts1(&mut self, old_out_rec: usize, new_out_rec: usize) {
        for i in 0..self.outs.len() {
            let first_left = self.parse_first_left(self.outs[i].first_left);
            if self.outs[i].pts != NIL
                && first_left == old_out_rec
                && self.poly2_contains_poly1(self.outs[i].pts, self.outs[new_out_rec].pts)
            {
                self.outs[i].first_left = new_out_rec;
            }
        }
    }

    fn fixup_first_lefts2(&mut self, inner_out_rec: usize, outer_out_rec: usize) {
        let orfl = self.outs[outer_out_rec].first_left;
        for i in 0..self.outs.len() {
            if self.outs[i].pts == NIL || i == outer_out_rec || i == inner_out_rec {
                continue;
            }
            let first_left = self.parse_first_left(self.outs[i].first_left);
            if first_left != orfl && first_left != inner_out_rec && first_left != outer_out_rec {
                continue;
            }
            if self.poly2_contains_poly1(self.outs[i].pts, self.outs[inner_out_rec].pts) {
                self.outs[i].first_left = inner_out_rec;
            } else if self.poly2_contains_poly1(self.outs[i].pts, self.outs[outer_out_rec].pts) {
                self.outs[i].first_left = outer_out_rec;
            } else if self.outs[i].first_left == inner_out_rec
                || self.outs[i].first_left == outer_out_rec
            {
                self.outs[i].first_left = orfl;
            }
        }
    }

    fn fixup_first_lefts3(&mut self, old_out_rec: usize, new_out_rec: usize) {
        for i in 0..self.outs.len() {
            let first_left = self.parse_first_left(self.outs[i].first_left);
            if self.outs[i].pts != NIL && first_left == old_out_rec {
                self.outs[i].first_left = new_out_rec;
            }
        }
    }

    fn update_out_pt_idxs(&mut self, outrec: usize) {
        let start = self.outs[outrec].pts;
        let idx = self.outs[outrec].idx;
        let mut op = start;
        loop {
            self.op[op].idx = idx;
            op = self.op[op].prev;
            if op == start {
                break;
            }
        }
    }

    fn join_common_edges(&mut self) {
        let mut i = 0;
        while i < self.joins.len() {
            let join = self.joins[i];
            let out_rec1 = self.get_out_rec(self.op[join.out_pt1].idx);
            let mut out_rec2 = self.get_out_rec(self.op[join.out_pt2].idx);
            i += 1;
            let ji = i - 1;

            if self.outs[out_rec1].pts == NIL || self.outs[out_rec2].pts == NIL {
                continue;
            }
            if self.outs[out_rec1].is_open || self.outs[out_rec2].is_open {
                continue;
            }

            let hole_state_rec = if out_rec1 == out_rec2 {
                out_rec1
            } else if self.out_rec1_right_of_out_rec2(out_rec1, out_rec2) {
                out_rec2
            } else if self.out_rec1_right_of_out_rec2(out_rec2, out_rec1) {
                out_rec1
            } else {
                self.get_lowermost_rec(out_rec1, out_rec2)
            };

            if !self.join_points(ji, out_rec1, out_rec2) {
                continue;
            }
            let join = self.joins[ji];

            if out_rec1 == out_rec2 {
                self.outs[out_rec1].pts = join.out_pt1;
                self.outs[out_rec1].bottom_pt = NIL;
                out_rec2 = self.create_out_rec();
                self.outs[out_rec2].pts = join.out_pt2;
                self.update_out_pt_idxs(out_rec2);

                if self.poly2_contains_poly1(self.outs[out_rec2].pts, self.outs[out_rec1].pts) {
                    self.outs[out_rec2].is_hole = !self.outs[out_rec1].is_hole;
                    self.outs[out_rec2].first_left = out_rec1;
                    if self.using_poly_tree {
                        self.fixup_first_lefts2(out_rec2, out_rec1);
                    }
                    if (self.outs[out_rec2].is_hole ^ self.reverse_output)
                        == (self.area_outrec(out_rec2) > 0.0)
                    {
                        self.reverse_poly_pt_links(self.outs[out_rec2].pts);
                    }
                } else if self
                    .poly2_contains_poly1(self.outs[out_rec1].pts, self.outs[out_rec2].pts)
                {
                    self.outs[out_rec2].is_hole = self.outs[out_rec1].is_hole;
                    self.outs[out_rec1].is_hole = !self.outs[out_rec2].is_hole;
                    self.outs[out_rec2].first_left = self.outs[out_rec1].first_left;
                    self.outs[out_rec1].first_left = out_rec2;
                    if self.using_poly_tree {
                        self.fixup_first_lefts2(out_rec1, out_rec2);
                    }
                    if (self.outs[out_rec1].is_hole ^ self.reverse_output)
                        == (self.area_outrec(out_rec1) > 0.0)
                    {
                        self.reverse_poly_pt_links(self.outs[out_rec1].pts);
                    }
                } else {
                    self.outs[out_rec2].is_hole = self.outs[out_rec1].is_hole;
                    self.outs[out_rec2].first_left = self.outs[out_rec1].first_left;
                    if self.using_poly_tree {
                        self.fixup_first_lefts1(out_rec1, out_rec2);
                    }
                }
            } else {
                self.outs[out_rec2].pts = NIL;
                self.outs[out_rec2].bottom_pt = NIL;
                self.outs[out_rec2].idx = self.outs[out_rec1].idx;
                self.outs[out_rec1].is_hole = self.outs[hole_state_rec].is_hole;
                if hole_state_rec == out_rec2 {
                    self.outs[out_rec1].first_left = self.outs[out_rec2].first_left;
                }
                self.outs[out_rec2].first_left = out_rec1;
                if self.using_poly_tree {
                    self.fixup_first_lefts3(out_rec2, out_rec1);
                }
            }
        }
    }

    fn area_op(&self, op: usize) -> f64 {
        if op == NIL {
            return 0.0;
        }
        let start = op;
        let mut op = op;
        let mut a = 0.0;
        loop {
            let prev = self.op[self.op[op].prev].pt;
            let cur = self.op[op].pt;
            a += prev.x.wrapping_add(cur.x) as f64 * prev.y.wrapping_sub(cur.y) as f64;
            op = self.op[op].next;
            if op == start {
                break;
            }
        }
        a * 0.5
    }

    fn area_outrec(&self, outrec: usize) -> f64 {
        self.area_op(self.outs[outrec].pts)
    }

    fn reverse_poly_pt_links(&mut self, pp: usize) {
        if pp == NIL {
            return;
        }
        let mut pp1 = pp;
        loop {
            let pp2 = self.op[pp1].next;
            self.op[pp1].next = self.op[pp1].prev;
            self.op[pp1].prev = pp2;
            pp1 = pp2;
            if pp1 == pp {
                break;
            }
        }
    }

    fn first_is_bottom_pt(&self, btm_pt1: usize, btm_pt2: usize) -> bool {
        let dx_away = |from: usize, forward: bool| -> f64 {
            let base = self.op[from].pt;
            let mut p = if forward {
                self.op[from].next
            } else {
                self.op[from].prev
            };
            while self.op[p].pt == base && p != from {
                p = if forward {
                    self.op[p].next
                } else {
                    self.op[p].prev
                };
            }
            get_dx(base, self.op[p].pt).abs()
        };
        let dx1p = dx_away(btm_pt1, false);
        let dx1n = dx_away(btm_pt1, true);
        let dx2p = dx_away(btm_pt2, false);
        let dx2n = dx_away(btm_pt2, true);
        if dx1p.max(dx1n) == dx2p.max(dx2n) && dx1p.min(dx1n) == dx2p.min(dx2n) {
            self.area_op(btm_pt1) > 0.0
        } else {
            (dx1p >= dx2p && dx1p >= dx2n) || (dx1n >= dx2p && dx1n >= dx2n)
        }
    }

    fn get_bottom_pt(&self, mut pp: usize) -> usize {
        let mut dups = NIL;
        let mut p = self.op[pp].next;
        while p != pp {
            let (ppt, pppt) = (self.op[p].pt, self.op[pp].pt);
            if ppt.y > pppt.y {
                pp = p;
                dups = NIL;
            } else if ppt.y == pppt.y && ppt.x <= pppt.x {
                if ppt.x < pppt.x {
                    dups = NIL;
                    pp = p;
                } else if self.op[p].next != pp && self.op[p].prev != pp {
                    dups = p;
                }
            }
            p = self.op[p].next;
        }
        if dups != NIL {
            // There appear to be at least two vertices at the bottom point.
            while dups != p {
                if !self.first_is_bottom_pt(p, dups) {
                    pp = dups;
                }
                dups = self.op[dups].next;
                while self.op[dups].pt != self.op[pp].pt {
                    dups = self.op[dups].next;
                }
            }
        }
        pp
    }

    fn point_in_polygon_op(&self, pt: IntPoint, op: usize) -> i32 {
        let mut result = 0;
        let start = op;
        let mut op = op;
        loop {
            let (a, b) = (self.op[op].pt, self.op[self.op[op].next].pt);
            if let Some(r) = pip_step(pt, a, b, &mut result) {
                return r;
            }
            op = self.op[op].next;
            if start == op {
                break;
            }
        }
        result
    }

    fn poly2_contains_poly1(&self, out_pt1: usize, out_pt2: usize) -> bool {
        let mut op = out_pt1;
        loop {
            let res = self.point_in_polygon_op(self.op[op].pt, out_pt2);
            if res >= 0 {
                return res > 0;
            }
            op = self.op[op].next;
            if op == out_pt1 {
                break;
            }
        }
        true
    }

    fn do_simple_polygons(&mut self) {
        let mut i = 0;
        while i < self.outs.len() {
            let outrec = i;
            i += 1;
            let mut op = self.outs[outrec].pts;
            if op == NIL || self.outs[outrec].is_open {
                continue;
            }
            loop {
                let mut op2 = self.op[op].next;
                while op2 != self.outs[outrec].pts {
                    if self.op[op].pt == self.op[op2].pt
                        && self.op[op2].next != op
                        && self.op[op2].prev != op
                    {
                        // Split the polygon into two.
                        let op3 = self.op[op].prev;
                        let op4 = self.op[op2].prev;
                        self.op[op].prev = op4;
                        self.op[op4].next = op;
                        self.op[op2].prev = op3;
                        self.op[op3].next = op2;

                        self.outs[outrec].pts = op;
                        let outrec2 = self.create_out_rec();
                        self.outs[outrec2].pts = op2;
                        self.update_out_pt_idxs(outrec2);
                        if self.poly2_contains_poly1(self.outs[outrec2].pts, self.outs[outrec].pts)
                        {
                            self.outs[outrec2].is_hole = !self.outs[outrec].is_hole;
                            self.outs[outrec2].first_left = outrec;
                            if self.using_poly_tree {
                                self.fixup_first_lefts2(outrec2, outrec);
                            }
                        } else if self
                            .poly2_contains_poly1(self.outs[outrec].pts, self.outs[outrec2].pts)
                        {
                            self.outs[outrec2].is_hole = self.outs[outrec].is_hole;
                            self.outs[outrec].is_hole = !self.outs[outrec2].is_hole;
                            self.outs[outrec2].first_left = self.outs[outrec].first_left;
                            self.outs[outrec].first_left = outrec2;
                            if self.using_poly_tree {
                                self.fixup_first_lefts2(outrec, outrec2);
                            }
                        } else {
                            self.outs[outrec2].is_hole = self.outs[outrec].is_hole;
                            self.outs[outrec2].first_left = self.outs[outrec].first_left;
                            if self.using_poly_tree {
                                self.fixup_first_lefts1(outrec, outrec2);
                            }
                        }
                        op2 = op;
                    }
                    op2 = self.op[op2].next;
                }
                op = self.op[op].next;
                if op == self.outs[outrec].pts {
                    break;
                }
            }
        }
    }
}

#[inline]
fn top_x(edge: &TEdge, current_y: CInt) -> CInt {
    if current_y == edge.top.y {
        edge.top.x
    } else {
        edge.bot.x + round(edge.dx * (current_y - edge.bot.y) as f64)
    }
}

fn intersect_point(edge1: &TEdge, edge2: &TEdge) -> IntPoint {
    let mut ip = IntPoint::default();
    if edge1.dx == edge2.dx {
        ip.y = edge1.curr.y;
        ip.x = top_x(edge1, ip.y);
        return ip;
    } else if edge1.dx == 0.0 {
        ip.x = edge1.bot.x;
        if edge2.dx == HORIZONTAL {
            ip.y = edge2.bot.y;
        } else {
            let b2 = edge2.bot.y as f64 - (edge2.bot.x as f64 / edge2.dx);
            ip.y = round(ip.x as f64 / edge2.dx + b2);
        }
    } else if edge2.dx == 0.0 {
        ip.x = edge2.bot.x;
        if edge1.dx == HORIZONTAL {
            ip.y = edge1.bot.y;
        } else {
            let b1 = edge1.bot.y as f64 - (edge1.bot.x as f64 / edge1.dx);
            ip.y = round(ip.x as f64 / edge1.dx + b1);
        }
    } else {
        let b1 = edge1.bot.x as f64 - edge1.bot.y as f64 * edge1.dx;
        let b2 = edge2.bot.x as f64 - edge2.bot.y as f64 * edge2.dx;
        let q = (b2 - b1) / (edge1.dx - edge2.dx);
        ip.y = round(q);
        if edge1.dx.abs() < edge2.dx.abs() {
            ip.x = round(edge1.dx * q + b1);
        } else {
            ip.x = round(edge2.dx * q + b2);
        }
    }

    if ip.y < edge1.top.y || ip.y < edge2.top.y {
        ip.y = if edge1.top.y > edge2.top.y {
            edge1.top.y
        } else {
            edge2.top.y
        };
        if edge1.dx.abs() < edge2.dx.abs() {
            ip.x = top_x(edge1, ip.y);
        } else {
            ip.x = top_x(edge2, ip.y);
        }
    }
    // Finally, don't allow ip to be below curr.y (ie bottom of scanbeam).
    if ip.y > edge1.curr.y {
        ip.y = edge1.curr.y;
        // Use the more vertical edge to derive x.
        if edge1.dx.abs() > edge2.dx.abs() {
            ip.x = top_x(edge2, ip.y);
        } else {
            ip.x = top_x(edge1, ip.y);
        }
    }
    ip
}

#[inline]
fn e2_inserts_before_e1(e1: &TEdge, e2: &TEdge) -> bool {
    if e2.curr.x == e1.curr.x {
        if e2.top.y > e1.top.y {
            e2.top.x < top_x(e1, e2.top.y)
        } else {
            e1.top.x > top_x(e2, e1.top.y)
        }
    } else {
        e2.curr.x < e1.curr.x
    }
}

fn get_overlap(a1: CInt, a2: CInt, b1: CInt, b2: CInt) -> Option<(CInt, CInt)> {
    let (left, right) = if a1 < a2 {
        if b1 < b2 {
            (a1.max(b1), a2.min(b2))
        } else {
            (a1.max(b2), a2.min(b1))
        }
    } else if b1 < b2 {
        (a2.max(b1), a1.min(b2))
    } else {
        (a2.max(b2), a1.min(b1))
    };
    if left < right {
        Some((left, right))
    } else {
        None
    }
}

// ---------------------------------------------------------------------------
// Offsetting
// ---------------------------------------------------------------------------

const DEF_ARC_TOLERANCE: f64 = 0.25;
const PI: f64 = std::f64::consts::PI;
const TWO_PI: f64 = PI * 2.0;
const TOLERANCE: f64 = 1.0e-20;

#[derive(Clone, Copy, Debug, Default)]
struct DoublePoint {
    x: f64,
    y: f64,
}

fn get_unit_normal(pt1: IntPoint, pt2: IntPoint) -> DoublePoint {
    if pt2.x == pt1.x && pt2.y == pt1.y {
        return DoublePoint::default();
    }
    let mut dx = (pt2.x - pt1.x) as f64;
    let mut dy = (pt2.y - pt1.y) as f64;
    let f = 1.0 / (dx * dx + dy * dy).sqrt();
    dx *= f;
    dy *= f;
    DoublePoint { x: dy, y: -dx }
}

#[derive(Clone, Debug)]
struct OffsetNode {
    contour: Path,
    join_type: JoinType,
    end_type: EndType,
}

/// Polygon offsetting (the C++ `ClipperOffset`).
#[derive(Clone, Debug)]
pub struct ClipperOffset {
    /// Miter limit (default 2).
    pub miter_limit: f64,
    /// Arc tolerance (default 0.25).
    pub arc_tolerance: f64,
    dest_polys: Paths,
    src_poly: Path,
    dest_poly: Path,
    normals: Vec<DoublePoint>,
    delta: f64,
    sin_a: f64,
    sin: f64,
    cos: f64,
    miter_lim: f64,
    steps_per_rad: f64,
    lowest: IntPoint,
    nodes: Vec<OffsetNode>,
}

impl Default for ClipperOffset {
    fn default() -> Self {
        Self::new(2.0, DEF_ARC_TOLERANCE)
    }
}

impl ClipperOffset {
    /// An offsetter with the given miter limit and arc tolerance.
    pub fn new(miter_limit: f64, arc_tolerance: f64) -> Self {
        Self {
            miter_limit,
            arc_tolerance,
            dest_polys: Vec::new(),
            src_poly: Vec::new(),
            dest_poly: Vec::new(),
            normals: Vec::new(),
            delta: 0.0,
            sin_a: 0.0,
            sin: 0.0,
            cos: 0.0,
            miter_lim: 0.0,
            steps_per_rad: 0.0,
            lowest: IntPoint::new(-1, 0),
            nodes: Vec::new(),
        }
    }

    /// Removes every added path.
    pub fn clear(&mut self) {
        self.nodes.clear();
        self.lowest.x = -1;
    }

    /// Adds a path to offset.
    pub fn add_path(&mut self, path: &Path, join_type: JoinType, end_type: EndType) {
        let mut high_i = path.len() as isize - 1;
        if high_i < 0 {
            return;
        }
        if end_type == EndType::ClosedLine || end_type == EndType::ClosedPolygon {
            while high_i > 0 && path[0] == path[high_i as usize] {
                high_i -= 1;
            }
        }
        let mut contour = Vec::with_capacity(high_i as usize + 1);
        contour.push(path[0]);
        let (mut j, mut k) = (0usize, 0usize);
        for i in 1..=high_i as usize {
            if contour[j] != path[i] {
                j += 1;
                contour.push(path[i]);
                if path[i].y > contour[k].y
                    || (path[i].y == contour[k].y && path[i].x < contour[k].x)
                {
                    k = j;
                }
            }
        }
        if end_type == EndType::ClosedPolygon && j < 2 {
            return;
        }
        self.nodes.push(OffsetNode {
            contour,
            join_type,
            end_type,
        });

        if end_type != EndType::ClosedPolygon {
            return;
        }
        let last = self.nodes.len() - 1;
        if self.lowest.x < 0 {
            self.lowest = IntPoint::new(last as CInt, k as CInt);
        } else {
            let ip = self.nodes[self.lowest.x as usize].contour[self.lowest.y as usize];
            let c = self.nodes[last].contour[k];
            if c.y > ip.y || (c.y == ip.y && c.x < ip.x) {
                self.lowest = IntPoint::new(last as CInt, k as CInt);
            }
        }
    }

    /// Adds several paths.
    pub fn add_paths(&mut self, paths: &Paths, join_type: JoinType, end_type: EndType) {
        for p in paths {
            self.add_path(p, join_type, end_type);
        }
    }

    fn fix_orientations(&mut self) {
        if self.lowest.x >= 0 && !orientation(&self.nodes[self.lowest.x as usize].contour) {
            for node in &mut self.nodes {
                if node.end_type == EndType::ClosedPolygon
                    || (node.end_type == EndType::ClosedLine && orientation(&node.contour))
                {
                    node.contour.reverse();
                }
            }
        } else {
            for node in &mut self.nodes {
                if node.end_type == EndType::ClosedLine && !orientation(&node.contour) {
                    node.contour.reverse();
                }
            }
        }
    }

    fn outer_rect(r: IntRect) -> Path {
        vec![
            IntPoint::new(r.left - 10, r.bottom + 10),
            IntPoint::new(r.right + 10, r.bottom + 10),
            IntPoint::new(r.right + 10, r.top - 10),
            IntPoint::new(r.left - 10, r.top - 10),
        ]
    }

    /// Offsets every added path by `delta` into flat paths.
    pub fn execute(&mut self, delta: f64) -> Result<Paths, ClipperError> {
        self.fix_orientations();
        self.do_offset(delta);
        let mut clpr = Clipper::new(0);
        clpr.add_paths(&self.dest_polys, PolyType::Subject, true)?;
        if delta > 0.0 {
            Ok(clpr
                .execute(
                    ClipType::Union,
                    PolyFillType::Positive,
                    PolyFillType::Positive,
                )?
                .unwrap_or_default())
        } else {
            let r = clpr.get_bounds();
            clpr.add_path(&Self::outer_rect(r), PolyType::Subject, true)?;
            clpr.set_reverse_solution(true);
            let mut solution = clpr
                .execute(
                    ClipType::Union,
                    PolyFillType::Negative,
                    PolyFillType::Negative,
                )?
                .unwrap_or_default();
            if !solution.is_empty() {
                solution.remove(0);
            }
            Ok(solution)
        }
    }

    /// Offsets every added path by `delta` into a [`PolyTree`].
    pub fn execute_tree(&mut self, delta: f64) -> Result<PolyTree, ClipperError> {
        self.fix_orientations();
        self.do_offset(delta);
        let mut clpr = Clipper::new(0);
        clpr.add_paths(&self.dest_polys, PolyType::Subject, true)?;
        if delta > 0.0 {
            Ok(clpr
                .execute_tree(
                    ClipType::Union,
                    PolyFillType::Positive,
                    PolyFillType::Positive,
                )
                .unwrap_or_default())
        } else {
            let r = clpr.get_bounds();
            clpr.add_path(&Self::outer_rect(r), PolyType::Subject, true)?;
            clpr.set_reverse_solution(true);
            let mut solution = clpr
                .execute_tree(
                    ClipType::Union,
                    PolyFillType::Negative,
                    PolyFillType::Negative,
                )
                .unwrap_or_default();
            // Remove the outer PolyNode rectangle.
            if solution.nodes[0].childs.len() == 1
                && !solution.nodes[solution.nodes[0].childs[0]]
                    .childs
                    .is_empty()
            {
                let outer = solution.nodes[0].childs[0];
                let outer_childs = solution.nodes[outer].childs.clone();
                solution.nodes[0].childs[0] = outer_childs[0];
                solution.nodes[outer_childs[0]].parent = solution.nodes[outer].parent;
                for &c in &outer_childs[1..] {
                    solution.add_child(0, c);
                }
            } else {
                solution.clear();
            }
            Ok(solution)
        }
    }

    fn do_offset(&mut self, delta: f64) {
        self.dest_polys.clear();
        self.delta = delta;

        // If Zero offset, just copy any CLOSED polygons to dest_polys and return.
        if delta > -TOLERANCE && delta < TOLERANCE {
            for node in &self.nodes {
                if node.end_type == EndType::ClosedPolygon {
                    self.dest_polys.push(node.contour.clone());
                }
            }
            return;
        }

        self.miter_lim = if self.miter_limit > 2.0 {
            2.0 / (self.miter_limit * self.miter_limit)
        } else {
            0.5
        };

        let y = if self.arc_tolerance <= 0.0 {
            DEF_ARC_TOLERANCE
        } else if self.arc_tolerance > delta.abs() * DEF_ARC_TOLERANCE {
            delta.abs() * DEF_ARC_TOLERANCE
        } else {
            self.arc_tolerance
        };
        let mut steps = PI / (1.0 - y / delta.abs()).acos();
        if steps > delta.abs() * PI {
            steps = delta.abs() * PI;
        }
        self.sin = (TWO_PI / steps).sin();
        self.cos = (TWO_PI / steps).cos();
        self.steps_per_rad = steps / TWO_PI;
        if delta < 0.0 {
            self.sin = -self.sin;
        }

        for ni in 0..self.nodes.len() {
            let (join_type, end_type) = (self.nodes[ni].join_type, self.nodes[ni].end_type);
            self.src_poly = self.nodes[ni].contour.clone();
            let len = self.src_poly.len();
            if len == 0 || (delta <= 0.0 && (len < 3 || end_type != EndType::ClosedPolygon)) {
                continue;
            }
            self.dest_poly.clear();
            if len == 1 {
                let s0 = self.src_poly[0];
                if join_type == JoinType::Round {
                    let (mut x, mut yy) = (1.0f64, 0.0f64);
                    let mut j: CInt = 1;
                    while j as f64 <= steps {
                        self.dest_poly.push(IntPoint::new(
                            round(s0.x as f64 + x * delta),
                            round(s0.y as f64 + yy * delta),
                        ));
                        let x2 = x;
                        x = x * self.cos - self.sin * yy;
                        yy = x2 * self.sin + yy * self.cos;
                        j += 1;
                    }
                } else {
                    let (mut x, mut yy) = (-1.0f64, -1.0f64);
                    for _ in 0..4 {
                        self.dest_poly.push(IntPoint::new(
                            round(s0.x as f64 + x * delta),
                            round(s0.y as f64 + yy * delta),
                        ));
                        if x < 0.0 {
                            x = 1.0;
                        } else if yy < 0.0 {
                            yy = 1.0;
                        } else {
                            x = -1.0;
                        }
                    }
                }
                let dp = std::mem::take(&mut self.dest_poly);
                self.dest_polys.push(dp);
                continue;
            }
            // Build normals.
            self.normals.clear();
            for j in 0..len - 1 {
                self.normals
                    .push(get_unit_normal(self.src_poly[j], self.src_poly[j + 1]));
            }
            if end_type == EndType::ClosedLine || end_type == EndType::ClosedPolygon {
                self.normals
                    .push(get_unit_normal(self.src_poly[len - 1], self.src_poly[0]));
            } else {
                self.normals.push(self.normals[len - 2]);
            }

            if end_type == EndType::ClosedPolygon {
                let mut k = len - 1;
                for j in 0..len {
                    self.offset_point(j, &mut k, join_type);
                }
                let dp = std::mem::take(&mut self.dest_poly);
                self.dest_polys.push(dp);
            } else if end_type == EndType::ClosedLine {
                let mut k = len - 1;
                for j in 0..len {
                    self.offset_point(j, &mut k, join_type);
                }
                let dp = std::mem::take(&mut self.dest_poly);
                self.dest_polys.push(dp);
                self.dest_poly.clear();
                // Re-build normals.
                let n = self.normals[len - 1];
                for j in (1..len).rev() {
                    self.normals[j] = DoublePoint {
                        x: -self.normals[j - 1].x,
                        y: -self.normals[j - 1].y,
                    };
                }
                self.normals[0] = DoublePoint { x: -n.x, y: -n.y };
                k = 0;
                for j in (0..len).rev() {
                    self.offset_point(j, &mut k, join_type);
                }
                let dp = std::mem::take(&mut self.dest_poly);
                self.dest_polys.push(dp);
            } else {
                let mut k = 0;
                for j in 1..len - 1 {
                    self.offset_point(j, &mut k, join_type);
                }
                if end_type == EndType::OpenButt {
                    let j = len - 1;
                    let (s, n) = (self.src_poly[j], self.normals[j]);
                    self.dest_poly.push(IntPoint::new(
                        round(s.x as f64 + n.x * delta),
                        round(s.y as f64 + n.y * delta),
                    ));
                    self.dest_poly.push(IntPoint::new(
                        round(s.x as f64 - n.x * delta),
                        round(s.y as f64 - n.y * delta),
                    ));
                } else {
                    let j = len - 1;
                    k = len - 2;
                    self.sin_a = 0.0;
                    self.normals[j] = DoublePoint {
                        x: -self.normals[j].x,
                        y: -self.normals[j].y,
                    };
                    if end_type == EndType::OpenSquare {
                        self.do_square(j, k);
                    } else {
                        self.do_round(j, k);
                    }
                }
                // Re-build normals.
                for j in (1..len).rev() {
                    self.normals[j] = DoublePoint {
                        x: -self.normals[j - 1].x,
                        y: -self.normals[j - 1].y,
                    };
                }
                self.normals[0] = DoublePoint {
                    x: -self.normals[1].x,
                    y: -self.normals[1].y,
                };

                k = len - 1;
                let mut j = k as isize - 1;
                while j > 0 {
                    self.offset_point(j as usize, &mut k, join_type);
                    j -= 1;
                }

                if end_type == EndType::OpenButt {
                    let (s, n) = (self.src_poly[0], self.normals[0]);
                    self.dest_poly.push(IntPoint::new(
                        round(s.x as f64 - n.x * delta),
                        round(s.y as f64 - n.y * delta),
                    ));
                    self.dest_poly.push(IntPoint::new(
                        round(s.x as f64 + n.x * delta),
                        round(s.y as f64 + n.y * delta),
                    ));
                } else {
                    self.sin_a = 0.0;
                    if end_type == EndType::OpenSquare {
                        self.do_square(0, 1);
                    } else {
                        self.do_round(0, 1);
                    }
                }
                let dp = std::mem::take(&mut self.dest_poly);
                self.dest_polys.push(dp);
            }
        }
    }

    fn offset_point(&mut self, j: usize, k: &mut usize, join_type: JoinType) {
        let (nk, nj) = (self.normals[*k], self.normals[j]);
        let s = self.src_poly[j];
        // Cross product.
        self.sin_a = nk.x * nj.y - nj.x * nk.y;
        if (self.sin_a * self.delta).abs() < 1.0 {
            // Dot product.
            let cos_a = nk.x * nj.x + nj.y * nk.y;
            if cos_a > 0.0 {
                // Angle => 0 degrees.
                self.dest_poly.push(IntPoint::new(
                    round(s.x as f64 + nk.x * self.delta),
                    round(s.y as f64 + nk.y * self.delta),
                ));
                return;
            }
            // else angle => 180 degrees
        } else if self.sin_a > 1.0 {
            self.sin_a = 1.0;
        } else if self.sin_a < -1.0 {
            self.sin_a = -1.0;
        }

        if self.sin_a * self.delta < 0.0 {
            self.dest_poly.push(IntPoint::new(
                round(s.x as f64 + nk.x * self.delta),
                round(s.y as f64 + nk.y * self.delta),
            ));
            self.dest_poly.push(s);
            self.dest_poly.push(IntPoint::new(
                round(s.x as f64 + nj.x * self.delta),
                round(s.y as f64 + nj.y * self.delta),
            ));
        } else {
            match join_type {
                JoinType::Miter => {
                    let r = 1.0 + (nj.x * nk.x + nj.y * nk.y);
                    if r >= self.miter_lim {
                        self.do_miter(j, *k, r);
                    } else {
                        self.do_square(j, *k);
                    }
                }
                JoinType::Square => self.do_square(j, *k),
                JoinType::Round => self.do_round(j, *k),
            }
        }
        *k = j;
    }

    fn do_square(&mut self, j: usize, k: usize) {
        let (nk, nj, s) = (self.normals[k], self.normals[j], self.src_poly[j]);
        let dx = (self.sin_a.atan2(nk.x * nj.x + nk.y * nj.y) / 4.0).tan();
        self.dest_poly.push(IntPoint::new(
            round(s.x as f64 + self.delta * (nk.x - nk.y * dx)),
            round(s.y as f64 + self.delta * (nk.y + nk.x * dx)),
        ));
        self.dest_poly.push(IntPoint::new(
            round(s.x as f64 + self.delta * (nj.x + nj.y * dx)),
            round(s.y as f64 + self.delta * (nj.y - nj.x * dx)),
        ));
    }

    fn do_miter(&mut self, j: usize, k: usize, r: f64) {
        let (nk, nj, s) = (self.normals[k], self.normals[j], self.src_poly[j]);
        let q = self.delta / r;
        self.dest_poly.push(IntPoint::new(
            round(s.x as f64 + (nk.x + nj.x) * q),
            round(s.y as f64 + (nk.y + nj.y) * q),
        ));
    }

    fn do_round(&mut self, j: usize, k: usize) {
        let (nk, nj, s) = (self.normals[k], self.normals[j], self.src_poly[j]);
        let a = self.sin_a.atan2(nk.x * nj.x + nk.y * nj.y);
        let steps = (round(self.steps_per_rad * a.abs()) as i32).max(1);

        let (mut x, mut y) = (nk.x, nk.y);
        for _ in 0..steps {
            self.dest_poly.push(IntPoint::new(
                round(s.x as f64 + x * self.delta),
                round(s.y as f64 + y * self.delta),
            ));
            let x2 = x;
            x = x * self.cos - self.sin * y;
            y = x2 * self.sin + y * self.cos;
        }
        self.dest_poly.push(IntPoint::new(
            round(s.x as f64 + nj.x * self.delta),
            round(s.y as f64 + nj.y * self.delta),
        ));
    }
}

// ---------------------------------------------------------------------------
// Miscellaneous public functions
// ---------------------------------------------------------------------------

impl PolyTree {
    /// Number of result nodes, with the C++ `Total` rule: one less when the
    /// first top-level child is not the first node created.
    pub fn total(&self) -> usize {
        let mut result = self.nodes.len() - 1;
        if result > 0 && self.nodes[0].childs.first() != Some(&1) {
            result -= 1;
        }
        result
    }

    fn add_to_paths(&self, n: usize, closed_only: bool, paths: &mut Paths) {
        let node = &self.nodes[n];
        let matches = !closed_only || !node.is_open;
        if !node.contour.is_empty() && matches {
            paths.push(node.contour.clone());
        }
        for &c in &node.childs {
            self.add_to_paths(c, closed_only, paths);
        }
    }

    /// Every contour, depth first.
    pub fn to_paths(&self) -> Paths {
        let mut paths = Vec::new();
        self.add_to_paths(0, false, &mut paths);
        paths
    }

    /// Every closed contour, depth first.
    pub fn closed_paths(&self) -> Paths {
        let mut paths = Vec::new();
        self.add_to_paths(0, true, &mut paths);
        paths
    }

    /// Open contours (top-level children only).
    pub fn open_paths(&self) -> Paths {
        self.nodes[0]
            .childs
            .iter()
            .filter(|&&c| self.nodes[c].is_open)
            .map(|&c| self.nodes[c].contour.clone())
            .collect()
    }
}

/// Removes self-intersections with a strictly simple union.
pub fn simplify_polygons(in_polys: &Paths, fill_type: PolyFillType) -> Result<Paths, ClipperError> {
    let mut c = Clipper::new(0);
    c.set_strictly_simple(true);
    c.add_paths(in_polys, PolyType::Subject, true)?;
    Ok(c.execute(ClipType::Union, fill_type, fill_type)?
        .unwrap_or_default())
}

fn distance_from_line_sqrd(pt: IntPoint, ln1: IntPoint, ln2: IntPoint) -> f64 {
    let a = (ln1.y - ln2.y) as f64;
    let b = (ln2.x - ln1.x) as f64;
    let mut c = a * ln1.x as f64 + b * ln1.y as f64;
    c = a * pt.x as f64 + b * pt.y as f64 - c;
    (c * c) / (a * a + b * b)
}

fn slopes_near_collinear(pt1: IntPoint, pt2: IntPoint, pt3: IntPoint, dist_sqrd: f64) -> bool {
    if (pt1.x - pt2.x).abs() > (pt1.y - pt2.y).abs() {
        if (pt1.x > pt2.x) == (pt1.x < pt3.x) {
            distance_from_line_sqrd(pt1, pt2, pt3) < dist_sqrd
        } else if (pt2.x > pt1.x) == (pt2.x < pt3.x) {
            distance_from_line_sqrd(pt2, pt1, pt3) < dist_sqrd
        } else {
            distance_from_line_sqrd(pt3, pt1, pt2) < dist_sqrd
        }
    } else if (pt1.y > pt2.y) == (pt1.y < pt3.y) {
        distance_from_line_sqrd(pt1, pt2, pt3) < dist_sqrd
    } else if (pt2.y > pt1.y) == (pt2.y < pt3.y) {
        distance_from_line_sqrd(pt2, pt1, pt3) < dist_sqrd
    } else {
        distance_from_line_sqrd(pt3, pt1, pt2) < dist_sqrd
    }
}

fn points_are_close(pt1: IntPoint, pt2: IntPoint, dist_sqrd: f64) -> bool {
    let dx = pt1.x as f64 - pt2.x as f64;
    let dy = pt1.y as f64 - pt2.y as f64;
    (dx * dx) + (dy * dy) <= dist_sqrd
}

/// Removes vertices closer than `distance` to a neighbour or to the line
/// through their neighbours (the C++ `CleanPolygon`, default 1.415).
pub fn clean_polygon(in_poly: &Path, distance: f64) -> Path {
    let mut size = in_poly.len();
    if size == 0 {
        return Vec::new();
    }
    let mut pts: Vec<OutPt> = (0..size)
        .map(|i| OutPt {
            idx: 0,
            pt: in_poly[i],
            next: (i + 1) % size,
            prev: (i + size - 1) % size,
        })
        .collect();
    let exclude = |pts: &mut Vec<OutPt>, op: usize| -> usize {
        let result = pts[op].prev;
        let n = pts[op].next;
        pts[result].next = n;
        pts[n].prev = result;
        pts[result].idx = 0;
        result
    };
    let dist_sqrd = distance * distance;
    let mut op = 0;
    while pts[op].idx == 0 && pts[op].next != pts[op].prev {
        let (p, n) = (pts[op].prev, pts[op].next);
        if points_are_close(pts[op].pt, pts[p].pt, dist_sqrd) {
            op = exclude(&mut pts, op);
            size -= 1;
        } else if points_are_close(pts[p].pt, pts[n].pt, dist_sqrd) {
            exclude(&mut pts, n);
            op = exclude(&mut pts, op);
            size -= 2;
        } else if slopes_near_collinear(pts[p].pt, pts[op].pt, pts[n].pt, dist_sqrd) {
            op = exclude(&mut pts, op);
            size -= 1;
        } else {
            pts[op].idx = 1;
            op = pts[op].next;
        }
    }
    if size < 3 {
        size = 0;
    }
    let mut out = Vec::with_capacity(size);
    for _ in 0..size {
        out.push(pts[op].pt);
        op = pts[op].next;
    }
    out
}

fn minkowski(poly: &Path, path: &Path, is_sum: bool, is_closed: bool) -> Paths {
    let delta = usize::from(is_closed);
    let poly_cnt = poly.len();
    let path_cnt = path.len();
    let pp: Paths = path
        .iter()
        .map(|q| {
            poly.iter()
                .map(|p| {
                    if is_sum {
                        IntPoint::new(q.x + p.x, q.y + p.y)
                    } else {
                        IntPoint::new(q.x - p.x, q.y - p.y)
                    }
                })
                .collect()
        })
        .collect();
    let mut solution = Vec::new();
    for i in 0..(path_cnt + delta).saturating_sub(1) {
        for j in 0..poly_cnt {
            let mut quad = vec![
                pp[i % path_cnt][j % poly_cnt],
                pp[(i + 1) % path_cnt][j % poly_cnt],
                pp[(i + 1) % path_cnt][(j + 1) % poly_cnt],
                pp[i % path_cnt][(j + 1) % poly_cnt],
            ];
            if !orientation(&quad) {
                quad.reverse();
            }
            solution.push(quad);
        }
    }
    solution
}

/// Minkowski sum of `pattern` along `path`.
pub fn minkowski_sum(
    pattern: &Path,
    path: &Path,
    path_is_closed: bool,
) -> Result<Paths, ClipperError> {
    let quads = minkowski(pattern, path, true, path_is_closed);
    let mut c = Clipper::new(0);
    c.add_paths(&quads, PolyType::Subject, true)?;
    Ok(c.execute(
        ClipType::Union,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    )?
    .unwrap_or_default())
}

/// Minkowski difference of two polygons.
pub fn minkowski_diff(poly1: &Path, poly2: &Path) -> Result<Paths, ClipperError> {
    let quads = minkowski(poly1, poly2, false, true);
    let mut c = Clipper::new(0);
    c.add_paths(&quads, PolyType::Subject, true)?;
    Ok(c.execute(
        ClipType::Union,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    )?
    .unwrap_or_default())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(v: &[CInt]) -> Path {
        v.chunks(2).map(|c| IntPoint::new(c[0], c[1])).collect()
    }

    fn square(x0: CInt, y0: CInt, x1: CInt, y1: CInt) -> Path {
        p(&[x0, y0, x1, y0, x1, y1, x0, y1])
    }

    // Expected values below are the outputs of the C++ library for the
    // same input.

    #[test]
    fn union_of_two_overlapping_squares() {
        let mut c = Clipper::new(0);
        c.add_path(&square(0, 0, 10, 10), PolyType::Subject, true)
            .unwrap();
        c.add_path(&square(5, 5, 15, 15), PolyType::Clip, true)
            .unwrap();
        let r = c
            .execute(
                ClipType::Union,
                PolyFillType::EvenOdd,
                PolyFillType::EvenOdd,
            )
            .unwrap()
            .unwrap();
        assert_eq!(
            r,
            vec![p(&[10, 5, 15, 5, 15, 15, 5, 15, 5, 10, 0, 10, 0, 0, 10, 0])]
        );
    }

    #[test]
    fn difference_leaves_a_hole_nested_in_the_tree() {
        let mut c = Clipper::new(0);
        c.add_path(&square(0, 0, 30, 30), PolyType::Subject, true)
            .unwrap();
        c.add_path(&square(10, 10, 20, 20), PolyType::Clip, true)
            .unwrap();
        let r = c
            .execute(
                ClipType::Difference,
                PolyFillType::NonZero,
                PolyFillType::NonZero,
            )
            .unwrap()
            .unwrap();
        assert_eq!(
            r,
            vec![
                p(&[30, 30, 0, 30, 0, 0, 30, 0]),
                p(&[10, 10, 10, 20, 20, 20, 20, 10])
            ]
        );
        let mut c = Clipper::new(0);
        c.add_path(&square(0, 0, 30, 30), PolyType::Subject, true)
            .unwrap();
        c.add_path(&square(10, 10, 20, 20), PolyType::Clip, true)
            .unwrap();
        let t = c
            .execute_tree(
                ClipType::Difference,
                PolyFillType::NonZero,
                PolyFillType::NonZero,
            )
            .unwrap();
        assert_eq!(t.total(), 2);
        let outer = t.nodes[0].childs[0];
        let hole = t.nodes[outer].childs[0];
        assert!(!t.is_hole(outer));
        assert!(t.is_hole(hole));
    }

    #[test]
    fn open_paths_need_a_tree_and_are_clipped_as_lines() {
        let mut c = Clipper::new(0);
        c.add_path(&p(&[-5, 5, 5, 5, 15, 5]), PolyType::Subject, false)
            .unwrap();
        assert_eq!(
            c.execute(
                ClipType::Intersection,
                PolyFillType::NonZero,
                PolyFillType::NonZero
            ),
            Err(ClipperError(
                "Error: PolyTree struct is needed for open path clipping."
            ))
        );
        assert_eq!(
            Clipper::new(0).add_path(&p(&[0, 0, 1, 1]), PolyType::Clip, false),
            Err(ClipperError("AddPath: Open paths must be subject."))
        );
        let mut c = Clipper::new(0);
        c.add_path(&square(0, 0, 10, 10), PolyType::Subject, true)
            .unwrap();
        c.add_path(&square(0, 0, 10, 10), PolyType::Clip, true)
            .unwrap();
        c.add_path(&p(&[-5, 5, 5, 5, 15, 5]), PolyType::Subject, false)
            .unwrap();
        let t = c
            .execute_tree(
                ClipType::Intersection,
                PolyFillType::NonZero,
                PolyFillType::NonZero,
            )
            .unwrap();
        assert_eq!(t.closed_paths(), vec![p(&[10, 10, 0, 10, 0, 0, 10, 0])]);
        assert_eq!(t.open_paths(), vec![p(&[10, 5, 5, 5, 0, 5])]);
    }

    #[test]
    fn strictly_simple_splits_a_bow_tie() {
        let mut c = Clipper::new(IO_STRICTLY_SIMPLE);
        c.add_path(&p(&[0, 0, 10, 10, 10, 0, 0, 10]), PolyType::Subject, true)
            .unwrap();
        let r = c
            .execute(
                ClipType::Union,
                PolyFillType::NonZero,
                PolyFillType::NonZero,
            )
            .unwrap()
            .unwrap();
        assert_eq!(r, vec![p(&[10, 10, 5, 5, 10, 0]), p(&[5, 5, 0, 10, 0, 0])]);
    }

    #[test]
    fn out_of_range_coordinates_are_refused() {
        let far = HI_RANGE + 1;
        assert_eq!(
            Clipper::new(0).add_path(&p(&[0, 0, far, 0, 0, 5]), PolyType::Subject, true),
            Err(ClipperError("Coordinate outside allowed range"))
        );
        let mut c = Clipper::new(0);
        assert!(
            !c.add_path(&p(&[0, 0, 5, 0, 10, 0]), PolyType::Subject, true)
                .unwrap()
        );
    }

    #[test]
    fn offsets_match_the_library() {
        let mut o = ClipperOffset::new(2.0, 0.25);
        o.add_path(
            &square(0, 0, 100, 100),
            JoinType::Round,
            EndType::ClosedPolygon,
        );
        let r = o.execute(10.0).unwrap();
        assert_eq!(
            r,
            vec![p(&[
                104, -9, 108, -6, 110, -2, 110, 100, 109, 104, 106, 108, 102, 110, 0, 110, -4, 109,
                -8, 106, -10, 102, -10, 0, -9, -4, -6, -8, -2, -10, 100, -10
            ])]
        );
        let mut o = ClipperOffset::new(2.0, 0.25);
        o.add_path(
            &p(&[0, 0, 100, 0, 100, 60]),
            JoinType::Miter,
            EndType::OpenButt,
        );
        assert_eq!(
            o.execute(5.0).unwrap(),
            vec![p(&[105, 60, 95, 60, 95, 5, 0, 5, 0, -5, 105, -5])]
        );
        let mut o = ClipperOffset::new(2.0, 0.25);
        o.add_path(
            &square(0, 0, 100, 100),
            JoinType::Square,
            EndType::ClosedPolygon,
        );
        assert_eq!(
            o.execute(-10.0).unwrap(),
            vec![p(&[90, 90, 10, 90, 10, 10, 90, 10])]
        );
        let t = {
            let mut o = ClipperOffset::new(2.0, 0.25);
            o.add_path(
                &square(0, 0, 100, 100),
                JoinType::Square,
                EndType::ClosedPolygon,
            );
            o.execute_tree(-10.0).unwrap()
        };
        assert_eq!(t.to_paths(), vec![p(&[90, 90, 10, 90, 10, 10, 90, 10])]);
        assert_eq!(t.total(), 1);
    }

    #[test]
    fn helpers_follow_the_library_rules() {
        assert_eq!(round(2.5), 3);
        assert_eq!(round(-2.5), -3);
        assert_eq!(round(-2.4), -2);
        let sq = square(0, 0, 10, 10);
        assert_eq!(area(&sq), 100.0);
        assert!(orientation(&sq));
        assert_eq!(point_in_polygon(IntPoint::new(5, 5), &sq), 1);
        assert_eq!(point_in_polygon(IntPoint::new(10, 5), &sq), -1);
        assert_eq!(point_in_polygon(IntPoint::new(11, 5), &sq), 0);
        assert_eq!(
            clean_polygon(&p(&[0, 0, 5, 0, 10, 0, 10, 10, 10, 11, 0, 10]), 1.415),
            p(&[0, 0, 10, 0, 10, 11, 0, 10])
        );
    }
}

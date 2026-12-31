//! The CAM processor's DXF drawing: the board outline and its holes, the copper of
//! the outer layers (unconnected pads first, then each signal), and the drills.
//!
//! The file is a bare header and an entities section. Each group is its code and
//! value joined by a line feed; groups are joined by line feeds, with none after
//! the last. Areas are closed `POLYLINE`s and drills are `CIRCLE`s.
use super::board_dxf::{
    Drill, Pt, dimension_shape, drill_sources, drilled_holes, pads_copper, per_signal_copper,
    slot_contours,
};
use super::*;
use crate::eagle::xml::XmlDocument;

/// The copper layers written: the stack's top and bottom.
const COPPER: [i32; 2] = [1, 16];

/// Characters taken out of a signal name before it is used in a layer name.
const NAME_STRIP: &str = "`~!@#$%^&*()\u{2014}+=|:;<>\u{ab}\u{bb},.?/{}'\"\\";

/// A double as the engine's variant prints it: the shortest digits that read back
/// to the same value, in decimal notation unless exponent notation (with a signed,
/// at least two-digit exponent) is strictly shorter. Negative zero prints `0`.
#[must_use]
pub fn number(v: f64) -> String {
    if v == 0.0 {
        return "0".into();
    }
    let neg = if v < 0.0 { "-" } else { "" };
    let e = format!("{:e}", v.abs());
    let (mantissa, exp) = e.split_once('e').unwrap_or((&e, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let digits: String = mantissa.chars().filter(char::is_ascii_digit).collect();
    let n = i32::try_from(digits.len()).unwrap_or(i32::MAX);
    let decimal = if exp >= 0 {
        if n <= exp + 1 {
            format!(
                "{digits}{}",
                "0".repeat(usize::try_from(exp + 1 - n).unwrap_or(0))
            )
        } else {
            let k = usize::try_from(exp + 1).unwrap_or(0);
            format!("{}.{}", &digits[..k], &digits[k..])
        }
    } else {
        format!(
            "0.{}{digits}",
            "0".repeat(usize::try_from(-exp - 1).unwrap_or(0))
        )
    };
    let point = if digits.len() > 1 {
        format!("{}.{}", &digits[..1], &digits[1..])
    } else {
        digits.clone()
    };
    let sign = if exp < 0 { '-' } else { '+' };
    let scientific = format!("{point}e{sign}{:02}", exp.unsigned_abs());
    if scientific.len() < decimal.len() {
        format!("{neg}{scientific}")
    } else {
        format!("{neg}{decimal}")
    }
}

/// The creation date: days since the Julian epoch, from 100 ns ticks since 1970.
#[must_use]
#[allow(clippy::cast_precision_loss)]
pub fn julian(ticks: i64) -> String {
    format!(
        "{:.8}",
        ((ticks as f64 / 864_000_000_000.0) * 24.0 + 58_574_100.0) / 24.0
    )
}

/// A signal name as a layer name suffix.
fn layer_suffix(name: &str) -> String {
    name.chars().filter(|c| !NAME_STRIP.contains(*c)).collect()
}

struct Out {
    groups: Vec<(i32, String)>,
    inch: bool,
}

impl Out {
    fn group(&mut self, code: i32, value: impl Into<String>) {
        self.groups.push((code, value.into()));
    }

    #[allow(clippy::cast_precision_loss)]
    fn coord(&self, v: i64) -> String {
        number(if self.inch {
            v as f64 / 8_128_000.0
        } else {
            v as f64 * 3.125e-06
        })
    }

    fn entity(&mut self, kind: &str) {
        self.group(0, kind);
        self.group(100, "AcDbEntity");
        self.group(67, "0");
    }

    fn polyline(&mut self, layer: &str, points: impl Iterator<Item = (i64, i64)>) {
        self.entity("POLYLINE");
        self.group(66, "1");
        self.group(8, layer);
        self.group(100, "AcDb2dPolyline ");
        for code in [10, 20, 30] {
            self.group(code, "0.0");
        }
        self.group(70, "1");
        for (x, y) in points {
            self.entity("VERTEX");
            self.group(8, layer);
            self.group(100, "AcDbVertex");
            let (x, y) = (self.coord(x), self.coord(y));
            self.group(10, x);
            self.group(20, y);
            self.group(30, "0");
        }
        self.group(0, "SEQEND");
    }

    #[allow(clippy::cast_precision_loss)]
    fn circle(&mut self, layer: &str, d: &Drill) {
        self.entity("CIRCLE");
        self.group(8, layer);
        self.group(100, "AcDbCircle");
        let (x, y) = (self.coord(d.x), self.coord(d.y));
        self.group(10, x);
        self.group(20, y);
        self.group(30, "0");
        let r = if self.inch {
            d.d as f64 / 8_128_000.0
        } else {
            d.d as f64 * 3.125e-06
        } * 0.5;
        self.group(40, number(r));
    }

    fn text(&self) -> String {
        self.groups
            .iter()
            .map(|(c, v)| format!("{c}\n{v}"))
            .collect::<Vec<_>>()
            .join("\n")
    }
}

/// The drawing of one board, created at `ticks` (100 ns since 1970, UTC).
pub(super) fn render_at(
    doc: &XmlDocument,
    name: &str,
    fmt: &Format,
    o: &Value,
    ticks: i64,
) -> Result<String> {
    let split = o["signals_on_individual_layers"] == true;
    let mut out = Out {
        groups: Vec::new(),
        inch: fmt.inch,
    };
    out.group(0, "SECTION");
    out.group(2, "HEADER");
    out.group(9, "$ANGDIR");
    out.group(70, "1");
    out.group(9, "$AUNITS");
    out.group(70, "0");
    if !name.is_empty() {
        out.group(9, "$PROJECTNAME");
        out.group(1, name);
    }
    out.group(9, "$TDCREATE");
    out.group(40, julian(ticks));
    out.group(9, "$INSUNITS");
    out.group(70, if fmt.inch { "1" } else { "4" });
    out.group(0, "ENDSEC");
    out.group(0, "SECTION");
    out.group(2, "ENTITIES");
    // The board shape: one outline and the loops inside it, or nothing at all.
    if let Some((outline, mut holes)) = detected_shape(doc) {
        holes.extend(drilled_holes(doc));
        out.polyline("outline", outline.iter().copied());
        for p in &holes {
            out.polyline("holes", p.iter().copied());
        }
    }
    // Copper: unconnected pads per layer, then each signal on each layer.
    let mut signals: Vec<Vec<(String, Vec<crate::clipper::Path>)>> = Vec::new();
    for layer in COPPER {
        // A first pass fills every pour, so that rank cutting sees all of them.
        let mut pours = Vec::new();
        let _ = per_signal_copper(doc, layer, &mut pours);
        let pads = pads_copper(doc, layer);
        let base = format!("{layer}_copper");
        for p in &pads {
            out.polyline(&base, p.iter().map(|q| (q.x, q.y)));
        }
        signals.push(per_signal_copper(doc, layer, &mut pours));
    }
    let order: Vec<String> = doc
        .root
        .child("drawing")
        .and_then(|d| d.child("board"))
        .and_then(|b| b.child("signals"))
        .map(|s| {
            s.children_named("signal")
                .filter_map(|e| e.attr("name").map(str::to_owned))
                .collect()
        })
        .unwrap_or_default();
    for sig in &order {
        for (k, layer) in COPPER.iter().enumerate() {
            let Some((_, paths)) = signals[k].iter().find(|(n, _)| n == sig) else {
                continue;
            };
            let lname = if split {
                format!("{layer}_copper_{}", layer_suffix(sig))
            } else {
                format!("{layer}_copper")
            };
            for p in paths {
                out.polyline(&lname, p.iter().map(|q| (q.x, q.y)));
            }
        }
    }
    // Plated slots, largest first.
    for c in slot_contours(doc) {
        out.polyline("slots_PTH", c.iter().copied());
    }
    // Drills: package holes, plain holes, pads and vias, sorted largest first.
    let (plain, pads, pkg, vias) = drill_sources(doc);
    let mut drills: Vec<Drill> = pkg
        .into_iter()
        .chain(plain)
        .chain(pads)
        .chain(vias)
        .collect();
    crate::stdsort::sort_by(&mut drills, |a, b| {
        a.d > b.d || (a.d == b.d && (a.from < b.from || (a.from == b.from && a.to < b.to)))
    });
    for d in &drills {
        let layer = if d.kind == "via" {
            format!("drills_via_{}_{}", d.from, d.to)
        } else {
            format!("drills_{}", d.kind)
        };
        out.circle(&layer, d);
    }
    out.group(0, "ENDSEC");
    out.group(0, "EOF");
    Ok(out.text())
}

/// The drawing of one board, created now.
pub(super) fn render(doc: &XmlDocument, name: &str, fmt: &Format, o: &Value) -> Result<String> {
    let ticks = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| i64::try_from(d.as_nanos() / 100).unwrap_or(i64::MAX));
    render_at(doc, name, fmt, o, ticks)
}

/// The sign of the turn from `a`–`b` to `a`–`c`.
fn turn(a: Pt, b: Pt, c: Pt) -> i128 {
    ((b.0 - a.0) as i128 * (c.1 - a.1) as i128 - (b.1 - a.1) as i128 * (c.0 - a.0) as i128).signum()
}

/// Whether edges `i` and `j` of a closed loop cross at a point inside both.
fn edges_cross(p: &[Pt], i: usize, j: usize) -> bool {
    let (a, b, c, d) = (p[i], p[i + 1], p[j], p[j + 1]);
    turn(a, b, c) * turn(a, b, d) < 0 && turn(c, d, a) * turn(c, d, b) < 0
}

/// Whether edges `i < j` of a closed loop of `n` edges are not neighbours along it (the
/// closing pair included).
fn apart(n: usize, i: usize, j: usize) -> bool {
    j >= i + 2 && !(i == 0 && j == n - 1)
}

/// The edges of a closed loop sorted into the cells of a square grid over it, each edge in
/// every cell its box touches, so every pair of edges that can cross shares a cell. `None`
/// when the loop is small, or its edges would fill too many cells, and every pair has to be
/// tested.
fn grid_cells(p: &[Pt]) -> Option<Vec<Vec<usize>>> {
    let n = p.len().saturating_sub(1);
    if n < 64 {
        return None;
    }
    let (x0, y0, x1, y1) = bounds(p);
    let side = (n as f64).sqrt().ceil() as i64;
    let w = ((x1 - x0) / side + 1).max(1);
    let h = ((y1 - y0) / side + 1).max(1);
    let cell = |x: i64, y: i64| ((x - x0) / w, (y - y0) / h);
    let mut cells: std::collections::HashMap<(i64, i64), Vec<usize>> =
        std::collections::HashMap::new();
    let mut filled = 0usize;
    for i in 0..n {
        let (a, b) = (p[i], p[i + 1]);
        let (cx0, cy0) = cell(a.0.min(b.0), a.1.min(b.1));
        let (cx1, cy1) = cell(a.0.max(b.0), a.1.max(b.1));
        filled += ((cx1 - cx0 + 1) * (cy1 - cy0 + 1)) as usize;
        if filled > 16 * n {
            return None;
        }
        for cx in cx0..=cx1 {
            for cy in cy0..=cy1 {
                cells.entry((cx, cy)).or_default().push(i);
            }
        }
    }
    Some(cells.into_values().collect())
}

/// Calls `f` with each pair of non-neighbouring edges `(i, j)`, `i < j`, of one grid cell
/// whose x ranges overlap, and stops at the first pair `f` accepts. The cell's edges are
/// swept in order of their left ends, so a crowded cell of edges side by side costs about as
/// many tests as it has edges, and nothing is collected first.
fn sweep_cell(p: &[Pt], edges: &[usize], mut f: impl FnMut(usize, usize) -> bool) -> bool {
    let n = p.len() - 1;
    let span = |i: usize| (p[i].0.min(p[i + 1].0), p[i].0.max(p[i + 1].0));
    let mut order: Vec<usize> = edges.to_vec();
    order.sort_by_key(|&i| span(i).0);
    for (k, &a) in order.iter().enumerate() {
        let right = span(a).1;
        for &b in &order[k + 1..] {
            if span(b).0 > right {
                break;
            }
            let (i, j) = (a.min(b), a.max(b));
            if apart(n, i, j) && f(i, j) {
                return true;
            }
        }
    }
    false
}

/// Whether a closed loop crosses itself (two edges that are not neighbours cross).
///
/// Only the edge pairs that share a grid cell and overlap in x are tested, which gives the
/// same answer as testing every pair.
fn crosses_itself(p: &[Pt]) -> bool {
    let n = p.len().saturating_sub(1);
    match grid_cells(p) {
        Some(cells) => cells
            .iter()
            .any(|edges| sweep_cell(p, edges, |i, j| edges_cross(p, i, j))),
        None => (0..n).any(|i| (i + 2..n).any(|j| apart(n, i, j) && edges_cross(p, i, j))),
    }
}

/// Whether `pt` lies inside the closed loop `poly` (even-odd rule).
fn inside(pt: Pt, poly: &[Pt]) -> bool {
    let mut c = false;
    for e in poly.windows(2) {
        let (a, b) = (e[0], e[1]);
        if (a.1 > pt.1) != (b.1 > pt.1) {
            // Left of the edge's crossing at pt's height, exactly.
            let lhs = (pt.0 - a.0) as i128 * (b.1 - a.1) as i128;
            let rhs = (pt.1 - a.1) as i128 * (b.0 - a.0) as i128;
            if (b.1 > a.1 && lhs < rhs) || (b.1 < a.1 && lhs > rhs) {
                c = !c;
            }
        }
    }
    c
}

/// The sign of `v`: -1, 0 or 1.
fn sign(v: i64) -> i64 {
    v.signum()
}

/// Whether every point of `inner` lies inside the closed loop `outer` (its first point
/// repeated at the end), as the board-shape code tests a cut-out against the outline: a
/// point on `outer`'s boundary counts as `on_edge`, and no edge of `inner` is tested
/// against `outer`'s edges. An `outer` without points holds nothing.
fn all_inside(outer: &[Pt], inner: &[Pt], on_edge: bool) -> bool {
    inner
        .iter()
        .all(|&pt| point_in(outer, pt).unwrap_or(on_edge))
}

/// Where `pt` lies against the closed loop `poly`: `Some(true)` inside, `Some(false)`
/// outside, `None` on its boundary. A crossing is found by walking the vertices with the
/// side (left or right of `pt`'s abscissa) of the last vertex off that vertical; each side
/// change compares the edge's height at `pt`, truncated to a whole unit, with `pt`'s.
fn point_in(poly: &[Pt], pt: Pt) -> Option<bool> {
    let (x, y) = pt;
    let Some(&first) = poly.first() else {
        return Some(false);
    };
    let mut inside = false;
    // The side of the last vertex off the vertical through `pt`.
    let mut side;
    // Whether the previous vertex is on that vertical, and if so its height's sign.
    let mut on_vertical;
    let mut height = 0;
    let dx = first.0 - x;
    if dx != 0 {
        side = sign(dx);
        on_vertical = false;
    } else {
        let dy = first.1 - y;
        if dy == 0 {
            return None;
        }
        height = sign(dy);
        // Back from the last distinct vertex to the first one off the vertical.
        let mut k = poly.len().saturating_sub(2);
        loop {
            if k == 0 {
                return Some(false);
            }
            let q = poly[k];
            if q.0 != x {
                side = sign(q.0 - x);
                break;
            }
            if sign(q.1 - y) != height {
                return None;
            }
            k -= 1;
        }
        on_vertical = true;
    }
    for i in 1..poly.len() {
        let (prev, cur) = (poly[i - 1], poly[i]);
        let dx = cur.0 - x;
        if dx == 0 {
            let dy = sign(cur.1 - y);
            if dy == 0 {
                return None;
            }
            if on_vertical && height != dy {
                return None;
            }
            on_vertical = true;
            height = dy;
            continue;
        }
        on_vertical = false;
        let s = sign(dx);
        if s == side {
            continue;
        }
        side = s;
        let (before, after) = (sign(prev.1 - y), sign(cur.1 - y));
        height = before;
        let cross = if before < 0 {
            after >= 0
        } else if before == 0 || after < 1 {
            if before == 0 && after == 0 {
                return None;
            }
            true
        } else {
            false
        };
        if before < 0 && after < 0 {
            inside = !inside;
        } else if cross {
            let at = ((cur.1 - prev.1) as f64 * (x - prev.0) as f64 / (cur.0 - prev.0) as f64)
                as i64
                + prev.1;
            if at < y {
                inside = !inside;
            } else if at == y {
                return None;
            }
        }
    }
    Some(inside)
}

/// The corner-to-corner box of a loop.
fn bounds(p: &[Pt]) -> (i64, i64, i64, i64) {
    p.iter()
        .fold((i64::MAX, i64::MAX, i64::MIN, i64::MIN), |b, q| {
            (b.0.min(q.0), b.1.min(q.1), b.2.max(q.0), b.3.max(q.1))
        })
}

/// The outline and holes of a board, when it has a shape.
pub(super) fn detected_shape(doc: &XmlDocument) -> Option<(Vec<Pt>, Vec<Vec<Pt>>)> {
    let (loops, circles, cycles) = dimension_shape(doc);
    let offered: Vec<Vec<Pt>> = cycles.into_iter().chain(circles.iter().cloned()).collect();
    let loops: Vec<Vec<Pt>> = loops.into_iter().chain(circles).collect();
    board_shape(&loops, &offered)
}

/// The board shape from the dimension loops, as the CAM processor detects it.
///
/// Loops that cross themselves are left out. The shape exists only when exactly one
/// loop does not start inside another; the outline is then the loop whose box encloses each
/// earlier pick's box, and the holes are the other loops inside it, in loop order.
fn board_shape(loops: &[Vec<Pt>], offered: &[Vec<Pt>]) -> Option<(Vec<Pt>, Vec<Vec<Pt>>)> {
    let loops: Vec<&Vec<Pt>> = loops.iter().filter(|l| !crosses_itself(l)).collect();
    let by_len: Vec<&Vec<Pt>> = offered.iter().filter(|l| !crosses_itself(l)).collect();
    let tops = loops
        .iter()
        .enumerate()
        .filter(|&(i, l)| {
            !loops
                .iter()
                .enumerate()
                .any(|(j, o)| i != j && inside(l[0], o))
        })
        .count();
    if tops != 1 {
        return None;
    }
    let mut pick: Option<&Vec<Pt>> = None;
    for l in &by_len {
        pick = match pick {
            None => Some(l),
            Some(c) => {
                let (a, b) = (bounds(c), bounds(l));
                if b.0 < a.0 && b.1 < a.1 && a.2 < b.2 && a.3 < b.3 {
                    Some(l)
                } else {
                    Some(c)
                }
            }
        };
    }
    let outline = pick?;
    let holes = loops
        .iter()
        .filter(|l| **l != outline && all_inside(outline, l, false))
        .map(|l| (*l).clone())
        .collect();
    Some((outline.clone(), holes))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every pair of non-neighbouring edges, tested one by one.
    fn crosses_pairwise(p: &[Pt]) -> bool {
        let n = p.len() - 1;
        (0..n).any(|i| {
            (i + 2..n).any(|j| {
                !(i == 0 && j == n - 1) && {
                    let (a, b, c, d) = (p[i], p[i + 1], p[j], p[j + 1]);
                    turn(a, b, c) * turn(a, b, d) < 0 && turn(c, d, a) * turn(c, d, b) < 0
                }
            })
        })
    }

    #[test]
    fn points_on_the_boundary_are_neither_inside_nor_outside() {
        // A right triangle with a vertical, a horizontal and a slanted edge.
        let tri: Vec<Pt> = vec![(0, 0), (100, 0), (0, 100), (0, 0)];
        assert_eq!(point_in(&tri, (20, 20)), Some(true));
        assert_eq!(point_in(&tri, (80, 80)), Some(false));
        assert_eq!(point_in(&tri, (-5, 50)), Some(false));
        assert_eq!(point_in(&tri, (50, 50)), None, "slanted edge");
        assert_eq!(point_in(&tri, (0, 40)), None, "vertical edge");
        assert_eq!(point_in(&tri, (40, 0)), None, "horizontal edge");
        assert_eq!(point_in(&tri, (100, 0)), None, "vertex");
        assert_eq!(point_in(&tri, (0, 0)), None, "first vertex");
        // A cut-out with a vertex on the outline is not a hole; one wholly inside is.
        assert!(!all_inside(
            &tri,
            &[(10, 10), (50, 50), (10, 50), (10, 10)],
            false
        ));
        assert!(all_inside(
            &tri,
            &[(10, 10), (40, 10), (10, 40), (10, 10)],
            false
        ));
    }

    #[test]
    fn grid_self_crossing_test_agrees_with_every_pair() {
        let mut seed = 0x2545_f491_4f6c_dd1d_u64;
        let mut next = |m: i64| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed % m as u64) as i64
        };
        let (mut crossed, mut clean, mut gridded) = (0, 0, 0);
        for case in 0..400 {
            let n = 60 + next(140) as usize;
            let mut p: Vec<Pt> = if case % 3 == 2 {
                // A round loop with two vertices two apart swapped: it crosses itself only
                // where the swap is, among cells that hold few edges.
                let mut p: Vec<Pt> = (0..n)
                    .map(|k| {
                        let t = std::f64::consts::TAU * k as f64 / n as f64;
                        ((1e6 * t.cos()) as i64, (1e6 * t.sin()) as i64)
                    })
                    .collect();
                let k = next(n as i64 - 3) as usize;
                p.swap(k, k + 2);
                p
            } else if case % 3 == 0 {
                // A random walk: usually crosses itself somewhere.
                let mut at = (0, 0);
                (0..n)
                    .map(|_| {
                        at = (at.0 + next(2001) - 1000, at.1 + next(2001) - 1000);
                        at
                    })
                    .collect()
            } else {
                // A star-shaped loop around the origin: never crosses itself, but its
                // edges crowd the same cells near the centre.
                (0..n)
                    .map(|k| {
                        let t = std::f64::consts::TAU * k as f64 / n as f64;
                        let r = 1000.0 + next(100_000) as f64;
                        ((r * t.cos()) as i64, (r * t.sin()) as i64)
                    })
                    .collect()
            };
            p.push(p[0]);
            let want = crosses_pairwise(&p);
            assert_eq!(crosses_itself(&p), want, "case {case}");
            if want {
                crossed += 1;
            } else {
                clean += 1;
            }
            // Every pair whose boxes overlap, so every pair that can cross, is among the
            // grid's candidates.
            let Some(cells) = grid_cells(&p) else {
                continue;
            };
            let mut pairs = std::collections::HashSet::new();
            for edges in &cells {
                sweep_cell(&p, edges, |i, j| {
                    pairs.insert((i, j));
                    false
                });
            }
            gridded += 1;
            let m = p.len() - 1;
            for i in 0..m {
                for j in i + 2..m {
                    let (e, f) = (bounds(&p[i..i + 2]), bounds(&p[j..j + 2]));
                    let overlap = e.0 <= f.2 && f.0 <= e.2 && e.1 <= f.3 && f.1 <= e.3;
                    if !(i == 0 && j == m - 1) && overlap {
                        assert!(pairs.contains(&(i, j)), "case {case}: {i} {j}");
                    }
                }
            }
        }
        assert!(
            crossed > 100 && clean > 50 && gridded > 300,
            "{crossed} {clean} {gridded}"
        );
    }

    #[test]
    fn dense_rings_are_tested_quickly() {
        let side = 12_500;
        let mut p: Vec<Pt> = Vec::new();
        for s in 0..4 {
            for k in 0..side {
                let f = 32_000_000 * k / side;
                p.push(
                    [
                        (f, 0),
                        (32_000_000, f),
                        (32_000_000 - f, 32_000_000),
                        (0, 32_000_000 - f),
                    ][s],
                );
            }
        }
        p.push(p[0]);
        let t = std::time::Instant::now();
        assert!(!crosses_itself(&p));
        assert!(t.elapsed().as_secs() < 5, "{:?}", t.elapsed());
    }

    #[test]
    fn a_crowded_zigzag_is_tested_quickly() {
        // A 1,000 mm square whose first 3 mm of one edge are 30,000 wires stepping 0.0001 mm
        // forward and alternating between two heights: every zigzag edge falls in one cell.
        let step = 32;
        let side = 320_000_000;
        let mut p: Vec<Pt> = (0..30_000).map(|k| (k * step, (k % 2) * step)).collect();
        p.extend([(side, 0), (side, side), (0, side), (0, 0)]);
        let t = std::time::Instant::now();
        assert!(!crosses_itself(&p));
        assert!(t.elapsed().as_secs() < 5, "{:?}", t.elapsed());
    }

    #[test]
    fn numbers_print_like_the_engine() {
        for (v, s) in [
            (0.0, "0"),
            (-0.0, "0"),
            (40.0, "40"),
            (0.0001, "1e-04"),
            (0.00010250000000000002, "0.00010250000000000002"),
            (-0.47000000000000003, "-0.47000000000000003"),
            (1e5, "1e+05"),
            (123_000.0, "123000"),
            (3.125e-06, "3.125e-06"),
        ] {
            assert_eq!(number(v), s, "{v}");
        }
    }

    #[test]
    fn the_creation_date_is_a_julian_day() {
        assert_eq!(julian(0), "2440587.50000000");
    }

    #[test]
    fn signal_names_lose_punctuation_but_keep_hyphens() {
        assert_eq!(layer_suffix("+5V"), "5V");
        assert_eq!(layer_suffix("5-GND"), "5-GND");
        assert_eq!(layer_suffix("A(1)/B.c"), "A1Bc");
    }

    /// FNV-1a over the bytes, as the vector file records each expected drawing.
    fn fnv(t: &str) -> u64 {
        t.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| {
            (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3)
        })
    }

    /// A rectangle on the board's dimension layer from `x0` to `x1` mm, 30 mm tall, read as a
    /// saved board is read.
    fn strip(x0: &str, x1: &str) -> crate::eagle::EagleFile {
        let w = |a: (&str, &str), b: (&str, &str)| {
            format!(
                r#"<wire x1="{}" y1="{}" x2="{}" y2="{}" width="0" layer="20"/>"#,
                a.0, a.1, b.0, b.1
            )
        };
        let (a, b, c, d) = ((x0, "0"), (x1, "0"), (x1, "30"), (x0, "30"));
        crate::eagle::EagleFile::parse(&format!(
            "<eagle version=\"9.7.0\"><drawing><board><plain>{}{}{}{}</plain><libraries/><elements/><signals/></board></drawing></eagle>",
            w(a, b),
            w(b, c),
            w(c, d),
            w(d, a)
        ))
        .unwrap()
    }

    /// The vertices of the drawing's outline.
    fn outline_of(f: &crate::eagle::EagleFile) -> Vec<(String, String)> {
        let fmt = Format {
            inch: false,
            integer: 3,
            decimal: 4,
        };
        let o = serde_json::json!({ "signals_on_individual_layers": false });
        let text = render_at(&f.doc, "b", &fmt, &o, 0).unwrap();
        let lines: Vec<&str> = text.split('\n').collect();
        let mut out = Vec::new();
        for (i, l) in lines.iter().enumerate() {
            if *l == "AcDbVertex" && lines[i - 2] == "outline" {
                out.push((lines[i + 2].to_string(), lines[i + 4].to_string()));
            }
        }
        out
    }

    /// A board of dimension wires joining the points, the last one with a curve.
    fn ring(points: &[(i32, i32)], curve: i32, signals: &str) -> crate::eagle::EagleFile {
        let n = points.len();
        let wires: String = (0..n)
            .map(|i| {
                let ((x1, y1), (x2, y2)) = (points[i], points[(i + 1) % n]);
                let c = if i + 1 == n { curve } else { 0 };
                format!(
                    r#"<wire x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" width="0" layer="20" curve="{c}"/>"#
                )
            })
            .collect();
        crate::eagle::EagleFile::parse(&format!(
            "<eagle version=\"9.7.0\"><drawing><board><plain>{wires}</plain><libraries/><elements/><signals>{signals}</signals></board></drawing></eagle>"
        ))
        .unwrap()
    }

    #[test]
    fn far_corners_leave_the_loops_that_still_enclose_something() {
        // The far corners read as x = 0: a line and an arc between two points remain.
        let arc = ring(&[(2010, 10), (2050, 10), (2050, 40), (2010, 40)], 120, "");
        assert_eq!(outline_of(&arc).len(), 26);
        // Here only a line there and back remains, or three points on one line.
        let flat = [(-2100, 10), (2100, 10), (5, 1500)];
        assert!(outline_of(&ring(&flat, 0, "")).is_empty());
        let notch = [
            (-2010, -2010),
            (2010, -2010),
            (2010, 2010),
            (5, 2010),
            (5, 0),
            (-5, 0),
            (-5, 2010),
            (-2010, 2010),
        ];
        assert!(outline_of(&ring(&notch, 0, "")).is_empty());
    }

    #[test]
    fn a_pour_that_crosses_itself_is_only_poured_without_a_board_outline() {
        // The arc cuts the opposite side twice.
        let pour = r#"<signal name="G"><polygon width="0.3" layer="1" pour="hatch" spacing="1.27" orphans="yes"><vertex x="50" y="10" curve="90"/><vertex x="10" y="10"/><vertex x="10" y="12"/><vertex x="50" y="12"/></polygon></signal>"#;
        let copper = |far: i32| {
            let f = ring(&[(0, 0), (far, 0), (far, 60), (0, 60)], 0, pour);
            let sheets = per_signal_copper(&f.doc, 1, &mut Vec::new());
            sheets.iter().map(|(_, c)| c.len()).sum::<usize>()
        };
        assert_eq!(copper(60), 0);
        // This board's far side reads as x = 0, so it has no outline.
        assert_eq!(copper(2040), 1);
    }

    /// The bounds of the copper of a pour, given by its vertices, on a board of the squares
    /// given by their corners and sides (mm).
    fn poured(squares: &[(i32, i32, i32)], vertices: &str) -> Vec<[i64; 4]> {
        let wires: String = squares
            .iter()
            .flat_map(|&(x, y, s)| {
                let p = [(x, y), (x + s, y), (x + s, y + s), (x, y + s)];
                (0..4).map(move |k| {
                    let ((a, b), (c, d)) = (p[k], p[(k + 1) % 4]);
                    format!(r#"<wire x1="{a}" y1="{b}" x2="{c}" y2="{d}" width="0" layer="20"/>"#)
                })
            })
            .collect();
        let f = crate::eagle::EagleFile::parse(&format!(
            "<eagle version=\"9.7.0\"><drawing><board><plain>{wires}</plain><libraries/><elements/><signals><signal name=\"G\"><polygon width=\"0.3\" layer=\"1\" pour=\"hatch\" spacing=\"1.27\" orphans=\"yes\">{vertices}</polygon></signal></signals></board></drawing></eagle>"
        ))
        .unwrap();
        per_signal_copper(&f.doc, 1, &mut Vec::new())
            .iter()
            .flat_map(|(_, c)| c)
            .map(|c| {
                let p: Vec<Pt> = c.iter().map(|q| (q.x, q.y)).collect();
                let b = bounds(&p);
                [b.0, b.1, b.2, b.3].map(|v| (v + 160_000).div_euclid(320_000))
            })
            .collect()
    }

    #[test]
    fn pours_follow_the_detected_board_and_not_its_loops() {
        let crossed = r#"<vertex x="50" y="40" curve="90"/><vertex x="10" y="40"/><vertex x="10" y="42"/><vertex x="50" y="42"/>"#;
        let square = r#"<vertex x="40" y="40"/><vertex x="50" y="40"/><vertex x="50" y="50"/><vertex x="40" y="50"/>"#;
        // Two boards side by side are none.
        let two = [(0, 0, 10), (20, 0, 10)];
        assert_eq!(poured(&two, crossed).len(), 1);
        assert_eq!(poured(&two, square), [[40, 40, 50, 50]]);
        // A pour is cut off at the board (and stays clear of its edge), but one with nothing
        // on it is kept.
        assert_eq!(poured(&[(0, 0, 45)], square), [[40, 40, 44, 44]]);
        assert_eq!(poured(&[(0, 0, 20)], square), [[40, 40, 50, 50]]);
    }

    #[test]
    fn a_coordinate_beyond_two_metres_is_read_as_zero() {
        // 2000 mm is taken; 2040 mm is not, and the strip spans 0..2000 instead.
        assert_eq!(
            outline_of(&strip("2000", "2040")),
            [
                ("0", "0"),
                ("2000", "0"),
                ("2000", "30"),
                ("0", "30"),
                ("0", "0")
            ]
            .map(|(x, y)| (x.to_string(), y.to_string()))
        );
        assert_eq!(
            outline_of(&strip("-2000", "-1960")),
            [
                ("-2000", "0"),
                ("-1960", "0"),
                ("-1960", "30"),
                ("-2000", "30"),
                ("-2000", "0")
            ]
            .map(|(x, y)| (x.to_string(), y.to_string()))
        );
        // Both ends lie beyond the limit: the strip has no width and no board shape.
        assert!(outline_of(&strip("2000.5", "2040.5")).is_empty());
        assert!(outline_of(&strip("-2045", "-2005")).is_empty());
        // Text that is not a number is not taken either.
        let f = strip("abc", "40");
        let wire = f
            .board()
            .unwrap()
            .child("plain")
            .unwrap()
            .child("wire")
            .unwrap();
        assert_eq!((wire.attr("x1"), wire.attr("x2")), (Some("0"), Some("40")));
    }

    /// Probe boards and the drawings the reference CAM processor wrote for them, in
    /// millimetres and (where recorded) inches, with the creation date masked.
    #[test]
    fn probe_boards_draw_as_recorded() {
        use std::io::Read;
        let mut text = String::new();
        flate2::read::GzDecoder::new(&include_bytes!("board_dxf_vectors.txt.gz")[..])
            .read_to_string(&mut text)
            .unwrap();
        let mut rest = text.as_str();
        let mut doc = None;
        let (mut boards, mut drawings) = (0, 0);
        while let Some((head, tail)) = rest.split_once('\n') {
            let f: Vec<&str> = head.split(' ').collect();
            match f[0] {
                "BOARD" => {
                    let n: usize = f[2].parse().unwrap();
                    doc = Some((f[1].to_string(), XmlDocument::parse(&tail[..n]).unwrap()));
                    rest = &tail[n + 1..];
                    boards += 1;
                }
                "DXF" => {
                    let (name, d) = doc.as_ref().unwrap();
                    assert_eq!(f[1], name);
                    let fmt = Format {
                        inch: f[2] == "inch",
                        integer: 3,
                        decimal: 4,
                    };
                    let o = serde_json::json!({ "signals_on_individual_layers": false });
                    let got = render_at(d, name, &fmt, &o, 0).unwrap();
                    let mut lines: Vec<&str> = got.split('\n').collect();
                    let i = lines.iter().position(|l| *l == "$TDCREATE").unwrap();
                    lines[i + 2] = "@TDCREATE";
                    let want = u64::from_str_radix(f[3], 16).unwrap();
                    assert_eq!(fnv(&lines.join("\n")), want, "{name} {}", f[2]);
                    rest = tail;
                    drawings += 1;
                }
                other => panic!("unexpected record {other}"),
            }
        }
        assert_eq!((boards, drawings), (158, 290));
    }
}

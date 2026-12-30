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
    let (loops, circles, cycles) = dimension_shape(doc);
    let offered: Vec<Vec<Pt>> = cycles.into_iter().chain(circles.iter().cloned()).collect();
    let loops: Vec<Vec<Pt>> = loops.into_iter().chain(circles).collect();
    if let Some((outline, mut holes)) = board_shape(&loops, &offered) {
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

/// Whether two closed point loops cross or touch anywhere.
fn loops_meet(p: &[Pt], q: &[Pt]) -> bool {
    p.windows(2)
        .any(|a| q.windows(2).any(|b| segments_meet(a[0], a[1], b[0], b[1])))
}

/// The sign of the turn from `a`–`b` to `a`–`c`.
fn turn(a: Pt, b: Pt, c: Pt) -> i128 {
    ((b.0 - a.0) as i128 * (c.1 - a.1) as i128 - (b.1 - a.1) as i128 * (c.0 - a.0) as i128).signum()
}

/// Whether two segments share a point.
fn segments_meet(a: Pt, b: Pt, c: Pt, d: Pt) -> bool {
    turn(a, b, c) * turn(a, b, d) <= 0 && turn(c, d, a) * turn(c, d, b) <= 0
}

/// Whether a closed loop crosses itself (two edges that are not neighbours cross).
fn crosses_itself(p: &[Pt]) -> bool {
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

/// Whether `inner` lies wholly inside `outer`.
fn contains(outer: &[Pt], inner: &[Pt]) -> bool {
    !loops_meet(outer, inner) && inside(inner[0], outer)
}

/// The corner-to-corner box of a loop.
fn bounds(p: &[Pt]) -> (i64, i64, i64, i64) {
    p.iter()
        .fold((i64::MAX, i64::MAX, i64::MIN, i64::MIN), |b, q| {
            (b.0.min(q.0), b.1.min(q.1), b.2.max(q.0), b.3.max(q.1))
        })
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
        .filter(|l| **l != outline && contains(outline, l))
        .map(|l| (*l).clone())
        .collect();
    Some((outline.clone(), holes))
}

#[cfg(test)]
mod tests {
    use super::*;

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
        assert_eq!((boards, drawings), (118, 212));
    }
}

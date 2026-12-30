//! Vector text: a board text decomposed into the stroke wires the engine plots.
//!
//! Two fonts exist. The default one keeps, per character, three metrics (lead,
//! width, trail in font units) and a stroke list of byte pairs: 7-bit x and y
//! (y offset by 20) with two flag bits, move (none), line (x flag), tangent arc
//! (both) and direction change (y flag). The old one keeps, per character, a width
//! and signed 7-bit stroke pairs scaled from the font's cap height. Both ship as
//! text tables ([`VectorFont::standard`], [`VectorFont::old`]).
//!
//! Coordinates are internal units (320000 per millimetre). Rotation words carry
//! the angle in 4096ths of a turn (low 12 bits), the mirror flag (0x1000) and the
//! spin flag (0x4000).

use cw_math::libm;
use std::collections::HashMap;

/// A vector font.
#[derive(Clone, Debug)]
pub enum VectorFont {
    /// The default font: per-character metrics and stroke bytes.
    Glyphs {
        /// `(lead, width, trail)` in font units by UTF-16 code.
        metrics: HashMap<u16, [i8; 3]>,
        /// Stroke byte pairs by UTF-16 code.
        strokes: HashMap<u16, Vec<u8>>,
    },
    /// The old font.
    Stroked(Stroked),
}

/// A stroke of a text: a line, or an arc of `curve` degrees anticlockwise.
#[derive(Clone, Debug, PartialEq)]
pub struct Stroke {
    /// Start point.
    pub start: (i32, i32),
    /// End point.
    pub end: (i32, i32),
    /// Pen width.
    pub width: i32,
    /// Arc angle in degrees (0 for a line).
    pub curve: f64,
}

/// A text as it is placed on a board.
#[derive(Clone, Copy, Debug)]
pub struct TextPlacement<'a> {
    /// The text.
    pub text: &'a str,
    /// Character height.
    pub size: i32,
    /// Pen width in percent of the size.
    pub ratio: u8,
    /// Rotation word.
    pub rotation: u16,
    /// Anchor point.
    pub at: (i32, i32),
    /// Alignment 0..=8: bottom-left, bottom-centre, bottom-right, centre-left,
    /// centre, centre-right, top-left, top-centre, top-right.
    pub align: i32,
    /// Line distance in percent of the size.
    pub distance: i32,
}

impl VectorFont {
    /// The default font from its glyph table: one line per character,
    /// `code lead width trail strokes` with the code and strokes in hexadecimal.
    ///
    /// # Errors
    /// A malformed line.
    pub fn parse_glyphs(text: &str) -> Result<Self, String> {
        let mut metrics = HashMap::new();
        let mut strokes = HashMap::new();
        for (n, line) in text.lines().enumerate() {
            let bad = || format!("glyph line {}: {line:?}", n + 1);
            let t: Vec<&str> = line.split(' ').collect();
            if t.len() < 4 {
                return Err(bad());
            }
            let code = u16::from_str_radix(t[0], 16).map_err(|_| bad())?;
            let m = |i: usize| t[i].parse::<i8>().map_err(|_| bad());
            metrics.insert(code, [m(1)?, m(2)?, m(3)?]);
            strokes.insert(
                code,
                bytes(t.get(4).copied().unwrap_or("")).ok_or_else(bad)?,
            );
        }
        metrics.insert(10, [0, 0, 0]);
        strokes.insert(10, Vec::new());
        Ok(Self::Glyphs { metrics, strokes })
    }

    /// The old font from its table: a first line `cap first last` (the last two
    /// in hexadecimal), then one line per character, `code width strokes`.
    ///
    /// # Errors
    /// A malformed line.
    pub fn parse_stroked(text: &str) -> Result<Self, String> {
        let mut lines = text.lines();
        let head: Vec<&str> = lines.next().unwrap_or("").split(' ').collect();
        let hex = |t: &str| u32::from_str_radix(t, 16).ok();
        let (Some(cap), Some(first), Some(last)) = (
            head.first().and_then(|t| t.parse::<u8>().ok()),
            head.get(1).and_then(|t| hex(t)),
            head.get(2).and_then(|t| hex(t)),
        ) else {
            return Err("stroked font header".into());
        };
        let mut glyphs = HashMap::new();
        for (n, line) in lines.enumerate() {
            let bad = || format!("stroked glyph line {}: {line:?}", n + 2);
            let t: Vec<&str> = line.split(' ').collect();
            let code = t.first().and_then(|t| hex(t)).ok_or_else(bad)?;
            let width = t
                .get(1)
                .and_then(|t| t.parse::<u8>().ok())
                .ok_or_else(bad)?;
            glyphs.insert(
                code,
                (
                    width,
                    bytes(t.get(2).copied().unwrap_or("")).ok_or_else(bad)?,
                ),
            );
        }
        Ok(Self::Stroked(Stroked {
            cap: f64::from(cap),
            first,
            last,
            glyphs,
        }))
    }

    /// The default font.
    ///
    /// # Panics
    /// Never: the shipped table is valid (a test reads it).
    #[must_use]
    pub fn standard() -> Self {
        Self::parse_glyphs(include_str!("vfont_glyphs.txt")).expect("shipped glyph table")
    }

    /// The old font.
    ///
    /// # Panics
    /// Never: the shipped table is valid (a test reads it).
    #[must_use]
    pub fn old() -> Self {
        Self::parse_stroked(include_str!("vfont_stroked.txt")).expect("shipped stroked table")
    }

    /// The strokes of a placed text.
    #[must_use]
    pub fn decompose(&self, t: &TextPlacement<'_>) -> Vec<Stroke> {
        decompose(self, t)
    }
}

/// Hexadecimal stroke bytes, in pairs.
fn bytes(hex: &str) -> Option<Vec<u8>> {
    if !hex.len().is_multiple_of(4) {
        return None;
    }
    (0..hex.len() / 2)
        .map(|i| u8::from_str_radix(hex.get(2 * i..2 * i + 2)?, 16).ok())
        .collect()
}

/// The old font's table.
#[derive(Clone, Debug)]
pub struct Stroked {
    cap: f64,
    first: u32,
    last: u32,
    glyphs: HashMap<u32, (u8, Vec<u8>)>,
}

impl Stroked {
    /// The font's code for `c`: Latin-1 when the font has it, a few symbols by
    /// their own slots, anything else a question mark.
    fn code(&self, c: u16) -> u32 {
        if c != 0 && c < 0x100 && u32::from(c) <= self.last {
            return u32::from(c);
        }
        match c {
            0x2205 => 0xdd,
            0x393 => 0xd4,
            0x3a3 => 0xf5,
            0x3a9 => 0xdb,
            0x3b1 => 0xd3,
            0x3b2 => 0xdf,
            0x3b3 => 0xfe,
            0x3b4 => 0xd9,
            0x3bc => 0xb5,
            0x3c0 => 0xd2,
            0x3c3 => 0xd5,
            0x2208 => 0xaf,
            0x221e => 0xfd,
            0x2264 => 0xbe,
            0x2265 => 0x8f,
            _ => 0x3f,
        }
    }

    fn glyph(&self, c: u16) -> Option<&(u8, Vec<u8>)> {
        let k = self.code(c);
        if (self.first..=self.last).contains(&k) {
            self.glyphs.get(&k)
        } else {
            None
        }
    }

    /// The width of `c` at `size`.
    #[allow(clippy::cast_possible_truncation)]
    fn width(&self, size: i32, c: u16) -> i32 {
        self.glyph(c).map_or(0, |g| {
            ((1.074_251_496_4 / self.cap) * f64::from(size) * f64::from(g.0)) as i32
        })
    }
}

/// Rounds half away from zero.
#[allow(clippy::cast_possible_truncation)]
fn round(v: f64) -> i32 {
    if v >= 0.0 {
        (v + 0.5).floor() as i32
    } else {
        (v - 0.5).ceil() as i32
    }
}

/// A rotation word's angle in radians, through tenths of a degree.
#[allow(clippy::cast_possible_truncation)]
fn tenths(a: u16) -> f64 {
    f64::from((f64::from(a & 0xfff) * 0.000_244_140_625 * 360.0 * 10.0 + 0.5) as i32) * 0.1
}

/// The engine's placement frame: origin, rotation word and optional pivot.
#[derive(Clone, Copy, Debug)]
struct Frame {
    a: u16,
    x: i32,
    y: i32,
    s: f64,
    c: f64,
}

impl Frame {
    const IDENTITY: Self = Self {
        a: 0,
        x: 0,
        y: 0,
        s: 0.0,
        c: 0.0,
    };

    #[allow(clippy::cast_possible_truncation)]
    fn apply(&self, x: i32, y: i32) -> (i32, i32) {
        let (mut ox, oy);
        if self.a & 0x3ff == 0 {
            (ox, oy) = match self.a & 0xfff {
                0 => (self.x + x, self.y + y),
                0x400 => (self.x - y, self.y + x),
                0x800 => (self.x - x, self.y - y),
                0xc00 => (self.x + y, self.y - x),
                _ => (0, 0),
            };
        } else {
            let (dx, dy) = (f64::from(x), f64::from(y));
            ox = ((dx * self.c + f64::from(self.x)) - dy * self.s) as i32;
            oy = (dx * self.s + f64::from(self.y) + dy * self.c) as i32;
        }
        if self.a & 0x1000 != 0 {
            ox = self.x * 2 - ox;
        }
        (ox, oy)
    }

    /// Moves the origin by `(dx, dy)` in this frame, then composes `rot`.
    fn translate(&mut self, rot: u16, dx: i32, dy: i32) {
        (self.x, self.y) = self.apply(dx, dy);
        self.a = compose(rot, self.a);
        if self.a & 0x3ff == 0 {
            self.s = 0.0;
            self.c = 0.0;
        } else {
            let d = tenths(self.a) * std::f64::consts::PI / 180.0;
            self.c = libm::cos(d);
            self.s = libm::sin(d);
        }
    }
}

/// `p1 ∘ p2` as the engine composes rotation words.
#[must_use]
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
pub fn compose(p1: u16, p2: u16) -> u16 {
    let mut u1 = p2;
    let u3 = (u1 & 0x5000) ^ p1;
    if p1 & 0x1000 != 0 {
        u1 = ((u1.wrapping_neg() ^ u1) & 0xfff) ^ u1;
    }
    let a1 = u1 & 0xfff;
    let a2 = p1 & 0xfff;
    if (a1 | a2) & 0x3ff == 0 {
        return ((a1.wrapping_add(a2) ^ u3) & 0xfff) ^ u3;
    }
    let d = tenths(a1) + tenths(a2);
    let h = if d >= 0.0 { 0.5 } else { -0.5 };
    (((((d * 4096.0) / 360.0 + h) as i32) as u16 ^ u3) & 0xfff) ^ u3
}

/// The default font's scale for one text size and ratio.
struct Scale {
    size: i32,
    pen: i32,
    gap: i32,
    hx: f64,
    sx: f64,
}

#[allow(clippy::cast_possible_truncation)]
fn scale(size: i32, ratio: u8) -> Scale {
    let a = round(f64::from(size) * (f64::from(ratio) / 100.0)).min(64_000_000);
    // The pen is a whole number of mils.
    let pen = round(f64::from(round(f64::from(a) / 8128.0) * 8128));
    let gap = ((f64::from(size) * 10.0) / 100.0) as i32;
    let v = ((f64::from(size) * 3.125e-06 - 1.5).max(0.0) / 2.0).min(1.0);
    let hx = (f64::from(size) - f64::from(gap)) / 36.0 * (1.2 - v * 0.2);
    let r = if pen < size { size - pen } else { size };
    Scale {
        size,
        pen,
        gap,
        hx,
        sx: f64::from(r) / 36.0,
    }
}

/// `(lead, glyph width, trail)` of one character in the default font.
#[allow(clippy::cast_possible_truncation)]
fn metric(m: [i8; 3], s: &Scale, notfirst: bool, notlast: bool) -> (i32, i32, i32) {
    let (l, wd, r) = (f64::from(m[0]), f64::from(m[1]), f64::from(m[2]));
    let b = (s.sx * wd) as i32;
    let i1 = (s.hx * wd - f64::from(b)) as i32;
    let i2 = (s.hx * l - f64::from(s.gap / 2)) as i32;
    let i3 = (s.hx * r - f64::from(s.gap / 2)) as i32;
    let frac = if i2.signum() + i3.signum() > 0 {
        f64::from(i2) / f64::from(i2 + i3)
    } else {
        0.5
    };
    let lead = if notfirst {
        s.hx * l + f64::from(i1) * frac
    } else {
        f64::from(s.pen / 2)
    };
    let trail = if notlast {
        s.hx * r + f64::from(i1) * (1.0 - frac)
    } else {
        f64::from(s.pen / 2)
    };
    (lead as i32, b, trail as i32)
}

impl VectorFont {
    fn glyph_metric(&self, c: u16) -> [i8; 3] {
        match self {
            Self::Glyphs { metrics, .. } => metrics
                .get(&c)
                .or_else(|| metrics.get(&0xfffd))
                .copied()
                .unwrap_or([0, 0, 0]),
            Self::Stroked(_) => [0, 0, 0],
        }
    }

    /// The width of the widest line of `s`.
    #[allow(clippy::cast_possible_truncation)]
    fn line_width(&self, s: &Scale, text: &[u16]) -> i32 {
        let (mut best, mut cur) = (0i32, 0i32);
        if let Self::Stroked(f) = self {
            for &c in text.iter().rev() {
                if c == 10 {
                    best = best.max(cur);
                    cur = 0;
                } else if let Some(g) = f.glyph(c) {
                    cur += i32::from(g.0);
                }
            }
            return (f64::from(best.max(cur)) * ((1.074_251_496_4 / f.cap) * f64::from(s.size)))
                as i32;
        }
        for i in (0..text.len()).rev() {
            if text[i] == 10 {
                best = best.max(cur);
                cur = 0;
                continue;
            }
            let notlast = i + 1 < text.len() && text[i + 1] != 10;
            let notfirst = i >= 1 && text[i - 1] != 10;
            let (a, b, c) = metric(self.glyph_metric(text[i]), s, notfirst, notlast);
            cur += a + b + c;
        }
        best.max(cur)
    }
}

/// The angle of `(dx, dy)` in `[0, 2π)`.
fn angle(dx: f64, dy: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    if dx == 0.0 {
        return if dy > 0.0 {
            PI / 2.0
        } else if dy < 0.0 {
            3.0 * PI / 2.0
        } else {
            0.0
        };
    }
    let t = libm::atan(dy / dx);
    if dx > 0.0 && dy >= 0.0 {
        t
    } else if dx < 0.0 {
        t + PI
    } else {
        t + TAU
    }
}

/// A line through `p` along `d`, with its slope.
#[derive(Clone, Copy)]
struct Line {
    dx: i32,
    px: i32,
    py: i32,
    m: f64,
}

fn line(p: (i32, i32), d: (i32, i32)) -> Line {
    Line {
        dx: d.0,
        px: p.0,
        py: p.1,
        m: if d.0 != 0 {
            f64::from(d.1) / f64::from(d.0)
        } else {
            0.0
        },
    }
}

/// Whether a coordinate lies in the engine's range of ±2000 mm.
#[allow(clippy::cast_sign_loss)]
fn in_range(v: i32) -> bool {
    (v as u32).wrapping_add(640_000_000) < 0x4c4b_4001
}

fn at_x(l: &Line, x: i32) -> Option<(i32, i32)> {
    if l.dx == 0 || !in_range(x) {
        return None;
    }
    let y = round(f64::from(x - l.px) * l.m) + l.py;
    in_range(y).then_some((x, y))
}

fn meet(a: &Line, b: &Line) -> Option<(i32, i32)> {
    if a.dx == 0 {
        return at_x(b, a.px);
    }
    if b.dx == 0 {
        return at_x(a, b.px);
    }
    if a.m == b.m {
        return None;
    }
    let x =
        ((f64::from(b.px) * b.m - f64::from(a.px) * a.m) + f64::from(a.py - b.py)) / (b.m - a.m);
    if !(-640_000_000.0..=640_000_000.0).contains(&x) {
        return None;
    }
    let y = a.py + round((x - f64::from(a.px)) * a.m);
    in_range(y).then_some((round(x), y))
}

#[allow(clippy::cast_possible_truncation)]
fn orient(p: (i32, i32), q: (i32, i32), r: (i32, i32)) -> i32 {
    let v =
        i64::from(r.1 - q.1) * i64::from(q.0 - p.0) - i64::from(q.1 - p.1) * i64::from(r.0 - q.0);
    v.signum() as i32
}

/// The displayed characters: escapes resolved and overline marks removed, and
/// whether an overline was closed (bars are not drawn here).
#[must_use]
pub fn display(s: &[u16]) -> (Vec<u16>, bool) {
    let special = |c: u16| c == u16::from(b'\\') || c == u16::from(b'!') || c == 13 || c == 10;
    let Some(i0) = s.iter().position(|&c| special(c)) else {
        return (s.to_vec(), false);
    };
    let mut segs: Vec<Vec<u16>> = Vec::new();
    let mut cur: Vec<u16> = s[..i0].to_vec();
    let (mut over, mut any, mut last_nl) = (false, false, 0usize);
    let mut i = i0;
    while i <= s.len() {
        let (mut toggle, mut append, mut nl) = (false, true, false);
        if i < s.len() {
            let c = s[i];
            if c == 13 {
                i += 1;
                continue;
            }
            if c == 10 {
                toggle = true;
                nl = true;
            } else if c == 32 || c == u16::from(b',') {
                toggle = over;
            } else if c == u16::from(b'!') {
                let mut t = over;
                if !over && i + 1 < s.len() {
                    let n = s[i + 1];
                    if !b" !\"')]}"
                        .iter()
                        .any(|&b| u16::from(b) == n)
                    {
                        t = true;
                    }
                }
                if t {
                    toggle = true;
                    append = false;
                }
            } else if c == u16::from(b'\\') {
                i += 1;
                toggle = s.len() <= i;
            }
        } else {
            toggle = true;
        }
        if toggle {
            any |= over;
            over = !over;
            if !cur.is_empty() {
                segs.push(std::mem::take(&mut cur));
            }
            if segs.len() == last_nl && over {
                segs.push(Vec::new());
            }
        }
        if nl {
            segs.push(vec![10]);
            last_nl = segs.len();
            over = false;
        } else if append && i < s.len() {
            cur.push(s[i]);
        }
        i += 1;
    }
    if segs.is_empty() {
        return (s.to_vec(), any);
    }
    (segs.concat(), any)
}

#[allow(
    clippy::too_many_lines,
    clippy::cast_possible_truncation,
    clippy::cast_possible_wrap
)]
fn decompose(f: &VectorFont, t: &TextPlacement<'_>) -> Vec<Stroke> {
    // A tab is drawn as a space.
    let raw: Vec<u16> = t
        .text
        .encode_utf16()
        .map(|c| if c == 9 { 32 } else { c })
        .collect();
    let (s, _) = display(&raw);
    let size = t.size;
    let sc = scale(size, t.ratio);
    let width = f.line_width(&sc, &s);
    let mut out = Vec::new();
    let mut tf = Frame::IDENTITY;
    tf.translate(t.rotation, t.at.0, t.at.1);
    let lines: Vec<&[u16]> = s.split(|&c| c == 10).collect();
    let linedist = ((t.distance + 100) * size) / 100;
    let height = (lines.len() as i32 - 1) * linedist + size;
    let widths: Vec<i32> = lines
        .iter()
        .map(|l| {
            if lines.len() < 2 {
                width
            } else {
                f.line_width(&sc, l)
            }
        })
        .collect();
    let maxw = widths.iter().copied().max().unwrap_or(0);
    let mut just = 0;
    if t.align != 0 {
        let (ox, oy) = match t.align {
            1 => (maxw / 2, 0),
            2 => (maxw, 0),
            3 => (0, height / 2),
            4 => (maxw / 2, height / 2),
            5 => (maxw, height / 2),
            6 => (0, height),
            7 => (maxw / 2, height),
            8 => (maxw, height),
            _ => (0, 0),
        };
        tf.translate(0, -ox, -oy);
        just = match t.align {
            1 | 4 | 7 => 1,
            2 | 5 | 8 => 2,
            _ => 0,
        };
    }
    let offs: Vec<i32> = widths.iter().map(|w| ((maxw - w) * just) / 2).collect();
    // Text reads upright: turned by half a turn when it would read upside down,
    // unless it is spun.
    let flip = tf.a & 0x4000 == 0 && (tf.a & 0xfff).wrapping_sub(0x401) < 0x800;
    if flip {
        tf.translate(0x800, width, height);
    }
    tf.translate(0, 0, (lines.len() as i32 - 1) * linedist);
    tf.translate(0, 0, sc.pen >> 1);
    let mut start = tf;
    let mut line_no = 0usize;
    tf.translate(0, offs[0], 0);
    for i in 0..s.len() {
        let c = s[i];
        let notlast = i + 1 < s.len() && s[i + 1] != 10;
        let notfirst = i >= 1 && s[i - 1] != 10;
        let (lead, wd, trail) = match f {
            VectorFont::Stroked(o) => {
                let w = o.width(size, c);
                (if notfirst { 0 } else { sc.pen / 2 }, w - w / 3, w / 3)
            }
            VectorFont::Glyphs { .. } => metric(f.glyph_metric(c), &sc, notfirst, notlast),
        };
        tf.translate(0, lead, 0);
        if c == 10 {
            start.translate(0, 0, -linedist);
            tf = start;
            line_no += 1;
            tf.translate(0, offs[line_no], 0);
            continue;
        }
        match f {
            VectorFont::Stroked(o) => stroked_glyph(o, c, size, sc.pen, &tf, &mut out),
            VectorFont::Glyphs { strokes, .. } => {
                let g = strokes
                    .get(&c)
                    .or_else(|| strokes.get(&0xfffd))
                    .map_or(&[][..], Vec::as_slice);
                glyph(g, &sc, &tf, &mut out);
            }
        }
        tf.translate(0, wd + trail, 0);
    }
    out
}

/// One old-font character's strokes.
#[allow(clippy::cast_possible_truncation, clippy::cast_possible_wrap)]
fn stroked_glyph(o: &Stroked, c: u16, size: i32, pen: i32, tf: &Frame, out: &mut Vec<Stroke>) {
    let Some((_, g)) = o.glyph(c) else {
        return;
    };
    let sc = (1.167_664_67 / o.cap) * f64::from(if pen < size { size - pen } else { size });
    let mut cur = (0, 0);
    for k in (0..g.len()).step_by(2) {
        let (b0, b1) = (g[k], g[k + 1]);
        let x = (sc * f64::from(i32::from(((b0 << 1) as i8) >> 1))) as i32;
        let y = (sc * f64::from(i32::from(((b1 << 1) as i8) >> 1))) as i32;
        let p = tf.apply(x, y);
        if b0 & 0x80 != 0 && b1 & 0x80 != 0 {
            out.push(Stroke {
                start: cur,
                end: p,
                width: pen,
                curve: 0.0,
            });
        }
        cur = p;
    }
}

/// One default-font character's strokes.
#[allow(clippy::cast_possible_truncation)]
fn glyph(g: &[u8], sc: &Scale, tf: &Frame, out: &mut Vec<Stroke>) {
    use std::f64::consts::{PI, TAU};
    let (mut cur, mut dir) = ((0, 0), (0i32, 0i32));
    for k in (0..g.len().saturating_sub(1)).step_by(2) {
        let (b1, b2) = (g[k], g[k + 1]);
        let x = (sc.sx * f64::from(i32::from(b1 & 0x7f))) as i32;
        let y = (sc.sx * f64::from(i32::from(b2 & 0x7f) - 20)) as i32;
        let p = tf.apply(x, y);
        match (b1 & 0x80 != 0, b2 & 0x80 != 0) {
            (false, false) => {
                cur = p;
                continue;
            }
            (true, false) => {
                out.push(Stroke {
                    start: cur,
                    end: p,
                    width: sc.pen,
                    curve: 0.0,
                });
                dir = (p.0 - cur.0, p.1 - cur.1);
            }
            (true, true) => {
                let o = orient(cur, (dir.0 + cur.0, dir.1 + cur.1), p);
                let l1 = line(cur, (-(o * dir.1), o * dir.0));
                let l2 = line(
                    ((p.0 + cur.0) / 2, (p.1 + cur.1) / 2),
                    (cur.1 - p.1, p.0 - cur.0),
                );
                if let Some(cn) = meet(&l1, &l2) {
                    let (cx, cy) = (f64::from(cn.0), f64::from(cn.1));
                    let (ux, uy) = (f64::from(cur.0), f64::from(cur.1));
                    let r = ((cy - uy) * (cy - uy) + (cx - ux) * (cx - ux)).sqrt();
                    let mut st = angle(ux - cx, uy - cy);
                    let mut en = angle(f64::from(p.0) - cx, f64::from(p.1) - cy);
                    if o != 1 {
                        std::mem::swap(&mut st, &mut en);
                    }
                    if en <= st {
                        en += TAU;
                    }
                    let sweep = en - st;
                    let e = st + sweep;
                    let on = |a: f64| {
                        (
                            (f64::from(round(libm::cos(a) * r)) + cx) as i32,
                            (f64::from(round(libm::sin(a) * r)) + cy) as i32,
                        )
                    };
                    out.push(Stroke {
                        start: on(st),
                        end: on(e),
                        width: sc.pen,
                        curve: (sweep * 180.0) / PI,
                    });
                    dir = (-((p.1 - cn.1) * o), (p.0 - cn.0) * o);
                } else {
                    out.push(Stroke {
                        start: cur,
                        end: p,
                        width: sc.pen,
                        curve: 0.0,
                    });
                    dir = (p.0 - cur.0, p.1 - cur.1);
                }
            }
            (false, true) => {
                dir = (p.0 - cur.0, p.1 - cur.1);
            }
        }
        cur = p;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotation_words_compose_like_the_engine() {
        // Quarter turns add; a mirror reflects the inner angle.
        assert_eq!(compose(0x400, 0x400), 0x800);
        assert_eq!(compose(0x1000, 0x400), 0x1c00);
        // 30 degrees is stored to the nearest 4096th through tenths of a degree.
        assert_eq!(compose(0, 341), 341);
    }

    #[test]
    fn overline_marks_and_escapes_are_resolved() {
        let s: Vec<u16> = "!RESET!".encode_utf16().collect();
        let (d, over) = display(&s);
        assert_eq!(String::from_utf16(&d).unwrap(), "RESET");
        assert!(over);
        let s: Vec<u16> = "a\\!b".encode_utf16().collect();
        assert_eq!(String::from_utf16(&display(&s).0).unwrap(), "a!b");
    }

    #[test]
    fn a_line_glyph_becomes_one_stroke_from_its_start() {
        // Code 0x41: lead 2, width 10, trail 2; move to (0, 20), line to (10, 20).
        let font = VectorFont::parse_glyphs("41 2 10 2 00148a14").unwrap();
        let s = font.decompose(&TextPlacement {
            text: "A",
            size: 320_000,
            ratio: 8,
            rotation: 0,
            at: (0, 0),
            align: 0,
            distance: 50,
        });
        assert_eq!(s.len(), 1);
        assert_eq!(s[0].curve, 0.0);
        assert_eq!(s[0].start.1, s[0].end.1);
        assert!(s[0].end.0 > s[0].start.0);
    }

    #[test]
    fn malformed_glyph_tables_are_refused() {
        assert!(VectorFont::parse_glyphs("zz 1 2 3").is_err());
        assert!(VectorFont::parse_glyphs("41 1 2 3 001").is_err());
        assert!(VectorFont::parse_stroked("x 20 fe").is_err());
        assert!(VectorFont::parse_stroked("7 20 fe\n41 4 801").is_err());
    }

    #[test]
    fn the_shipped_fonts_load() {
        assert!(
            matches!(VectorFont::standard(), VectorFont::Glyphs { metrics, .. } if metrics.len() > 2000)
        );
        assert!(matches!(VectorFont::old(), VectorFont::Stroked(o) if o.glyphs.len() == 223));
    }
}

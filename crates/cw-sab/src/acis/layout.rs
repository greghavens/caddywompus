//! Version rules and shared field layouts: which fields a save version carries, the
//! B-spline data blocks and the enumeration words.

use super::Result;
use super::model::{Cursor, Field, Tok, bad, parse_real};

/// A save version as the header states it (save version divided by 100: 700, 21800, …).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Version(pub i64);

impl Version {
    /// The version of a header's first number.
    #[must_use]
    pub const fn from_header(v: i64) -> Self {
        Self(v)
    }

    /// Whether this is an ASM version (218 and later).
    #[must_use]
    pub const fn is_asm(self) -> bool {
        self.0 >= 21800
    }

    /// Whether entity records carry an integer after their attribute pointer.
    #[must_use]
    pub const fn has_entity_id(self) -> bool {
        self.0 >= 700
    }

    /// Whether entity records carry a pattern pointer.
    #[must_use]
    pub const fn has_pattern(self) -> bool {
        self.0 >= 700
    }

    /// Whether edges store their parameters next to their vertices.
    #[must_use]
    pub const fn has_edge_params(self) -> bool {
        self.0 >= 500
    }
}

/// The interpolated-curve subtypes whose stored B-spline is the curve itself.
pub const EXACT_CURVE_CLASSES: [&str; 2] = ["exactcur", "exact_int_cur"];

/// B-spline closure words and values.
pub const CLOSURE: [(&str, i64); 3] = [("open", 0), ("closed", 1), ("periodic", 2)];

/// Whether a token is the save level that announces full B-spline data.
#[must_use]
pub fn is_full_level(t: &Tok) -> bool {
    matches!(t, Tok::Enum(0)) || matches!(t, Tok::Word(w) | Tok::Ident(w) if w == "full")
}

/// Reads knots stored as `count` (value, multiplicity) pairs into a clamped knot vector
/// for `degree`, and the number of control points they imply. The stored end
/// multiplicities are one short of a clamped vector's, so each end gains one knot. No knot
/// of a spline repeats more than `degree + 1` times, so the vector stays in proportion to
/// the data that states it.
fn knots(c: &mut Cursor<'_>, count: i64, degree: usize) -> Result<(Vec<f64>, usize)> {
    let mut out = Vec::new();
    for _ in 0..count {
        let k = c.real()?;
        let m = usize::try_from(c.int()?).map_err(|_| bad("negative knot multiplicity"))?;
        if m > degree + 1 {
            return Err(bad("knot multiplicity above the degree"));
        }
        out.extend(std::iter::repeat_n(k, m));
    }
    let (Some(&first), Some(&last)) = (out.first(), out.last()) else {
        return Err(bad("B-spline without knots"));
    };
    let ncp = (out.len() + 1)
        .checked_sub(degree)
        .filter(|&n| n > degree)
        .ok_or_else(|| bad("too few knots for the degree"))?;
    out.insert(0, first);
    out.push(last);
    Ok((out, ncp))
}

fn degree(c: &mut Cursor<'_>) -> Result<usize> {
    usize::try_from(c.int()?)
        .ok()
        .filter(|&d| (1..=32).contains(&d))
        .ok_or_else(|| bad("B-spline degree out of range"))
}

/// The data block of a 3D B-spline curve.
#[derive(Clone, Debug, PartialEq)]
pub struct Bs3Curve {
    /// The degree.
    pub degree: usize,
    /// The closure value ([`CLOSURE`]).
    pub closure: i64,
    /// The clamped knot vector (control point count + degree + 1 values).
    pub knots: Vec<f64>,
    /// The control points.
    pub points: Vec<[f64; 3]>,
    /// One weight per control point for a rational curve, empty otherwise.
    pub weights: Vec<f64>,
}

/// The data block of a 3D B-spline surface.
#[derive(Clone, Debug, PartialEq)]
pub struct Bs3Surface {
    /// The degrees in u and v.
    pub degree: [usize; 2],
    /// The closure values in u and v ([`CLOSURE`]).
    pub closure: [i64; 2],
    /// The singularity values in u and v ([`SINGULARITY`]).
    pub singularity: [i64; 2],
    /// The clamped knot vectors in u and v.
    pub knots: [Vec<f64>; 2],
    /// The control point counts in u and v.
    pub count: [usize; 2],
    /// The control points, the one at (i, j) at index `i * count[1] + j`.
    pub points: Vec<[f64; 3]>,
    /// One weight per control point (same indexing) for a rational surface, empty
    /// otherwise.
    pub weights: Vec<f64>,
    /// The rational directions, u then v: neither for `nubs`, else as the `u`, `v` or `both`
    /// word names them.
    pub rational: [bool; 2],
}

fn rational_kind(c: &mut Cursor<'_>) -> Result<bool> {
    match c.ident()? {
        "nubs" => Ok(false),
        "nurbs" => Ok(true),
        other => Err(bad(format!("unknown B-spline kind {other}"))),
    }
}

/// Checks, before room is made for them, that the numbers of `points` control points
/// follow: three each, and a weight when `rational`.
fn holds_points(c: &Cursor<'_>, points: Option<usize>, rational: bool) -> Result<()> {
    let needed = points.and_then(|n| n.checked_mul(3 + usize::from(rational)));
    let mut held = 0;
    for t in c.rest() {
        if needed.is_some_and(|n| held >= n) {
            break;
        }
        held += match t {
            Tok::Pos(_) | Tok::Dir(_) => 3,
            Tok::Real(_) | Tok::Int(_) => 1,
            Tok::Word(w) if parse_real(w).is_some() => 1,
            _ => break,
        };
    }
    if needed.is_some_and(|n| held >= n) {
        Ok(())
    } else {
        Err(bad("B-spline with fewer points than its knots imply"))
    }
}

/// Reads a 3D B-spline curve: `nubs|nurbs degree closure knot-count knots… points…`,
/// each weight after its point.
///
/// # Errors
/// A malformed block.
pub fn read_bs3_curve(c: &mut Cursor<'_>) -> Result<Bs3Curve> {
    let rational = rational_kind(c)?;
    let degree = degree(c)?;
    let closure = c.enumeration(&CLOSURE)?;
    let n = c.int()?;
    let (knots, ncp) = knots(c, n, degree)?;
    holds_points(c, Some(ncp), rational)?;
    let mut points = Vec::with_capacity(ncp);
    let mut weights = Vec::new();
    for _ in 0..ncp {
        points.push(c.vec3()?);
        if rational {
            weights.push(c.real()?);
        }
    }
    Ok(Bs3Curve {
        degree,
        closure,
        knots,
        points,
        weights,
    })
}

/// Skips a 2D B-spline curve: `nullbs` for none, else `nubs|nurbs degree closure
/// knot-count knots… points…`, each point two reals and its weight after it.
///
/// # Errors
/// A malformed block.
pub fn skip_bs2_curve(c: &mut Cursor<'_>) -> Result<()> {
    let rational = match c.ident()? {
        "nullbs" => return Ok(()),
        "nubs" => false,
        "nurbs" => true,
        other => return Err(bad(format!("unknown B-spline kind {other}"))),
    };
    let degree = degree(c)?;
    c.enumeration(&CLOSURE)?;
    let n = c.int()?;
    let (_, ncp) = knots(c, n, degree)?;
    for _ in 0..ncp {
        c.real()?;
        c.real()?;
        if rational {
            c.real()?;
        }
    }
    Ok(())
}

/// Reads a 3D B-spline surface: `nubs du dv` (or `nurbs du dv` and the rational
/// directions `u`, `v` or `both`), `closure-u closure-v singularity-u singularity-v
/// knot-count-u knot-count-v knots-u… knots-v… points…`, the points with u varying
/// fastest and each weight after its point.
///
/// # Errors
/// A malformed block.
pub fn read_bs3_surface(c: &mut Cursor<'_>) -> Result<Bs3Surface> {
    let rational = rational_kind(c)?;
    let (du, dv) = (degree(c)?, degree(c)?);
    let mut dirs = [false; 2];
    if rational {
        // Which directions are rational: `u` or `v` names one, anything else both.
        dirs = match c.ident()? {
            "u" => [true, false],
            "v" => [false, true],
            _ => [true, true],
        };
    }
    let closure = [c.enumeration(&CLOSURE)?, c.enumeration(&CLOSURE)?];
    let singularity = [c.enumeration(&SINGULARITY)?, c.enumeration(&SINGULARITY)?];
    let (nu, nv) = (c.int()?, c.int()?);
    let (ku, cu) = knots(c, nu, du)?;
    let (kv, cv) = knots(c, nv, dv)?;
    holds_points(c, cu.checked_mul(cv), rational)?;
    let mut points = vec![[0.0; 3]; cu * cv];
    let mut weights = if rational {
        vec![1.0; cu * cv]
    } else {
        Vec::new()
    };
    for j in 0..cv {
        for i in 0..cu {
            points[i * cv + j] = c.vec3()?;
            if rational {
                weights[i * cv + j] = c.real()?;
            }
        }
    }
    Ok(Bs3Surface {
        degree: [du, dv],
        closure,
        singularity,
        knots: [ku, kv],
        count: [cu, cv],
        points,
        weights,
        rational: dirs,
    })
}

fn word(table: &[(&'static str, i64)], v: i64) -> Field {
    let w = table
        .iter()
        .find(|(_, x)| *x == v)
        .map_or(table[0].0, |(w, _)| w);
    Field::Enum(v, w)
}

fn count(n: usize) -> Field {
    Field::Int(i64::try_from(n).unwrap_or(i64::MAX))
}

/// Knot pairs with a line break after every fifth and after the last.
fn knot_lines(knots: &[f64], f: &mut Vec<Field>) {
    let pairs = stored_knots(knots);
    for (i, (k, m)) in pairs.iter().enumerate() {
        f.push(Field::Real(*k));
        f.push(Field::Int(*m));
        if (i + 1) % 5 == 0 && i + 1 != pairs.len() {
            f.push(Field::Newline);
        }
    }
    f.push(Field::Newline);
}

fn point_line(p: [f64; 3], w: Option<f64>, f: &mut Vec<Field>) {
    f.extend(p.map(Field::Real));
    if let Some(w) = w {
        f.push(Field::Real(w));
    }
    f.push(Field::Newline);
}

/// The fields of a 3D B-spline curve's data block.
#[must_use]
pub fn bs3_curve_fields(n: &Bs3Curve) -> Vec<Field> {
    let rational = !n.weights.is_empty();
    let mut f = vec![
        Field::Word(if rational { "nurbs" } else { "nubs" }),
        count(n.degree),
        word(&CLOSURE, n.closure),
        count(stored_knots(&n.knots).len()),
        Field::Newline,
    ];
    knot_lines(&n.knots, &mut f);
    for (i, p) in n.points.iter().enumerate() {
        point_line(*p, n.weights.get(i).copied(), &mut f);
    }
    f
}

/// The word naming a rational surface's rational directions: `u`, `v` or `both`.
#[must_use]
pub fn rational_word(dirs: [bool; 2]) -> &'static str {
    match dirs {
        [true, false] => "u",
        [false, true] => "v",
        _ => "both",
    }
}

/// The fields of a 3D B-spline surface's data block, the points with u varying fastest.
#[must_use]
pub fn bs3_surface_fields(n: &Bs3Surface) -> Vec<Field> {
    let rational = !n.weights.is_empty();
    let mut f = vec![
        Field::Word(if rational { "nurbs" } else { "nubs" }),
        count(n.degree[0]),
        count(n.degree[1]),
    ];
    if rational {
        f.push(Field::Word(rational_word(n.rational)));
    }
    f.extend(n.closure.map(|c| word(&CLOSURE, c)));
    f.extend(n.singularity.map(|s| word(&SINGULARITY, s)));
    f.push(count(stored_knots(&n.knots[0]).len()));
    f.push(count(stored_knots(&n.knots[1]).len()));
    f.push(Field::Newline);
    knot_lines(&n.knots[0], &mut f);
    knot_lines(&n.knots[1], &mut f);
    let [cu, cv] = n.count;
    for j in 0..cv {
        for i in 0..cu {
            let k = i * cv + j;
            point_line(n.points[k], n.weights.get(k).copied(), &mut f);
        }
    }
    f
}

/// B-spline surface singularity words and values.
pub const SINGULARITY: [(&str, i64); 4] = [("none", 0), ("low", 1), ("high", 2), ("both", 3)];

/// Knot values with their multiplicities, the clamped ends trimmed by one (the stored
/// convention).
#[must_use]
pub fn stored_knots(knots: &[f64]) -> Vec<(f64, i64)> {
    let inner = if knots.len() >= 2 {
        &knots[1..knots.len() - 1]
    } else {
        knots
    };
    let mut out: Vec<(f64, i64)> = Vec::new();
    for &k in inner {
        match out.last_mut() {
            Some((v, m)) if *v == k => *m += 1,
            _ => out.push((k, 1)),
        }
    }
    out
}

/// The fields of knots in stored form.
pub fn knot_fields(knots: &[(f64, i64)], out: &mut Vec<Field>) {
    for &(k, m) in knots {
        out.push(Field::Real(k));
        out.push(Field::Int(m));
    }
}

/// The kernel version the files name: `major.minor.point.build`.
pub const KERNEL_VERSION: &str = "232.8.1.65535";
/// The kernel string of header line 2.
pub const KERNEL_STRING: &str = "ASM 232.8.1.65535 NT";
/// The version tag of the geometry our kernel creates, which the writer stores after
/// every spline-surface and interpolated-curve subtype name at the ASM versions: the tag
/// the current kernel stamps on new geometry.
pub const SUBTYPE_TAG: i64 = 23100;
/// Millimetres per model unit (the model unit is the centimetre).
pub const UNITS: f64 = 10.0;
/// The distance resolution written to the header.
pub const RESABS: f64 = 1e-6;
/// The normal resolution written to the header.
pub const RESNOR: f64 = 1e-10;

/// A save target: the header version and the file-format revision of a version enum
/// value (7 for SAT 7.0, 218 to 232 for the ASM versions).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Target {
    /// The header version (save version divided by 100).
    pub header: i64,
    /// The file-format revision.
    pub revision: i64,
}

impl Target {
    /// The target of a version enum value; `None` outside 7 and 218–232.
    #[must_use]
    pub const fn for_enum(v: i32) -> Option<Self> {
        let revision = match v {
            7 => 0,
            218 => 6,
            219 => 4,
            220..=223 | 226 | 227 => 2,
            224 | 228..=232 => 1,
            225 => 3,
            _ => return None,
        };
        let header = if v == 7 { 700 } else { v as i64 * 100 };
        Some(Self { header, revision })
    }

    /// The full save version number (major·10000 + minor·100 + revision).
    #[must_use]
    pub const fn save_number(self) -> i64 {
        self.header * 100 + self.revision
    }

    /// Whether this is an ASM version.
    #[must_use]
    pub const fn is_asm(self) -> bool {
        self.header >= 21800
    }

    /// The header flags without history: the revision in bits 1 to 7.
    #[must_use]
    pub const fn flags(self) -> i64 {
        if self.save_number() > 2_100_000 {
            self.revision << 1
        } else {
            0
        }
    }

    /// Whether the binary form takes the old `ACIS BinaryFile` signature.
    #[must_use]
    pub const fn legacy_magic(self) -> bool {
        let decoded = self.header * 100
            + if self.header > 20999 {
                self.revision
            } else {
                0
            };
        decoded < 2_190_003
    }

    /// The product word of the end marker.
    #[must_use]
    pub const fn end_word(self) -> &'static str {
        if self.save_number() >= 2_180_005 {
            "ASM"
        } else {
            "ACIS"
        }
    }

    /// The text end marker.
    #[must_use]
    pub fn end_marker(self) -> String {
        format!("End-of-{}-data", self.end_word())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A degree-(1, 1) rational surface block naming `dirs` as its rational directions.
    fn block(dirs: &str) -> Vec<Tok> {
        let w = |s: &str| Tok::Word(s.to_string());
        let mut t = vec![w("nurbs"), w("1"), w("1"), w(dirs)];
        t.extend(["open", "open", "none", "none", "2", "2"].map(w));
        for _ in 0..2 {
            t.extend(["0", "1", "1", "1"].map(w));
        }
        for p in [[0, 0, 0], [1, 0, 0], [0, 1, 0], [1, 1, 1]] {
            t.extend(p.map(|x| w(&x.to_string())));
            t.push(w("1"));
        }
        t
    }

    /// Counts far above the data are refused before room is made for them.
    #[test]
    fn knots_that_outrun_the_data_are_refused() {
        let w = |s: &str| Tok::Word(s.to_string());
        let mut toks = block("both");
        // The first knot's multiplicity.
        toks[11] = w("4000000000000");
        assert!(read_bs3_surface(&mut Cursor::new(&toks, "test")).is_err());
        // One number for each of the four points, and all but the last weight.
        let whole = block("both");
        for kept in [whole.len() - 12, whole.len() - 1] {
            let e = read_bs3_surface(&mut Cursor::new(&whole[..kept], "test")).unwrap_err();
            assert!(e.to_string().contains("fewer points"), "{kept}: {e}");
        }
        // Many plain knots each way state a net the points do not fill.
        let mut toks = [
            "nubs", "1", "1", "open", "open", "none", "none", "3000", "3000",
        ]
        .map(w)
        .to_vec();
        for k in 0..6000 {
            toks.extend([w(&(k % 3000).to_string()), w("1")]);
        }
        assert!(read_bs3_surface(&mut Cursor::new(&toks, "test")).is_err());
    }

    /// The word after the degrees names the rational directions; it is written back the same.
    #[test]
    fn rational_directions_read_and_write() {
        for (word, dirs) in [
            ("u", [true, false]),
            ("v", [false, true]),
            ("both", [true, true]),
        ] {
            let toks = block(word);
            let b = read_bs3_surface(&mut Cursor::new(&toks, "test")).unwrap();
            assert_eq!(b.rational, dirs, "{word}");
            assert_eq!(bs3_surface_fields(&b)[3], Field::Word(word), "{word}");
        }
    }
}

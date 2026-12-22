//! Version rules and shared field layouts: which fields a save version carries, the
//! B-spline data blocks, enumeration words and the cone conventions.

use cw_geom::{NurbsCurve3, NurbsSurface, NurbsSurfaceProperties};
use cw_math::{Point3, Vector3};

use super::model::{Cursor, Field, Tok, bad};
use crate::error::Result;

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
/// multiplicities are one short of a clamped vector's, so each end gains one knot.
fn knots(c: &mut Cursor<'_>, count: i64, degree: usize) -> Result<(Vec<f64>, usize)> {
    let mut out = Vec::new();
    for _ in 0..count {
        let k = c.real()?;
        let m = usize::try_from(c.int()?).map_err(|_| bad("negative knot multiplicity"))?;
        for _ in 0..m {
            out.push(k);
        }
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

/// Reads a 3D B-spline curve: `nubs|nurbs degree closure knot-count knots… points…`.
///
/// # Errors
/// A malformed block or a curve the NURBS layer refuses.
pub fn read_bs3_curve(c: &mut Cursor<'_>) -> Result<NurbsCurve3> {
    let rational = match c.ident()? {
        "nubs" => false,
        "nurbs" => true,
        other => return Err(bad(format!("unknown B-spline kind {other}"))),
    };
    let deg = degree(c)?;
    c.enumeration(&CLOSURE)?;
    let n = c.int()?;
    let (k, ncp) = knots(c, n, deg)?;
    let mut pts = Vec::with_capacity(ncp);
    let mut w = Vec::new();
    for _ in 0..ncp {
        let [x, y, z] = c.vec3()?;
        pts.push(Point3::new(x, y, z));
        if rational {
            w.push(c.real()?);
        }
    }
    let r = if rational {
        NurbsCurve3::create_rational(&pts, deg, &k, &w, false)
    } else {
        NurbsCurve3::create_non_rational(&pts, deg, &k, false)
    };
    r.map_err(|e| bad(format!("B-spline curve: {e}")))
}

/// Reads a 3D B-spline surface: `nubs du dv` (or `nurbs du dv` and the rational
/// directions `u`, `v` or `both`), `closure-u closure-v singularity-u singularity-v
/// knot-count-u knot-count-v knots-u… knots-v… points…`, the points with u varying
/// fastest and each weight after its point.
///
/// # Errors
/// A malformed block or a surface the NURBS layer refuses.
pub fn read_bs3_surface(c: &mut Cursor<'_>) -> Result<NurbsSurface> {
    let rational = match c.ident()? {
        "nubs" => false,
        "nurbs" => true,
        other => return Err(bad(format!("unknown B-spline kind {other}"))),
    };
    let (du, dv) = (degree(c)?, degree(c)?);
    if rational {
        // Which directions are rational: `u`, `v` or `both`.
        c.ident()?;
    }
    c.enumeration(&CLOSURE)?;
    c.enumeration(&CLOSURE)?;
    c.enumeration(&SINGULARITY)?;
    c.enumeration(&SINGULARITY)?;
    let (nu, nv) = (c.int()?, c.int()?);
    let (ku, cu) = knots(c, nu, du)?;
    let (kv, cv) = knots(c, nv, dv)?;
    let mut pts = vec![Point3::new(0.0, 0.0, 0.0); cu * cv];
    let mut w = if rational {
        vec![1.0; cu * cv]
    } else {
        Vec::new()
    };
    for j in 0..cv {
        for i in 0..cu {
            let [x, y, z] = c.vec3()?;
            pts[i * cv + j] = Point3::new(x, y, z);
            if rational {
                w[i * cv + j] = c.real()?;
            }
        }
    }
    let props = if rational {
        NurbsSurfaceProperties::RATIONAL
    } else {
        NurbsSurfaceProperties::NONE
    };
    NurbsSurface::create(du, dv, cu, cv, &pts, &ku, &kv, &w, props, props)
        .map_err(|e| bad(format!("B-spline surface: {e}")))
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

/// The cone conventions: the record's sine and cosine of the half angle.
#[derive(Clone, Copy, Debug)]
pub struct ConeSense {
    sine: f64,
    cosine: f64,
}

impl ConeSense {
    /// From the stored values.
    #[must_use]
    pub const fn new(sine: f64, cosine: f64) -> Self {
        Self { sine, cosine }
    }

    /// The kernel cone's axis and signed half angle: the radius grows by
    /// `tan(half)` per unit along the axis.
    #[must_use]
    pub fn kernel_axis_and_half_angle(self, axis: Vector3) -> (Vector3, f64) {
        (axis, (self.sine / self.cosine.abs()).atan())
    }

    /// The record's normal at `q`: away from the axis tilted back by the half angle,
    /// inward when the cosine is negative.
    #[must_use]
    pub fn normal(self, center: Point3, axis: Vector3, q: Point3) -> Option<Vector3> {
        let d = q - center;
        let radial = d - axis * d.dot(axis);
        if radial.length() <= 0.0 {
            return None;
        }
        let r = radial.normalized();
        let s = if self.cosine < 0.0 { -1.0 } else { 1.0 };
        Some((r * self.cosine.abs() - axis * self.sine) * s)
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

//! The IGES reader: independent entities (subordinate status 00, whatever their use
//! flag) are the roots; physically dependent ones are read as roots too when the
//! producer option for their use flag is on. Curves become free curves, points and
//! point sets points and point clouds, every root surface its own sheet body (no
//! sewing), manifold solid B-Rep objects solid bodies, groups geometric sets or groups,
//! subfigure instances placed parts, levels layers, colours render styles and the
//! first name property the object's name (a running number otherwise). Annotations are
//! read only with the drawing option.

use std::collections::{BTreeMap, HashMap};

use cw_geom::{Curve3D, Line3D, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Matrix4, Point2, Point3, Vector3};
use cw_nurbs::Direction;

use super::file::{Colour, Entity, IgesFile, Param, UNREADABLE, parse, resolve};
use super::geom::{Geo, ISurf, UvMap, join_curves};
use crate::atf::extension::ExtensionData;
use crate::atf::model::{AtfData, AtfNode, NodeId, RenderStyle, Rgba, Universe};
use crate::atf::processor::{EventManager, Severity};
use crate::error::{FileErrorCode, Result, TranslatorError};
use crate::ext::dwg_iges::{CopiousPair, Dimension, EntityFlags, Group, Leader, Planar};
use crate::formats::construct;
use crate::formats::exchange::{
    XBody, XCoedge, XEdge, XFace, XShell, face_walk, to_body, trim_curve,
};
use crate::options::IgesProducerOptions;
use crate::units::AtfUnit;

fn bad(msg: impl Into<String>) -> TranslatorError {
    TranslatorError::invalid(msg)
}

/// The length unit of an IGES unit flag, and the factor from the file unit to
/// centimetres. A missing flag and flags 1 and 3 read as inches; 8 and 11 leave the unit
/// unspecified (the values are taken as centimetres).
#[must_use]
pub fn file_unit(flag: Option<i64>) -> (Option<AtfUnit>, f64) {
    let unit = match flag {
        None | Some(1 | 3) => Some(AtfUnit::Inch),
        Some(2) => Some(AtfUnit::Millimeter),
        Some(4) => Some(AtfUnit::Foot),
        Some(5) => Some(AtfUnit::Mile),
        Some(6) => Some(AtfUnit::Meter),
        Some(7) => Some(AtfUnit::Kilometer),
        Some(9) => Some(AtfUnit::Micrometer),
        Some(10) => Some(AtfUnit::Centimeter),
        _ => None,
    };
    let s = unit.map_or(1.0, |u| u.factor_to(AtfUnit::Centimeter));
    (unit, s)
}

/// The colour of a standard IGES colour number (1 black ... 8 white) and its name.
#[must_use]
pub fn standard_colour(n: i64) -> Option<(&'static str, Rgba)> {
    let c = |r, g, b| Rgba { r, g, b, a: 255 };
    Some(match n {
        1 => ("Black", c(0, 0, 0)),
        2 => ("Red", c(255, 0, 0)),
        3 => ("Green", c(0, 255, 0)),
        4 => ("Blue", c(0, 0, 255)),
        5 => ("Yellow", c(255, 255, 0)),
        6 => ("Magenta", c(255, 0, 255)),
        7 => ("Cyan", c(0, 255, 255)),
        8 => ("White", c(255, 255, 255)),
        _ => return None,
    })
}

/// The number of an entity's own parameters (before the back pointers), for the
/// entity types whose parameter count is known.
fn own_len(e: &Entity) -> Option<usize> {
    // No count is above the number of parameters that would state its members.
    let int = |k: usize| {
        usize::try_from(e.int(k)?)
            .ok()
            .filter(|n| *n <= e.params.len())
    };
    Some(match e.kind {
        100 => 7,
        102 | 402 => 1 + int(0)?,
        202 => 8,
        206 | 216 => 5,
        210 => int(1)?.checked_add(2)?,
        214 => int(0)?.checked_mul(2)?.checked_add(6)?,
        222 => {
            if e.form == 1 {
                5
            } else {
                4
            }
        }
        212 => int(0)?.checked_mul(12)?.checked_add(1)?,
        104 => 11,
        106 => {
            let n = int(1)?;
            2 + match e.int(0)? {
                1 => 1 + 2 * n,
                2 => 3 * n,
                3 => 6 * n,
                _ => return None,
            }
        }
        108 => 9,
        110 => 6,
        112 => {
            let n = int(3)?;
            4 + (n + 1) + 12 * n + 12
        }
        114 => {
            let (m, n) = (int(2)?, int(3)?);
            4 + (m + 1) + (n + 1) + m * 48 * (n + 1) + 48 * (n + 1)
        }
        116 => 4,
        118 | 120 | 122 => 4,
        123 => 3,
        124 => 12,
        125 => 6,
        126 => {
            let (k, m) = (int(0)?, int(1)?);
            6 + (k + m + 2) + (k + 1) + 3 * (k + 1) + 2 + 3
        }
        128 => {
            let (k1, k2, m1, m2) = (int(0)?, int(1)?, int(2)?, int(3)?);
            9 + (k1 + m1 + 2) + (k2 + m2 + 2) + 4 * (k1 + 1) * (k2 + 1) + 4
        }
        130 => 14,
        140 => 5,
        141 => {
            let n = int(3)?;
            let mut at = 4;
            for _ in 0..n {
                let k = int(at + 2)?;
                at += 3 + k;
            }
            at
        }
        142 => 5,
        143 => 3 + int(2)?,
        144 => 4 + int(2)?,
        186 => 3 + 2 * int(2)?,
        190 => 2 + usize::from(e.form == 1),
        192 => 3 + usize::from(e.form == 1),
        194 | 198 => 4 + usize::from(e.form == 1),
        196 => 2 + 2 * usize::from(e.form == 1),
        308 => 3 + int(2)?,
        314 => 4,
        408 => 5,
        502 => 1 + 3 * int(0)?,
        504 => 1 + 5 * int(0)?,
        510 => 3 + int(1)?,
        514 => 1 + 2 * int(0)?,
        _ => return None,
    })
}

/// What a parameter holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Kind {
    /// A measure.
    Real,
    /// A count, index or flag.
    Int,
    /// An entity, or none.
    Entity,
    /// An entity that a list or a construction cannot do without.
    Member,
    /// Text.
    Text,
}

/// A parameter of an entity: what it holds and what stands for it when the file leaves it
/// out, between two delimiters or by ending the entity before it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Field {
    pub kind: Kind,
    /// The value of a blank field; `None` where nothing is defined without one.
    pub blank: Option<f64>,
    /// Whether the entity may end before the field. A list may not: an entity that ends
    /// inside the data its own count states has lost some.
    pub may_end: bool,
}

const fn field(kind: Kind, blank: Option<f64>, may_end: bool) -> Field {
    Field {
        kind,
        blank,
        may_end,
    }
}

/// A measure, zero when left out.
const REAL: Field = field(Kind::Real, Some(0.0), true);
/// A measure of a list: zero when blank.
const LISTED: Field = field(Kind::Real, Some(0.0), false);
/// A knot, weight or control point: nothing is defined without it.
const KNOT: Field = field(Kind::Real, None, false);
/// A flag or an optional count, zero when left out.
const FLAG: Field = field(Kind::Int, Some(0.0), true);
/// A flag that is on when left out.
const YES: Field = field(Kind::Int, Some(1.0), true);
/// A count, or a place in a list: nothing is defined without it.
const COUNT: Field = field(Kind::Int, None, false);
/// An entity that may be left out.
const ENTITY: Field = field(Kind::Entity, Some(0.0), true);
/// An entity nothing is defined without.
const MEMBER: Field = field(Kind::Member, None, false);
/// Text, empty when left out.
const TEXT: Field = field(Kind::Text, None, true);

/// The parameters of an entity, up to the last one its reader needs or has a default for;
/// `None` for a type whose parameters are not known here.
///
/// # Errors
/// A count that is not there, or not a whole number the entity has parameters for.
pub(super) fn fields(e: &Entity) -> Result<Option<Vec<Field>>> {
    use {
        COUNT as N, ENTITY as E, FLAG as F, KNOT as K, LISTED as L, MEMBER as M, REAL as R,
        TEXT as T, YES as Y,
    };
    let count = |k: usize| members_of(e, k);
    // A count that is zero when it is left out.
    let some = |k: usize| match e.p(k) {
        None | Some(Param::Null) => Ok(0),
        _ => members_of(e, k),
    };
    let list = |head: &[Field], n: usize, each: &[Field]| [head, &each.repeat(n)].concat();
    Ok(Some(match e.kind {
        100 => vec![R; 7],
        102 => list(&[N], count(0)?, &[M]),
        104 => vec![R; 11],
        106 => match e.int(0) {
            Some(1) => list(&[N, N, R], count(1)?, &[L; 2]),
            Some(2) => list(&[N, N], count(1)?, &[L; 3]),
            Some(3) => list(&[N, N], count(1)?, &[L; 6]),
            _ => return Err(bad("copious data states no kind of point")),
        },
        108 => vec![R, R, R, R, E],
        110 => vec![R; 6],
        112 => {
            let n = count(3)?;
            // The dimension is 3 when it is left out.
            let of = field(Kind::Int, Some(3.0), true);
            [vec![F, F, of, N], vec![K; n + 1], vec![L; 12 * n]].concat()
        }
        114 => {
            let (m, n) = (count(2)?, count(3)?);
            // The values after the last row of patches are not used.
            let patches = (48 * m)
                .checked_mul(n + 1)
                .map_or(0, |p| p.saturating_sub(48));
            sized(e, patches)?;
            [vec![F, F, N, N], vec![K; m + n + 2], vec![L; patches]].concat()
        }
        116 | 123 => vec![R; 3],
        118 => vec![M, M, F, F],
        120 => vec![M, M, R, R],
        122 => vec![M, R, R, R],
        124 => vec![R; 12],
        125 => vec![R; 2],
        126 => {
            let (k, m) = (count(0)?, count(1)?);
            [vec![N, N, F, F, F, F], vec![K; k + m + 2 + 4 * (k + 1)]].concat()
        }
        128 => {
            let (k1, k2, m1, m2) = (count(0)?, count(1)?, count(2)?, count(3)?);
            let net = (k1 + 1).checked_mul(k2 + 1).and_then(|n| n.checked_mul(4));
            let net = sized(e, net.unwrap_or(usize::MAX))?;
            let values = k1 + m1 + 2 + k2 + m2 + 2 + net;
            [vec![N, N, N, N, F, F, F, F, F], vec![K; values]].concat()
        }
        130 => [vec![M, Y, E, F, F], vec![R; 7]].concat(),
        140 => vec![R, R, R, R, M],
        141 => {
            let mut out = vec![F, F, M, N];
            for _ in 0..count(3)? {
                let at = out.len();
                sized(e, at)?;
                // The entity may not end before a curve its count states.
                let curve = field(Kind::Entity, Some(0.0), false);
                out.extend([curve, Y, F]);
                out.extend(vec![M; some(at + 2)?]);
            }
            out
        }
        142 => vec![F, E, E, E, F],
        143 => list(&[F, M, N], count(2)?, &[M]),
        144 => {
            // Without an outer boundary of its own the surface's is meant.
            let outer = if some(1)? == 0 { E } else { M };
            list(&[M, F, F, outer], some(2)?, &[M])
        }
        186 => list(&[M, Y, F], some(2)?, &[M, Y]),
        190 if e.form == 1 => vec![M, M, M],
        190 => vec![M, M],
        192 if e.form == 1 => vec![M, M, R, M],
        192 => vec![M, M, R],
        194 if e.form == 1 => vec![M, M, R, R, M],
        194 => vec![M, M, R, R],
        196 if e.form == 1 => vec![M, R, M, M],
        196 => vec![M, R],
        198 if e.form == 1 => vec![M, M, R, R, M],
        198 => vec![M, M, R, R],
        202 => vec![E, E, E, R, R, R, E, E],
        206 => vec![E, E, E, R, R],
        210 => list(&[E, N], count(1)?, &[E]),
        212 => {
            // The font is 1 and the slant a right angle when they are left out.
            let slant = field(Kind::Real, Some(std::f64::consts::FRAC_PI_2), true);
            let letters = field(Kind::Int, Some(0.0), false);
            let each = [letters, R, R, Y, slant, R, F, F, R, R, R, T];
            list(&[N], count(0)?, &each)
        }
        214 => list(&[N, R, R, R, R, R], count(0)?, &[L, L]),
        216 => vec![E; 5],
        222 if e.form == 1 => vec![E, E, R, R, E],
        222 => vec![E, E, R, R],
        308 => list(&[F, T, N], count(2)?, &[M]),
        402 if matches!(e.form, 1 | 7 | 14 | 15) => list(&[N], count(0)?, &[M]),
        408 => {
            // The scale is 1 when it is left out.
            vec![M, R, R, R, field(Kind::Real, Some(1.0), true)]
        }
        502 => list(&[N], count(0)?, &[L, L, L]),
        504 => list(&[N], count(0)?, &[M, M, N, M, N]),
        508 => {
            let mut out = vec![N];
            for _ in 0..count(0)? {
                let at = out.len();
                sized(e, at)?;
                out.extend([F, M, N, Y, F]);
                out.extend([F, M].repeat(some(at + 4)?));
            }
            out
        }
        510 => list(&[M, N, F], count(1)?, &[M]),
        514 => list(&[N], count(0)?, &[M, Y]),
        _ => return Ok(None),
    }))
}

/// `n`, when the entity has that many parameters.
fn sized(e: &Entity, n: usize) -> Result<usize> {
    if n <= e.params.len() {
        Ok(n)
    } else {
        Err(bad("it ends before the data its counts state"))
    }
}

/// Writes out the values an entity leaves out, as far as the format defines them, and then
/// says why it cannot be read as it stands, if it cannot: nothing stands for a value left
/// out, one that is there is not a number, is not a whole one where a count, index or flag
/// belongs, or names none of the `count` entities of the file.
pub(super) fn complete(e: &mut Entity, count: usize) -> Option<String> {
    let fields = match fields(e) {
        Ok(fields) => fields?,
        Err(err) => return Some(err.detail),
    };
    // How many holes or voids there are may be left out when there is none; what follows is
    // then the end of the entity or its pointers to notes and properties.
    let holes = matches!(e.kind, 144 | 186) && matches!(e.p(2), None | Some(Param::Null));
    if holes && !ends_with_pointers(e, fields.len(), count) {
        return Some("its value 3, a count, is left out and members follow".to_owned());
    }
    for (k, f) in fields.iter().enumerate() {
        let there = e.params.get(k);
        if there.is_some_and(|p| *p != Param::Null) {
            continue;
        }
        let value = match (f.kind, f.blank) {
            (Kind::Text, _) => Param::Null,
            (_, None) => return Some(format!("its value {} is left out", k + 1)),
            (_, Some(_)) if there.is_none() && !f.may_end => {
                return Some("it ends before the data its counts state".to_owned());
            }
            (Kind::Real, Some(v)) => Param::Real(v),
            #[allow(clippy::cast_possible_truncation)]
            (_, Some(v)) => Param::Int(v as i64),
        };
        match e.params.get_mut(k) {
            Some(p) => *p = value,
            None => e.params.push(value),
        }
    }
    // Values after these are read when they are there.
    let more = own_len(e).unwrap_or(0).saturating_sub(fields.len());
    let rest = std::iter::repeat_n(Kind::Real, more);
    let kinds = fields.iter().map(|f| f.kind).chain(rest);
    kinds
        .zip(&e.params)
        .enumerate()
        .find_map(|(k, (kind, p))| unreadable(kind, p, count).map(|why| (k, why)))
        .map(|(k, why)| format!("its value {} {why}", k + 1))
}

/// Whether what follows the first `n` parameters is what may end any entity: two counted
/// lists of pointers, to notes and to properties.
fn ends_with_pointers(e: &Entity, n: usize, count: usize) -> bool {
    let mut at = n;
    for _ in 0..2 {
        let some = match e.p(at) {
            None | Some(Param::Null) => 0,
            Some(p) => match p.int().and_then(|n| usize::try_from(n).ok()) {
                Some(some) if some < e.params.len() => some,
                _ => return false,
            },
        };
        if (at + 1..=at + some).any(|k| resolve(e.p(k), count).is_none()) {
            return false;
        }
        at += 1 + some;
    }
    e.params.iter().skip(at).all(|p| *p == Param::Null)
}

/// Why a parameter cannot be what it should.
fn unreadable(kind: Kind, p: &Param, count: usize) -> Option<&'static str> {
    let found = || resolve(Some(p), count).is_some();
    match (kind, p) {
        (Kind::Text, _) | (_, Param::Null) => None,
        (_, Param::Str(_)) => Some("is not a number"),
        (_, Param::Real(r)) if !r.is_finite() => Some("is not a number"),
        (Kind::Int, Param::Ptr(_)) => Some("is not a whole number"),
        (Kind::Int, _) if p.int().is_none() => Some("is not a whole number"),
        (Kind::Member, _) if p.int() == Some(0) => Some("names no entity"),
        (Kind::Entity, _) if p.int() == Some(0) => None,
        (Kind::Entity | Kind::Member, _) if !found() => {
            Some("names an entity the file does not hold")
        }
        _ => None,
    }
}

/// Why a complete entity is none all the same: a matrix that flattens what it places.
fn degenerate(e: &Entity) -> Option<String> {
    if e.kind != 124 {
        return None;
    }
    let at = |k: usize| e.real(k).unwrap_or(0.0);
    let row = |r: usize| Vector3::new(at(4 * r), at(4 * r + 1), at(4 * r + 2));
    let det = row(0).cross(row(1)).dot(row(2));
    (det.abs() < 1e-12).then(|| "its matrix flattens what it places".to_owned())
}

/// Writes out what the entities leave out, and takes out of use every entity that cannot be
/// read as it stands, or whose matrix cannot: what refers to such an entity then fails as it
/// would for an entity that is not there.
fn refuse_unreadable(f: &mut IgesFile, events: &mut EventManager) {
    let count = f.entities.len();
    let mut broken: Vec<bool> = Vec::with_capacity(count);
    let reasons: Vec<Option<String>> = f
        .entities
        .iter_mut()
        .map(|e| complete(e, count).or_else(|| degenerate(e)))
        .collect();
    for (i, (e, reason)) in f.entities.iter().zip(reasons).enumerate() {
        // A matrix that is none places nothing.
        let matrix = e
            .transform
            .filter(|&t| {
                f.entities
                    .get(t)
                    .is_none_or(|m| m.kind != 124 && m.kind != UNREADABLE)
            })
            .map(|_| "its matrix is not in the file".to_owned());
        let reason = reason.or(matrix);
        broken.push(reason.is_some() || e.kind == UNREADABLE);
        let at = 2 * i + 1;
        if let Some(reason) = reason {
            lost(
                events,
                format!("entity {at} (type {}) is not read: {reason}", e.kind),
            );
        } else if e.kind == UNREADABLE {
            lost(
                events,
                format!("entity {at} is not read: its directory entry holds no numbers"),
            );
        }
    }
    // Matrices may be placed by matrices.
    loop {
        let mut more = false;
        for i in 0..count {
            let by = f.entities[i].transform;
            if !broken[i] && by.is_some_and(|t| broken.get(t).copied().unwrap_or(false)) {
                broken[i] = true;
                more = true;
                lost(
                    events,
                    format!(
                        "entity {} (type {}) is not read: its matrix is not",
                        2 * i + 1,
                        f.entities[i].kind
                    ),
                );
            }
        }
        if !more {
            break;
        }
    }
    for (e, broken) in f.entities.iter_mut().zip(broken) {
        if broken {
            e.kind = UNREADABLE;
        }
    }
}

/// Parameter `k` as a count of members the entity has parameters for.
///
/// # Errors
/// A value that is missing, or is no such count.
fn members_of(e: &Entity, k: usize) -> Result<usize> {
    let n = match e.p(k) {
        None | Some(Param::Null) => {
            return Err(bad(format!("its value {}, a count, is left out", k + 1)));
        }
        Some(p) => p.int().and_then(|n| usize::try_from(n).ok()),
    };
    n.filter(|n| *n <= e.params.len())
        .ok_or_else(|| bad(format!("its value {} is no count of what it holds", k + 1)))
}

/// Parameter `k` as an index into another entity's list, small enough to scale safely.
///
/// # Errors
/// A value that is no index.
fn list_index(e: &Entity, k: usize) -> Result<usize> {
    e.int(k)
        .and_then(|n| u32::try_from(n).ok())
        .map(|n| n as usize)
        .ok_or_else(|| bad(format!("its value {} is no place in a list", k + 1)))
}

/// Parameter `k` as a flag or code; `default` when it is left out.
///
/// # Errors
/// A value that is no whole number.
fn code(e: &Entity, k: usize, default: i64) -> Result<i64> {
    match e.p(k) {
        None | Some(Param::Null) => Ok(default),
        Some(p) => p
            .int()
            .ok_or_else(|| bad(format!("its value {} is not a whole number", k + 1))),
    }
}

/// Parameter `k` as a measure; zero when it is left out.
///
/// # Errors
/// A value that is no number.
fn measure(e: &Entity, k: usize) -> Result<f64> {
    match e.p(k) {
        None | Some(Param::Null) => Ok(0.0),
        Some(p) => p
            .real()
            .filter(|r| r.is_finite())
            .ok_or_else(|| bad(format!("its value {} is not a number", k + 1))),
    }
}

/// The entities listed after the count at `k`.
///
/// # Errors
/// A count or a member that is not there.
fn member_list(g: &Geo<'_>, e: &Entity, k: usize) -> Result<Vec<usize>> {
    (0..members_of(e, k)?)
        .map(|m| {
            g.ptr(e, k + 1 + m)
                .ok_or_else(|| bad(format!("its member {} is not in the file", m + 1)))
        })
        .collect()
}

/// Reports geometry the file holds and the result will lack.
fn lost(events: &mut EventManager, message: String) {
    events.object(Severity::Error, None, message);
}

/// The property entities an entity points to through its back pointers.
fn properties(e: &Entity, count: usize) -> Vec<usize> {
    let Some(n) = own_len(e) else {
        return Vec::new();
    };
    if e.params.len() <= n {
        return Vec::new();
    }
    // Counts that cannot be read lead to no names.
    let Ok(na) = members_of(e, n) else {
        return Vec::new();
    };
    let at = n + 1 + na;
    let Ok(np) = members_of(e, at) else {
        return Vec::new();
    };
    (0..np.min(e.params.len().saturating_sub(at + 1)))
        .filter_map(|k| resolve(e.p(at + 1 + k), count))
        .collect()
}

/// Builds the exchange form of one body.
struct Builder {
    x: XBody,
    /// Joint tolerance, centimetres.
    vtol: f64,
    /// Exchange vertex of a vertex-list entry.
    listed: HashMap<(usize, usize), usize>,
    /// Exchange edge of an edge-list entry.
    edges: HashMap<(usize, usize), usize>,
}

/// The curve's ends moved onto `a` and `b` when they miss them (a NURBS form with its
/// end control points moved; lines are rebuilt).
fn fit_ends(c: Curve3D, a: Point3, b: Point3) -> Result<Curve3D> {
    let r = c.parameter_range();
    let ends = (c.evaluate(r.start, 0), c.evaluate(r.end, 0));
    let scale = [a, b].iter().fold(1.0f64, |m, p| {
        m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs())
    });
    let tol = 1e-9 * scale;
    if let (Ok(s), Ok(e)) = &ends
        && s.point.distance_to(a) <= tol
        && e.point.distance_to(b) <= tol
    {
        return Ok(c);
    }
    if let Curve3D::Line(_) = c {
        return Ok(Curve3D::Line(
            Line3D::create(a, b).map_err(|e| bad(format!("edge: {e}")))?,
        ));
    }
    let n = c
        .as_nurbs_curve()
        .map_err(|e| bad(format!("edge: {e}")))?
        .to_clamped();
    let (mut p, w) = construct::parts(&n);
    let last = p.len() - 1;
    p[0] = a;
    p[last] = b;
    Ok(Curve3D::Nurbs(construct::curve(
        &p,
        &w,
        n.degree(),
        n.knots(),
    )?))
}

fn ends(c: &Curve3D) -> Option<(Point3, Point3)> {
    let r = c.parameter_range();
    Some((
        c.evaluate(r.start, 0).ok()?.point,
        c.evaluate(r.end, 0).ok()?.point,
    ))
}

fn as_edge_curve(c: Curve3D) -> Result<Curve3D> {
    match c {
        Curve3D::Polyline(_) | Curve3D::InfiniteLine(_) => Ok(Curve3D::Nurbs(
            c.as_nurbs_curve().map_err(|e| bad(format!("edge: {e}")))?,
        )),
        other => Ok(other),
    }
}

impl Builder {
    fn new(vtol: f64) -> Self {
        Self {
            x: XBody::default(),
            vtol,
            listed: HashMap::new(),
            edges: HashMap::new(),
        }
    }

    fn vertex_at(&mut self, p: Point3) -> usize {
        if let Some(i) = self
            .x
            .vertices
            .iter()
            .position(|q| q.distance_to(p) <= self.vtol)
        {
            return i;
        }
        self.x.vertices.push(p);
        self.x.vertices.len() - 1
    }

    fn pole(&mut self, v: usize) -> Result<usize> {
        let p = self.x.vertices[v];
        let stand_in = Line3D::create(p, p + Vector3::new(1.0, 0.0, 0.0))
            .map_err(|e| bad(format!("pole: {e}")))?;
        self.x.edges.push(XEdge {
            curve: Curve3D::Line(stand_in),
            start: v,
            end: v,
            degenerate: true,
        });
        Ok(self.x.edges.len() - 1)
    }

    /// An edge on `c` from vertex `a` to vertex `b`, reusing an edge of the body that
    /// already joins them along the same course.
    fn edge_on(&mut self, c: Curve3D, a: usize, b: usize) -> Result<XCoedge> {
        let c = as_edge_curve(c)?;
        let (pa, pb) = (self.x.vertices[a], self.x.vertices[b]);
        let c = fit_ends(c, pa, pb)?;
        let (mid, tangent) = {
            let r = c.parameter_range();
            c.evaluate(0.5 * (r.start + r.end), 1)
                .ok()
                .map_or((None, None), |d| (Some(d.point), Some(d.d1)))
        };
        for (k, e) in self.x.edges.iter().enumerate() {
            if e.degenerate {
                continue;
            }
            let same = (e.start == a && e.end == b) || (e.start == b && e.end == a);
            if !same {
                continue;
            }
            let r = e.curve.parameter_range();
            let Ok(ed) = e.curve.evaluate(0.5 * (r.start + r.end), 1) else {
                continue;
            };
            if let Some(m) = mid
                && m.distance_to(ed.point) <= self.vtol
            {
                // A closed edge has one vertex at both ends: its direction is the curve's.
                let forward = if a == b {
                    tangent.is_none_or(|t| t.dot(ed.d1) >= 0.0)
                } else {
                    e.start == a
                };
                return Ok(XCoedge { edge: k, forward });
            }
        }
        self.x.edges.push(XEdge {
            curve: c,
            start: a,
            end: b,
            degenerate: false,
        });
        Ok(XCoedge {
            edge: self.x.edges.len() - 1,
            forward: true,
        })
    }

    /// A loop through curves given in order (each with a hint that it runs backwards):
    /// pieces are turned to chain end to start, each joint gets one vertex, and the
    /// loop closes on its first vertex.
    fn chain(
        &mut self,
        pieces: Vec<(Curve3D, bool)>,
        events: &mut EventManager,
    ) -> Result<Vec<XCoedge>> {
        let mut oriented: Vec<(Curve3D, Point3, Point3, bool)> = Vec::new();
        for (c, back) in pieces {
            let Some((s, e)) = ends(&c) else {
                return Err(bad("boundary curve does not evaluate"));
            };
            let (s, e) = if back { (e, s) } else { (s, e) };
            oriented.push((c, s, e, back));
        }
        let n = oriented.len();
        if n == 0 {
            return Ok(Vec::new());
        }
        // Turn pieces that join better the other way round. A closed piece (both ends at
        // one point) gives no such hint: its sense stays as the file states it.
        let open = |o: &(Curve3D, Point3, Point3, bool), tol: f64| o.1.distance_to(o.2) > tol;
        let tol = self.vtol;
        if n > 1 {
            let (s0, e0) = (oriented[0].1, oriented[0].2);
            let (s1, e1) = (oriented[1].1, oriented[1].2);
            let fwd = e0.distance_to(s1).min(e0.distance_to(e1));
            let rev = s0.distance_to(s1).min(s0.distance_to(e1));
            if open(&oriented[0], tol) && rev < fwd {
                let o = &mut oriented[0];
                (o.1, o.2) = (o.2, o.1);
                o.3 = !o.3;
            }
            for k in 1..n {
                let prev_end = oriented[k - 1].2;
                let o = &mut oriented[k];
                if open(o, tol) && o.2.distance_to(prev_end) < o.1.distance_to(prev_end) {
                    (o.1, o.2) = (o.2, o.1);
                    o.3 = !o.3;
                }
            }
        }
        let mut worst: f64 = 0.0;
        for k in 0..n {
            let next = &oriented[(k + 1) % n];
            worst = worst.max(oriented[k].2.distance_to(next.1));
        }
        if worst > 10.0 * self.vtol {
            events.warning(format!(
                "a boundary has a gap of {worst:.3e} cm; its ends are joined"
            ));
        }
        // One vertex per joint (the mean of the two ends), the loop closing on itself.
        let joints: Vec<usize> = (0..n)
            .map(|k| {
                let prev = &oriented[(k + n - 1) % n];
                let p = prev.2 + (oriented[k].1 - prev.2) * 0.5;
                self.vertex_at(p)
            })
            .collect();
        let mut out = Vec::new();
        for (k, (c, _, _, back)) in oriented.into_iter().enumerate() {
            let (a, b) = (joints[k], joints[(k + 1) % n]);
            // The edge runs along its curve: from the loop's later vertex when backwards.
            let (ea, eb) = if back { (b, a) } else { (a, b) };
            let mut ce = self.edge_on(c, ea, eb)?;
            if back {
                ce.forward = !ce.forward;
            }
            out.push(ce);
        }
        Ok(out)
    }

    /// The loop of a surface's natural boundary: a NURBS surface's four sides (sides
    /// that collapse becoming poles); empty (the whole surface) for a sphere, a torus or
    /// a NURBS surface that closes on itself; `None` for an unbounded surface.
    fn natural_loop(&mut self, s: &Surface) -> Result<Option<Vec<XCoedge>>> {
        let Surface::Nurbs(n) = s else {
            return Ok(match s {
                Surface::Sphere(_) | Surface::Torus(_) => Some(Vec::new()),
                _ => None,
            });
        };
        let (ur, vr) = (n.u_range(), n.v_range());
        let vtol = self.vtol;
        let iso = |d: Direction, t: f64| -> Result<Curve3D> {
            n.iso_curve(d, t)
                .map(Curve3D::Nurbs)
                .map_err(|e| TranslatorError::failed(format!("surface boundary: {e}")))
        };
        let at = |u: f64, v: f64| -> Result<Point3> {
            n.evaluate(Point2::new(u, v), 0)
                .map(|d| d.point)
                .map_err(|e| bad(format!("{e:?}")))
        };
        let same = |a: &Curve3D, b: &Curve3D| -> bool {
            let (ra, rb) = (a.parameter_range(), b.parameter_range());
            (0..=4).all(|k| {
                let f = f64::from(k) / 4.0;
                match (
                    a.evaluate(ra.start + f * (ra.end - ra.start), 0),
                    b.evaluate(rb.start + f * (rb.end - rb.start), 0),
                ) {
                    (Ok(p), Ok(q)) => p.point.distance_to(q.point) <= vtol,
                    _ => false,
                }
            })
        };
        let collapsed = |c: &Curve3D| -> bool {
            let r = c.parameter_range();
            let p0 = c.evaluate(r.start, 0).map(|d| d.point);
            (0..=4).all(|k| {
                let t = r.start + f64::from(k) / 4.0 * (r.end - r.start);
                matches!((&p0, c.evaluate(t, 0)), (Ok(a), Ok(b)) if a.distance_to(b.point) <= vtol)
            })
        };
        // Sides: v = v0 (along u), u = u1 (along v), v = v1, u = u0.
        let bottom = iso(Direction::V, vr.start)?;
        let right = iso(Direction::U, ur.end)?;
        let top = iso(Direction::V, vr.end)?;
        let left = iso(Direction::U, ur.start)?;
        // A surface closing on itself is used whole (a face without loops covers the
        // whole domain), with no seam edge.
        if same(&left, &right) || same(&bottom, &top) {
            return Ok(Some(Vec::new()));
        }
        let corners = [
            at(ur.start, vr.start)?,
            at(ur.end, vr.start)?,
            at(ur.end, vr.end)?,
            at(ur.start, vr.end)?,
        ];
        let vs: Vec<usize> = corners.iter().map(|p| self.vertex_at(*p)).collect();
        // Each side from corner `from` to corner `to`; a side whose curve runs the other
        // way is used backwards. A side that meets another (a seam) finds that edge
        // again in `edge_on`.
        let mut lp = Vec::new();
        for (c, from, to, back) in [
            (bottom, 0, 1, false),
            (right, 1, 2, false),
            (top, 2, 3, true),
            (left, 3, 0, true),
        ] {
            if collapsed(&c) {
                let e = self.pole(vs[from])?;
                lp.push(XCoedge {
                    edge: e,
                    forward: true,
                });
                continue;
            }
            let (a, z) = if back {
                (vs[to], vs[from])
            } else {
                (vs[from], vs[to])
            };
            let mut ce = self.edge_on(c, a, z)?;
            if back {
                ce.forward = !ce.forward;
            }
            lp.push(ce);
        }
        Ok(Some(lp))
    }
}

/// The colour of a directory entry as a style key.
type StyleKey = (String, [u8; 4]);

struct Reader<'a> {
    g: Geo<'a>,
    options: &'a IgesProducerOptions,
    vtol: f64,
    styles: HashMap<StyleKey, NodeId>,
    /// The nodes made per entity (for groups, layers and instances).
    made: HashMap<usize, Vec<NodeId>>,
    /// Parts made from subfigure definitions.
    parts: HashMap<usize, NodeId>,
    counter: usize,
    unread: BTreeMap<i64, usize>,
    reading_groups: Vec<usize>,
}

impl Reader<'_> {
    fn count(&self) -> usize {
        self.g.f.entities.len()
    }

    fn name_of(&mut self, i: usize) -> String {
        let e = &self.g.f.entities[i];
        for p in properties(e, self.count()) {
            let pe = &self.g.f.entities[p];
            if pe.kind == 406
                && pe.form == 15
                && let Some(Param::Str(s)) = pe.p(1)
            {
                return s.clone();
            }
        }
        self.counter += 1;
        self.counter.to_string()
    }

    fn style(&mut self, u: &mut Universe, c: Colour) -> Option<NodeId> {
        let (name, rgba) = match c {
            Colour::Unset => return None,
            Colour::Number(n) => {
                let (name, rgba) = standard_colour(n)?;
                (name.to_string(), rgba)
            }
            Colour::Entity(k) => {
                let e = self.g.f.entities.get(k)?;
                if e.kind != 314 {
                    return None;
                }
                // A colour with a part that is no number is none.
                let pct = |j: usize| -> Option<u8> {
                    let v = measure(e, j).ok()?.clamp(0.0, 100.0);
                    Some((v / 100.0 * 255.0).round() as u8)
                };
                let name = match e.p(3) {
                    Some(Param::Str(s)) if !s.is_empty() => s.clone(),
                    _ => format!("Color {}", 2 * k + 1),
                };
                (
                    name,
                    Rgba {
                        r: pct(0)?,
                        g: pct(1)?,
                        b: pct(2)?,
                        a: 255,
                    },
                )
            }
        };
        let key = (name.clone(), [rgba.r, rgba.g, rgba.b, rgba.a]);
        if let Some(&s) = self.styles.get(&key) {
            return Some(s);
        }
        let s = u.add(AtfNode::new(
            name,
            AtfData::RenderStyle(RenderStyle {
                color: rgba,
                texture: None,
            }),
        ));
        self.styles.insert(key, s);
        Some(s)
    }

    /// A node for entity `i` with its name, visibility and colour.
    fn node(&mut self, u: &mut Universe, i: usize, data: AtfData) -> AtfNode {
        let name = self.name_of(i);
        let e = &self.g.f.entities[i];
        let (visible, colour) = (e.status.blank == 0, e.colour);
        let mut n = AtfNode::new(name, data);
        n.visible = visible;

        if self.options.want_iges_drawing.is_some() {
            let st = e.status;
            n.extensions.push(
                EntityFlags {
                    usage: st.use_flag,
                    hierarchy: st.hierarchy,
                    subordinate: st.subordinate,
                }
                .to_content(),
            );
            if e.kind == 402 && matches!(e.form, 1 | 7 | 14 | 15) {
                n.extensions.push(Group(e.form).to_content());
            }
        }
        n.style = self.style(u, colour);
        n
    }

    /// The model-space pieces of a boundary curve given on a surface: the model curve,
    /// or the parameter-space curve mapped through the surface.
    fn boundary_pieces(
        &self,
        model: Option<usize>,
        pspace: Option<usize>,
        prefer_pspace: bool,
        surf: &ISurf,
    ) -> Result<Vec<Curve3D>> {
        let from_model = || -> Result<Vec<Curve3D>> {
            let m = model.ok_or_else(|| bad("boundary without a model curve"))?;
            self.g.curves(m)
        };
        let from_pspace = || -> Result<Vec<Curve3D>> {
            let p = pspace.ok_or_else(|| bad("boundary without a parameter-space curve"))?;
            if matches!(surf.map, UvMap::None) {
                return Err(bad("surface has no parameterisation"));
            }
            let mut out = Vec::new();
            for c in self.g.param_curves(p)? {
                let r = c.parameter_range();
                let f = |t: f64| -> Option<Point3> {
                    let q = c.evaluate(t, 0).ok()?.point;
                    surf.eval(q.x, q.y)
                };
                out.push(Curve3D::Nurbs(construct::approximate_curve(
                    &f, r.start, r.end, self.g.tol,
                )?));
            }
            Ok(out)
        };
        if prefer_pspace {
            from_pspace().or_else(|_| from_model())
        } else {
            from_model().or_else(|_| from_pspace())
        }
    }

    /// One face of a bounded (143) or trimmed (144) surface, or a surface used alone.
    fn surface_face(&self, b: &mut Builder, i: usize, events: &mut EventManager) -> Result<XFace> {
        let e = &self.g.f.entities[i];
        let face = |surf: &ISurf, loops: Vec<Vec<XCoedge>>| XFace {
            surface: surf.surface.clone(),
            same_sense: surf.kernel_agrees(),
            loops: if only_seams(&loops) && seams_bound_everything(&surf.surface) {
                // Seams alone on a surface they cannot cut (a torus, a sphere) bound
                // nothing: the face is the whole surface, as the kernel's own are.
                Vec::new()
            } else {
                loops
            },
        };
        match e.kind {
            143 => {
                let surf = self.g.surface(
                    self.g
                        .ptr(e, 1)
                        .ok_or_else(|| bad("bounded surface without surface"))?,
                )?;
                let n = members_of(e, 2)?;
                let mut loops = Vec::new();
                for k in 0..n {
                    let bi = self
                        .g
                        .ptr(e, 3 + k)
                        .ok_or_else(|| bad("bounded surface without one of its boundaries"))?;
                    let be = &self.g.f.entities[bi];
                    if be.kind != 141 {
                        return Err(bad("bounded-surface boundary is not a boundary"));
                    }
                    let pref = code(be, 1, 0)?;
                    let nc = members_of(be, 3)?;
                    let mut at = 4;
                    let mut pieces = Vec::new();
                    for _ in 0..nc {
                        let model = self.g.ptr(be, at);
                        let back = code(be, at + 1, 1)? == 2;
                        let kc = members_of(be, at + 2)?;
                        let pspace = (kc > 0).then(|| self.g.ptr(be, at + 3)).flatten();
                        at += 3 + kc;
                        let mut parts = self.boundary_pieces(model, pspace, pref == 1, &surf)?;
                        if back {
                            parts.reverse();
                        }
                        pieces.extend(parts.into_iter().map(|c| (c, back)));
                    }
                    let lp = b.chain(pieces, events)?;
                    if !lp.is_empty() {
                        loops.push(lp);
                    }
                }
                // The outer boundary first: the loop spanning the most.
                sort_outer_first(b, &mut loops);
                Ok(face(&surf, loops))
            }
            144 => {
                let surf = self.g.surface(
                    self.g
                        .ptr(e, 0)
                        .ok_or_else(|| bad("trimmed surface without surface"))?,
                )?;
                let n1 = code(e, 1, 0)?;
                let n2 = members_of(e, 2)?;
                let curve_on = |k: usize| -> Result<usize> {
                    self.g
                        .ptr(e, k)
                        .ok_or_else(|| bad("trimmed surface without one of its boundaries"))
                };
                let mut loops = Vec::new();
                let read_142 = |b: &mut Builder,
                                ci: usize,
                                events: &mut EventManager|
                 -> Result<Vec<XCoedge>> {
                    let ce = &self.g.f.entities[ci];
                    if ce.kind != 142 {
                        return Err(bad("trimmed-surface boundary is not a curve on a surface"));
                    }
                    let pref = code(ce, 4, 0)?;
                    let pieces = self.boundary_pieces(
                        self.g.ptr(ce, 3),
                        self.g.ptr(ce, 2),
                        pref == 1,
                        &surf,
                    )?;
                    b.chain(pieces.into_iter().map(|c| (c, false)).collect(), events)
                };
                if n1 == 0 {
                    match b.natural_loop(&surf.surface)? {
                        Some(lp) => {
                            if !lp.is_empty() {
                                loops.push(lp);
                            }
                        }
                        None => {
                            return Err(TranslatorError::unsupported(
                                "trimmed surface on an unbounded surface without an outer boundary",
                            ));
                        }
                    }
                } else {
                    loops.push(read_142(b, curve_on(3)?, events)?);
                }
                for k in 0..n2 {
                    loops.push(read_142(b, curve_on(4 + k)?, events)?);
                }
                Ok(face(&surf, loops))
            }
            108 => {
                let surf = self.g.surface(i)?;
                let bound = self.g.ptr(e, 4).filter(|_| e.form != 0);
                let Some(c) = bound else {
                    return Err(TranslatorError::unsupported("an unbounded plane"));
                };
                let pieces = self.g.curves(c)?;
                let lp = b.chain(pieces.into_iter().map(|c| (c, false)).collect(), events)?;
                Ok(face(&surf, vec![lp]))
            }
            _ => {
                let surf = self.g.surface(i)?;
                let Some(lp) = b.natural_loop(&surf.surface)? else {
                    return Err(TranslatorError::unsupported("an unbounded surface"));
                };
                let loops = if lp.is_empty() { Vec::new() } else { vec![lp] };
                Ok(face(&surf, loops))
            }
        }
    }

    /// The exchange vertex of a vertex-list entry.
    fn listed_vertex(&self, b: &mut Builder, list: usize, k: usize) -> Result<usize> {
        if let Some(&v) = b.listed.get(&(list, k)) {
            return Ok(v);
        }
        let e = &self.g.f.entities[list];
        if e.kind != 502 || k == 0 {
            return Err(bad("vertex reference is not a vertex-list entry"));
        }
        let s = self.g.s;
        let o = 1 + 3 * (k - 1);
        if k > members_of(e, 0)? {
            return Err(bad("vertex index out of range"));
        }
        let p = Point3::new(
            measure(e, o)? * s,
            measure(e, o + 1)? * s,
            measure(e, o + 2)? * s,
        );
        let p = self.g.placement(list, s) * p;
        b.x.vertices.push(p);
        let v = b.x.vertices.len() - 1;
        b.listed.insert((list, k), v);
        Ok(v)
    }

    /// The exchange edge of an edge-list entry.
    fn listed_edge(&self, b: &mut Builder, list: usize, k: usize) -> Result<usize> {
        if let Some(&ed) = b.edges.get(&(list, k)) {
            return Ok(ed);
        }
        let e = &self.g.f.entities[list];
        if e.kind != 504 || k == 0 {
            return Err(bad("edge reference is not an edge-list entry"));
        }
        let o = 1 + 5 * (k - 1);
        if k > members_of(e, 0)? {
            return Err(bad("edge index out of range"));
        }
        let curve = self.g.ptr(e, o).ok_or_else(|| bad("edge without curve"))?;
        let sl = self
            .g
            .ptr(e, o + 1)
            .ok_or_else(|| bad("edge without start vertex"))?;
        let si = list_index(e, o + 2)?;
        let tl = self
            .g
            .ptr(e, o + 3)
            .ok_or_else(|| bad("edge without end vertex"))?;
        let ti = list_index(e, o + 4)?;
        let (a, z) = (
            self.listed_vertex(b, sl, si)?,
            self.listed_vertex(b, tl, ti)?,
        );
        let c = as_edge_curve(join_curves(&self.g.curves(curve)?)?)?;
        let (pa, pz) = (b.x.vertices[a], b.x.vertices[z]);
        let c = trim_curve(&c, pa, pz, a == z).unwrap_or(c);
        let c = fit_ends(c, pa, pz)?;
        b.x.edges.push(XEdge {
            curve: c,
            start: a,
            end: z,
            degenerate: false,
        });
        let ed = b.x.edges.len() - 1;
        b.edges.insert((list, k), ed);
        Ok(ed)
    }

    /// A face entity (510) with its material sense against the IGES surface normal.
    fn b_face(&self, b: &mut Builder, fi: usize, material_is_iges_normal: bool) -> Result<XFace> {
        let e = &self.g.f.entities[fi];
        if e.kind != 510 {
            return Err(bad("shell member is not a face"));
        }
        let surf = self.g.surface(
            self.g
                .ptr(e, 0)
                .ok_or_else(|| bad("face without surface"))?,
        )?;
        let n = members_of(e, 1)?;
        let outer_given = code(e, 2, 0)? == 1;
        let mut loops = Vec::new();
        for k in 0..n {
            let li = self
                .g
                .ptr(e, 3 + k)
                .ok_or_else(|| bad("face without one of its loops"))?;
            let le = &self.g.f.entities[li];
            if le.kind != 508 {
                return Err(bad("face boundary is not a loop"));
            }
            let count = members_of(le, 0)?;
            let mut at = 1;
            let mut lp = Vec::new();
            for _ in 0..count {
                let ty = code(le, at, 0)?;
                let list = self
                    .g
                    .ptr(le, at + 1)
                    .ok_or_else(|| bad("loop without one of its edges"))?;
                let idx = list_index(le, at + 2)?;
                let of = code(le, at + 3, 1)? != 0;
                let kc = members_of(le, at + 4)?;
                at += 5 + 2 * kc;
                if ty == 1 {
                    let v = self.listed_vertex(b, list, idx)?;
                    lp.push(XCoedge {
                        edge: b.pole(v)?,
                        forward: true,
                    });
                } else {
                    let ed = self.listed_edge(b, list, idx)?;
                    lp.push(XCoedge {
                        edge: ed,
                        forward: of,
                    });
                }
            }
            if !lp.is_empty() {
                loops.push(lp);
            }
        }
        if !outer_given {
            match b.natural_loop(&surf.surface)? {
                Some(nat) if !nat.is_empty() => loops.insert(0, nat),
                Some(_) => {}
                None if loops.is_empty() => {
                    return Err(TranslatorError::unsupported("unbounded face"));
                }
                None => {}
            }
        }
        Ok(XFace {
            surface: surf.surface.clone(),
            same_sense: material_is_iges_normal == surf.kernel_agrees(),
            loops,
        })
    }

    /// A shell entity (514): its faces, and the colours of its faces.
    fn b_shell(
        &self,
        b: &mut Builder,
        si: usize,
        shell_agrees: bool,
        events: &mut EventManager,
        colours: &mut Vec<Colour>,
    ) -> Result<XShell> {
        let e = &self.g.f.entities[si];
        if e.kind != 514 {
            return Err(bad("solid member is not a shell"));
        }
        let n = members_of(e, 0)?;
        let mut faces = Vec::new();
        for k in 0..n {
            let fi = self
                .g
                .ptr(e, 1 + 2 * k)
                .ok_or_else(|| bad("shell without one of its faces"))?;
            let of = code(e, 2 + 2 * k, 1)? != 0;
            match self.b_face(b, fi, of == shell_agrees) {
                Ok(f) => {
                    faces.push(f);
                    colours.push(self.g.f.entities[fi].colour);
                }
                Err(err) => lost(events, format!("a face is not read: {}", err.detail)),
            }
        }
        Ok(XShell {
            faces,
            closed: e.form == 1,
        })
    }
}

fn sort_outer_first(b: &Builder, loops: &mut [Vec<XCoedge>]) {
    let extent = |lp: &Vec<XCoedge>| -> f64 {
        let mut bb = cw_math::BoundingBox3::EMPTY;
        for c in lp {
            let e = &b.x.edges[c.edge];
            bb.expand(b.x.vertices[e.start]);
            let r = e.curve.parameter_range();
            for k in 0..=8 {
                if let Ok(d) = e
                    .curve
                    .evaluate(r.start + f64::from(k) / 8.0 * (r.end - r.start), 0)
                {
                    bb.expand(d.point);
                }
            }
        }
        if bb.is_empty() {
            0.0
        } else {
            bb.min.distance_to(bb.max)
        }
    };
    loops.sort_by(|a, c| extent(c).total_cmp(&extent(a)));
}

/// Reads IGES text into a universe.
///
/// # Errors
/// A file without a global section (file error 4) or one from which nothing is read
/// (file error 5).
pub fn read(
    bytes: &[u8],
    name: &str,
    options: &IgesProducerOptions,
    events: &mut EventManager,
) -> Result<Universe> {
    let (mut f, _) = parse(bytes)?;
    refuse_unreadable(&mut f, events);
    let f = f;
    let flag = (f.global.unit_flag != 0).then_some(f.global.unit_flag);
    let (unit, s) = file_unit(flag);
    let res = f.global.resolution * s;
    let vtol = if res > 0.0 {
        res.clamp(1e-7, 0.01)
    } else {
        1e-4
    };
    let n = f.entities.len();
    // Entities used by others (as members, curves, surfaces): not roots even when the
    // writer marked them independent, except groups' members and instances.
    let use_option = |u: u8| match u {
        1 => options.want_geometry_used_as_annotation,
        2 => options.want_geometry_used_as_definition,
        4 => options.want_geometry_used_as_construction,
        5 => options.want_geometry_used_as_parametric,
        _ => false,
    };
    let roots: Vec<usize> = (0..n)
        .filter(|&i| {
            let e = &f.entities[i];
            match e.status.subordinate {
                0 => true,
                1 => use_option(e.status.use_flag),
                _ => false,
            }
        })
        .collect();
    let has_instances = roots.iter().any(|&i| f.entities[i].kind == 408);
    let mut u = Universe::new(name, unit.or(None), has_instances);
    let mut r = Reader {
        g: Geo {
            f: &f,
            s,
            tol: vtol,
        },
        options,
        vtol,
        styles: HashMap::new(),
        made: HashMap::new(),
        parts: HashMap::new(),
        counter: 0,
        unread: BTreeMap::new(),
        reading_groups: Vec::new(),
    };
    // Loose geometry goes into the root part, or a part instanced at the identity in an
    // assembly.
    let loose = if has_instances {
        let p = u.add(AtfNode::new(
            name,
            AtfData::Part {
                children: Vec::new(),
            },
        ));
        let root = u.root();
        u.add_child(
            root,
            AtfNode::new(
                name,
                AtfData::Instance {
                    target: p,
                    transform: Matrix4::IDENTITY,
                },
            ),
        );
        p
    } else {
        u.root()
    };
    let mut any = false;
    for &i in &roots {
        let kind = f.entities[i].kind;
        if kind == UNREADABLE {
            // Told already.
            continue;
        }
        let parent = if kind == 408 { u.root() } else { loose };
        match read_entity(&mut r, &mut u, i, parent, events) {
            Ok(made) => any |= !made.is_empty(),
            Err(e) => lost(
                events,
                format!(
                    "entity {} (type {kind}) is not read: {}",
                    2 * i + 1,
                    e.detail
                ),
            ),
        }
    }
    for (kind, count) in &r.unread {
        let message = format!("{count} entities of type {kind} are not read");
        // Hatches and unbounded planes are helpers, and notes and views are not part of
        // the model; other curves, surfaces, solids, patterns and references are.
        let geometry = matches!(kind, 100..=199 | 412..=430) && !matches!(kind, 106 | 108 | 190);
        if geometry {
            lost(events, message);
        } else {
            events.warning(message);
        }
    }
    // Layers from levels.
    let mut levels: BTreeMap<i64, Vec<NodeId>> = BTreeMap::new();
    let mut level_names: HashMap<i64, String> = HashMap::new();
    for e in &f.entities {
        if e.kind == 406
            && e.form == 3
            && let (Some(l), Some(Param::Str(d))) = (e.int(1), e.p(2))
        {
            level_names.insert(l, d.clone());
        }
    }
    for (&i, nodes) in &r.made {
        let e = &f.entities[i];
        let lv: Vec<i64> = match e.level {
            Some(l) if l > 0 => vec![l],
            Some(l) if l < 0 => {
                match usize::try_from(l.unsigned_abs())
                    .ok()
                    .and_then(|d| d.checked_sub(1))
                    .map(|x| x / 2)
                    .and_then(|k| f.entities.get(k))
                {
                    Some(le) if le.kind == 406 && le.form == 1 => {
                        // A layer list that cannot be read names no layers.
                        let c = members_of(le, 0).unwrap_or_default();
                        (0..c).filter_map(|k| le.int(1 + k)).collect()
                    }
                    _ => Vec::new(),
                }
            }
            _ => Vec::new(),
        };
        for l in lv {
            levels.entry(l).or_default().extend(nodes.iter().copied());
        }
    }
    for (l, mut members) in levels {
        members.sort_unstable();
        members.dedup();
        let lname = level_names
            .get(&l)
            .cloned()
            .unwrap_or_else(|| l.to_string());
        let root = u.root();
        u.add_child(root, AtfNode::new(lname, AtfData::Layer { members }));
    }
    if !any {
        return Err(TranslatorError::file(
            FileErrorCode::EmptyFile,
            "nothing in the file could be read",
        ));
    }
    Ok(u)
}

/// Builds the body of a face list, solid or sheet, with face colours.
fn body_node(
    r: &mut Reader<'_>,
    u: &mut Universe,
    i: usize,
    x: XBody,
    solid: bool,
    colours: &[Colour],
) -> Result<AtfNode> {
    let body = to_body(&x)?;
    let walk = face_walk(&body);
    let mut node = r.node(
        u,
        i,
        AtfData::Brep {
            body: Box::new(body),
            solid,
        },
    );
    for (fid, c) in walk.iter().zip(colours) {
        if let Some(s) = r.style(u, *c)
            && Some(s) != node.style
        {
            node.face_styles.push((*fid, s));
        }
    }
    Ok(node)
}

fn add(r: &mut Reader<'_>, u: &mut Universe, i: usize, parent: NodeId, n: AtfNode) -> Vec<NodeId> {
    let id = u.add_child(parent, n);
    r.made.entry(i).or_default().push(id);
    vec![id]
}

/// Reads one entity under `parent`; returns the nodes made.
fn read_entity(
    r: &mut Reader<'_>,
    u: &mut Universe,
    i: usize,
    parent: NodeId,
    events: &mut EventManager,
) -> Result<Vec<NodeId>> {
    let f = r.g.f;
    let e = &f.entities[i];
    match e.kind {
        100 | 102 | 104 | 110 | 112 | 126 | 130 => {
            let c = r.g.curve(i)?;
            let n = r.node(u, i, AtfData::Curve(c));
            Ok(add(r, u, i, parent, n))
        }
        106 => {
            if matches!(e.form, 1..=3) {
                let pts = r.g.copious_points(e, r.g.s)?;
                let m = r.g.placement(i, r.g.s);
                let pts = pts.into_iter().map(|p| m * p).collect();
                let n = r.node(u, i, AtfData::PointCloud(pts));
                Ok(add(r, u, i, parent, n))
            } else if matches!(e.form, 11..=13 | 63) {
                let c = r.g.curve(i)?;
                let n = r.node(u, i, AtfData::Curve(c));
                Ok(add(r, u, i, parent, n))
            } else {
                *r.unread.entry(106).or_default() += 1;
                Ok(Vec::new())
            }
        }
        116 | 125 => {
            let p = r.g.point(i)?;
            let n = r.node(u, i, AtfData::Point(p));
            Ok(add(r, u, i, parent, n))
        }
        108 | 190 if e.kind == 190 || e.form == 0 => {
            // An unbounded plane: a work plane with the option, nothing otherwise.
            if !r.options.want_unbounded_plane_as_work_plane {
                *r.unread.entry(e.kind).or_default() += 1;
                return Ok(Vec::new());
            }
            let s = r.g.surface(i)?;
            let Surface::Plane(p) = &s.surface else {
                return Ok(Vec::new());
            };
            let n = r.node(
                u,
                i,
                AtfData::WorkPlane {
                    origin: p.origin(),
                    normal: p.normal().normalized(),
                    x_axis: p.u_direction().normalized(),
                },
            );
            Ok(add(r, u, i, parent, n))
        }
        108 | 114 | 118 | 120 | 122 | 128 | 140 | 143 | 144 | 192..=198 => {
            let mut b = Builder::new(r.vtol);
            let face = r.surface_face(&mut b, i, events)?;
            b.x.lumps.push(vec![XShell {
                faces: vec![face],
                closed: false,
            }]);
            let x = std::mem::take(&mut b.x);
            let n = body_node(r, u, i, x, false, &[])?;
            Ok(add(r, u, i, parent, n))
        }
        124 => {
            if !r.options.want_transformation_as_work_plane {
                return Ok(Vec::new());
            }
            let m = r.g.placement(i, r.g.s);
            let mut own = Matrix4::IDENTITY;
            for (row, line) in own.m.iter_mut().enumerate().take(3) {
                for (col, cell) in line.iter_mut().enumerate().take(3) {
                    *cell = measure(e, 4 * row + col)?;
                }
                line[3] = measure(e, 4 * row + 3)? * r.g.s;
            }
            let t = m * own;
            let col = |c: usize| Vector3::new(t.m[0][c], t.m[1][c], t.m[2][c]);
            let n = r.node(
                u,
                i,
                AtfData::WorkPlane {
                    origin: Point3::new(t.m[0][3], t.m[1][3], t.m[2][3]),
                    normal: col(2).normalized(),
                    x_axis: col(0).normalized(),
                },
            );
            Ok(add(r, u, i, parent, n))
        }
        186 => {
            let mut b = Builder::new(r.vtol);
            let mut colours = Vec::new();
            let sh = r.g.ptr(e, 0).ok_or_else(|| bad("solid without shell"))?;
            let sof = code(e, 1, 1)? != 0;
            let mut shells = vec![r.b_shell(&mut b, sh, sof, events, &mut colours)?];
            let nv = members_of(e, 2)?;
            for k in 0..nv {
                let v =
                    r.g.ptr(e, 3 + 2 * k)
                        .ok_or_else(|| bad("solid without one of its voids"))?;
                let vof = code(e, 4 + 2 * k, 1)? != 0;
                shells.push(r.b_shell(&mut b, v, vof, events, &mut colours)?);
            }
            b.x.lumps.push(shells);
            let x = std::mem::take(&mut b.x);
            let solid = x.is_solid();
            let n = body_node(r, u, i, x, solid, &colours)?;
            Ok(add(r, u, i, parent, n))
        }
        514 => {
            let mut b = Builder::new(r.vtol);
            let mut colours = Vec::new();
            let shell = r.b_shell(&mut b, i, true, events, &mut colours)?;
            b.x.lumps.push(vec![shell]);
            let x = std::mem::take(&mut b.x);
            let solid = x.is_solid();
            let n = body_node(r, u, i, x, solid, &colours)?;
            Ok(add(r, u, i, parent, n))
        }
        510 => {
            let mut b = Builder::new(r.vtol);
            let face = r.b_face(&mut b, i, true)?;
            let colours = vec![e.colour];
            b.x.lumps.push(vec![XShell {
                faces: vec![face],
                closed: false,
            }]);
            let x = std::mem::take(&mut b.x);
            let n = body_node(r, u, i, x, false, &colours)?;
            Ok(add(r, u, i, parent, n))
        }
        402 if matches!(e.form, 1 | 7 | 14 | 15) => {
            if r.reading_groups.len() >= 32 || r.reading_groups.contains(&i) {
                return Err(bad("recursive or excessively nested group"));
            }
            r.reading_groups.push(i);
            let result = read_group(r, u, i, parent, events);
            r.reading_groups.pop();
            result
        }
        408 => {
            let def =
                r.g.ptr(e, 0)
                    .ok_or_else(|| bad("instance without definition"))?;
            let target = subfigure(r, u, def, events, 0)?;
            let (x, y, z) = (
                measure(e, 1)? * r.g.s,
                measure(e, 2)? * r.g.s,
                measure(e, 3)? * r.g.s,
            );
            let sc = measure(e, 4)?;
            if sc == 0.0 {
                return Err(bad("an instance of no size"));
            }
            if (sc - 1.0).abs() > 1e-12 {
                events.warning("an instance scale other than 1 is kept in its placement");
            }
            let mut local = Matrix4::IDENTITY;
            for (k, line) in local.m.iter_mut().enumerate().take(3) {
                line[k] = sc;
            }
            local.m[0][3] = x;
            local.m[1][3] = y;
            local.m[2][3] = z;
            let transform = r.g.placement(i, r.g.s) * local;
            let n = r.node(u, i, AtfData::Instance { target, transform });
            Ok(add(r, u, i, parent, n))
        }
        214 if r.options.want_iges_drawing.is_some() => {
            let arrow = leader(r, i)?;
            let [x, y] = arrow.tip;
            let position = arrow.path.planar.plane * Point3::new(x, y, arrow.path.z);
            let mut n = r.node(
                u,
                i,
                AtfData::AnnotationCallout {
                    text: String::new(),
                    position,
                },
            );
            n.extensions.push(arrow.to_content());
            Ok(add(r, u, i, parent, n))
        }
        212 if r.options.want_iges_drawing.is_some() => {
            let n = note(r, u, i)?;
            Ok(add(r, u, i, parent, n))
        }
        202 | 206 | 210 | 216 | 218 | 220 | 222 if r.options.want_iges_drawing.is_some() => {
            let ni = r.g.ptr(e, 0).ok_or_else(|| bad("dimension without note"))?;
            let label = note(r, u, ni)?;
            let mut n = r.node(u, i, label.data);
            if n.name.chars().all(|c| c.is_ascii_digit()) {
                n.name = label.name;
            }
            if !matches!(e.kind, 218 | 220) {
                dimension(r, i, &mut n)?;
            }
            Ok(add(r, u, i, parent, n))
        }
        // Definitions, properties, matrices and structure entities are read through
        // what refers to them.
        123 | 141 | 142 | 308 | 314 | 406 | 502 | 504 | 508 => Ok(Vec::new()),
        k => {
            *r.unread.entry(k).or_default() += 1;
            Ok(Vec::new())
        }
    }
}

fn planar(r: &Reader<'_>, i: usize) -> Planar {
    Planar {
        index: (2 * i + 1) as i64,
        form: r.g.f.entities[i].form,
        plane: r.g.placement(i, r.g.s),
        ..Default::default()
    }
}

fn coordinate(e: &Entity, k: usize, s: f64) -> Result<f64> {
    e.real(k)
        .map(|x| x * s)
        .filter(|x| x.is_finite())
        .ok_or_else(|| bad("invalid drawing coordinate"))
}

fn pair(e: &Entity, k: usize, s: f64) -> Result<[f64; 2]> {
    Ok([coordinate(e, k, s)?, coordinate(e, k + 1, s)?])
}

fn path(r: &Reader<'_>, i: usize, arrow: bool) -> Result<CopiousPair> {
    let e = &r.g.f.entities[i];
    let (count, z, start) = if arrow && e.kind == 214 {
        (0, 3, 6)
    } else if !arrow && e.kind == 106 && e.int(0) == Some(1) {
        (1, 2, 3)
    } else {
        return Err(bad("incorrect drawing path type"));
    };
    let n = e
        .int(count)
        .and_then(|v| usize::try_from(v).ok())
        .filter(|&v| v > 0 && v <= e.params.len().saturating_sub(start) / 2)
        .ok_or_else(|| bad("invalid drawing path length"))?;
    Ok(CopiousPair {
        planar: planar(r, i),
        z: coordinate(e, z, r.g.s)?,
        points: (0..n)
            .map(|k| pair(e, start + 2 * k, r.g.s))
            .collect::<Result<_>>()?,
    })
}

fn leader(r: &Reader<'_>, i: usize) -> Result<Leader> {
    let e = &r.g.f.entities[i];
    Ok(Leader {
        path: path(r, i, true)?,
        tip: pair(e, 4, r.g.s)?,
        height: coordinate(e, 1, r.g.s)?,
        width: coordinate(e, 2, r.g.s)?,
    })
}

fn dimension(r: &Reader<'_>, i: usize, n: &mut AtfNode) -> Result<()> {
    let e = &r.g.f.entities[i];
    let mut d = Dimension {
        planar: planar(r, i),
        kind: e.kind,
        ..Default::default()
    };
    let (leaders, witnesses) = match e.kind {
        202 => {
            d.point = pair(e, 3, r.g.s)?;
            d.radius = coordinate(e, 5, r.g.s)?;
            (6..8, 1..3)
        }
        206 => {
            d.point = pair(e, 3, r.g.s)?;
            (1..3, 0..0)
        }
        210 => {
            let end = own_len(e)
                .filter(|&end| end > 2 && end <= e.params.len())
                .ok_or_else(|| bad("invalid label leader count"))?;
            (2..end, 0..0)
        }
        216 => (1..3, 3..5),
        222 => {
            d.point = pair(e, 2, r.g.s)?;
            (1..2, 0..0)
        }
        _ => return Err(bad("invalid dimension type")),
    };
    n.extensions.push(d.to_content());
    let second = (e.kind == 222 && e.form == 1).then_some(4);
    for k in leaders.chain(second) {
        let j =
            r.g.ptr(e, k)
                .ok_or_else(|| bad("missing dimension leader"))?;
        n.extensions.push(leader(r, j)?.to_content());
    }
    for k in witnesses {
        // Preserve the slot of an omitted witness line.
        let witness = match r.g.ptr(e, k) {
            Some(j) => path(r, j, false)?,
            None if matches!(e.p(k), None | Some(Param::Null)) || e.int(k) == Some(0) => {
                CopiousPair::default()
            }
            None => return Err(bad("invalid witness line pointer")),
        };
        n.extensions.push(witness.to_content());
    }
    Ok(())
}

/// A general note (212) as an annotation callout: all strings anchored at the first start point.
fn note(r: &mut Reader<'_>, u: &mut Universe, i: usize) -> Result<AtfNode> {
    let e = &r.g.f.entities[i];
    if e.kind != 212 {
        return Err(bad("not a general note"));
    }
    let count = members_of(e, 0)?;
    if count == 0 || count > e.params.len().saturating_sub(1) / 12 {
        return Err(bad("invalid general note string count"));
    }
    let mut text = String::new();
    for k in 1..=count {
        if k > 1 {
            text.push('\n');
        }
        match e.p(12 * k) {
            Some(Param::Str(s)) => text.push_str(s),
            Some(Param::Null) if e.int(12 * k - 11) == Some(0) => (),
            _ => return Err(bad("invalid general note string")),
        }
    }
    let s = r.g.s;
    let p = Point3::new(measure(e, 9)? * s, measure(e, 10)? * s, measure(e, 11)? * s);
    let position = r.g.placement(i, s) * p;
    let mut n = r.node(
        u,
        i,
        AtfData::AnnotationCallout {
            text: text.clone(),
            position,
        },
    );
    if n.name.chars().all(|c| c.is_ascii_digit()) && !text.is_empty() {
        n.name = text;
    }
    Ok(n)
}

/// A group (402): a geometric set when its members are curves and points, otherwise
/// a group listing member nodes placed in the parent.
fn read_group(
    r: &mut Reader<'_>,
    u: &mut Universe,
    i: usize,
    parent: NodeId,
    events: &mut EventManager,
) -> Result<Vec<NodeId>> {
    let f = r.g.f;
    let e = &f.entities[i];
    let members = member_list(&r.g, e, 0)?;
    let wire = members.iter().all(|&m| {
        matches!(
            f.entities[m].kind,
            100 | 102 | 104 | 106 | 110 | 112 | 116 | 125 | 126 | 130
        ) || (f.entities[m].kind == 402 && r.options.keep_nested_group)
    });
    if wire && !members.is_empty() {
        let set = r.node(
            u,
            i,
            AtfData::GeometricSet {
                children: Vec::new(),
            },
        );
        let sid = u.add_child(parent, set);
        r.made.entry(i).or_default().push(sid);
        for m in members {
            if let Err(err) = read_entity(r, u, m, sid, events) {
                lost(
                    events,
                    format!("a group member is not read: {}", err.detail),
                );
            }
        }
        return Ok(vec![sid]);
    }
    let mut made = Vec::new();
    for m in members {
        // Nested groups are flattened unless asked to keep them.
        let sub = if f.entities[m].kind == 402 && !r.options.keep_nested_group {
            let inner = &f.entities[m];
            member_list(&r.g, inner, 0)?
        } else {
            vec![m]
        };
        for s in sub {
            if let Some(done) = r.made.get(&s) {
                made.extend(done.iter().copied());
                continue;
            }
            match read_entity(r, u, s, parent, events) {
                Ok(n) => made.extend(n),
                Err(err) => lost(
                    events,
                    format!("a group member is not read: {}", err.detail),
                ),
            }
        }
    }
    if made.is_empty() {
        return Ok(Vec::new());
    }
    let g = r.node(u, i, AtfData::Group { members: made });
    let root = u.root();
    let gid = u.add_child(root, g);
    r.made.entry(i).or_default().push(gid);
    Ok(vec![gid])
}

/// The part (or assembly, when it holds instances) of a subfigure definition (308),
/// made once.
fn subfigure(
    r: &mut Reader<'_>,
    u: &mut Universe,
    def: usize,
    events: &mut EventManager,
    depth: usize,
) -> Result<NodeId> {
    if let Some(&p) = r.parts.get(&def) {
        return Ok(p);
    }
    if depth > 32 {
        return Err(bad("subfigures nest too deeply"));
    }
    let f = r.g.f;
    let e = &f.entities[def];
    if e.kind != 308 {
        return Err(bad(
            "instance of something other than a subfigure definition",
        ));
    }
    let name = match e.p(1) {
        Some(Param::Str(s)) if !s.is_empty() => s.clone(),
        _ => r.name_of(def),
    };
    let members = member_list(&r.g, e, 2)?;
    let nested = members.iter().any(|&m| f.entities[m].kind == 408);
    let node = if nested {
        u.add(AtfNode::new(
            &name,
            AtfData::Assembly {
                children: Vec::new(),
            },
        ))
    } else {
        u.add(AtfNode::new(
            &name,
            AtfData::Part {
                children: Vec::new(),
            },
        ))
    };
    r.parts.insert(def, node);
    // In an assembly the geometry goes in an own part placed at the identity.
    let geometry_parent = if nested && members.iter().any(|&m| f.entities[m].kind != 408) {
        let own = u.add(AtfNode::new(
            &name,
            AtfData::Part {
                children: Vec::new(),
            },
        ));
        u.add_child(
            node,
            AtfNode::new(
                &name,
                AtfData::Instance {
                    target: own,
                    transform: Matrix4::IDENTITY,
                },
            ),
        );
        own
    } else {
        node
    };
    for m in members {
        let parent = if f.entities[m].kind == 408 {
            node
        } else {
            geometry_parent
        };
        if let Err(err) = read_entity(r, u, m, parent, events) {
            lost(
                events,
                format!("a subfigure member is not read: {}", err.detail),
            );
        }
    }
    Ok(node)
}

/// Whether every edge of the loops is used exactly twice, once each way: the loops are
/// seams only.
fn only_seams(loops: &[Vec<XCoedge>]) -> bool {
    let mut uses: HashMap<usize, (u32, u32)> = HashMap::new();
    for c in loops.iter().flatten() {
        let u = uses.entry(c.edge).or_default();
        if c.forward {
            u.0 += 1;
        } else {
            u.1 += 1;
        }
    }
    !uses.is_empty() && uses.values().all(|&(f, b)| f == 1 && b == 1)
}

/// Whether seams alone bound the whole of a surface: it closes on itself one way and,
/// the other way, closes too or shrinks to a pole at both ends (a torus, a sphere).
fn seams_bound_everything(s: &Surface) -> bool {
    match s {
        Surface::Torus(_) | Surface::Sphere(_) => true,
        Surface::Nurbs(n) => {
            let (ur, vr) = (n.u_range(), n.v_range());
            let collapsed = |d: Direction, t: f64| -> bool {
                let Ok(c) = n.iso_curve(d, t) else {
                    return false;
                };
                let r = c.parameter_range();
                let Ok(p0) = c.evaluate(r.start, 0) else {
                    return false;
                };
                let size = n
                    .control_points()
                    .iter()
                    .fold(0.0f64, |m, p| {
                        m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs())
                    })
                    .max(1.0);
                (1..=8).all(|k| {
                    let t = r.start + f64::from(k) / 8.0 * (r.end - r.start);
                    c.evaluate(t, 0)
                        .is_ok_and(|d| d.point.distance_to(p0.point) <= 1e-9 * size)
                })
            };
            let ends_closed_v = n.is_closed_v()
                || (collapsed(Direction::V, vr.start) && collapsed(Direction::V, vr.end));
            let ends_closed_u = n.is_closed_u()
                || (collapsed(Direction::U, ur.start) && collapsed(Direction::U, ur.end));
            (n.is_closed_u() && ends_closed_v) || (n.is_closed_v() && ends_closed_u)
        }
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn units_and_colours() {
        assert_eq!(file_unit(None), (Some(AtfUnit::Inch), 2.54));
        assert_eq!(file_unit(Some(3)).0, Some(AtfUnit::Inch));
        assert_eq!(file_unit(Some(2)), (Some(AtfUnit::Millimeter), 0.1));
        assert_eq!(file_unit(Some(8)), (None, 1.0));
        assert_eq!(file_unit(Some(11)), (None, 1.0));
        assert_eq!(
            standard_colour(2).unwrap().1,
            Rgba {
                r: 255,
                g: 0,
                b: 0,
                a: 255
            }
        );
        assert!(standard_colour(0).is_none());
        assert!(standard_colour(-1).is_none());
    }
}

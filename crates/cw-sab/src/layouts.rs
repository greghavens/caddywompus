//! The layouts of the registered subtypes and of the shared data inside them, read as the
//! kernel reads them: field by field, with the kernel's version thresholds, checks and errors.
//!
//! `v` is the restore version (header version × 100 plus the format revision). A check
//! reported as a problem stops the restore when problems do, and is reported while the
//! restore carries on; nothing is recovered when carrying on, the value read is kept.

use crate::error::Result;
use crate::plane::{NO_U_AXIS_CODE, UAxis, restored_u_axis};
use crate::subtype::{Base, Curve, Def, Family, Obj, Sub, Surf};

/// Approximation levels of curve and surface data.
const LEVELS: &[(&str, i64)] = &[
    ("full", 0),
    ("summary", 1),
    ("none", 2),
    ("historical", 3),
    ("optimal", 4),
];
/// Closure of approximated curve and surface data.
const CLOSURES: &[(&str, i64)] = &[
    ("OPEN", 0),
    ("CLOSED", 1),
    ("PERIODIC", 2),
    ("CLOSURE_UNSET", 3),
];
/// Singularity of approximated surface data.
const SINGULARITIES: &[(&str, i64)] = &[
    ("NON_SINGULAR", 0),
    ("SINGULAR_LOW", 1),
    ("SINGULAR_HIGH", 2),
    ("SINGULAR_BOTH", 3),
    ("SINGULARITY_UNKNOWN", 4),
];
/// The form of 3D and 2D spline data.
const FORMS: &[(&str, i64)] = &[("open", 0), ("closed", 1), ("periodic", 2)];
/// The closure of spline surface data in each direction.
const SURFACE_CLOSURES: &[(&str, i64)] =
    &[("open", 0), ("closed", 1), ("periodic", 2), ("Unknown", 3)];
/// The singularity of spline surface data in each direction.
const SURFACE_SINGULARITIES: &[(&str, i64)] = &[("none", 0), ("low", 1), ("high", 2), ("both", 3)];
/// How an exact spline surface is extended.
const SURFACE_EXTENSIONS: &[(&str, i64)] = &[
    ("UNEXTENDED", 0),
    ("EXTENDED_G1", 1),
    ("VERSION_213_G2", 2),
    ("VERSION_214_G2", 3),
];
/// How an exact intersection curve is extended.
const CURVE_EXTENSIONS: &[(&str, i64)] = &[
    ("UNEXTENDED", 0),
    ("EXTEND_G1", 1),
    ("EXTEND_213", 2),
    ("EXTEND_214_G2", 3),
    ("EXTEND_213_G2", -1),
];
const SPRING_SIDES: &[(&str, i64)] = &[("left", 0), ("middle", 1), ("right", 2)];
const SUBSET_KINDS: &[(&str, i64)] = &[("curvature", 0), ("tangent", 1)];
const RADIUS_COUNTS: &[(&str, i64)] = &[("no_radius", -1), ("single_radius", 0), ("two_radii", 1)];
const RADIUS_ORIENTATIONS: &[(&str, i64)] = &[("none", 0), ("inverted", 1)];
const INTERPOLATIONS: &[(&str, i64)] = &[("none", 0), ("linear", 1), ("g2", 2)];
const CROSS_SECTIONS: &[(&str, i64)] = &[
    ("unknown", -1),
    ("circular", 0),
    ("thumbweights", 1),
    ("rotated_ellipse", 2),
    ("rounded_chamfer", 3),
    ("G2_continuous", 4),
    ("flat_chamfer", 5),
    ("round", 6),
    ("G2_round", 7),
    ("inverted", 8),
];
const CIRCLE_KINDS: &[(&str, i64)] = &[
    ("cylinder", 0),
    ("torus", 1),
    ("pipe", 2),
    ("given_twist", 3),
];

/// The largest knot or control point count the kernel reads.
const MAX_COUNT: i64 = 100_000_000;

impl Sub<'_, '_> {
    // ---- Embedded geometry -----------------------------------------------------------------

    /// A surface's tail: from version 10600, its u and v ranges.
    fn surface_tail(&mut self) -> Result<()> {
        if self.v >= 10600 {
            self.interval()?;
            self.interval()?;
        }
        Ok(())
    }

    /// A curve's tail: from version 10600, its range.
    fn curve_tail(&mut self) -> Result<()> {
        if self.v >= 10600 {
            self.interval()?;
        }
        Ok(())
    }

    /// An ellipse's data: centre, normal, major axis, radius ratio, then the curve's tail.
    fn ellipse_data(&mut self) -> Result<()> {
        self.pos()?;
        self.uvec()?;
        self.vec()?;
        self.real()?;
        self.curve_tail()
    }

    /// A surface held by a field: its kind (an integer before version 10300, a name from it
    /// on), then its data.
    pub(crate) fn surface(&mut self) -> Result<Surf> {
        let at = self.at();
        let kind: &[u8] = if self.v < 10300 {
            match self.int()? {
                1 => b"plane",
                2 => b"cone",
                3 => b"sphere",
                4 => b"torus",
                5 => b"spline",
                6 => b"stripc",
                -1 => b"null_surface",
                _ => return Err(self.hard(73006, "unknown surface kind", at)),
            }
        } else {
            let bytes = self.r.type_name()?;
            match self.name_text(bytes).as_slice() {
                b"plane" => b"plane",
                b"cone" => b"cone",
                b"sphere" => b"sphere",
                b"torus" => b"torus",
                b"spline" => b"spline",
                b"stripc" => b"stripc",
                b"null_surface" => b"null_surface",
                _ => return Err(self.hard(73006, "unknown surface kind", at)),
            }
        };
        let surf = match kind {
            b"plane" => {
                self.pos()?;
                let normal = self.uvec()?;
                let stored = if self.v >= 10300 {
                    let u = self.vec()?;
                    self.log("forward_v", "reverse_v")?;
                    Some(u)
                } else {
                    None
                };
                if restored_u_axis(normal, stored) == UAxis::Fails {
                    return Err(self.hard(NO_U_AXIS_CODE, "plane without a U axis", at));
                }
                Surf::Plane
            }
            b"cone" => {
                if self.v < 10300 {
                    self.int()?;
                }
                self.ellipse_data()?;
                self.real()?;
                self.real()?;
                if self.v >= 40000 {
                    self.real()?;
                }
                if self.v >= 10300 {
                    self.log("forward", "reversed")?;
                }
                Surf::Cone
            }
            b"sphere" => {
                self.pos()?;
                self.real()?;
                if self.v >= 10300 {
                    self.uvec()?;
                    self.uvec()?;
                    self.log("forward_v", "reverse_v")?;
                }
                Surf::Sphere
            }
            b"torus" => {
                self.pos()?;
                self.uvec()?;
                self.real()?;
                self.real()?;
                if self.v >= 10300 {
                    self.uvec()?;
                    self.log("forward_v", "reverse_v")?;
                }
                Surf::Torus
            }
            b"spline" => {
                let obj = if self.v >= 10300 {
                    self.log("forward", "reversed")?;
                    self.nested(Family::SplSur, Some("sur"), None)?
                } else {
                    self.nested(Family::SplSur, Some("sur"), Some("exactsur"))?
                };
                Surf::Spline(obj.unwrap_or(Obj::UNKNOWN))
            }
            b"stripc" => {
                self.curve()?;
                self.surface()?;
                self.log("forward", "reversed")?;
                self.bs2()?;
                self.real()?;
                self.log("forward_v", "reverse_v")?;
                Surf::Stripc
            }
            _ => return Ok(Surf::Null),
        };
        self.surface_tail()?;
        Ok(surf)
    }

    /// A curve held by a field: its kind (an integer before version 10300, a name from it
    /// on), then its data.
    pub(crate) fn curve(&mut self) -> Result<Curve> {
        let at = self.at();
        let kind: &[u8] = if self.v < 10300 {
            match self.int()? {
                1 => b"straight",
                2 => b"ellipse",
                3 => b"intcurve",
                4 => b"degenerate_curve",
                5 => b"undefc",
                -1 => b"null_curve",
                _ => return Err(self.hard(68003, "unknown curve kind", at)),
            }
        } else {
            let bytes = self.r.type_name()?;
            match self.name_text(bytes).as_slice() {
                b"straight" => b"straight",
                b"ellipse" => b"ellipse",
                b"intcurve" => b"intcurve",
                b"degenerate_curve" => b"degenerate_curve",
                b"undefc" => b"undefc",
                b"null_curve" => b"null_curve",
                _ => return Err(self.hard(68003, "unknown curve kind", at)),
            }
        };
        let curve = match kind {
            b"straight" => {
                self.pos()?;
                self.vec()?;
                Curve::Straight
            }
            b"ellipse" => {
                self.pos()?;
                self.uvec()?;
                self.vec()?;
                self.real()?;
                Curve::Ellipse
            }
            b"intcurve" => {
                self.log("forward", "reversed")?;
                let implied = (self.v < 10300).then_some("surfintcur");
                let obj = self.nested(Family::IntCurve, Some("cur"), implied)?;
                Curve::Intcurve(obj.unwrap_or(Obj::UNKNOWN))
            }
            b"degenerate_curve" => {
                self.pos()?;
                Curve::Degenerate
            }
            b"undefc" => {
                for _ in 0..2 {
                    self.pos()?;
                    self.uvec()?;
                    self.vec()?;
                }
                Curve::Undefc
            }
            _ => return Ok(Curve::Null),
        };
        self.curve_tail()?;
        Ok(curve)
    }

    /// A parameter curve held by a field: `pcurve` then its data, any other name for none.
    /// Returns whether there is one.
    pub(crate) fn pcurve(&mut self) -> Result<bool> {
        let bytes = self.r.type_name()?;
        if self.name_text(bytes) != b"pcurve" {
            return Ok(false);
        }
        self.log("forward", "reversed")?;
        if self.v < 10500 {
            exp_par_cur_body(self, false)?;
        } else {
            self.nested(Family::ParCurve, None, None)?;
            self.real()?;
            self.real()?;
        }
        Ok(true)
    }

    // ---- Spline data -----------------------------------------------------------------------

    /// The knots of spline data in one direction: their count, then each knot's value and
    /// multiplicity. Returns the total multiplicity.
    fn knots(&mut self, count: i64) -> Result<i64> {
        let mut total = 0i64;
        let mut prev: Option<f64> = None;
        let mut checks = Vec::new();
        for _ in 0..count {
            let at = self.at();
            let value = self.real()?;
            let mult = i64::from(self.int()?);
            checks.push((at, value, mult));
        }
        // The kernel checks the knots once all are read.
        for (at, value, mult) in checks {
            if !(0..=MAX_COUNT).contains(&mult) {
                self.nr("knot multiplicity out of range", at)?;
            }
            total = total.wrapping_add(mult);
            if total > MAX_COUNT {
                self.nr("too many knots", at)?;
            }
            if prev.is_some_and(|p| value < p) {
                self.nr("decreasing knots", at)?;
            }
            prev = Some(value);
        }
        Ok(total)
    }

    /// 3D (`dim` 3) or 2D (`dim` 2) spline data. Returns whether there is any (not
    /// `nullbs`).
    fn bs(&mut self, dim: i64) -> Result<bool> {
        let at = self.at();
        let (degree, rational, old_spans);
        if self.v < 10300 {
            if self.int()? == -1 {
                return Ok(false);
            }
            self.int()?;
            let d = i64::from(self.int()?);
            degree = i64::from(self.int()?);
            old_spans = i64::from(self.int()?);
            rational = self.int()? != 0;
            self.int()?;
            if d != dim {
                return Err(self.hard(90001, "spline data of another dimension", at));
            }
        } else {
            let bytes = self.r.type_name()?;
            rational = match self.name_text(bytes).as_slice() {
                b"nullbs" => return Ok(false),
                b"nubs" => false,
                b"nurbs" => true,
                _ => return Err(self.hard(89001, "unknown spline data kind", at)),
            };
            degree = i64::from(self.int()?);
            old_spans = -1;
            if self.v < 20000 {
                let at = self.at();
                let bytes = self.r.type_name()?;
                let form = self.name_text(bytes);
                if dim == 3 && !matches!(form.as_slice(), b"open" | b"closed" | b"periodic") {
                    return Err(self.hard(90009, "unknown spline form", at));
                }
            } else {
                self.enumeration(FORMS, true)?;
            }
        }
        if !(1..=25).contains(&degree) {
            self.nr("spline degree out of range", at)?;
        }
        let at = self.at();
        let count = i64::from(self.int()?);
        if count < 2 {
            return Err(self.hard(90000, "too few knots", at));
        }
        if count > MAX_COUNT {
            self.nr("too many knots", at)?;
        }
        let total = self.knots(count)?;
        let spans = total - 2 * degree + 1;
        if old_spans >= 0 && old_spans != spans {
            return Err(self.hard(90000, "span count does not match the knots", at));
        }
        if spans < 1 {
            return Err(self.hard(90000, "no spans", at));
        }
        let per = dim + i64::from(rational);
        for _ in 0..spans + degree {
            self.reals(per)?;
        }
        Ok(true)
    }

    pub(crate) fn bs3(&mut self) -> Result<bool> {
        self.bs(3)
    }

    pub(crate) fn bs2(&mut self) -> Result<bool> {
        self.bs(2)
    }

    /// Spline surface data. Returns whether there is any (not `nullbs`).
    pub(crate) fn bs3_surface(&mut self) -> Result<bool> {
        let at = self.at();
        let (du, dv, rational);
        let (mut old_su, mut old_sv) = (-1, -1);
        if self.v < 10300 {
            if self.int()? == -1 {
                return Ok(false);
            }
            self.int()?;
            let d = self.int()?;
            du = i64::from(self.int()?);
            dv = i64::from(self.int()?);
            old_su = i64::from(self.int()?);
            old_sv = i64::from(self.int()?);
            let ru = self.int()? != 0;
            let rv = self.int()? != 0;
            rational = ru || rv;
            for _ in 0..4 {
                self.int()?;
            }
            if d != 3 {
                return Err(self.hard(90001, "spline data of another dimension", at));
            }
        } else {
            let bytes = self.r.type_name()?;
            match self.name_text(bytes).as_slice() {
                b"nullbs" => return Ok(false),
                b"nubs" => {
                    du = i64::from(self.int()?);
                    dv = i64::from(self.int()?);
                    rational = false;
                }
                b"nurbs" => {
                    du = i64::from(self.int()?);
                    dv = i64::from(self.int()?);
                    // `u` or `v` names the rational direction, anything else both.
                    self.r.type_name()?;
                    rational = true;
                }
                _ => return Err(self.hard(90010, "unknown spline surface data kind", at)),
            }
            if self.v < 20000 {
                for _ in 0..2 {
                    let at = self.at();
                    let bytes = self.r.type_name()?;
                    let word = self.name_text(bytes);
                    if !matches!(
                        word.as_slice(),
                        b"open" | b"closed" | b"periodic" | b"unknown"
                    ) {
                        return Err(self.hard(90009, "unknown spline closure", at));
                    }
                }
                // An unknown singularity word is a warning: both are taken as none.
                for _ in 0..2 {
                    self.r.type_name()?;
                }
            } else {
                self.enumeration(SURFACE_CLOSURES, true)?;
                self.enumeration(SURFACE_CLOSURES, true)?;
                self.enumeration(SURFACE_SINGULARITIES, true)?;
                self.enumeration(SURFACE_SINGULARITIES, true)?;
            }
        }
        for d in [du, dv] {
            if !(1..=25).contains(&d) {
                self.nr("spline degree out of range", at)?;
            }
        }
        let at = self.at();
        let cu = i64::from(self.int()?);
        let cv = if self.v >= 10300 {
            Some(i64::from(self.int()?))
        } else {
            None
        };
        let check_count = |s: &mut Self, c: i64| -> Result<()> {
            if !(2..=MAX_COUNT).contains(&c) {
                s.nr("knot count out of range", at)?;
            }
            Ok(())
        };
        check_count(self, cu)?;
        if let Some(cv) = cv {
            check_count(self, cv)?;
        }
        let tu = self.knots(cu)?;
        let cv = match cv {
            Some(cv) => cv,
            None => {
                let at = self.at();
                let cv = i64::from(self.int()?);
                if !(2..=MAX_COUNT).contains(&cv) {
                    self.nr("knot count out of range", at)?;
                }
                cv
            }
        };
        let tv = self.knots(cv)?;
        let su = tu - 2 * du + 1;
        let sv = tv - 2 * dv + 1;
        if (old_su >= 0 && old_su != su) || (old_sv >= 0 && old_sv != sv) {
            self.nr("span count does not match the knots", at)?;
        }
        if su < 1 || sv < 1 {
            self.nr("no spans", at)?;
        }
        if su.saturating_mul(sv) > MAX_COUNT {
            self.nr("too many spans", at)?;
        }
        let per = 3 + i64::from(rational);
        let points = (sv + dv).max(0).saturating_mul((su + du).max(0));
        for _ in 0..points {
            self.reals(per)?;
        }
        Ok(true)
    }

    /// Discontinuity information: three counted lists of reals.
    fn disc_info(&mut self) -> Result<()> {
        for _ in 0..3 {
            let n = self.array_len(0)?;
            self.reals(n.max(0))?;
        }
        Ok(())
    }

    /// An approximation cache, read and discarded.
    fn approx_cache(&mut self) -> Result<()> {
        let n = self.int()?;
        for _ in 0..n {
            let kind = self.int()?;
            self.real()?;
            self.real()?;
            if kind != 1 && kind != 2 {
                // Each count is kept as a signed byte.
                let a = i64::from(self.int()? as i8);
                let b = i64::from(self.int()? as i8);
                let c = i64::from(self.int()? as i8);
                for count in [a, b, c] {
                    self.real()?;
                    self.reals(count.max(0))?;
                }
                self.transform()?;
            }
        }
        Ok(())
    }

    // ---- Base blocks -----------------------------------------------------------------------

    /// The approximation level of curve or surface data: an enumeration from version 50000,
    /// full before it.
    fn level(&mut self) -> Result<i64> {
        if self.v >= 50000 {
            self.enumeration(LEVELS, false)
        } else {
            Ok(0)
        }
    }

    /// The base block of intersection curve data.
    pub(crate) fn int_cur_base(&mut self) -> Result<Base> {
        let at = self.at();
        let level = self.level()?;
        let mut approx = false;
        match level {
            0 => {
                let at = self.at();
                let some = self.bs3()?;
                if !some {
                    self.nr("no approximation", at)?;
                }
                let fit = self.real()?;
                approx = some && fit >= 0.0;
            }
            1 => {
                let n = self.array_len(2)?;
                self.reals(n.max(0))?;
                self.real()?;
                self.enumeration(CLOSURES, true)?;
            }
            _ => {
                let range = self.interval()?;
                if range.is_empty() || !range.bounded() {
                    self.nr("approximation range not bounded", at)?;
                }
                self.enumeration(CLOSURES, true)?;
            }
        }
        let surf1 = self.surface()? != Surf::Null;
        let surf2 = self.surface()? != Surf::Null;
        // A parameter curve on no surface is dropped, with a warning.
        let pcur1 = self.bs2()? && surf1;
        let pcur2 = self.bs2()? && surf2;
        if self.v >= 10700 {
            self.interval()?;
        }
        if self.v >= 30000 {
            self.disc_info()?;
        }
        if self.v > 2_110_002 {
            self.approx_cache()?;
        }
        Ok(Base {
            surf1,
            surf2,
            pcur1,
            pcur2,
            approx,
        })
    }

    /// The base block of spline surface data. Returns whether its approximation was read.
    pub(crate) fn spl_sur_base(&mut self) -> Result<bool> {
        let level = self.level()?;
        let mut approx = false;
        match level {
            0 => {
                let at = self.at();
                approx = self.bs3_surface()?;
                if !approx {
                    self.nr("no approximation", at)?;
                }
                if self.v >= 10300 {
                    self.real()?;
                }
            }
            1 => {
                for _ in 0..2 {
                    let n = self.array_len(2)?;
                    self.reals(n.max(0))?;
                }
                self.real()?;
                self.closures_and_singularities()?;
            }
            _ => {
                for _ in 0..2 {
                    let at = self.at();
                    let range = self.interval()?;
                    if range.is_empty() || !range.bounded() {
                        self.nr("approximation range not bounded", at)?;
                    }
                }
                self.closures_and_singularities()?;
            }
        }
        if self.v >= 30000 {
            self.disc_info()?;
            self.disc_info()?;
        }
        if self.v > 2_150_010 && self.ft()? {
            let n = self.int()?;
            for _ in 0..n {
                let reals = match self.int()? {
                    1 => 2,
                    2 => 4,
                    _ => continue,
                };
                let m = i64::from(self.int()?);
                self.reals(m.max(0).saturating_mul(reals))?;
            }
        }
        Ok(approx)
    }

    fn closures_and_singularities(&mut self) -> Result<()> {
        self.enumeration(CLOSURES, true)?;
        self.enumeration(CLOSURES, true)?;
        self.enumeration(SINGULARITIES, true)?;
        self.enumeration(SINGULARITIES, true)?;
        Ok(())
    }

    // ---- Laws ------------------------------------------------------------------------------

    /// A law: its expression text (`null_law` for none), then the counted data its expression
    /// refers to. Returns the expression, or `None` for no law; with `required`, no law is a
    /// problem.
    pub(crate) fn law(&mut self, required: bool) -> Result<Option<Vec<u8>>> {
        let at = self.at();
        let expr = self.string()?;
        let law = if expr == b"null_law" {
            None
        } else {
            let n = self.array_len(0)?;
            for _ in 0..n {
                self.law_data()?;
            }
            Some(expr)
        };
        if required && law.is_none() {
            self.nr("no law", at)?;
        }
        Ok(law)
    }

    /// One item of a law's data: its tag, then its fields.
    fn law_data(&mut self) -> Result<()> {
        let at = self.at();
        let tag = self.string()?;
        match tag.as_slice() {
            b"TRANS" => {
                self.transform()?;
            }
            b"WIRE" => {
                let n = self.array_len(1)?;
                for _ in 0..n {
                    let at = self.at();
                    if self.curve()? == Curve::Null {
                        self.nr("law data without a curve", at)?;
                    }
                    self.real()?;
                    self.real()?;
                    self.interval()?;
                }
            }
            b"EDGE" => {
                let at = self.at();
                if self.curve()? == Curve::Null {
                    self.nr("law data without a curve", at)?;
                }
                self.real()?;
                self.real()?;
            }
            b"SURF" => {
                let at = self.at();
                if self.surface()? == Surf::Null {
                    self.nr("law data without a surface", at)?;
                }
                self.interval()?;
                self.interval()?;
            }
            b"PCURVE" => {
                let at = self.at();
                if !self.pcurve()? {
                    self.nr("law data without a parameter curve", at)?;
                }
                self.real()?;
                self.real()?;
            }
            b"PATTERN" => {
                self.pattern()?;
                self.int()?;
            }
            b"SWEDGE" => {
                let mut c = [0i64; 6];
                for x in &mut c {
                    *x = i64::from(self.int()?);
                }
                let k = self.array_len(5 * c[0] + c[1] + 11)?;
                self.reals(k.max(0))?;
                self.real()?;
                self.real()?;
            }
            b"SPLINE_LAW" => {
                let d = self.array_len(1)?;
                let k = self.array_len(2 * d)?;
                self.reals(k.max(0))?;
                let m = self.array_len(1)?;
                self.reals((k - d).max(0).saturating_mul(m.max(0)))?;
            }
            _ => return Err(self.hard(96024, "unknown law data", at)),
        }
        Ok(())
    }

    /// A pattern: six laws, the counted list of optional transforms of its elements, then an
    /// optional root transform.
    fn pattern(&mut self) -> Result<()> {
        for _ in 0..6 {
            self.law(false)?;
        }
        let n = self.array_len(0)?;
        for _ in 0..n {
            if self.ft()? {
                let at = self.at();
                if self.transform()?.shear {
                    return Err(self.hard(77019, "pattern transform shears", at));
                }
                self.ft()?;
            }
        }
        if self.ft()? {
            self.transform()?;
        }
        Ok(())
    }

    // ---- Blends ----------------------------------------------------------------------------

    /// A blend support: its kind, then its geometry. Returns its kind and whether it has the
    /// geometry its kind needs.
    fn blend_support(&mut self) -> Result<bool> {
        let at = self.at();
        let kind = self.string()?;
        let prefix = |p: &[&str]| p.iter().any(|p| kind.starts_with(p.as_bytes()));
        let kind = if prefix(&["blendsupsur", "blend_support_surface"]) {
            0
        } else if prefix(&["blendsupcos", "blend_support_curve_on_surface"]) {
            1
        } else if prefix(&["blendsupcur", "blend_support_curve"]) {
            2
        } else if prefix(&["blendsupzro", "blend_support_zero_curve"]) {
            3
        } else if prefix(&["blendsuppnt", "blend_support_point"]) {
            4
        } else {
            // The kernel cannot read on past an unknown support.
            self.nr("unknown blend support", at)?;
            return Err(crash("unknown blend support", at));
        };
        let surf = self.surface()? != Surf::Null;
        let curve = self.curve()? != Curve::Null;
        self.bs2()?;
        self.pos()?;
        if self.v >= 2_120_004 {
            self.bs2()?;
            let n = self.int()?;
            if n != 0 {
                if n > 0 {
                    self.reals(i64::from(n) * 5)?;
                }
                if self.v >= 2_200_002 {
                    self.real()?;
                }
            }
        }
        if self.v >= 2_120_007 {
            self.bs2()?;
        }
        Ok(match kind {
            0 => surf,
            1 => surf && curve,
            2 | 3 => curve,
            _ => true,
        })
    }

    /// A radius function: its kind, then its fields.
    fn radius(&mut self) -> Result<()> {
        let at = self.at();
        let kind: &[u8] = if self.v >= 20000 {
            let bytes = self.r.type_name()?;
            match self.name_text(bytes).as_slice() {
                b"two_ends" => b"two_ends",
                b"functional" => b"functional",
                b"interp" => b"interp",
                b"elliptical" => b"elliptical",
                b"fixed_width" => b"fixed_width",
                b"edge_offset" => b"edge_offset",
                b"op_angle" => b"op_angle",
                _ => return Err(self.hard(86000, "unknown radius kind", at)),
            }
        } else {
            match self.int()? {
                0 => b"two_ends",
                1 => b"functional",
                2 => b"fixed_width",
                3 => b"elliptical",
                // The kernel has no radius to read on with.
                _ => return Err(crash("unknown radius kind", at)),
            }
        };
        if self.v >= 2_230_002 {
            self.enumeration(RADIUS_ORIENTATIONS, false)?;
        }
        self.log("uncalibrated", "calibrated")?;
        self.real()?;
        self.real()?;
        match kind {
            b"two_ends" => {
                self.real()?;
                self.real()?;
            }
            b"fixed_width" | b"edge_offset" | b"op_angle" => {
                self.real()?;
            }
            b"functional" => {
                let at = self.at();
                if !self.bs2()? {
                    self.nr("radius function without data", at)?;
                }
            }
            b"interp" => {
                let at = self.at();
                let some = self.bs2()?;
                self.enumeration(INTERPOLATIONS, false)?;
                let n = self.array_len(0)?;
                for _ in 0..n {
                    self.reals(4)?;
                    self.pos()?;
                    self.uvec()?;
                }
                if !some {
                    self.nr("radius function without data", at)?;
                }
            }
            _ => {
                self.reals(6)?;
                self.log("right", "left")?;
            }
        }
        Ok(())
    }

    /// A blend's cross section.
    fn cross_section(&mut self) -> Result<()> {
        match self.enumeration(CROSS_SECTIONS, false)? {
            1 | 7 => {
                self.real()?;
                self.real()?;
            }
            3 if self.log("no_radius", "radius")? => self.radius()?,
            _ => {}
        }
        Ok(())
    }

    /// The fields every rolling-ball blend's data starts with. Returns whether its supports
    /// and spine are there.
    fn blend_base(&mut self) -> Result<bool> {
        let at = self.at();
        let left = self.blend_support()?;
        let right = self.blend_support()?;
        let spine = self.curve()? != Curve::Null;
        self.real()?;
        self.real()?;
        if !(left && right && spine) {
            self.nr("blend without its supports or spine", at)?;
        }
        match self.enumeration(RADIUS_COUNTS, false)? {
            0 => {
                self.radius()?;
                self.cross_section()?;
            }
            1 => {
                self.radius()?;
                self.radius()?;
                self.cross_section()?;
            }
            _ => {}
        }
        if self.v < 50000 {
            for _ in 0..3 {
                self.interval()?;
            }
            self.int()?;
            self.int()?;
        } else {
            self.interval()?;
        }
        if self.v >= 20100 {
            self.interval()?;
            self.int()?;
            self.real()?;
            self.real()?;
            self.int()?;
            if self.v >= 50000 {
                self.spl_sur_base()?;
            }
        }
        if self.v >= 2_110_003 {
            for _ in 0..3 {
                self.approx_cache()?;
            }
        }
        Ok(left && right && spine)
    }

    // ---- Sweeps ----------------------------------------------------------------------------

    /// The fields every sweep path starts with.
    fn path_head(&mut self) -> Result<()> {
        let at = self.at();
        self.log("has_z", "no_z")?;
        let curve = self.curve()? != Curve::Null;
        self.interval()?;
        self.real()?;
        if self.log("no_scale", "has_scale")? {
            self.law(true)?;
        }
        if !curve {
            self.nr("sweep path without a curve", at)?;
        }
        Ok(())
    }

    /// A sweep path: its kind, then its fields. Returns whether there is one.
    fn sweep_path(&mut self) -> Result<bool> {
        let at = self.at();
        let kind = self.int()?;
        if !(1..=6).contains(&kind) {
            self.nr("unknown sweep path", at)?;
            return Ok(false);
        }
        self.path_body(kind)?;
        Ok(true)
    }

    /// The fields of a sweep path of `kind`.
    fn path_body(&mut self, kind: i32) -> Result<()> {
        self.path_head()?;
        match kind {
            1 => {
                self.law(true)?;
                if self.v >= 2_180_006 {
                    self.log("no_twist_periodic", "yes_twist_periodic")?;
                }
            }
            2 => {
                let at = self.at();
                if self.log("has_rail", "no_rail")? {
                    let curve = self.curve()? != Curve::Null;
                    self.interval()?;
                    self.param_map()?;
                    if !curve {
                        self.nr("rail without a curve", at)?;
                    }
                } else {
                    self.pos()?;
                }
                self.log("no_x_scaling", "yes_x_scaling")?;
                self.log("no_y_scaling", "yes_y_scaling")?;
            }
            3 => {
                let at = self.at();
                let surf = self.surface()? != Surf::Null;
                let flagged = self.log("no_pcurve", "has_pcurve")?;
                let pcurve = flagged && self.pcurve()?;
                if self.v < 2_190_001 {
                    self.log("no_svec", "has_svec")?;
                }
                if !surf || (flagged && !pcurve) {
                    self.nr("normal path without its surface", at)?;
                }
                if self.v >= 2_150_002 && self.log("no_correction", "has_correction")? {
                    self.vec()?;
                    self.vec()?;
                }
            }
            4 => {}
            5 => {
                let at = self.at();
                if !self.sweep_path()? {
                    self.nr("twist path without a path", at)?;
                }
                self.pos()?;
                self.uvec()?;
                self.real()?;
                self.real()?;
            }
            _ => {
                for _ in 0..2 {
                    let at = self.at();
                    match self.int()? {
                        0 => {}
                        1 => {
                            self.surface()?;
                            if self.ft()? {
                                self.pcurve()?;
                            }
                        }
                        2 => {
                            self.law(true)?;
                        }
                        _ => self.nr("unknown sweep axis", at)?,
                    }
                }
            }
        }
        Ok(())
    }

    /// A rail's parameter map.
    fn param_map(&mut self) -> Result<()> {
        let n = self.array_len(2)?;
        let m = self.array_len(2 * n)?;
        self.reals(m.max(0))?;
        self.reals((m - n).max(0))?;
        if self.v >= 2_130_009 {
            self.log("not_periodic", "is_periodic")?;
        }
        Ok(())
    }

    /// A sweep profile; with `draft`, the draft form's extra fields.
    fn profile(&mut self, draft: bool) -> Result<()> {
        let at = self.at();
        let curve = self.curve()? != Curve::Null;
        self.interval()?;
        if self.log("not_planar", "is_planar")? {
            self.pos()?;
            self.uvec()?;
        }
        if self.v >= 2_130_005 {
            self.pos()?;
            self.r.matrix()?;
        }
        if !curve {
            self.nr("profile without a curve", at)?;
        }
        if draft {
            self.law(true)?;
            self.interval()?;
            self.uvec()?;
        }
        Ok(())
    }

    // ---- Skins and lofts -------------------------------------------------------------------

    /// A section's reparametrisation.
    fn reparam(&mut self) -> Result<()> {
        let list = self.v >= 2_120_002 && matches!(self.int()?, 212 | 213);
        if list {
            let n = self.array_len(1)?;
            let d = self.bounded_int(0, 2)?;
            for _ in 0..n {
                self.reals(4)?;
                self.reals(2 * d.clamp(0, 2))?;
            }
        } else {
            self.reals(4)?;
            if self.v >= 2_100_000 {
                self.reals(2)?;
            }
        }
        Ok(())
    }

    /// One piece of a skin section.
    fn section_piece(&mut self) -> Result<()> {
        if self.v < 2_140_004 {
            let at = self.at();
            if self.curve()? == Curve::Null {
                self.nr("section without a curve", at)?;
            }
            if self.v < 2_100_000 {
                if self.v >= 2_090_000 {
                    self.reals(4)?;
                }
            } else {
                self.reparam()?;
                if self.v >= 2_120_006 {
                    match self.int()? {
                        1 | 3 => {
                            self.surface()?;
                            self.bs2()?;
                        }
                        2 => {
                            self.uvec()?;
                        }
                        _ => {}
                    }
                } else {
                    self.surface()?;
                    self.bs2()?;
                }
            }
            return Ok(());
        }
        let at = self.at();
        match self.int()? {
            0 => {
                let at = self.at();
                let curve = self.curve()? != Curve::Null;
                self.bs3()?;
                self.bs3()?;
                if !curve {
                    self.nr("boundary without a curve", at)?;
                }
            }
            1 => self.untoleranced_boundary()?,
            _ => return Err(self.hard(84004, "unknown boundary kind", at)),
        }
        self.reparam()?;
        if self.ft()? {
            self.uvec()?;
        }
        Ok(())
    }

    /// An untoleranced section boundary.
    fn untoleranced_boundary(&mut self) -> Result<()> {
        let at = self.at();
        let curve = self.curve()? != Curve::Null;
        self.surface()?;
        let spline = self.bs2()?;
        let flag = self.ft()?;
        if !curve || (flag && !spline) {
            self.nr("boundary without its geometry", at)?;
        }
        if self.v >= 2_270_002 {
            let idx = self.int()?;
            if idx >= 0 {
                self.int()?;
                self.ft()?;
                self.ft()?;
                self.interval()?;
            }
        }
        Ok(())
    }

    /// A skin section: before version 2,100,000 one piece, from it on its pieces, an optional
    /// curve and its spline data.
    fn skin_section(&mut self) -> Result<()> {
        if self.v < 2_100_000 {
            return self.section_piece();
        }
        let k = self.array_len(1)?;
        for _ in 0..k {
            self.section_piece()?;
        }
        self.curve()?;
        if (2_110_005..2_120_003).contains(&self.v) {
            self.bs3()?;
        }
        if self.v >= 2_120_003 {
            let c = self.int()?;
            for _ in 0..c {
                let at = self.at();
                if !self.bs3()? {
                    return Err(self.hard(65002, "section without spline data", at));
                }
            }
        }
        if self.v >= 2_130_002 {
            self.int()?;
        }
        Ok(())
    }

    // ---- Deformations ----------------------------------------------------------------------

    /// A cone's data inside a deformation.
    fn cone_data(&mut self) -> Result<()> {
        self.pos()?;
        self.uvec()?;
        self.vec()?;
        self.real()?;
        self.curve_tail()?;
        self.real()?;
        self.real()?;
        if self.v >= 40000 {
            self.real()?;
        }
        if self.v >= 10300 {
            self.log("forward", "reversed")?;
        }
        self.surface_tail()
    }

    /// A ruled surface's handle inside a deformation.
    fn ruled_handle(&mut self) -> Result<()> {
        let at = self.at();
        let surf = self.surface()? != Surf::Null;
        if self.v >= 2_180_001 {
            self.int()?;
        }
        self.ft()?;
        self.real()?;
        if !surf {
            self.nr("ruled handle without a surface", at)?;
        }
        Ok(())
    }

    /// A ruled surface's map inside a deformation.
    fn ruled_map(&mut self) -> Result<()> {
        if self.v < 2_150_003 {
            return Ok(());
        }
        let kind = if self.v >= 2_150_010 { self.int()? } else { 0 };
        match kind {
            0 => {
                for _ in 0..2 {
                    self.log("forward", "reversed")?;
                    self.nested(Family::ParCurve, None, None)?;
                    self.real()?;
                    self.real()?;
                }
            }
            1 => {
                self.real()?;
                self.log("forward", "reversed")?;
                self.nested(Family::IntCurve, Some("cur"), None)?;
                self.interval()?;
            }
            _ => {}
        }
        Ok(())
    }

    /// A deformation: its kind, then its fields.
    fn deformation(&mut self) -> Result<()> {
        let at = self.at();
        match self.int()? {
            1 | 2 => {
                self.transform()?;
                self.cone_data()?;
            }
            3 | 4 => {
                self.transform()?;
                self.cone_data()?;
                self.real()?;
            }
            5 => {
                self.ruled_handle()?;
                self.ruled_map()?;
                self.transform()?;
            }
            6 => {
                self.transform()?;
                self.int()?;
                self.ruled_handle()?;
                self.ruled_map()?;
                self.transform()?;
                self.transform()?;
            }
            7 => {
                self.pos()?;
                self.pos()?;
                self.real()?;
                self.real()?;
                self.transform()?;
            }
            8 => {
                self.r.matrix()?;
                self.vec()?;
            }
            _ => {
                self.nr("unknown deformation", at)?;
                return Err(crash("unknown deformation", at));
            }
        }
        Ok(())
    }

    // ---- Other shared blocks ---------------------------------------------------------------

    /// The fields every taper surface's data starts with. Returns whether its approximation
    /// was read.
    fn taper_base(&mut self) -> Result<bool> {
        let at = self.at();
        let surf = self.surface()? != Surf::Null;
        let curve = self.curve()? != Curve::Null;
        if self.v < 50000 {
            self.interval()?;
            self.interval()?;
            self.int()?;
        } else {
            self.bs2()?;
            self.real()?;
        }
        if !(surf && curve) {
            self.nr("taper without its surface or curve", at)?;
        }
        if self.v >= 50000 {
            return self.spl_sur_base();
        }
        if self.v >= 30000 {
            self.disc_info()?;
            self.disc_info()?;
        }
        Ok(false)
    }

    /// The base block of a silhouette curve's data.
    fn silhouette_base(&mut self) -> Result<Base> {
        let at = self.at();
        let base = self.int_cur_base()?;
        if !(base.surf1 && base.approx) {
            self.nr("silhouette without its surface or approximation", at)?;
        }
        if self.v >= 2_260_002 {
            self.interval()?;
            self.interval()?;
        }
        Ok(base)
    }

    /// A helix's data.
    fn helix(&mut self) -> Result<()> {
        self.interval()?;
        self.pos()?;
        self.vec()?;
        self.vec()?;
        self.vec()?;
        self.real()?;
        if self.v >= 2_100_000 {
            self.uvec()?;
        }
        if self.v > 2_110_003 {
            self.surface()?;
            self.surface()?;
            self.bs2()?;
            self.bs2()?;
        }
        Ok(())
    }

    /// The entity version intersection curve data starts with from version 2,130,005.
    fn ev_cur(&mut self) -> Result<i64> {
        if self.v > 2_130_004 {
            Ok(i64::from(self.int()?))
        } else {
            Ok(20900)
        }
    }

    /// The entity version spline surface and blend data start with from version 2,110,002.
    fn ev_sur(&mut self) -> Result<i64> {
        if self.v >= 2_110_002 {
            Ok(i64::from(self.int()?))
        } else {
            Ok(20900)
        }
    }
}

/// The failure for data the kernel itself cannot read on past when carrying on (it does not
/// survive it): reported as the problem it would have stopped on.
fn crash(what: &'static str, at: usize) -> crate::error::SabError {
    crate::error::SabError::new(crate::error::ErrorKind::Inconsistent(what), at)
}

// ---- Intersection curve data -------------------------------------------------------------

/// NR unless the selected surface (and, with `pcurve`, its parameter curve) or, with
/// `approx`, the approximation is there.
fn require(s: &mut Sub<'_, '_>, ok: bool, what: &'static str, at: usize) -> Result<()> {
    if !ok {
        s.nr(what, at)?;
    }
    Ok(())
}

/// Data whose fields name one of the two surfaces: `surf2`/`surf1` from version 10500, the
/// first before it. Returns whether the first is selected.
fn which_surface(s: &mut Sub<'_, '_>) -> Result<bool> {
    if s.v >= 10500 {
        s.log("surf2", "surf1")
    } else {
        Ok(true)
    }
}

fn selected(base: &Base, first: bool) -> (bool, bool) {
    if first {
        (base.surf1, base.pcur1)
    } else {
        (base.surf2, base.pcur2)
    }
}

fn bldcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let at = s.at();
    let base = s.int_cur_base()?;
    let first = which_surface(s)?;
    let (surf, pcur) = selected(&base, first);
    require(s, surf && pcur, "blend curve without its surface", at)?;
    Ok(base.approx)
}

fn compintcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let base = s.int_cur_base()?;
    let n = s.array_len(1)?;
    s.reals(n.max(0))?;
    s.ft()?;
    let mut missing = None;
    for _ in 0..n {
        let at = s.at();
        if s.curve()? == Curve::Null && missing.is_none() {
            missing = Some(at);
        }
    }
    if let Some(at) = missing {
        s.nr("compound curve without a curve", at)?;
    }
    Ok(base.approx)
}

fn defm_int_cur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let base = s.int_cur_base()?;
    let at = s.at();
    let curve = s.curve()? != Curve::Null;
    s.deformation()?;
    let m = s.array_len(0)?;
    s.reals(m.max(0).saturating_mul(2))?;
    require(s, curve, "deformed curve without its curve", at)?;
    Ok(base.approx)
}

fn exactcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let at = s.at();
    let base = s.int_cur_base()?;
    if s.v >= 20100 {
        s.interval()?;
    }
    if s.v >= 2_140_003 {
        s.enumeration(CURVE_EXTENSIONS, true)?;
        s.enumeration(CURVE_EXTENSIONS, true)?;
    }
    require(s, base.approx, "exact curve without an approximation", at)?;
    Ok(base.approx)
}

fn helixintcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    s.helix()?;
    Ok(true)
}

fn surfintcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let at = s.at();
    let base = s.int_cur_base()?;
    require(
        s,
        base.surf1 && base.surf2 && base.approx,
        "intersection curve without its surfaces or approximation",
        at,
    )?;
    Ok(base.approx)
}

fn offintcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let at = s.at();
    let base = s.int_cur_base()?;
    s.real()?;
    s.real()?;
    require(
        s,
        base.surf1 && base.surf2 && base.approx,
        "offset curve without its surfaces or approximation",
        at,
    )?;
    Ok(base.approx)
}

fn offsurfintcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let at = s.at();
    let base = s.int_cur_base()?;
    s.interval()?;
    s.interval()?;
    let curve = s.curve()? != Curve::Null;
    s.interval()?;
    s.reals(3)?;
    require(
        s,
        base.surf1 && curve,
        "offset surface curve without its surface or curve",
        at,
    )?;
    Ok(base.approx)
}

fn parcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let at = s.at();
    let base = s.int_cur_base()?;
    let first = which_surface(s)?;
    if s.v > 2_170_001 {
        s.ft()?;
    }
    let (surf, pcur) = selected(&base, first);
    require(s, surf && pcur, "parameter curve without its surface", at)?;
    Ok(base.approx)
}

fn parasil(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let base = s.silhouette_base()?;
    s.uvec()?;
    s.real()?;
    Ok(base.approx)
}

fn projcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let at = s.at();
    let base = s.int_cur_base()?;
    let curve = s.curve()? != Curve::Null;
    if s.v < 2_100_000 && curve {
        s.interval()?;
    }
    let first = s.log("surf2", "surf1")?;
    let (surf, _) = selected(&base, first);
    require(
        s,
        curve && surf && base.approx,
        "projected curve without its curve, surface or approximation",
        at,
    )?;
    Ok(base.approx)
}

fn perspsil(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let base = s.silhouette_base()?;
    s.pos()?;
    Ok(base.approx)
}

fn blndsprngcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let at = s.at();
    let base = s.int_cur_base()?;
    if s.v > 2_120_006 {
        s.enumeration(SPRING_SIDES, false)?;
    } else if s.v >= 10700 {
        s.log("right", "left")?;
    } else {
        s.int()?;
    }
    require(s, base.surf1, "spring curve without its surface", at)?;
    Ok(base.approx)
}

/// The older blend edge layout, which the kernel finds first for its name.
fn blndedgecur(s: &mut Sub<'_, '_>) -> Result<bool> {
    let at = s.at();
    let base = s.int_cur_base()?;
    s.int()?;
    require(s, base.surf1, "blend edge curve without its surface", at)?;
    Ok(base.approx)
}

fn sss_int_cur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let at = s.at();
    let base = s.int_cur_base()?;
    let third = s.surface()? != Surf::Null;
    s.bs2()?;
    require(
        s,
        base.surf1 && base.surf2 && third && base.approx,
        "three-surface curve without its surfaces or approximation",
        at,
    )?;
    Ok(base.approx)
}

fn surfcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let at = s.at();
    let base = s.int_cur_base()?;
    let first = which_surface(s)?;
    let (surf, _) = selected(&base, first);
    require(
        s,
        surf && base.approx,
        "surface curve without its surface or approximation",
        at,
    )?;
    Ok(base.approx)
}

fn sweep_silh_int_cur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let base = s.silhouette_base()?;
    s.vec()?;
    s.vec()?;
    Ok(base.approx)
}

fn sweep_lat_silh_int_cur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let base = s.silhouette_base()?;
    s.sweep_path()?;
    let at = s.at();
    let curve = s.curve()? != Curve::Null;
    s.bs2()?;
    let surf = s.surface()? != Surf::Null;
    s.interval()?;
    s.interval()?;
    require(
        s,
        curve && surf,
        "lateral silhouette without its curve or surface",
        at,
    )?;
    Ok(base.approx)
}

fn offsetintcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let base = s.int_cur_base()?;
    let at = s.at();
    let curve = s.curve()? != Curve::Null;
    s.real()?;
    s.real()?;
    s.uvec()?;
    if s.v < 20200 {
        s.real()?;
        s.real()?;
    } else {
        s.law(false)?;
        s.law(false)?;
    }
    if !curve && !s.skip_late_checks() {
        s.nr("offset curve without its curve", at)?;
    }
    Ok(base.approx)
}

fn subsetintcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let base = s.int_cur_base()?;
    if s.v < 20000 {
        s.int()?;
    } else {
        s.enumeration(SUBSET_KINDS, false)?;
    }
    let at = s.at();
    if s.curve()? == Curve::Null {
        s.nr("subset curve without its curve", at)?;
    }
    Ok(base.approx)
}

fn lawintcur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_cur()?;
    let base = s.int_cur_base()?;
    if s.v < 50000 {
        s.real()?;
        s.real()?;
    }
    s.law(true)?;
    let n = s.array_len(0)?;
    for _ in 0..n {
        s.law(false)?;
    }
    Ok(base.approx)
}

// ---- Parameter curve data ----------------------------------------------------------------

/// An explicit parameter curve: its spline data, fit tolerance and surface.
fn exp_par_cur_body(s: &mut Sub<'_, '_>, _registered: bool) -> Result<bool> {
    let at = s.at();
    let spline = s.bs2()?;
    s.real()?;
    let sat = s.at();
    if s.surface()? == Surf::Null {
        s.rp("parameter curve without its surface", sat)?;
    }
    if !spline {
        s.nr("parameter curve without spline data", at)?;
    }
    Ok(spline)
}

fn exppc(s: &mut Sub<'_, '_>) -> Result<bool> {
    exp_par_cur_body(s, true)
}

fn imppc(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.log("forward", "reversed")?;
    let implied = (s.v < 10300).then_some("surfintcur");
    s.nested(Family::IntCurve, Some("cur"), implied)?;
    if s.v >= 10600 {
        s.interval()?;
    }
    s.log("surf2", "surf1")?;
    Ok(true)
}

fn lawpc(s: &mut Sub<'_, '_>) -> Result<bool> {
    let spline = s.bs2()?;
    s.real()?;
    let at = s.at();
    let surf = s.surface()? != Surf::Null;
    s.law(!spline)?;
    s.real()?;
    s.real()?;
    if s.v > 2_150_007 {
        s.ft()?;
    }
    require(s, surf, "law parameter curve without its surface", at)?;
    Ok(spline)
}

// ---- Spline surface data -----------------------------------------------------------------

fn compsplsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let approx = s.spl_sur_base()?;
    let n = s.array_len(1)?;
    s.reals(n.max(0))?;
    let mut missing = None;
    for _ in 0..n {
        let at = s.at();
        if s.surface()? == Surf::Null && missing.is_none() {
            missing = Some(at);
        }
    }
    if let Some(at) = missing {
        s.nr("compound surface without a surface", at)?;
    }
    Ok(approx)
}

fn cylsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let at = s.at();
    let curve = s.curve()? != Curve::Null;
    s.vec()?;
    s.pos()?;
    require(s, curve, "cylinder surface without its curve", at)?;
    s.spl_sur_base()
}

fn defm_spl_sur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let at = s.at();
    let surf = s.surface()? != Surf::Null;
    s.deformation()?;
    let n = s.array_len(0)?;
    s.reals(n.max(0).saturating_mul(3))?;
    if (2_120_008..=2_120_012).contains(&s.v) && s.ft()? {
        s.real()?;
        s.real()?;
    }
    let approx = s.spl_sur_base()?;
    require(s, surf, "deformed surface without its surface", at)?;
    Ok(approx)
}

/// The fields of exact spline surface data after its entity version.
fn exact_fields(s: &mut Sub<'_, '_>) -> Result<bool> {
    let at = s.at();
    let approx = s.spl_sur_base()?;
    if !approx {
        return Err(s.hard(65001, "exact surface without an approximation", at));
    }
    if s.v >= 20100 {
        s.interval()?;
        s.interval()?;
    }
    if s.v >= 2_120_010 {
        s.enumeration(SURFACE_EXTENSIONS, true)?;
    }
    Ok(approx)
}

fn exactsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    exact_fields(s)
}

fn g2_blend_spl_sur(s: &mut Sub<'_, '_>) -> Result<bool> {
    let ev = s.ev_sur()?;
    if ev == 0 || ev >= 21501 {
        s.real()?;
        s.real()?;
    }
    s.blend_base()?;
    Ok(false)
}

fn helixsplcirc(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.interval()?;
    s.interval()?;
    s.real()?;
    s.helix()?;
    s.real()?;
    Ok(true)
}

fn helixsplline(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.interval()?;
    s.interval()?;
    s.helix()?;
    s.vec()?;
    Ok(true)
}

fn orthosur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let approx = s.taper_base()?;
    s.ft()?;
    Ok(approx)
}

/// The surface tail of data whose spline surface base block is read from version 50000,
/// and only discontinuity information from 30000 before it.
fn late_base(s: &mut Sub<'_, '_>) -> Result<bool> {
    if s.v >= 50000 {
        return s.spl_sur_base();
    }
    if s.v >= 30000 {
        s.disc_info()?;
        s.disc_info()?;
    }
    Ok(false)
}

fn pipesur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.real()?;
    let at = s.at();
    let a = s.curve()? != Curve::Null;
    let b = s.curve()? != Curve::Null;
    s.interval()?;
    require(s, a && b, "pipe surface without its curves", at)?;
    late_base(s)
}

fn rbblnsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.blend_base()?;
    Ok(false)
}

fn rotsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let at = s.at();
    let curve = s.curve()? != Curve::Null;
    s.pos()?;
    s.uvec()?;
    require(s, curve, "revolved surface without its curve", at)?;
    if s.v >= 50000 {
        return s.spl_sur_base();
    }
    s.interval()?;
    s.interval()?;
    late_base(s)
}

fn ruledtapersur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let approx = s.taper_base()?;
    s.uvec()?;
    s.real()?;
    s.real()?;
    if s.v >= 60000 {
        s.int()?;
    }
    Ok(approx)
}

fn shadowtapersur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let approx = s.taper_base()?;
    s.uvec()?;
    s.real()?;
    s.real()?;
    Ok(approx)
}

fn tansur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.taper_base()
}

/// The older taper layout, read at every version.
fn tapersur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.surface()?;
    s.curve()?;
    s.uvec()?;
    s.real()?;
    s.real()?;
    s.interval()?;
    s.interval()?;
    s.int()?;
    Ok(false)
}

fn sss_blend_spl_sur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.blend_base()?;
    let at = s.at();
    let third = s.blend_support()?;
    s.log("concave", "convex")?;
    if !third && !s.skip_late_checks() {
        s.nr("three-surface blend without its third support", at)?;
    }
    Ok(false)
}

fn sumsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let at = s.at();
    let a = s.curve()? != Curve::Null;
    let b = s.curve()? != Curve::Null;
    s.pos()?;
    require(s, a && b, "sum surface without its curves", at)?;
    if s.v >= 50000 {
        return s.spl_sur_base();
    }
    s.interval()?;
    s.interval()?;
    late_base(s)
}

/// A lateral boundary of a sweep surface.
fn lateral_boundary(s: &mut Sub<'_, '_>) -> Result<()> {
    let m = s.array_len(1)?;
    for _ in 0..m {
        let at = s.at();
        if !s.bs2()? {
            s.nr("lateral boundary without spline data", at)?;
        }
        for _ in 0..3 {
            s.int()?;
        }
    }
    Ok(())
}

fn sweep_lat_spl_sur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let approx = s.spl_sur_base()?;
    s.curve()?;
    s.sweep_path()?;
    let at = s.at();
    let n = i64::from(s.int()?);
    if !(0..=2).contains(&n) {
        s.nr("sweep surface count out of range", at)?;
    }
    for _ in 0..n {
        let at = s.at();
        if s.surface()? == Surf::Null {
            s.nr("sweep without a surface", at)?;
        }
    }
    let at = s.at();
    let p = i64::from(s.int()?);
    if p < 0 || p > n {
        s.nr("sweep parameter curve count out of range", at)?;
    }
    for _ in 0..p {
        let at = s.at();
        if !s.bs2()? {
            s.nr("sweep without spline data", at)?;
        }
    }
    lateral_boundary(s)?;
    lateral_boundary(s)?;
    Ok(approx)
}

fn sweep_silh_spl_sur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let approx = s.spl_sur_base()?;
    s.sweep_path()?;
    let at = s.at();
    if s.surface()? == Surf::Null {
        s.nr("silhouette sweep without its surface", at)?;
    }
    s.interval()?;
    s.interval()?;
    let at = s.at();
    if !s.bs3_surface()? {
        s.nr("silhouette sweep without spline data", at)?;
    }
    if s.ft()? {
        let c = s.array_len(1)?;
        for _ in 0..c {
            s.curve()?;
        }
        let q = s.array_len(0)?;
        for _ in 0..q {
            s.bs2()?;
        }
        lateral_boundary(s)?;
        lateral_boundary(s)?;
    }
    s.ft()?;
    Ok(approx)
}

fn t_spl_sur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let approx = exact_fields(s)?;
    let at = s.at();
    let obj = s.dispatch(None, None, false)?;
    if obj.is_none_or(|o| o.name != Some("t_spl_subtrans_object")) {
        return Err(s.hard(94002, "T-spline surface without its data", at));
    }
    s.size()?;
    Ok(approx)
}

fn tubesur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let approx = s.spl_sur_base()?;
    s.real()?;
    let at = s.at();
    let curve = s.curve()? != Curve::Null;
    require(
        s,
        curve && approx,
        "tube surface without its curve or approximation",
        at,
    )?;
    Ok(approx)
}

fn lawsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    if s.v < 50000 {
        s.reals(4)?;
    }
    s.law(true)?;
    let n = s.array_len(0)?;
    for _ in 0..n {
        s.law(false)?;
    }
    s.spl_sur_base()
}

/// The fields of closed-loft spline surface data after its entity version.
fn cl_loft_fields(s: &mut Sub<'_, '_>) -> Result<(bool, i64)> {
    let approx = s.spl_sur_base()?;
    s.skin_section()?;
    let n = s.array_len(2)?;
    for _ in 0..n {
        s.skin_section()?;
        s.real()?;
    }
    if s.v >= 2_120_014 {
        s.ft()?;
        s.ft()?;
        s.bounded_int(0, 9)?;
    }
    for _ in 0..2 {
        if s.ft()? {
            s.skin_section()?;
            s.real()?;
        }
    }
    let at = s.at();
    match s.int()? {
        0 => {
            s.uvec()?;
        }
        1 => {
            let at = s.at();
            if !s.bs3()? {
                s.nr("loft normals without spline data", at)?;
            }
        }
        _ => return Err(s.hard(72015, "unknown loft normals", at)),
    }
    if s.v < 2_120_012 {
        if s.ft()? {
            s.skin_section()?;
        }
    } else {
        let range = s.interval()?;
        if range.lo.is_some() || range.hi.is_some() {
            let at = s.at();
            if !s.bs3()? {
                s.nr("loft tangents without spline data", at)?;
            }
        }
    }
    Ok((approx, n))
}

fn cl_loft_spl_sur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    Ok(cl_loft_fields(s)?.0)
}

fn scaled_cloft_spl_sur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let (approx, n) = cl_loft_fields(s)?;
    let at = s.at();
    if s.int()? != 2 {
        return Err(s.hard(72015, "scaled loft without its positions", at));
    }
    for _ in 0..n {
        s.pos()?;
    }
    let at = s.at();
    if s.int()? != 11 {
        return Err(s.hard(72015, "scaled loft without its spline data", at));
    }
    s.bs3()?;
    Ok(approx)
}

fn loft_spl_sur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let at = s.at();
    if s.v < 2_120_002 {
        return Err(s.hard(65001, "loft data of an older version", at));
    }
    let at = s.at();
    let a = s.array_len(0)?;
    if a == 0 {
        s.rp("loft without sections in one direction", at)?;
    } else if a == 1 {
        s.nr("loft with one section", at)?;
    }
    for _ in 0..a {
        s.real()?;
        s.skin_section()?;
    }
    let at = s.at();
    let b = s.array_len(0)?;
    if b == 1 {
        s.nr("loft with one section", at)?;
    }
    if a == 0 && b == 0 {
        s.nr("loft without sections", at)?;
    }
    for _ in 0..b {
        s.real()?;
        s.skin_section()?;
    }
    if s.v > 2_120_010 {
        s.interval()?;
        s.interval()?;
    }
    for _ in 0..4 {
        s.ft()?;
    }
    let at = s.at();
    let c = s.int()?;
    if c < 0 {
        s.nr("negative loft continuity", at)?;
    } else if c > 9 {
        return Err(s.hard(65001, "loft continuity out of range", at));
    }
    if s.v > 2_160_002 {
        s.int()?;
    }
    s.spl_sur_base()
}

fn netsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let a = s.array_len(2)?;
    for _ in 0..a {
        s.real()?;
        s.skin_section()?;
        if (2_080_000..2_100_000).contains(&s.v) {
            s.surface()?;
        }
    }
    let b = s.array_len(2)?;
    for _ in 0..b {
        s.real()?;
        s.skin_section()?;
    }
    let ab = a.max(0).saturating_mul(b.max(0));
    s.reals(ab.saturating_mul(2))?;
    if s.v >= 2_090_000 {
        s.reals(a.max(0).saturating_mul(2))?;
        let one = if s.v >= 2_100_000 {
            s.int()? != 0
        } else {
            true
        };
        for _ in 0..ab {
            s.vec()?;
            if !one {
                s.vec()?;
            }
        }
    }
    if s.v >= 70000 {
        for _ in 0..4 {
            s.law(false)?;
        }
    }
    s.spl_sur_base()
}

fn offsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let at = s.at();
    let surf = s.surface()?;
    s.real()?;
    if s.v < 50000 {
        s.reals(4)?;
    }
    s.log("forward", "reversed")?;
    if s.v >= 20200 {
        s.log("forward", "reversed")?;
    }
    if s.v >= 2_150_005 {
        s.ft()?;
    }
    if s.v >= 2_160_004 && s.ft()? && s.ft()? {
        offset_records(s)?;
    }
    require(
        s,
        surf != Surf::Null,
        "offset surface without its surface",
        at,
    )?;
    if s.v >= 50000 {
        return s.spl_sur_base();
    }
    Ok(false)
}

/// The intersection records of offset surface data: a list of intersections, then a list
/// of terms they name by key.
fn offset_records(s: &mut Sub<'_, '_>) -> Result<()> {
    let mut ids = Vec::new();
    loop {
        let at = s.at();
        let id = s.int()?;
        if id < 0 {
            break;
        }
        ids.push((id, at));
        for _ in 0..5 {
            s.int()?;
        }
        if s.ft()? {
            s.curve()?;
        }
        for _ in 0..2 {
            if s.ft()? {
                s.pcurve()?;
            }
        }
        s.real()?;
        for _ in 0..2 {
            if s.int()? >= 0 {
                s.real()?;
            }
        }
    }
    let mut keys = Vec::new();
    loop {
        let key = s.int()?;
        if key < 0 {
            break;
        }
        keys.push(key);
        if s.ft()? {
            s.pos()?;
            s.ft()?;
            s.par_pos()?;
            s.par_pos()?;
            s.int()?;
            s.ft()?;
            s.ft()?;
            s.ft()?;
            s.real()?;
            s.ft()?;
            s.ft()?;
        }
    }
    // The kernel does not survive an intersection whose term is missing.
    if let Some(&(_, at)) = ids.iter().find(|(id, _)| !keys.contains(id)) {
        return Err(crash("offset intersection without its term", at));
    }
    Ok(())
}

fn skinsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    if s.v >= 20200 {
        s.log("FALSE", "TRUE")?;
        s.log("ISO", "ARC")?;
        s.log("SKIN", "PERPENDICULAR")?;
    }
    let n = s.array_len(2)?;
    for _ in 0..n {
        s.reals(5)?;
        s.skin_section()?;
        s.uvec()?;
        if s.v < 2_100_000 {
            s.surface()?;
        }
        s.real()?;
        if s.v >= 40000 {
            s.law(false)?;
        }
        if s.v >= 60000 {
            s.pcurve()?;
        }
    }
    if s.v >= 40000 {
        let c = s.int()?;
        for _ in 0..c {
            s.curve()?;
        }
    }
    s.spl_sur_base()
}

fn subsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.interval()?;
    s.interval()?;
    let at = s.at();
    match s.surface()? {
        Surf::Spline(o) if o.family == Family::SplSur => {}
        Surf::Plane => {
            // The kernel takes the plane's data for a spline's and does not survive it.
            s.nr("subset surface over a plane", at)?;
            return Err(crash("subset surface over a plane", at));
        }
        Surf::Null => {
            s.nr("subset surface without its surface", at)?;
            return Err(crash("subset surface without its surface", at));
        }
        _ => s.nr("subset surface over another surface", at)?,
    }
    Ok(false)
}

fn swp_2rail_path(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.path_body(2)?;
    Ok(false)
}

fn swp_law_path(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.path_body(1)?;
    Ok(false)
}

fn swp_normal_path(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.path_body(3)?;
    Ok(false)
}

fn profile_manager(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.profile(false)?;
    Ok(false)
}

fn profile_draft_manager(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.profile(true)?;
    Ok(false)
}

fn sweep_sur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.log("not_on", "on_xy")?;
    let draft = s.int()? == -2;
    s.profile(draft)?;
    s.sweep_path()?;
    s.spl_sur_base()
}

fn sweepsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.log("angled", "normal")?;
    let at = s.at();
    let a = s.curve()? != Curve::Null;
    let b = s.curve()? != Curve::Null;
    s.log("angled", "normal")?;
    s.uvec()?;
    if s.v >= 2_090_000 {
        s.vec()?;
    }
    s.pos()?;
    for _ in 0..3 {
        s.vec()?;
    }
    s.reals(if s.v < 50000 { 4 } else { 2 })?;
    s.reals(2)?;
    if s.v >= 20200 {
        for _ in 0..3 {
            s.law(true)?;
        }
    }
    if !(a && b) && !s.skip_late_checks() {
        s.nr("sweep surface without its curves", at)?;
    }
    s.spl_sur_base()
}

// ---- Blend and patch data ----------------------------------------------------------------

/// A variable-radius blend's data after its entity version.
fn var_blend(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.blend_base()?;
    s.curve()?;
    s.log("concave", "convex")?;
    if s.v >= 40000 {
        s.log("rb_snapshot", "rb_envelope")?;
    }
    if s.v >= 2_100_002 {
        s.interval()?;
        s.bs3()?;
        s.bs3()?;
    }
    Ok(false)
}

fn varblndsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let approx = s.spl_sur_base()?;
    let at = s.at();
    let a = s.surface()? != Surf::Null;
    let b = s.surface()? != Surf::Null;
    s.int()?;
    for _ in 0..2 {
        if s.int()? == 1 {
            s.pcurve()?;
        }
    }
    let spine = s.curve()? != Curve::Null;
    s.radius()?;
    if s.int()? == 0 {
        s.radius()?;
    }
    s.cross_section()?;
    s.reals(4)?;
    s.int()?;
    s.int()?;
    require(
        s,
        a && b && spine,
        "blend without its supports or spine",
        at,
    )?;
    Ok(approx)
}

/// One boundary of a vertex blend.
fn boundary_geometry(s: &mut Sub<'_, '_>) -> Result<()> {
    let at = s.at();
    let kind: &[u8] = if s.v < 20000 {
        match s.int()? {
            0 => b"pcurve",
            1 => b"plane",
            2 => b"circle",
            3 => b"degenerate",
            _ => {
                // The kernel has no boundary to read on with.
                return Err(crash("unknown boundary geometry", at));
            }
        }
    } else {
        let bytes = s.r.type_name()?;
        match s.name_text(bytes).as_slice() {
            b"pcurve" => b"pcurve",
            b"exact" => b"exact",
            b"plane" => b"plane",
            b"circle" => b"circle",
            b"degenerate" => b"degenerate",
            _ => return Err(s.hard(69000, "unknown boundary geometry", at)),
        }
    };
    let old = s.v == 10500;
    if old {
        s.real()?;
    } else {
        s.log("non_cross", "cross")?;
        s.uvec()?;
        s.log("non_smooth", "smooth")?;
        s.log("non_smooth", "smooth")?;
        s.real()?;
    }
    let at = s.at();
    match kind {
        b"pcurve" => {
            if old {
                s.int()?;
            }
            let surf = s.surface()? != Surf::Null;
            let spline = s.bs2()?;
            s.log("forward", "reversed")?;
            s.real()?;
            require(s, surf && spline, "boundary without its surface", at)?;
        }
        b"plane" => {
            s.vec()?;
            s.real()?;
            s.real()?;
            if s.curve()? == Curve::Null {
                s.nr("boundary without its curve", at)?;
            }
        }
        b"circle" => {
            if s.curve()? != Curve::Ellipse {
                s.nr("circle boundary without its circle", at)?;
            }
            if old {
                if s.int()? == 0 {
                    s.real()?;
                    s.real()?;
                    s.int()?;
                } else {
                    s.pos()?;
                    s.real()?;
                    s.real()?;
                    s.int()?;
                }
            } else {
                let kind = if s.v < 20000 {
                    i64::from(s.int()?)
                } else {
                    s.enumeration(CIRCLE_KINDS, false)?
                };
                match kind {
                    0 => {
                        s.real()?;
                        s.real()?;
                        s.log("forward", "reversed")?;
                    }
                    1 => {
                        s.pos()?;
                        s.real()?;
                        s.real()?;
                        s.log("forward", "reversed")?;
                    }
                    2 => {
                        let at = s.at();
                        let surf = s.surface()? != Surf::Null;
                        let spline = s.bs2()?;
                        s.log("forward", "reversed")?;
                        s.reals(3)?;
                        s.log("forward", "reversed")?;
                        require(s, surf && spline, "pipe boundary without its surface", at)?;
                    }
                    3 => {
                        s.vec()?;
                        s.vec()?;
                        s.real()?;
                        s.real()?;
                        s.log("forward", "reversed")?;
                    }
                    _ => {
                        s.real()?;
                        s.real()?;
                        s.log("forward", "reversed")?;
                        s.nr("unknown circle boundary", at)?;
                    }
                }
            }
        }
        b"degenerate" => {
            s.pos()?;
            s.vec()?;
            s.vec()?;
        }
        _ => {
            let a = s.curve()? != Curve::Null;
            let b = s.curve()? != Curve::Null;
            require(s, a && b, "exact boundary without its curves", at)?;
        }
    }
    Ok(())
}

fn vertex_blend_fields(s: &mut Sub<'_, '_>) -> Result<()> {
    let n = s.array_len(3)?;
    for _ in 0..n {
        boundary_geometry(s)?;
    }
    s.int()?;
    s.real()?;
    Ok(())
}

fn vertexblendsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    vertex_blend_fields(s)?;
    Ok(false)
}

fn offsetvbsur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    s.real()?;
    vertex_blend_fields(s)?;
    Ok(false)
}

fn npatch_spl_sur(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.ev_sur()?;
    let approx = s.spl_sur_base()?;
    let at = s.at();
    let n = s.array_len(0)?;
    let a = s.int()?;
    let b = s.int()?;
    if n > 0 {
        for _ in 0..n {
            s.int()?;
        }
        for _ in 0..n {
            s.par_pos()?;
        }
    }
    let m = s.array_len(0)?;
    s.reals(m.max(0))?;
    let mut lens = [[0i64; 3]; 6];
    for set in &mut lens {
        for len in set.iter_mut() {
            *len = s.array_len(0)?;
            s.reals((*len).max(0))?;
        }
    }
    if lens[0][0] != n + 3 {
        s.pos()?;
        s.vec()?;
        s.vec()?;
    }
    let consistent = matches!(a, 1 | 3)
        && matches!(b, 2 | 3)
        && lens.iter().all(|set| set[1] == set[0] && set[2] == set[0])
        && lens[2][0] == lens[1][0]
        && lens[4][0] == lens[3][0]
        && lens[5][0] == lens[3][0];
    require(s, consistent, "inconsistent n-sided patch", at)?;
    for _ in 0..5 {
        s.interval()?;
    }
    Ok(approx)
}

fn t_spl_subtrans_object(s: &mut Sub<'_, '_>) -> Result<bool> {
    s.string()?;
    if s.v >= 2_210_002 && !s.ft()? {
        s.transform()?;
    }
    s.string()?;
    Ok(false)
}

macro_rules! def {
    ($family:ident, $read:ident, $($name:literal),+) => {
        Def {
            names: &[$($name),+],
            family: Family::$family,
            read: $read,
        }
    };
}

/// Every subtype the kernel registers, by its names.
pub(crate) static REGISTRY: &[Def] = &[
    def!(IntCurve, bldcur, "bldcur", "blend_int_cur"),
    def!(IntCurve, compintcur, "compintcur", "comp_int_cur"),
    def!(IntCurve, defm_int_cur, "defm_int_cur"),
    def!(IntCurve, exactcur, "exactcur", "exact_int_cur"),
    def!(IntCurve, helixintcur, "helixintcur", "helix_int_cur"),
    def!(IntCurve, surfintcur, "surfintcur", "int_int_cur"),
    def!(IntCurve, offintcur, "offintcur", "off_int_cur"),
    def!(IntCurve, offsurfintcur, "offsurfintcur", "off_surf_int_cur"),
    def!(IntCurve, parcur, "parcur", "par_int_cur"),
    def!(IntCurve, parasil, "parasil", "para_silh_int_cur"),
    def!(IntCurve, projcur, "projcur", "proj_int_cur"),
    def!(IntCurve, perspsil, "perspsil", "persp_silh_int_cur"),
    def!(IntCurve, blndsprngcur, "blndsprngcur", "spring_int_cur"),
    def!(IntCurve, blndedgecur, "blndedgecur"),
    def!(IntCurve, sss_int_cur, "sss_int_cur"),
    def!(IntCurve, surfcur, "surfcur", "surf_int_cur"),
    def!(IntCurve, sweep_silh_int_cur, "sweep_silh_int_cur"),
    def!(IntCurve, sweep_lat_silh_int_cur, "sweep_lat_silh_int_cur"),
    def!(IntCurve, offsetintcur, "offsetintcur", "offset_int_cur"),
    def!(IntCurve, subsetintcur, "subsetintcur", "subset_int_cur"),
    def!(IntCurve, lawintcur, "lawintcur", "law_int_cur"),
    def!(ParCurve, exppc, "exppc", "exp_par_cur"),
    def!(ParCurve, imppc, "imppc", "imp_par_cur"),
    def!(ParCurve, lawpc, "lawpc", "law_par_cur"),
    def!(SplSur, compsplsur, "compsplsur", "comp_spl_sur"),
    def!(SplSur, cylsur, "cylsur", "cyl_spl_sur"),
    def!(SplSur, defm_spl_sur, "defm_spl_sur"),
    def!(SplSur, exactsur, "exactsur", "exact_spl_sur"),
    def!(SplSur, g2_blend_spl_sur, "g2_blend_spl_sur"),
    def!(
        SplSur,
        helixsplcirc,
        "helixsplcirc",
        "helixsplsur",
        "helix_spl_circ"
    ),
    def!(SplSur, helixsplline, "helixsplline", "helix_spl_line"),
    def!(SplSur, orthosur, "orthosur", "ortho_spl_sur"),
    def!(SplSur, pipesur, "pipesur", "pipe_spl_sur"),
    def!(SplSur, rbblnsur, "rbblnsur", "rb_blend_spl_sur"),
    def!(SplSur, rotsur, "rotsur", "rot_spl_sur"),
    def!(SplSur, ruledtapersur, "ruledtapersur", "ruled_tpr_spl_sur"),
    def!(
        SplSur,
        shadowtapersur,
        "shadowtapersur",
        "shadow_tpr_spl_sur"
    ),
    def!(SplSur, shadowtapersur, "swepttapersur", "swept_tpr_spl_sur"),
    def!(SplSur, tansur, "tansur", "tan_spl_sur"),
    def!(SplSur, tapersur, "tapersur", "taper_spl_sur"),
    def!(
        SplSur,
        sss_blend_spl_sur,
        "sss_blend_spl_sur",
        "three_surface_blend_spl_sur"
    ),
    def!(SplSur, sumsur, "sumsur", "sum_spl_sur"),
    def!(SplSur, sweep_lat_spl_sur, "sweep_lat_spl_sur"),
    def!(SplSur, sweep_silh_spl_sur, "sweep_silh_spl_sur"),
    def!(SplSur, t_spl_sur, "t_spl_sur"),
    def!(Other, t_spl_subtrans_object, "t_spl_subtrans_object"),
    def!(SplSur, tubesur, "tubesur", "tube_spl_sur"),
    def!(SplSur, lawsur, "lawsur", "law_spl_sur"),
    def!(SplSur, cl_loft_spl_sur, "cl_loft_spl_sur"),
    def!(SplSur, loft_spl_sur, "loft_spl_sur"),
    def!(SplSur, scaled_cloft_spl_sur, "scaled_cloft_spl_sur"),
    def!(SplSur, netsur, "netsur", "net_spl_sur"),
    def!(SplSur, offsur, "offsur", "off_spl_sur"),
    def!(SplSur, skinsur, "skinsur", "skin_spl_sur"),
    def!(SplSur, subsur, "subsur", "sub_spl_sur"),
    def!(Other, swp_2rail_path, "swp_2rail_path"),
    def!(Other, swp_law_path, "swp_law_path"),
    def!(Other, swp_normal_path, "swp_normal_path"),
    def!(Other, profile_manager, "profile_manager"),
    def!(Other, profile_draft_manager, "profile_draft_manager"),
    def!(SplSur, sweep_sur, "sweep_sur"),
    def!(SplSur, sweepsur, "sweepsur", "sweep_spl_sur"),
    def!(SplSur, var_blend, "crvcrvblndsur", "crv_crv_v_bl_spl_sur"),
    def!(SplSur, var_blend, "crvsrfblndsur", "crv_srf_v_bl_spl_sur"),
    def!(SplSur, var_blend, "sfcvfreeblndsur", "sfcv_free_bl_spl_sur"),
    def!(SplSur, var_blend, "srfsrfblndsur", "srf_srf_v_bl_spl_sur"),
    def!(SplSur, varblndsur, "varblndsur"),
    def!(SplSur, vertexblendsur, "vertexblendsur", "VBL_SURF"),
    def!(SplSur, offsetvbsur, "offsetvbsur", "VBL_OFFSURF"),
    def!(SplSur, npatch_spl_sur, "npatch_spl_sur"),
];

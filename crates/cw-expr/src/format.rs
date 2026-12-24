//! Rebuilt expression text (the units-manager standardization entry), unit text, numbers
//! joined to text, formatted values and the equation form of value inputs.

use core::fmt::Write as _;

use cw_units::{
    ComplexUnit, DisplaySettings, FormatOptions, SimpleUnit, UnitFactor,
    display::unit_display_symbol, format_value_in,
};

use crate::ast::{BinOp, NodeId, NodeKind, NumberForm, NumericDetails};
use crate::compile::{Expression, dimless};
use crate::error::ExprError;
use crate::policy;
use crate::vm::VariableValues;

// ---------------------------------------------------------------------------------------------
// Unit text
// ---------------------------------------------------------------------------------------------

/// Whether a simple unit is a named derived unit (newton, joule, pascal, hertz, …) rather than
/// a unit of one base quantity.
fn is_derived(unit: SimpleUnit) -> bool {
    let d = unit.quantity().dimensions();
    let nonzero: Vec<i32> = d.0.iter().copied().filter(|&p| p != 0).collect();
    !(nonzero.len() == 1 && nonzero[0] == 1)
}

fn write_factor_name(out: &mut String, f: &UnitFactor, power: i32, settings: &DisplaySettings) {
    if let Some(p) = f.prefix {
        out.push_str(if settings.display_abbreviated {
            p.short()
        } else {
            p.long()
        });
    }
    let symbol = settings
        .display_symbol
        .then(|| unit_display_symbol(f.unit))
        .flatten()
        .filter(|_| f.prefix.is_none());
    match symbol {
        Some(s) => out.push_str(s),
        None if settings.display_abbreviated => out.push_str(f.unit.abbreviation()),
        None => out.push_str(f.unit.name()),
    }
    if power != 1 {
        let _ = write!(out, "^{power}");
    }
}

/// One side of a unit: the entries in order, named derived units first, neighbouring copies of
/// the same unit merged into a power.
fn unit_side(factors: &[UnitFactor], numerator: bool) -> Vec<(UnitFactor, i32)> {
    let side = factors
        .iter()
        .filter(|f| (f.power > 0) == numerator && f.power != 0);
    let (derived, base): (Vec<&UnitFactor>, Vec<&UnitFactor>) =
        side.partition(|f| is_derived(f.unit));
    let mut out: Vec<(UnitFactor, i32)> = Vec::new();
    for f in derived.into_iter().chain(base) {
        let p = f.power.abs();
        match out.last_mut() {
            Some((g, q)) if g.unit == f.unit && g.prefix == f.prefix => *q += p,
            _ => out.push((*f, p)),
        }
    }
    out
}

/// Writes unit text from factors in written order (a negative power is in the denominator):
/// numerator entries separated by blanks, ` / ` and the denominator, several denominator entries
/// in parentheses, `/ s` when there is no numerator. A dimensionless unit writes nothing.
pub fn write_unit_factors(out: &mut String, factors: &[UnitFactor], settings: &DisplaySettings) {
    let mut u = ComplexUnit::UNITLESS;
    for f in factors {
        if u.push(*f).is_err() {
            break;
        }
    }
    if dimless(&u) {
        return;
    }
    let num = unit_side(factors, true);
    let den = unit_side(factors, false);
    for (i, (f, p)) in num.iter().enumerate() {
        if i > 0 {
            out.push(' ');
        }
        write_factor_name(out, f, *p, settings);
    }
    if den.is_empty() {
        return;
    }
    out.push_str(if num.is_empty() { "/ " } else { " / " });
    if den.len() > 1 {
        out.push('(');
    }
    for (i, (f, p)) in den.iter().enumerate() {
        if i > 0 {
            out.push(' ');
        }
        write_factor_name(out, f, *p, settings);
    }
    if den.len() > 1 {
        out.push(')');
    }
}

/// Writes the text of a unit (see [`write_unit_factors`]).
pub fn write_unit(out: &mut String, unit: &ComplexUnit, settings: &DisplaySettings) {
    write_unit_factors(out, unit.factors(), settings);
}

/// Writes a unit after a number: a blank and the unit text, nothing for a dimensionless unit.
pub fn write_unit_after_number(out: &mut String, unit: &ComplexUnit) {
    let mut t = String::new();
    write_unit(&mut t, unit, &DisplaySettings::default());
    if !t.is_empty() {
        out.push(' ');
        out.push_str(&t);
    }
}

/// Writes text as a quoted literal: tab as `\t`, line feed as `\n`, and the quote and the
/// escape character escaped.
pub fn write_text_literal(out: &mut String, s: &str) {
    out.push(policy::STANDARD_QUOTE);
    for c in s.chars() {
        match c {
            '\t' => out.push_str("\\t"),
            '\n' => out.push_str("\\n"),
            c if c == policy::STANDARD_QUOTE || c == policy::ESCAPE_CHAR => {
                out.push(policy::ESCAPE_CHAR);
                out.push(c);
            }
            c => out.push(c),
        }
    }
    out.push(policy::STANDARD_QUOTE);
}

// ---------------------------------------------------------------------------------------------
// Numbers joined to text
// ---------------------------------------------------------------------------------------------

/// Writes a number joined to text: the value in its own unit, 3 decimals (1 for degrees),
/// trailing zeros trimmed, a full stop, and the abbreviated unit after a blank. Scientific form
/// (3 decimals, `E` and a signed exponent of at least two digits) is used from 2147483646, and
/// above 99999.99999 or below 0.0001 (when above 1e-10).
pub fn write_concatenated_number(out: &mut String, internal: f64, unit: &ComplexUnit) {
    let v = unit.from_internal(internal);
    let a = v.abs();
    let degree = unit
        .as_simple()
        .is_some_and(|f| f.unit == SimpleUnit::Degree && f.prefix.is_none());
    let precision: i32 = if degree { 1 } else { 3 };
    if a >= 2_147_483_646.0 || (a > 1e-10 && (a > 99_999.999_99 || a < 0.0001)) {
        write_scientific(out, v, 3);
    } else {
        let mut whole = a.trunc();
        let scale = 10f64.powi(precision);
        let mut digits = ((a - whole + 1e-8) * scale).round();
        if digits >= scale {
            whole += 1.0;
            digits -= scale;
        }
        let mut text = format!("{whole:.0}");
        if digits > 0.0 {
            let mut d = format!("{:0width$.0}", digits, width = precision as usize);
            while d.ends_with('0') {
                d.pop();
            }
            text.push('.');
            text.push_str(&d);
        }
        if v < 0.0 && text.bytes().any(|b| (b'1'..=b'9').contains(&b)) {
            out.push('-');
        }
        out.push_str(&text);
    }
    let mut t = String::new();
    write_unit(&mut t, unit, &DisplaySettings::default());
    if !t.is_empty() {
        out.push(' ');
        out.push_str(&t);
    }
}

/// Writes `v` in scientific form with `decimals` mantissa decimals: `1.235E+05`.
fn write_scientific(out: &mut String, v: f64, decimals: usize) {
    let s = format!("{v:.decimals$e}");
    let (mantissa, exp) = s.split_once('e').unwrap_or((&s, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let _ = write!(
        out,
        "{mantissa}E{}{:02}",
        if exp < 0 { '-' } else { '+' },
        exp.unsigned_abs()
    );
}

// ---------------------------------------------------------------------------------------------
// Rebuilt text
// ---------------------------------------------------------------------------------------------

/// Writes a fixed-point number with exactly `decimals` decimals and the decimal mark of the
/// settings.
fn write_fixed(out: &mut String, v: f64, decimals: usize, settings: &DisplaySettings) {
    let start = out.len();
    let _ = write!(out, "{v:.decimals$}");
    if !settings.decimal_point_is_full_stop
        && let Some(dot) = out[start..].find('.').map(|i| start + i)
    {
        out.replace_range(dot..=dot, ",");
    }
}

fn reduce(mut n: u64, mut d: u64) -> (u64, u64) {
    while n > 0 && n.is_multiple_of(2) && d.is_multiple_of(2) {
        n /= 2;
        d /= 2;
    }
    (n, d)
}

/// Writes a number literal in its written form.
fn write_literal_number(
    out: &mut String,
    value: f64,
    negative: bool,
    details: &NumericDetails,
    settings: &DisplaySettings,
) {
    if negative {
        out.push('-');
    }
    match details.form {
        NumberForm::Decimal { exponent: Some(e) } => {
            let mantissa = value / 10f64.powi(e);
            let p = details.precision as usize;
            let s = format!("{mantissa:.p$}");
            let _ = write!(
                out,
                "{s}E{}{:02}",
                if e < 0 { '-' } else { '+' },
                e.unsigned_abs()
            );
        }
        NumberForm::Decimal { exponent: None } => {
            write_fixed(out, value, details.precision as usize, settings);
        }
        NumberForm::Fraction {
            whole,
            numerator,
            denominator,
        } => {
            if let Some(w) = whole {
                let _ = write!(out, "{w} ");
            }
            let _ = write!(out, "{numerator}/{denominator}");
        }
        NumberForm::FeetInches { .. } => {
            let den = 1u64 << details.precision.min(16);
            let units = (value * 12.0 * den as f64).round().max(0.0) as u64;
            let per_foot = 12 * den;
            let (feet, rest) = (units / per_foot, units % per_foot);
            let (inches, frac) = (rest / den, rest % den);
            let _ = write!(out, "{feet}'-");
            if frac == 0 || inches > 0 {
                let _ = write!(out, "{inches}");
            }
            if frac > 0 {
                // The blank before the fraction stays when there are no whole inches:
                // `0'- 3/4"`.
                let (n, d) = reduce(frac, den);
                out.push(' ');
                let _ = write!(out, "{n}/{d}");
            }
            out.push('"');
        }
        NumberForm::Inches => {
            let _ = write!(out, "{value:.0}\"");
        }
        NumberForm::DegreesMinutesSeconds {
            degrees,
            minutes,
            seconds,
        } => {
            let _ = write!(out, "{degrees}");
            let f = UnitFactor {
                unit: SimpleUnit::Degree,
                prefix: None,
                power: 1,
                spelling: cw_units::Spelling::Symbol,
            };
            write_factor_name(out, &f, 1, settings);
            let _ = write!(out, " {minutes}'");
            if let Some(s) = seconds {
                out.push(' ');
                write_fixed(
                    out,
                    s,
                    usize::from(details.precision.saturating_sub(2)),
                    settings,
                );
                out.push('"');
            }
        }
    }
}

impl Expression {
    /// Appends the rebuilt (standardized) text with the default display settings.
    pub fn write_standardized(&self, out: &mut String) {
        self.write_standardized_with(out, &DisplaySettings::default());
    }

    /// Appends the rebuilt text: literals in their written form (typed decimals kept, an
    /// exponent as `E+03`), units as abbreviations, one blank around binary operators, typed
    /// parentheses as `( x )`, calls as `name(a; b)`. A unitless literal that takes a unit
    /// (from the expected unit, a sibling or a trigonometric argument) is written with it,
    /// pushed through `+`, `-`, unary minus and parentheses; any other unitless node that takes
    /// a unit is written `( text ) * 1 unit`. The decimal mark and unit symbols follow the
    /// settings.
    pub fn write_standardized_with(&self, out: &mut String, settings: &DisplaySettings) {
        self.write_node(out, self.ast.root, None, settings);
    }

    /// Appends the rebuilt text of one node (default settings).
    pub(crate) fn write_node_standardized(&self, out: &mut String, id: NodeId) {
        self.write_node(out, id, None, &DisplaySettings::default());
    }

    /// The rebuilt text (see [`Expression::write_standardized_with`]).
    #[must_use]
    pub fn standardized(&self) -> String {
        let mut s = String::with_capacity(self.ast.source.len() + 8);
        self.write_standardized(&mut s);
        s
    }

    fn write_node(
        &self,
        out: &mut String,
        id: NodeId,
        pushed: Option<ComplexUnit>,
        settings: &DisplaySettings,
    ) {
        let ann = &self.ann[id as usize];
        // A boolean literal read in the expected unit is still written as itself; one given a
        // unit by the operator around it is wrapped like any other node.
        if pushed.is_none() && matches!(self.ast.node(id).kind, NodeKind::Bool(_)) {
            self.write_plain(out, id, settings);
            return;
        }
        if let Some(u) = ann.adopt.clone().or(pushed) {
            self.write_with_unit(out, id, u, settings);
        } else {
            self.write_plain(out, id, settings);
        }
    }

    /// Writes a unitless node that is read in `u`.
    fn write_with_unit(
        &self,
        out: &mut String,
        id: NodeId,
        u: ComplexUnit,
        settings: &DisplaySettings,
    ) {
        match &self.ast.node(id).kind {
            NodeKind::Number {
                value,
                negative,
                unit: None,
                lent_unit: None,
                details,
                ..
            } => {
                write_literal_number(out, *value, *negative, details, settings);
                let mut t = String::new();
                write_unit(&mut t, &u, settings);
                if !t.is_empty() {
                    out.push(' ');
                    out.push_str(&t);
                }
            }
            NodeKind::Neg(a) => {
                out.push('-');
                self.write_node(out, *a, Some(u), settings);
            }
            NodeKind::Paren(a) => {
                out.push_str("( ");
                self.write_node(out, *a, Some(u), settings);
                out.push_str(" )");
            }
            NodeKind::Binary {
                op: op @ (BinOp::Add | BinOp::Sub),
                lhs,
                rhs,
            } => {
                self.write_node(out, *lhs, Some(u.clone()), settings);
                let _ = write!(out, " {} ", op.symbol());
                self.write_node(out, *rhs, Some(u), settings);
            }
            NodeKind::Binary {
                op:
                    op @ (BinOp::Gt
                    | BinOp::Lt
                    | BinOp::Ge
                    | BinOp::Le
                    | BinOp::Eq
                    | BinOp::Ne
                    | BinOp::And
                    | BinOp::Or),
                lhs,
                rhs,
            } => {
                // The unit reaches the unitless operands of a comparison or a logical operator
                // too, and the result is then read in it.
                out.push_str("( ");
                self.write_operand(out, *lhs, u.clone(), settings);
                let _ = write!(out, " {} ", op.symbol());
                self.write_operand(out, *rhs, u.clone(), settings);
                out.push_str(" ) * 1 ");
                write_unit(out, &u, settings);
            }
            _ => {
                out.push_str("( ");
                self.write_plain(out, id, settings);
                out.push_str(" ) * 1 ");
                write_unit(out, &u, settings);
            }
        }
    }

    /// Writes an operand of a comparison or logical operator read in `u`: with `u` when it is
    /// unitless, as itself otherwise.
    fn write_operand(
        &self,
        out: &mut String,
        id: NodeId,
        u: ComplexUnit,
        settings: &DisplaySettings,
    ) {
        let pushed = dimless(&self.ann[id as usize].ty.unit()).then_some(u);
        self.write_node(out, id, pushed, settings);
    }

    fn write_plain(&self, out: &mut String, id: NodeId, settings: &DisplaySettings) {
        match &self.ast.node(id).kind {
            NodeKind::Number {
                value,
                negative,
                unit_factors,
                details,
                lent_unit,
                unit,
            } => {
                write_literal_number(out, *value, *negative, details, settings);
                let special = !matches!(details.form, NumberForm::Decimal { .. });
                if let Some((a, b)) = lent_unit {
                    out.push(' ');
                    out.push_str(&self.ast.source()[*a as usize..*b as usize]);
                } else if !special && unit.is_some() {
                    let mut t = String::new();
                    write_unit_factors(&mut t, unit_factors, settings);
                    if !t.is_empty() {
                        out.push(' ');
                        out.push_str(&t);
                    }
                } else if special
                    && matches!(details.form, NumberForm::Fraction { .. })
                    && unit.is_some()
                {
                    out.push('"');
                }
            }
            NodeKind::Constant(c) => out.push_str(c.name()),
            NodeKind::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
            NodeKind::Text(s) => write_text_literal(out, s),
            NodeKind::Name => out.push_str(self.ast.text(id)),
            NodeKind::Unit { factors, .. } => write_unit_factors(out, factors, settings),
            NodeKind::Neg(a) => {
                out.push('-');
                self.write_node(out, *a, None, settings);
            }
            NodeKind::Paren(a) => {
                out.push_str("( ");
                self.write_node(out, *a, None, settings);
                out.push_str(" )");
            }
            NodeKind::Binary { op, lhs, rhs } => {
                self.write_node(out, *lhs, None, settings);
                let _ = write!(out, " {} ", op.symbol());
                self.write_node(out, *rhs, None, settings);
            }
            NodeKind::Call { func, .. } => {
                out.push_str(func.name());
                out.push('(');
                for (i, &a) in self.ast.call_args(id).iter().enumerate() {
                    if i > 0 {
                        out.push_str(policy::STANDARD_ARG_SEPARATOR);
                    }
                    self.write_node(out, a, None, settings);
                }
                out.push(')');
            }
        }
    }

    /// Evaluates and appends the value formatted in the result's unit with the display
    /// settings (`formattedValue`). Text results are appended as they are; booleans as `true`
    /// or `false`.
    ///
    /// # Errors
    /// Evaluation errors.
    pub fn write_formatted_value<V: VariableValues + ?Sized>(
        &self,
        vars: &V,
        settings: &DisplaySettings,
        out: &mut String,
    ) -> Result<(), ExprError> {
        match self.evaluate_value(vars)? {
            crate::Value::Text(s) => out.push_str(&s),
            crate::Value::Boolean(b) => out.push_str(if b { "true" } else { "false" }),
            crate::Value::Number(v) => {
                let unit = self.unit().unwrap_or(ComplexUnit::UNITLESS);
                format_value_in(v, &unit, &FormatOptions::default(), settings, out);
            }
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------------
// Equation form
// ---------------------------------------------------------------------------------------------

/// What the equation form keeps as names.
pub struct EquationContext<'a> {
    /// Parameters written as their value even when driven.
    pub fixed: &'a [&'a str],
    /// Kept parameters written negated, `(-name)`.
    pub negated: &'a [&'a str],
    /// Whether a constant standing alone is written as its value (else by name).
    pub constants_as_values: bool,
    /// Whether a negative value is written in parentheses.
    pub parenthesize_negatives: bool,
    /// Whether a parameter, or one it references, is driven.
    pub driven: &'a dyn Fn(&str) -> bool,
}

impl core::fmt::Debug for EquationContext<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("EquationContext")
            .field("fixed", &self.fixed)
            .field("negated", &self.negated)
            .field("constants_as_values", &self.constants_as_values)
            .field("parenthesize_negatives", &self.parenthesize_negatives)
            .finish_non_exhaustive()
    }
}

/// Writes an internal value with 12 significant digits, at least one decimal, trailing zeros
/// trimmed.
fn write_equation_value(out: &mut String, v: f64, parenthesize: bool) {
    let rounded: f64 = format!("{v:.11e}").parse().unwrap_or(v);
    let mut s = format!("{rounded}");
    if !s.contains('.') && !s.contains("inf") && !s.contains("NaN") {
        s.push_str(".0");
    }
    if parenthesize && rounded < 0.0 {
        let _ = write!(out, "({s})");
    } else {
        out.push_str(&s);
    }
}

impl Expression {
    /// The equation form of the expression used by value inputs: kept parameters (driven, not
    /// fixed) by name, every sub-expression without one as its internal value (no unit; empty
    /// text when it does not evaluate).
    #[must_use]
    pub fn construct_equation<V: VariableValues + ?Sized>(
        &self,
        vars: &V,
        ctx: &EquationContext<'_>,
    ) -> String {
        let mut out = String::new();
        self.write_equation(&mut out, self.ast.root, vars, ctx);
        out
    }

    fn kept(&self, id: NodeId, ctx: &EquationContext<'_>) -> bool {
        let name = self.ast.text(id);
        self.ann[id as usize].var.is_some() && !ctx.fixed.contains(&name) && (ctx.driven)(name)
    }

    fn has_kept(&self, id: NodeId, ctx: &EquationContext<'_>) -> bool {
        match &self.ast.node(id).kind {
            NodeKind::Name => self.kept(id, ctx),
            NodeKind::Neg(a) | NodeKind::Paren(a) => self.has_kept(*a, ctx),
            NodeKind::Binary { lhs, rhs, .. } => {
                self.has_kept(*lhs, ctx) || self.has_kept(*rhs, ctx)
            }
            NodeKind::Call { .. } => self
                .ast
                .call_args(id)
                .iter()
                .any(|&a| self.has_kept(a, ctx)),
            _ => false,
        }
    }

    fn write_equation<V: VariableValues + ?Sized>(
        &self,
        out: &mut String,
        id: NodeId,
        vars: &V,
        ctx: &EquationContext<'_>,
    ) {
        if !self.has_kept(id, ctx) {
            if let NodeKind::Constant(c) = self.ast.node(id).kind
                && !ctx.constants_as_values
            {
                out.push_str(c.name());
                return;
            }
            let walker = crate::eval::Walker::new(self, vars);
            if let Ok(v) = walker.eval(id) {
                let x = match v {
                    crate::eval::Val::Num(x) => x,
                    crate::eval::Val::Bool(b) => crate::vm::from_bool(b),
                    crate::eval::Val::Text(_) => return,
                };
                write_equation_value(out, x, ctx.parenthesize_negatives);
            }
            return;
        }
        match &self.ast.node(id).kind {
            NodeKind::Name => {
                let name = self.ast.text(id);
                if ctx.negated.contains(&name) {
                    let _ = write!(out, "(-{name})");
                } else {
                    out.push_str(name);
                }
            }
            NodeKind::Neg(a) => {
                out.push('-');
                self.write_equation(out, *a, vars, ctx);
            }
            NodeKind::Paren(a) => {
                out.push_str("( ");
                self.write_equation(out, *a, vars, ctx);
                out.push_str(" )");
            }
            NodeKind::Binary { op, lhs, rhs } => {
                self.write_equation(out, *lhs, vars, ctx);
                let _ = write!(out, " {} ", op.symbol());
                self.write_equation(out, *rhs, vars, ctx);
            }
            NodeKind::Call { func, .. } => {
                out.push_str(func.name());
                out.push('(');
                for (i, &a) in self.ast.call_args(id).iter().enumerate() {
                    if i > 0 {
                        out.push_str(policy::STANDARD_ARG_SEPARATOR);
                    }
                    self.write_equation(out, a, vars, ctx);
                }
                out.push(')');
            }
            _ => {}
        }
    }
}

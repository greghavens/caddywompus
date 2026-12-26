//! Compilation: name resolution, type and unit checking with implicit units, and bytecode.
//!
//! Unit rules:
//!
//! * `+`, `-`, `max`, `min` and the two branches of `if` need dimensionally equivalent
//!   operands. When exactly one side is unitless, that side (a literal or a whole
//!   sub-expression, read once as a whole) takes: its own default unit when that already has
//!   the other side's dimension, else the expected unit when it has, else the unit system's
//!   unit of that dimension (a default unit, or one built from the base defaults); with no
//!   such unit (no unit system, as in the units manager's calls) the units do not evaluate. A
//!   unitless parameter never takes a unit. The result has the left operand's unit.
//! * The comparisons, `and` and `or` never check dimensions; a unitless side takes the other
//!   side's unit by the same steps, except that the last step uses the other side's exact
//!   unit. A comparison's unit is the left unit over the right one.
//! * `%` needs dimensionally equivalent operands and adopts nothing; the result has the left
//!   unit. `*` and `/` combine units (a boolean is a unitless 0 or 1 for `*`).
//! * `^`, `pow` and `sqrt` raise a unit to a whole power or take an exact whole root of it,
//!   judged on the exponent's value when the expression is compiled.
//! * The forward trigonometric functions read a unitless argument in the trigonometric argument
//!   unit; the inverse ones act on the raw internal value and return radians.
//! * A bare number's own default unit is the expected unit (inside a function argument other
//!   than a forward trigonometric one, and in an exponent, it is the empty unit).
//! * A unitless result is read once in a dimensioned expected unit, unless it is a bare
//!   unitless parameter.

use cw_units::{ComplexUnit, Dimensions, UnitContext, UnitFactor};

use crate::ast::{Ast, BinOp, NodeId, NodeKind};
use crate::error::{ErrorKind, ExprError};
use crate::functions::Function;
use crate::parser::{Lookup, ParseOptions, parse_with};
use crate::policy;
use crate::vm::{self, Cmp, F1, Op, Rounding, VariableValues};

/// The unit an expression is expected to have.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Expected {
    /// A unit (present). A unitless result is read in it; any other result must be
    /// dimensionally equivalent to it. The unitless unit (present but empty) accepts only
    /// unitless results.
    Unit(ComplexUnit),
    /// Internal units of whatever dimension the expression has: no expected unit, and a text
    /// result is refused.
    Internal,
    /// A text result (a text parameter).
    Text,
    /// Any result, with no expected unit.
    Any,
    /// A unit for a numeric result, as [`Expected::Unit`], while a text result is accepted as
    /// it is (the units-manager standardization reads text with any units).
    UnitOrText(ComplexUnit),
}

impl Expected {
    /// The expected unit, when one is present.
    #[must_use]
    pub fn unit(&self) -> Option<ComplexUnit> {
        match self {
            Expected::Unit(u) | Expected::UnitOrText(u) => Some(u.clone()),
            _ => None,
        }
    }
}

/// The kind of a variable.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum VariableKind {
    /// A number with a unit (the unitless unit for a unitless parameter).
    Number(ComplexUnit),
    /// A text value.
    Text,
}

/// A variable (parameter) as seen by the compiler.
#[derive(Debug, Clone, PartialEq)]
pub struct Variable {
    /// Id passed to [`VariableValues`] at evaluation time.
    pub id: u32,
    /// Number with unit, or text.
    pub kind: VariableKind,
    /// Whether the variable is driven by a configuration table.
    pub configured: bool,
    /// The current value in internal units, when known. Needed only when the variable is in
    /// the exponent of a dimensioned value (the resulting unit depends on it).
    pub value: Option<f64>,
}

/// Name lookup for the compiler.
pub trait VariableResolver {
    /// The variable with this exact name, if any.
    fn resolve(&self, name: &str) -> Option<Variable>;
}

/// A scope with no variables.
#[derive(Debug, Clone, Copy, Default)]
pub struct NoVariables;

impl VariableResolver for NoVariables {
    fn resolve(&self, _name: &str) -> Option<Variable> {
        None
    }
}

impl VariableValues for NoVariables {
    fn number(&self, _id: u32) -> f64 {
        f64::NAN
    }
}

/// Options of a compilation.
#[derive(Debug, Clone, PartialEq)]
pub struct CompileOptions<'a> {
    /// Units of the document: the angle unit for trigonometric arguments and the default unit
    /// of each dimension, among others.
    pub context: UnitContext,
    /// The expected result.
    pub expected: Expected,
    /// The name of the parameter that owns the expression: a reference to it is
    /// [`ErrorKind::SameVariableUsed`].
    pub self_name: Option<&'a str>,
    /// Whether configured variables may be referenced; when false a reference is
    /// [`ErrorKind::ConfiguredVariableUsed`] (checked after a successful parse).
    pub allow_configured: bool,
    /// The expression-language version (see [`policy::CURRENT_VERSION`]).
    pub version: u32,
    /// Lengths are displayed as fractions: a lone `N/D` is one number.
    pub fractional_lengths: bool,
}

impl Default for CompileOptions<'_> {
    fn default() -> Self {
        Self {
            context: UnitContext::default(),
            expected: Expected::Any,
            self_name: None,
            allow_configured: true,
            version: policy::CURRENT_VERSION,
            fractional_lengths: false,
        }
    }
}

impl<'a> CompileOptions<'a> {
    /// Options with the given expected result and the default context.
    #[must_use]
    pub fn expecting(expected: Expected) -> Self {
        Self {
            expected,
            ..Self::default()
        }
    }

    /// Sets the unit context.
    #[must_use]
    pub fn with_context(mut self, context: UnitContext) -> Self {
        self.context = context;
        self
    }

    /// Sets the owning parameter's name.
    #[must_use]
    pub fn with_self_name(mut self, name: &'a str) -> Self {
        self.self_name = Some(name);
        self
    }

    /// Sets the expression-language version.
    #[must_use]
    pub fn with_version(mut self, version: u32) -> Self {
        self.version = version;
        self
    }

    /// The parse options these compile options imply.
    #[must_use]
    pub fn parse_options(&self) -> ParseOptions {
        ParseOptions {
            version: self.version,
            fractional_lengths: self.fractional_lengths,
        }
    }
}

/// The type of an expression's result.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ResultType {
    /// A number in internal units of this unit's dimension (the unitless unit for a
    /// dimensionless result).
    Number(ComplexUnit),
    /// A boolean (evaluates to 1 or 0).
    Boolean,
    /// Text.
    Text,
}

/// A variable referenced by an expression.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VariableRef {
    /// The variable's id.
    pub id: u32,
    /// The name as written.
    pub name: Box<str>,
}

/// The type of a node: a number or boolean with its unit, or text.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Ty {
    Num(ComplexUnit),
    Bool(ComplexUnit),
    Text,
}

impl Ty {
    pub(crate) fn unit(&self) -> ComplexUnit {
        match self {
            Ty::Num(u) | Ty::Bool(u) => u.clone(),
            Ty::Text => ComplexUnit::UNITLESS,
        }
    }
}

/// Per-node results of compilation.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Ann {
    pub ty: Ty,
    /// Unit of a number literal: written after it, or lent by a parameter.
    pub literal_unit: Option<ComplexUnit>,
    /// A unitless node read once in this unit (taken from a sibling, the expected unit or the
    /// trigonometric argument unit).
    pub adopt: Option<ComplexUnit>,
    /// Variable id of a name that is a parameter.
    pub var: Option<u32>,
    /// The evaluation of this node fails with this kind (a value of the wrong type).
    pub fail: Option<ErrorKind>,
}

const UNTYPED: Ann = Ann {
    ty: Ty::Text,
    literal_unit: None,
    adopt: None,
    var: None,
    fail: None,
};

impl Ann {
    /// The internal value of a number literal written as `v` (sign included), before any
    /// adopted unit.
    #[inline]
    pub(crate) fn literal_value(&self, v: f64) -> f64 {
        match self.literal_unit {
            Some(ref u) => u.to_internal(v),
            None => v,
        }
    }
}

/// A compiled expression: the syntax tree, per-node types and units, and (for numeric and
/// boolean expressions without text) a bytecode program that evaluates without allocation.
#[derive(Debug, Clone, PartialEq)]
pub struct Expression {
    pub(crate) ast: Ast,
    pub(crate) ann: Vec<Ann>,
    pub(crate) result: ResultType,
    pub(crate) code: Vec<Op>,
    pub(crate) max_stack: usize,
    pub(crate) tree_walk: bool,
    pub(crate) variables: Vec<VariableRef>,
    pub(crate) has_random: bool,
    pub(crate) context: UnitContext,
    pub(crate) version: u32,
}

#[inline]
pub(crate) fn dimless(u: &ComplexUnit) -> bool {
    u.dimensions().is_none()
}

/// The unit raised to a real exponent: a whole exponent repeats the unit (inverting it when
/// negative; 0 gives no unit), otherwise one over the exponent must be exactly a whole number
/// `k` and each unit, prefix included, must come in a multiple of `|k|` copies on its side
/// (the copies need not be next to each other); the root is inverted for a negative `k`. A
/// unitless or dimensionless base is kept as it is. `None` when no unit results.
pub(crate) fn unit_pow(u: &ComplexUnit, e: f64) -> Option<ComplexUnit> {
    if dimless(u) {
        return Some(u.clone());
    }
    if e.fract() == 0.0 {
        // The unit multiplied in |e| times, inverted for a negative power: `(m s)^2` is
        // `m s m s`.
        if e.abs() > f64::from(i32::MAX) {
            return None;
        }
        if u.factors().len() == 1 {
            // One factor merges with itself each time: its power times |e|.
            let mut r = u.clone();
            r.powi(e as i32).ok()?;
            return Some(r);
        }
        let mut r = ComplexUnit::UNITLESS;
        for _ in 0..e.abs() as i32 {
            r.multiply_by(u).ok()?;
        }
        if e < 0.0 {
            r.invert();
        }
        return Some(r);
    }
    let k = 1.0 / e;
    if k.fract() != 0.0 || k.abs() > f64::from(i32::MAX) || !k.is_finite() {
        return None;
    }
    let k = k as i32;
    // Each side is a list of unit copies in order; every copy keeps itself and takes away the
    // next |k| - 1 equal copies anywhere after it, so `sqrt(m s m s)` is `m s`. Too few copies
    // left of any unit means no root.
    let root_of = |side: &mut Vec<UnitFactor>| -> Option<()> {
        let mut i = 0;
        while i < side.len() {
            let mut need = k.unsigned_abs() - 1;
            let mut j = i + 1;
            while need > 0 && j < side.len() {
                if (side[j].unit, side[j].prefix) == (side[i].unit, side[i].prefix) {
                    side.remove(j);
                    need -= 1;
                } else {
                    j += 1;
                }
            }
            if need > 0 {
                return None;
            }
            i += 1;
        }
        Some(())
    };
    let copies = |num: bool| -> Vec<UnitFactor> {
        u.factors()
            .iter()
            .filter(|f| (f.power > 0) == num)
            .flat_map(|f| {
                std::iter::repeat_n(
                    UnitFactor {
                        power: f.power.signum(),
                        ..*f
                    },
                    f.power.unsigned_abs() as usize,
                )
            })
            .collect()
    };
    let mut num = copies(true);
    let mut den = copies(false);
    root_of(&mut num)?;
    root_of(&mut den)?;
    let mut out = ComplexUnit::UNITLESS;
    for f in num.into_iter().chain(den) {
        out.push(f).ok()?;
    }
    if k < 0 {
        out.invert();
    }
    Some(out)
}

/// A unit of the given dimensions built from the context's default unit of each base quantity
/// (`m / s^2` in a metre document). `None` when a base quantity has no default unit.
pub(crate) fn unit_from_base_defaults(dims: &Dimensions, ctx: &UnitContext) -> Option<ComplexUnit> {
    if !ctx.has_system {
        return None;
    }
    let bases = [
        (Dimensions::LENGTH, ctx.length.clone()),
        (Dimensions::MASS, ctx.mass.clone()),
        (Dimensions::TIME, ctx.time.clone()),
        (Dimensions::ANGLE, ctx.angle.clone()),
        (Dimensions::TEMPERATURE, ctx.temperature.clone()),
    ];
    let mut out = ComplexUnit::UNITLESS;
    for (i, &p) in dims.0.iter().enumerate() {
        if p == 0 {
            continue;
        }
        let (_, base) = bases.iter().find(|(b, _)| *b == i)?;
        let f = base.as_simple()?;
        out.push(UnitFactor { power: p, ..*f }).ok()?;
    }
    Some(out)
}

/// How a unitless side takes a unit from a dimensioned sibling.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Sibling {
    /// `+`, `-`, `max`, `min`, the branches of `if`: dimensions must agree; the last step is
    /// the document unit; a unitless parameter refuses (an error).
    Additive,
    /// Comparisons, `and`, `or`: no dimension check; the last step is the sibling's unit; a
    /// unitless parameter keeps no unit.
    Compare,
}

struct Compiler<'a, R: VariableResolver + ?Sized> {
    ast: &'a Ast,
    ann: Vec<Ann>,
    opts: &'a CompileOptions<'a>,
    resolver: &'a R,
    variables: Vec<VariableRef>,
    /// Ids in `variables`, for de-duplication in constant time.
    seen_variables: std::collections::HashSet<u32>,
    known_values: Vec<(u32, f64)>,
    has_text: bool,
    has_random: bool,
    code: Vec<Op>,
    depth: usize,
    max_depth: usize,
}

impl<R: VariableResolver + ?Sized> Compiler<'_, R> {
    fn err(&self, kind: ErrorKind) -> ExprError {
        ExprError::new(kind)
    }

    fn ty(&self, id: NodeId) -> Ty {
        self.ann[id as usize].ty.clone()
    }

    fn set_ty(&mut self, id: NodeId, ty: Ty) -> Ty {
        self.ann[id as usize].ty = ty.clone();
        ty
    }

    fn fail_at(&mut self, id: NodeId, kind: ErrorKind) {
        if self.ann[id as usize].fail.is_none() {
            self.ann[id as usize].fail = Some(kind);
        }
    }

    /// Whether the node is a reference to a unitless parameter standing alone.
    fn is_unitless_parameter(&self, id: NodeId) -> bool {
        matches!(self.ast.node(id).kind, NodeKind::Name)
            && self.ann[id as usize].var.is_some()
            && matches!(self.ty(id), Ty::Num(u) if dimless(&u))
    }

    /// Reads a unitless node once in `u`.
    fn adopt(&mut self, id: NodeId, u: ComplexUnit) {
        self.ann[id as usize].adopt = Some(u.clone());
        let ty = match self.ty(id) {
            Ty::Bool(_) => Ty::Bool(u),
            _ => Ty::Num(u),
        };
        self.set_ty(id, ty);
    }

    /// The sibling rule for two operands; returns the left operand's unit afterwards.
    fn sibling(
        &mut self,
        a: NodeId,
        b: NodeId,
        def: Option<ComplexUnit>,
        mode: Sibling,
    ) -> Result<ComplexUnit, ExprError> {
        let (ua, ub) = (self.ty(a).unit(), self.ty(b).unit());
        let (da, db) = (dimless(&ua), dimless(&ub));
        if da == db {
            if !da && mode == Sibling::Additive && !ua.is_dimensionally_equivalent(&ub) {
                return Err(self.err(ErrorKind::UnitsDontEval));
            }
            return Ok(ua);
        }
        let (x, other) = if da { (a, ub) } else { (b, ua.clone()) };
        if matches!(self.ty(x), Ty::Bool(_)) {
            return Ok(ua);
        }
        if self.is_unitless_parameter(x) {
            return match mode {
                Sibling::Additive => Err(self.err(ErrorKind::UnitsDontEval)),
                Sibling::Compare => Ok(ua),
            };
        }
        let dims = other.dimensions();
        let expected = self.opts.expected.unit();
        let unit = if let Some(own) = def.filter(|u| u.dimensions() == dims) {
            own
        } else if let Some(e) = expected.filter(|u| u.dimensions() == dims) {
            e
        } else {
            match mode {
                Sibling::Additive => self
                    .opts
                    .context
                    .default_for(&dims)
                    .or_else(|| unit_from_base_defaults(&dims, &self.opts.context))
                    .ok_or_else(|| self.err(ErrorKind::UnitsDontEval))?,
                Sibling::Compare => other,
            }
        };
        self.adopt(x, unit);
        Ok(self.ty(a).unit())
    }

    fn resolve_name(&mut self, id: NodeId) -> Result<Ty, ExprError> {
        let name = self.ast.text(id);
        let v = self
            .resolver
            .resolve(name)
            .ok_or_else(|| ExprError::named(ErrorKind::InvalidVariable, name))?;
        if v.configured && !self.opts.allow_configured {
            return Err(ExprError::named(ErrorKind::ConfiguredVariableUsed, name));
        }
        self.ann[id as usize].var = Some(v.id);
        if self.seen_variables.insert(v.id) {
            self.variables.push(VariableRef {
                id: v.id,
                name: name.into(),
            });
            if let Some(val) = v.value {
                self.known_values.push((v.id, val));
            }
        }
        Ok(match v.kind {
            VariableKind::Number(unit) => Ty::Num(unit),
            VariableKind::Text => {
                self.has_text = true;
                Ty::Text
            }
        })
    }

    /// The unit a parameter written right after a number lends to it (versions 0 to 2): the
    /// parameter must have one simple unit.
    fn lent_unit(&mut self, span: (u32, u32)) -> Result<ComplexUnit, ExprError> {
        let name = &self.ast.source()[span.0 as usize..span.1 as usize];
        let fail = || {
            ExprError::at(
                ErrorKind::FailedToParse,
                crate::lexer::utf16_index(self.ast.source(), span.0 as usize),
            )
        };
        match self.resolver.resolve(name) {
            Some(Variable {
                kind: VariableKind::Number(u),
                ..
            }) if u.is_simple_unit() => Ok(u),
            _ => Err(fail()),
        }
    }

    /// The value of an exponent at compile time (constants, or variables with known values).
    fn exponent_value(&self, id: NodeId) -> Option<f64> {
        if self.contains_random(id) {
            return None;
        }
        let known = KnownValues(&self.known_values);
        let ev = crate::eval::Walker {
            ast: self.ast,
            ann: &self.ann,
            vars: &known,
            version: self.opts.version,
        };
        match ev.eval(id) {
            Ok(crate::eval::Val::Num(v)) => Some(v),
            _ => None,
        }
    }

    fn contains_random(&self, id: NodeId) -> bool {
        match &self.ast.node(id).kind {
            NodeKind::Neg(a) | NodeKind::Paren(a) => self.contains_random(*a),
            NodeKind::Binary { lhs, rhs, .. } => {
                self.contains_random(*lhs) || self.contains_random(*rhs)
            }
            NodeKind::Call { func, .. } => {
                *func == Function::Random
                    || self
                        .ast
                        .call_args(id)
                        .iter()
                        .any(|&a| self.contains_random(a))
            }
            _ => false,
        }
    }

    /// `base ^ exp`: numbers only; the exponent unitless; the unit by [`unit_pow`].
    fn power(&mut self, base: NodeId, exp: NodeId) -> Result<Ty, ExprError> {
        let (Ty::Num(ub), Ty::Num(ue)) = (self.ty(base), self.ty(exp)) else {
            return Err(self.err(ErrorKind::UnitsDontEval));
        };
        if !dimless(&ue) {
            return Err(self.err(ErrorKind::UnitsDontEval));
        }
        if dimless(&ub) {
            return Ok(Ty::Num(ub));
        }
        let n = self
            .exponent_value(exp)
            .ok_or_else(|| self.err(ErrorKind::UnitsDontEval))?;
        let unit = unit_pow(&ub, n).ok_or_else(|| self.err(ErrorKind::UnitsDontEval))?;
        Ok(Ty::Num(unit))
    }

    fn infer(&mut self, id: NodeId, def: Option<ComplexUnit>) -> Result<Ty, ExprError> {
        let ty = self.infer_inner(id, def)?;
        Ok(self.set_ty(id, ty))
    }

    /// A numeric operand: text is refused; a boolean fails the evaluation of `at`.
    fn number_operand(&mut self, operand: NodeId, at: NodeId) -> Result<ComplexUnit, ExprError> {
        match self.ty(operand) {
            Ty::Num(u) => Ok(u),
            Ty::Bool(u) => {
                self.fail_at(at, ErrorKind::TypeMismatch);
                Ok(u)
            }
            Ty::Text => Err(self.err(ErrorKind::UnitsDontEval)),
        }
    }

    fn infer_inner(&mut self, id: NodeId, def: Option<ComplexUnit>) -> Result<Ty, ExprError> {
        let kind = self.ast.node(id).kind.clone();
        match kind {
            NodeKind::Number {
                unit, lent_unit, ..
            } => {
                let unit = match (unit, lent_unit) {
                    (Some(u), _) => Some(u),
                    (None, Some(span)) => Some(self.lent_unit(span)?),
                    (None, None) => None,
                };
                self.ann[id as usize].literal_unit = unit.clone();
                Ok(Ty::Num(unit.unwrap_or(ComplexUnit::UNITLESS)))
            }
            NodeKind::Constant(c) => Ok(Ty::Num(c.unit())),
            NodeKind::Bool(_) => Ok(Ty::Bool(ComplexUnit::UNITLESS)),
            NodeKind::Text(_) => {
                self.has_text = true;
                Ok(Ty::Text)
            }
            NodeKind::Name => self.resolve_name(id),
            NodeKind::Unit { unit, .. } => Ok(Ty::Num(unit)),
            NodeKind::Paren(a) => self.infer(a, def),
            NodeKind::Neg(a) => {
                self.infer(a, def)?;
                let u = self.number_operand(a, id)?;
                Ok(Ty::Num(u))
            }
            NodeKind::Binary { op, lhs, rhs } => {
                let (dl, dr) = if op == BinOp::Pow {
                    (def.clone(), Some(ComplexUnit::UNITLESS))
                } else {
                    (def.clone(), def.clone())
                };
                self.infer(lhs, dl)?;
                self.infer(rhs, dr)?;
                self.binary(id, op, lhs, rhs, def)
            }
            NodeKind::Call { func, .. } => {
                let args: Vec<NodeId> = self.ast.call_args(id).to_vec();
                let arg_def = if func.is_trig() {
                    policy::trig_argument_unit(
                        self.opts.expected.unit().as_ref(),
                        &self.opts.context,
                    )
                } else {
                    ComplexUnit::UNITLESS
                };
                for &a in &args {
                    self.infer(a, Some(arg_def.clone()))?;
                }
                self.call(id, func, &args)
            }
        }
    }

    fn binary(
        &mut self,
        id: NodeId,
        op: BinOp,
        lhs: NodeId,
        rhs: NodeId,
        def: Option<ComplexUnit>,
    ) -> Result<Ty, ExprError> {
        let (tl, tr) = (self.ty(lhs), self.ty(rhs));
        let dont = || ExprError::new(ErrorKind::UnitsDontEval);
        match op {
            BinOp::Add | BinOp::Sub => match (tl, tr) {
                (Ty::Text, Ty::Text) | (Ty::Text, Ty::Num(_)) | (Ty::Num(_), Ty::Text)
                    if op == BinOp::Add =>
                {
                    Ok(Ty::Text)
                }
                (Ty::Num(_), Ty::Num(_)) => {
                    Ok(Ty::Num(self.sibling(lhs, rhs, def, Sibling::Additive)?))
                }
                _ => Err(dont()),
            },
            BinOp::Mod => match (tl, tr) {
                (Ty::Num(a), Ty::Num(b)) if a.dimensions() == b.dimensions() => Ok(Ty::Num(a)),
                _ => Err(dont()),
            },
            BinOp::Mul | BinOp::Div => {
                let num = |t: Ty, bool_ok: bool| match t {
                    Ty::Num(u) => Some(u),
                    Ty::Bool(_) if bool_ok => Some(ComplexUnit::UNITLESS),
                    _ => None,
                };
                let bool_ok = op == BinOp::Mul;
                let (Some(ua), Some(ub)) = (num(tl, bool_ok), num(tr, bool_ok)) else {
                    return Err(dont());
                };
                let mut u = ua;
                let combined = if op == BinOp::Mul {
                    u.multiply_by(&ub)
                } else {
                    u.divide_by(&ub)
                };
                combined.map_err(|_| dont())?;
                Ok(Ty::Num(u))
            }
            BinOp::Pow => self.power(lhs, rhs),
            BinOp::Eq | BinOp::Ne | BinOp::Gt | BinOp::Lt | BinOp::Ge | BinOp::Le => {
                let ordering = !matches!(op, BinOp::Eq | BinOp::Ne);
                match (tl, tr) {
                    (Ty::Text, Ty::Text) if !ordering => Ok(Ty::Bool(ComplexUnit::UNITLESS)),
                    (Ty::Text, _) | (_, Ty::Text) => Err(dont()),
                    (Ty::Bool(_), Ty::Bool(_)) if !ordering => Ok(Ty::Bool(ComplexUnit::UNITLESS)),
                    (Ty::Num(_), Ty::Num(_)) => {
                        self.sibling(lhs, rhs, def, Sibling::Compare)?;
                        let mut u = self.ty(lhs).unit();
                        let _ = u.divide_by(&self.ty(rhs).unit());
                        Ok(Ty::Bool(u))
                    }
                    _ => {
                        self.fail_at(id, ErrorKind::TypeMismatch);
                        Ok(Ty::Bool(ComplexUnit::UNITLESS))
                    }
                }
            }
            BinOp::And | BinOp::Or => {
                if tl == Ty::Text || tr == Ty::Text {
                    return Err(dont());
                }
                self.sibling(lhs, rhs, def, Sibling::Compare)?;
                Ok(Ty::Bool(ComplexUnit::UNITLESS))
            }
        }
    }

    fn call(&mut self, id: NodeId, func: Function, args: &[NodeId]) -> Result<Ty, ExprError> {
        let dont = || ExprError::new(ErrorKind::UnitsDontEval);
        match func {
            f if f.is_trig() => {
                let a = args[0];
                let angle = policy::trig_argument_unit(
                    self.opts.expected.unit().as_ref(),
                    &self.opts.context,
                );
                match self.ty(a) {
                    Ty::Text => return Err(dont()),
                    Ty::Num(u) | Ty::Bool(u) if dimless(&u) => self.adopt(a, angle),
                    Ty::Num(u) if u.dimensions().is_angle() => {}
                    _ => return Err(dont()),
                }
                Ok(Ty::Num(ComplexUnit::UNITLESS))
            }
            f if f.is_inverse_trig() => {
                self.number_operand(args[0], id)?;
                Ok(Ty::Num(ComplexUnit::simple(cw_units::SimpleUnit::Radian)))
            }
            Function::Exp | Function::Ln | Function::Log => {
                let u = self.number_operand(args[0], id)?;
                if !dimless(&u) {
                    return Err(dont());
                }
                Ok(Ty::Num(ComplexUnit::UNITLESS))
            }
            Function::Sqrt => {
                let u = self.number_operand(args[0], id)?;
                Ok(Ty::Num(unit_pow(&u, 0.5).ok_or_else(dont)?))
            }
            Function::Pow => self.power(args[0], args[1]),
            Function::Floor | Function::Ceil | Function::Round | Function::Abs => {
                Ok(Ty::Num(self.number_operand(args[0], id)?))
            }
            Function::Sign => {
                self.number_operand(args[0], id)?;
                Ok(Ty::Num(ComplexUnit::UNITLESS))
            }
            Function::Max | Function::Min => {
                let (a, b) = (args[0], args[1]);
                self.number_operand(a, id)?;
                self.number_operand(b, id)?;
                if self.ann[id as usize].fail.is_some() {
                    return Ok(Ty::Num(self.ty(a).unit()));
                }
                Ok(Ty::Num(self.sibling(
                    a,
                    b,
                    Some(ComplexUnit::UNITLESS),
                    Sibling::Additive,
                )?))
            }
            Function::If => {
                let (c, a, b) = (args[0], args[1], args[2]);
                if self.ty(c) == Ty::Text {
                    return Err(dont());
                }
                match (self.ty(a), self.ty(b)) {
                    (Ty::Text, Ty::Text) => Ok(Ty::Text),
                    (Ty::Text, _) | (_, Ty::Text) => Err(dont()),
                    (Ty::Num(_), Ty::Num(_)) => Ok(Ty::Num(self.sibling(
                        a,
                        b,
                        Some(ComplexUnit::UNITLESS),
                        Sibling::Additive,
                    )?)),
                    (first, _) => Ok(first),
                }
            }
            Function::Not => match self.ty(args[0]) {
                Ty::Text => Err(dont()),
                Ty::Num(u) | Ty::Bool(u) => Ok(Ty::Bool(u)),
            },
            Function::Random => {
                self.has_random = true;
                Ok(Ty::Num(ComplexUnit::UNITLESS))
            }
            _ => Err(dont()),
        }
    }

    /// Checks the root against the expected result.
    fn root(&mut self) -> Result<ResultType, ExprError> {
        let root = self.ast.root();
        let ty = self.ty(root);
        let mismatch = || ExprError::new(ErrorKind::UnitMismatch);
        let plain = |ty: Ty| match ty {
            Ty::Text => ResultType::Text,
            Ty::Bool(_) => ResultType::Boolean,
            Ty::Num(u) => ResultType::Number(u),
        };
        match self.opts.expected {
            Expected::Text => match ty {
                Ty::Text => Ok(ResultType::Text),
                _ => Err(mismatch()),
            },
            Expected::Any => Ok(plain(ty)),
            Expected::Internal => match ty {
                Ty::Text => Err(mismatch()),
                _ => Ok(plain(ty)),
            },
            Expected::UnitOrText(_) if ty == Ty::Text => Ok(ResultType::Text),
            Expected::Unit(ref want) | Expected::UnitOrText(ref want) => {
                let unit = ty.unit();
                if ty == Ty::Text {
                    return Err(mismatch());
                }
                if dimless(want) {
                    return if dimless(&unit) {
                        Ok(plain(ty))
                    } else {
                        Err(mismatch())
                    };
                }
                if dimless(&unit) {
                    if self.is_unitless_parameter(root) {
                        return Err(mismatch());
                    }
                    self.adopt(root, want.clone());
                    return Ok(ResultType::Number(want.clone()));
                }
                if !unit.is_dimensionally_equivalent(want) {
                    return Err(mismatch());
                }
                Ok(ResultType::Number(unit))
            }
        }
    }

    // -----------------------------------------------------------------------------------------
    // Bytecode
    // -----------------------------------------------------------------------------------------

    fn emit_op(&mut self, op: Op, delta: isize) {
        self.code.push(op);
        self.depth = (self.depth as isize + delta) as usize;
        self.max_depth = self.max_depth.max(self.depth);
    }

    fn emit(&mut self, id: NodeId) {
        let ann = self.ann[id as usize].clone();
        let tolerant = policy::comparisons_use_tolerance(self.opts.version);
        match self.ast.node(id).kind.clone() {
            NodeKind::Number {
                value, negative, ..
            } => {
                let v = if negative { -value } else { value };
                self.emit_op(Op::Const(ann.literal_value(v)), 1);
            }
            NodeKind::Constant(c) => self.emit_op(Op::Const(c.value()), 1),
            NodeKind::Bool(b) => self.emit_op(Op::Const(vm::from_bool(b)), 1),
            NodeKind::Text(_) => self.emit_op(Op::Const(f64::NAN), 1),
            NodeKind::Name => match ann.var {
                Some(v) => self.emit_op(Op::Var(v), 1),
                None => self.emit_op(Op::Const(f64::NAN), 1),
            },
            NodeKind::Unit { unit, .. } => self.emit_op(Op::Const(unit.conversion_factor()), 1),
            NodeKind::Paren(a) => self.emit(a),
            NodeKind::Neg(a) => {
                self.emit(a);
                self.emit_fail_or(&ann, Op::Neg, 0);
            }
            NodeKind::Binary { op, lhs, rhs } => {
                self.emit(lhs);
                self.emit(rhs);
                self.emit_fail_or(&ann, binop_code(op, tolerant), -1);
            }
            NodeKind::Call { func, .. } => {
                let args: Vec<NodeId> = self.ast.call_args(id).to_vec();
                self.emit_call(func, &args, &ann);
            }
        }
        if let Some(u) = ann.adopt {
            self.emit_op(Op::Affine(u.conversion_factor(), u.offset()), 0);
        }
    }

    /// Emits `op`, or a failure when the node's evaluation fails.
    fn emit_fail_or(&mut self, ann: &Ann, op: Op, delta: isize) {
        match ann.fail {
            Some(k) => self.emit_op(Op::Fail(k), delta),
            None => self.emit_op(op, delta),
        }
    }

    fn emit_call(&mut self, func: Function, args: &[NodeId], ann: &Ann) {
        let pops = 1 - args.len() as isize;
        match func {
            Function::If => {
                self.emit(args[0]);
                let jf = self.code.len();
                self.emit_op(Op::JumpIfFalse(0), -1);
                let before = self.depth;
                self.emit(args[1]);
                let j = self.code.len();
                self.emit_op(Op::Jump(0), 0);
                self.depth = before;
                let else_at = self.code.len() as u32;
                self.emit(args[2]);
                let end = self.code.len() as u32;
                self.code[jf] = Op::JumpIfFalse(else_at);
                self.code[j] = Op::Jump(end);
                return;
            }
            Function::Random => {
                self.emit_op(Op::Random, 1);
                return;
            }
            _ => {}
        }
        for &a in args {
            self.emit(a);
        }
        let op = match func {
            Function::Pow => Op::Pow,
            Function::Floor | Function::Ceil | Function::Round => {
                let r = match func {
                    Function::Floor => Rounding::Floor,
                    Function::Ceil => Rounding::Ceil,
                    _ => Rounding::Round,
                };
                let (f, o) = self.rounding_factors(args[0]);
                Op::RoundIn(r, f, o, self.opts.version)
            }
            Function::Sign => Op::Sign,
            Function::Max => Op::Max,
            Function::Min => Op::Min,
            Function::Not => Op::Not,
            f => Op::F1(f1_of(f)),
        };
        self.emit_fail_or(ann, op, pops);
    }

    fn rounding_factors(&self, arg: NodeId) -> (f64, f64) {
        rounding_factors(self.ty(arg), self.opts.version)
    }
}

/// The factor and offset of the unit `floor`, `ceil` and `round` act in: the argument's own
/// unit (for a unitless argument, from version 2, the raw value).
pub(crate) fn rounding_factors(ty: Ty, version: u32) -> (f64, f64) {
    let unit = ty.unit();
    if dimless(&unit) && !policy::rounding_converts_unitless(version) {
        return (1.0, 0.0);
    }
    (unit.conversion_factor(), unit.offset())
}

struct KnownValues<'a>(&'a [(u32, f64)]);

impl VariableValues for KnownValues<'_> {
    fn number(&self, id: u32) -> f64 {
        self.0
            .iter()
            .find(|(i, _)| *i == id)
            .map_or(f64::NAN, |(_, v)| *v)
    }
}

pub(crate) fn binop_code(op: BinOp, tolerant: bool) -> Op {
    match op {
        BinOp::Add => Op::Add,
        BinOp::Sub => Op::Sub,
        BinOp::Mul => Op::Mul,
        BinOp::Div => Op::Div,
        BinOp::Mod => Op::Mod,
        BinOp::Pow => Op::Pow,
        BinOp::Gt => Op::Cmp(Cmp::Gt, tolerant),
        BinOp::Lt => Op::Cmp(Cmp::Lt, tolerant),
        BinOp::Ge => Op::Cmp(Cmp::Ge, tolerant),
        BinOp::Le => Op::Cmp(Cmp::Le, tolerant),
        BinOp::Eq => Op::Cmp(Cmp::Eq, tolerant),
        BinOp::Ne => Op::Cmp(Cmp::Ne, tolerant),
        BinOp::And => Op::And(tolerant),
        BinOp::Or => Op::Or(tolerant),
    }
}

pub(crate) fn f1_of(f: Function) -> F1 {
    match f {
        Function::Cos => F1::Cos,
        Function::Acos => F1::Acos,
        Function::Cosh => F1::Cosh,
        Function::Acosh => F1::Acosh,
        Function::Sin => F1::Sin,
        Function::Asin => F1::Asin,
        Function::Sinh => F1::Sinh,
        Function::Asinh => F1::Asinh,
        Function::Tan => F1::Tan,
        Function::Atan => F1::Atan,
        Function::Tanh => F1::Tanh,
        Function::Atanh => F1::Atanh,
        Function::Sqrt => F1::Sqrt,
        Function::Exp => F1::Exp,
        Function::Ln => F1::Ln,
        Function::Log => F1::Log,
        _ => F1::Abs,
    }
}

/// Stack size evaluated without heap allocation.
pub(crate) const INLINE_STACK: usize = 64;
/// Stack size of typical expressions (cheaper to set up).
const SMALL_STACK: usize = 8;
/// Stack size of the deepest expression the parser accepts: the stack never holds more values
/// than the syntax tree is high (a leaf pushes one value, an operator pops what its operands
/// pushed but one), so every accepted expression evaluates without heap allocation.
const DEEP_STACK: usize = policy::MAX_TREE_DEPTH as usize;

/// The name lookup of a parse: a reference to the owning parameter first, then the
/// parameters.
pub(crate) fn lookup_in<R: VariableResolver + ?Sized>(
    resolver: &R,
    self_name: Option<&str>,
    name: &str,
) -> Result<Lookup, ExprError> {
    if self_name == Some(name) {
        return Err(ExprError::named(ErrorKind::SameVariableUsed, name));
    }
    Ok(if resolver.resolve(name).is_some() {
        Lookup::Parameter
    } else {
        Lookup::NotParameter
    })
}

impl Expression {
    /// Parses and compiles expression text.
    ///
    /// # Errors
    /// Any parse error (see [`crate::parse`]); [`ErrorKind::InvalidVariable`] for an unknown
    /// name, [`ErrorKind::SameVariableUsed`] for a reference to the owning parameter,
    /// [`ErrorKind::ConfiguredVariableUsed`] for a disallowed configured parameter,
    /// [`ErrorKind::UnitsDontEval`] when units or types cannot be combined and
    /// [`ErrorKind::UnitMismatch`] when the result does not fit the expected unit.
    pub fn compile<R: VariableResolver + ?Sized>(
        src: &str,
        opts: &CompileOptions<'_>,
        resolver: &R,
    ) -> Result<Self, ExprError> {
        let ast = parse_with(src, &opts.parse_options(), &mut |name| {
            lookup_in(resolver, opts.self_name, name)
        })?;
        Self::from_ast(ast, opts, resolver)
    }

    /// Compiles an already parsed syntax tree.
    ///
    /// # Errors
    /// As [`Expression::compile`], without the parse errors.
    pub fn from_ast<R: VariableResolver + ?Sized>(
        ast: Ast,
        opts: &CompileOptions<'_>,
        resolver: &R,
    ) -> Result<Self, ExprError> {
        let n = ast.nodes.len();
        let mut c = Compiler {
            ast: &ast,
            ann: vec![UNTYPED; n],
            opts,
            resolver,
            variables: Vec::new(),
            seen_variables: std::collections::HashSet::new(),
            known_values: Vec::new(),
            has_text: false,
            has_random: false,
            code: Vec::new(),
            depth: 0,
            max_depth: 0,
        };
        let root_default = opts.expected.unit();
        c.infer(ast.root, root_default)?;
        let result = c.root()?;
        let tree_walk = c.has_text;
        if !tree_walk {
            c.code.reserve(n + 2);
            c.emit(ast.root);
        }
        let Compiler {
            ann,
            variables,
            has_random,
            code,
            max_depth,
            ..
        } = c;
        Ok(Self {
            ast,
            ann,
            result,
            code,
            max_stack: max_depth.max(1),
            tree_walk,
            variables,
            has_random,
            context: opts.context.clone(),
            version: opts.version,
        })
    }

    /// The syntax tree.
    #[must_use]
    pub fn ast(&self) -> &Ast {
        &self.ast
    }

    /// The source text.
    #[must_use]
    pub fn source(&self) -> &str {
        self.ast.source()
    }

    /// The type of the result (the reference's unit-evaluation entry).
    #[must_use]
    pub fn result_type(&self) -> ResultType {
        self.result.clone()
    }

    /// The unit of a numeric result (`None` for text and booleans).
    #[must_use]
    pub fn unit(&self) -> Option<ComplexUnit> {
        match self.result {
            ResultType::Number(ref u) => Some(u.clone()),
            _ => None,
        }
    }

    /// The variables the expression references directly, in order of first use, without
    /// duplicates.
    #[must_use]
    pub fn variables(&self) -> &[VariableRef] {
        &self.variables
    }

    /// Whether the expression references the variable.
    #[must_use]
    pub fn references(&self, id: u32) -> bool {
        self.variables.iter().any(|v| v.id == id)
    }

    /// Whether the expression uses `random` (and so is not reproducible).
    #[must_use]
    pub fn uses_random(&self) -> bool {
        self.has_random
    }

    /// Whether the expression is evaluated by the bytecode machine (numbers and booleans
    /// only); text expressions use the tree walker.
    #[must_use]
    pub fn is_bytecode(&self) -> bool {
        !self.tree_walk
    }

    /// The unit context the expression was compiled with.
    #[must_use]
    pub fn context(&self) -> &UnitContext {
        &self.context
    }

    /// The expression-language version the expression was compiled with.
    #[must_use]
    pub fn version(&self) -> u32 {
        self.version
    }

    /// Evaluates a numeric or boolean expression to a value in internal units (booleans are 1
    /// or 0). Does not allocate, unless text is concatenated.
    ///
    /// # Errors
    /// [`ErrorKind::UnitMismatch`] for a text result; [`ErrorKind::NonFiniteResult`],
    /// [`ErrorKind::DivisionByZero`], [`ErrorKind::OutsideDomain`] and
    /// [`ErrorKind::TypeMismatch`] from the evaluation.
    #[inline]
    pub fn evaluate<V: VariableValues + ?Sized>(&self, vars: &V) -> Result<f64, ExprError> {
        if self.tree_walk {
            return self.evaluate_tree(vars);
        }
        let v = if self.max_stack <= SMALL_STACK {
            let mut stack = [0.0f64; SMALL_STACK];
            vm::run(&self.code, vars, &mut stack)
        } else if self.max_stack <= INLINE_STACK {
            let mut stack = [0.0f64; INLINE_STACK];
            vm::run(&self.code, vars, &mut stack)
        } else if self.max_stack <= DEEP_STACK {
            let mut stack = [0.0f64; DEEP_STACK];
            vm::run(&self.code, vars, &mut stack)
        } else {
            // Not reached: the stack depth is bounded by the tree height.
            let mut stack = vec![0.0f64; self.max_stack];
            vm::run(&self.code, vars, &mut stack)
        }
        .map_err(ExprError::new)?;
        check(v)
    }

    /// Evaluates with the tree walker (the reference path; slower than
    /// [`Expression::evaluate`]).
    ///
    /// # Errors
    /// As [`Expression::evaluate`].
    pub fn evaluate_tree<V: VariableValues + ?Sized>(&self, vars: &V) -> Result<f64, ExprError> {
        match crate::eval::Walker::new(self, vars).eval(self.ast.root)? {
            crate::eval::Val::Num(v) => check(v),
            crate::eval::Val::Bool(b) => Ok(vm::from_bool(b)),
            crate::eval::Val::Text(_) => Err(ExprError::new(ErrorKind::UnitMismatch)),
        }
    }
}

/// The final check of a numeric result: not-a-number and the infinities are the non-finite
/// compute error, never a successful value.
#[inline]
fn check(v: f64) -> Result<f64, ExprError> {
    if v.is_finite() {
        Ok(v)
    } else {
        Err(ExprError::new(ErrorKind::NonFiniteResult))
    }
}

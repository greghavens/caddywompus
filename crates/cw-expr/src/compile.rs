//! Compilation: name resolution, type and unit inference with implicit units, and bytecode.
//!
//! Unit rules:
//!
//! * `+`, `-`, `%`, comparisons, `max`, `min` and the two branches of `if` need dimensionally
//!   equivalent operands. A dimensionless operand next to a dimensioned one is read in that
//!   operand's unit (`1 cm + 1` is 2 cm); the result keeps the left operand's unit.
//! * `*` and `/` combine units; `^` and `pow` multiply unit exponents by a unitless exponent;
//!   `sqrt` halves them. A unit power that is not a whole number cannot be evaluated.
//! * Trigonometric functions take an angle (a dimensionless argument is read in the context's
//!   angle unit) and return a unitless value; inverse trigonometric functions take a unitless
//!   value and return an angle; `exp`, `ln`, `log` take and return unitless values; `floor`,
//!   `ceil`, `round`, `abs`, `sign` keep their argument's unit.
//! * A dimensionless result is read in the expected unit, so a bare number takes the expected
//!   unit (`1` expected in mm is 1 mm).
//!
//! When a dimensionless value is read in a unit, the unit is attached to the bare number
//! literals it was computed from where possible (`2 * 3` expected in mm becomes `2 mm * 3`), so
//! re-formatted text shows where the unit went.

use cw_units::{ComplexUnit, Dimensions, UnitContext, UnitFactor};

use crate::ast::{Ast, BinOp, NodeId, NodeKind};
use crate::error::{ErrorKind, ExprError};
use crate::functions::{Constant, Function};
use crate::lexer::char_index;
use crate::parser::{parse, unit_name};
use crate::policy;
use crate::vm::{self, F1, Op, Rounding, VariableValues};

/// The unit an expression is expected to have.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Expected {
    /// A unit; a dimensionless result is read in it, any other result must be dimensionally
    /// equivalent to it. The unitless unit accepts only dimensionless results.
    Unit(ComplexUnit),
    /// Internal units of whatever dimension the expression has (the internal-units
    /// sentinel); bare numbers stay unitless.
    Internal,
    /// A text result (a text parameter).
    Text,
    /// Any result, with no implicit unit.
    Any,
}

/// The kind of a variable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VariableKind {
    /// A number with a unit (the unitless unit for a unitless parameter).
    Number(ComplexUnit),
    /// A text value.
    Text,
}

/// A variable (parameter) as seen by the compiler.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Variable {
    /// Id passed to [`VariableValues`] at evaluation time.
    pub id: u32,
    /// Number with unit, or text.
    pub kind: VariableKind,
    /// Whether the variable is driven by a configuration table.
    pub configured: bool,
    /// The current value in internal units, when known. Needed only when the variable is the
    /// exponent of a dimensioned value (the resulting unit depends on it).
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
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CompileOptions<'a> {
    /// Units of the document: the angle unit for trigonometric arguments, among others.
    pub context: UnitContext,
    /// The expected result.
    pub expected: Expected,
    /// The name of the parameter that owns the expression: a reference to it is
    /// [`ErrorKind::SameVariableUsed`].
    pub self_name: Option<&'a str>,
    /// Whether configured variables may be referenced; when false a reference is
    /// [`ErrorKind::ConfiguredVariableUsed`].
    pub allow_configured: bool,
}

impl Default for CompileOptions<'_> {
    fn default() -> Self {
        Self {
            context: UnitContext::default(),
            expected: Expected::Any,
            self_name: None,
            allow_configured: true,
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
}

/// The type of an expression's result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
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

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Ty {
    Num { unit: ComplexUnit, bare: bool },
    Bool,
    Text,
}

/// Per-node results of compilation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Ann {
    pub ty: Ty,
    /// Unit of a number literal (written or implicit).
    pub literal_unit: Option<ComplexUnit>,
    /// A dimensionless node read in this unit.
    pub wrap: Option<ComplexUnit>,
    /// Variable id of a name that is a parameter.
    pub var: Option<u32>,
    /// Unit of a name that is a unit.
    pub unit_operand: Option<ComplexUnit>,
    /// Exponent a dimensioned power was computed with, when it is not a constant.
    pub pow_guard: Option<f64>,
    /// A literal in an offset unit (Celsius, Fahrenheit) read as a difference, without the
    /// offset, because it is part of a compound unit (`10 C / s`).
    pub no_offset: bool,
}

const UNTYPED: Ann = Ann {
    ty: Ty::Bool,
    literal_unit: None,
    wrap: None,
    var: None,
    unit_operand: None,
    pow_guard: None,
    no_offset: false,
};

impl Ann {
    /// The internal value of a number literal written as `v` (sign included).
    #[inline]
    pub(crate) fn literal_value(&self, v: f64) -> f64 {
        match self.literal_unit {
            Some(u) if self.no_offset => v * u.conversion_factor(),
            Some(u) => u.to_internal(v),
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
}

#[inline]
fn dimless(u: &ComplexUnit) -> bool {
    u.dimensions().is_none()
}

fn factor_unit(f: UnitFactor) -> ComplexUnit {
    let mut u = ComplexUnit::UNITLESS;
    // A single factor always fits.
    let _ = u.push(f);
    u
}

/// Raises a unit to a real power; `None` when a resulting exponent is not a whole number.
fn unit_powf(u: &ComplexUnit, n: f64) -> Option<ComplexUnit> {
    let mut out = ComplexUnit::UNITLESS;
    for f in u.factors() {
        let p = f64::from(f.power) * n;
        if p.fract() != 0.0 || !(-127.0..=127.0).contains(&p) {
            return None;
        }
        let p = p as i8;
        if p != 0 {
            out.push(UnitFactor { power: p, ..*f }).ok()?;
        }
    }
    Some(out)
}

/// The unit with the factors of each simple unit merged into one, keeping the first factor's
/// prefix and spelling (`cm * mm` becomes `cm^2`). Only the label changes: values are kept in
/// internal units, so the unit of a result decides display and checks, not the value.
fn merge_same_units(u: &ComplexUnit) -> Option<ComplexUnit> {
    let mut merged: [Option<(UnitFactor, i32)>; cw_units::MAX_FACTORS] =
        [None; cw_units::MAX_FACTORS];
    let mut n = 0;
    for f in u.factors() {
        match merged[..n]
            .iter_mut()
            .flatten()
            .find(|(g, _)| g.unit == f.unit)
        {
            Some((_, p)) => *p += i32::from(f.power),
            None => {
                *merged.get_mut(n)? = Some((*f, i32::from(f.power)));
                n += 1;
            }
        }
    }
    let mut out = ComplexUnit::UNITLESS;
    for &(f, p) in merged[..n].iter().flatten() {
        if p != 0 {
            let power = i8::try_from(p).ok()?;
            out.push(UnitFactor { power, ..f }).ok()?;
        }
    }
    Some(out)
}

/// Raises a unit to a real power, for `sqrt`, `pow` and `^`: factor by factor when every
/// resulting power is whole, else after merging the factors of each simple unit
/// (`sqrt(4 cm * 1 mm)` is in cm), else in the context's default unit of the resulting
/// dimension. `None` when a resulting dimension exponent is not whole or no unit fits.
pub(crate) fn unit_powf_in(u: &ComplexUnit, n: f64, ctx: &UnitContext) -> Option<ComplexUnit> {
    if let Some(r) = unit_powf(u, n) {
        return Some(r);
    }
    if let Some(r) = merge_same_units(u).and_then(|m| unit_powf(&m, n)) {
        return Some(r);
    }
    let mut dims = u.dimensions();
    for d in &mut dims.0 {
        let p = f64::from(*d) * n;
        if p.fract() != 0.0 || p.abs() > 127.0 {
            return None;
        }
        *d = p as _;
    }
    ctx.default_for(&dims)
        .or_else(|| unit_from_base_defaults(&dims, ctx))
}

/// A unit of the given dimensions built from the context's default unit of each base quantity
/// (`sqrt(1 m * 1 in / s^2)` is in mm/s in a millimetre document). `None` when a base quantity
/// has no default unit.
pub(crate) fn unit_from_base_defaults(dims: &Dimensions, ctx: &UnitContext) -> Option<ComplexUnit> {
    let bases = [
        (Dimensions::LENGTH, ctx.length),
        (Dimensions::MASS, ctx.mass),
        (Dimensions::TIME, ctx.time),
        (Dimensions::ANGLE, ctx.angle),
        (Dimensions::TEMPERATURE, ctx.temperature),
    ];
    let mut out = ComplexUnit::UNITLESS;
    for (i, &p) in dims.0.iter().enumerate() {
        if p == 0 {
            continue;
        }
        let (_, base) = bases.iter().find(|(b, _)| *b == i)?;
        let f = base.as_simple()?;
        let power = i8::try_from(p).ok()?;
        out.push(UnitFactor { power, ..*f }).ok()?;
    }
    Some(out)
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
    fn err(&self, kind: ErrorKind, id: NodeId) -> ExprError {
        let start = self.ast.node(id).start as usize;
        ExprError::at(kind, char_index(self.ast.source(), start))
    }

    fn set_ty(&mut self, id: NodeId, ty: Ty) -> Ty {
        self.ann[id as usize].ty = ty;
        ty
    }

    fn ty(&self, id: NodeId) -> Ty {
        self.ann[id as usize].ty
    }

    /// A numeric view of a type: `(unit, bare)`.
    fn num(&self, id: NodeId, ty: Ty) -> Result<(ComplexUnit, bool), ExprError> {
        match ty {
            Ty::Num { unit, bare } => Ok((unit, bare)),
            Ty::Bool if policy::BOOLEANS_AS_NUMBERS => Ok((ComplexUnit::UNITLESS, false)),
            _ => Err(self.err(ErrorKind::UnitsDontEval, id)),
        }
    }

    /// A condition operand: a boolean, or a dimensionless number when allowed.
    fn condition(&self, id: NodeId) -> Result<(), ExprError> {
        match self.ty(id) {
            Ty::Bool => Ok(()),
            Ty::Num { unit, .. } if policy::NUMBERS_AS_CONDITIONS && dimless(&unit) => Ok(()),
            _ => Err(self.err(ErrorKind::UnitsDontEval, id)),
        }
    }

    /// Whether [`Self::apply_default`] on a bare node would attach the unit to number literals
    /// only, without reading a whole sub-expression in it.
    fn takes_literal(&self, id: NodeId) -> bool {
        if !matches!(self.ty(id), Ty::Num { bare: true, .. }) {
            return false;
        }
        match self.ast.node(id).kind {
            NodeKind::Number { unit: None, .. } => true,
            NodeKind::Neg(a) | NodeKind::Paren(a) => self.takes_literal(a),
            NodeKind::Binary {
                op: BinOp::Add | BinOp::Sub | BinOp::Mod,
                lhs,
                rhs,
                ..
            } => self.takes_literal(lhs) && self.takes_literal(rhs),
            NodeKind::Binary {
                op: BinOp::Mul,
                lhs,
                rhs,
                ..
            } => self.takes_literal(lhs) || self.takes_literal(rhs),
            NodeKind::Binary {
                op: BinOp::Div,
                lhs,
                ..
            } => self.takes_literal(lhs),
            NodeKind::Call { func, .. } => {
                let args = self.ast.call_args(id);
                match func {
                    Function::Floor
                    | Function::Ceil
                    | Function::Round
                    | Function::Abs
                    | Function::Sign => self.takes_literal(args[0]),
                    Function::Max | Function::Min => args.iter().all(|&a| self.takes_literal(a)),
                    Function::If => self.takes_literal(args[1]) && self.takes_literal(args[2]),
                    _ => false,
                }
            }
            _ => false,
        }
    }

    /// Reads a dimensionless node in `u`, pushing the unit down to the bare literals it was
    /// computed from where the value is unchanged by doing so.
    fn apply_default(&mut self, id: NodeId, u: ComplexUnit) {
        let bare = matches!(self.ty(id), Ty::Num { bare: true, .. });
        let node = &self.ast.node(id).kind;
        let mut wrap = !bare;
        if bare {
            match *node {
                NodeKind::Number { unit: None, .. } => {
                    self.ann[id as usize].literal_unit = Some(u);
                }
                // A unit with an offset (Celsius, Fahrenheit) reads the whole value once, so
                // `20 + 5` expected in Celsius is 25 degrees, not two offsets.
                _ if policy::offset_unit_reads_whole_value(&u) => wrap = true,
                NodeKind::Neg(a) | NodeKind::Paren(a) => self.apply_default(a, u),
                NodeKind::Binary {
                    op: BinOp::Add | BinOp::Sub | BinOp::Mod,
                    lhs,
                    rhs,
                    ..
                } => {
                    self.apply_default(lhs, u);
                    self.apply_default(rhs, u);
                }
                // A product takes the unit once, on the first factor that can show it as a
                // literal unit (`PI * 2` expected in mm is `PI * 2 mm`).
                NodeKind::Binary {
                    op: BinOp::Mul,
                    lhs,
                    rhs,
                    ..
                } => {
                    if !self.takes_literal(lhs) && self.takes_literal(rhs) {
                        self.apply_default(rhs, u);
                    } else {
                        self.apply_default(lhs, u);
                    }
                }
                NodeKind::Binary {
                    op: BinOp::Div,
                    lhs,
                    ..
                } => self.apply_default(lhs, u),
                NodeKind::Call { func, .. } => {
                    let args = self.ast.call_args(id);
                    match func {
                        Function::Floor
                        | Function::Ceil
                        | Function::Round
                        | Function::Abs
                        | Function::Sign => self.apply_default(args[0], u),
                        Function::Max | Function::Min => {
                            for &a in args {
                                self.apply_default(a, u);
                            }
                        }
                        Function::If => {
                            self.apply_default(args[1], u);
                            self.apply_default(args[2], u);
                        }
                        _ => wrap = true,
                    }
                }
                _ => wrap = true,
            }
        }
        if wrap {
            self.ann[id as usize].wrap = Some(u);
        }
        self.set_ty(
            id,
            Ty::Num {
                unit: u,
                bare: false,
            },
        );
    }

    /// A literal written in an offset unit (`10 C`) that is multiplied or divided by a
    /// dimensioned operand forms a compound unit (`10 C / s`), in which the unit is a
    /// difference: its offset does not apply.
    fn mark_offset_literal_in_compound(&mut self, id: NodeId, other_dimensioned: bool) {
        if !other_dimensioned || !policy::OFFSET_LITERAL_IN_COMPOUND_IS_DIFFERENCE {
            return;
        }
        // Parentheses and signs around the literal do not change what it is (`(10 C) / s`).
        let mut id = id;
        while let NodeKind::Paren(a) | NodeKind::Neg(a) = self.ast.node(id).kind {
            id = a;
        }
        if matches!(
            self.ast.node(id).kind,
            NodeKind::Number { unit: Some(_), .. }
        ) && self.ann[id as usize]
            .literal_unit
            .is_some_and(|u| u.offset() != 0.0)
        {
            self.ann[id as usize].no_offset = true;
        }
    }

    /// Makes two numeric operands dimensionally equivalent. Returns the common unit (the left
    /// one's) and whether both are bare.
    fn unify(&mut self, a: NodeId, b: NodeId) -> Result<(ComplexUnit, bool), ExprError> {
        let (ua, ba) = self.num(a, self.ty(a))?;
        let (ub, bb) = self.num(b, self.ty(b))?;
        let (da, db) = (dimless(&ua), dimless(&ub));
        if da && !db {
            self.apply_default(a, ub);
            Ok((ub, false))
        } else if !da && db {
            self.apply_default(b, ua);
            Ok((ua, false))
        } else if !da && !db && !ua.is_dimensionally_equivalent(&ub) {
            Err(self.err(ErrorKind::UnitsDontEval, b))
        } else {
            Ok((ua, ba && bb))
        }
    }

    fn resolve_name(&mut self, id: NodeId) -> Result<Ty, ExprError> {
        let name = self.ast.text(id);
        if let Some(v) = self.resolver.resolve(name) {
            if self.opts.self_name == Some(name) {
                return Err(ExprError::named(
                    ErrorKind::SameVariableUsed,
                    char_index(self.ast.source(), self.ast.node(id).start as usize),
                    name,
                ));
            }
            if v.configured && !self.opts.allow_configured {
                return Err(ExprError::named(
                    ErrorKind::ConfiguredVariableUsed,
                    char_index(self.ast.source(), self.ast.node(id).start as usize),
                    name,
                ));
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
            return Ok(match v.kind {
                VariableKind::Number(unit) => Ty::Num { unit, bare: false },
                VariableKind::Text => {
                    self.has_text = true;
                    Ty::Text
                }
            });
        }
        if self.opts.self_name == Some(name) {
            return Err(ExprError::named(
                ErrorKind::SameVariableUsed,
                char_index(self.ast.source(), self.ast.node(id).start as usize),
                name,
            ));
        }
        if let Some(f) = unit_name(name) {
            let u = factor_unit(f);
            self.ann[id as usize].unit_operand = Some(u);
            return Ok(Ty::Num {
                unit: u,
                bare: false,
            });
        }
        Err(ExprError::named(
            ErrorKind::InvalidVariable,
            char_index(self.ast.source(), self.ast.node(id).start as usize),
            name,
        ))
    }

    /// Whether a subtree contains a variable or `random`.
    fn is_constant(&self, id: NodeId) -> bool {
        match &self.ast.node(id).kind {
            NodeKind::Name => self.ann[id as usize].var.is_none(),
            NodeKind::Neg(a) | NodeKind::Paren(a) => self.is_constant(*a),
            NodeKind::Binary { lhs, rhs, .. } => self.is_constant(*lhs) && self.is_constant(*rhs),
            NodeKind::Call { func, .. } => {
                *func != Function::Random
                    && self.ast.call_args(id).iter().all(|&a| self.is_constant(a))
            }
            _ => true,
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
            settings: None,
        };
        match ev.eval(id) {
            Ok(crate::eval::Val::Num(v)) => Some(v),
            Ok(crate::eval::Val::Bool(b)) => Some(vm::from_bool(b)),
            _ => None,
        }
    }

    fn power(&mut self, id: NodeId, base: NodeId, exp: NodeId) -> Result<Ty, ExprError> {
        let (ub, bb) = self.num(base, self.ty(base))?;
        let (ue, be) = self.num(exp, self.ty(exp))?;
        if !dimless(&ue) {
            return Err(self.err(ErrorKind::UnitsDontEval, exp));
        }
        if dimless(&ub) {
            return Ok(Ty::Num {
                unit: ComplexUnit::UNITLESS,
                bare: bb && be,
            });
        }
        let constant = self.is_constant(exp);
        let n = self
            .exponent_value(exp)
            .ok_or_else(|| self.err(ErrorKind::UnitsDontEval, exp))?;
        let unit = unit_powf_in(&ub, n, &self.opts.context)
            .ok_or_else(|| self.err(ErrorKind::UnitsDontEval, id))?;
        if !constant {
            self.ann[id as usize].pow_guard = Some(n);
        }
        Ok(Ty::Num { unit, bare: false })
    }

    fn infer(&mut self, id: NodeId) -> Result<Ty, ExprError> {
        let ty = self.infer_inner(id)?;
        Ok(self.set_ty(id, ty))
    }

    fn infer_inner(&mut self, id: NodeId) -> Result<Ty, ExprError> {
        let kind = self.ast.node(id).kind.clone();
        match kind {
            NodeKind::Number { unit, .. } => match unit {
                Some(f) => {
                    let u = factor_unit(f);
                    self.ann[id as usize].literal_unit = Some(u);
                    Ok(Ty::Num {
                        unit: u,
                        bare: false,
                    })
                }
                None => Ok(Ty::Num {
                    unit: ComplexUnit::UNITLESS,
                    bare: true,
                }),
            },
            NodeKind::Constant(c) => {
                let unit = c.unit();
                Ok(Ty::Num {
                    unit,
                    bare: unit.is_unitless(),
                })
            }
            NodeKind::Bool(_) => Ok(Ty::Bool),
            NodeKind::Text(_) => {
                self.has_text = true;
                Ok(Ty::Text)
            }
            NodeKind::Name => self.resolve_name(id),
            NodeKind::Paren(a) => self.infer(a),
            NodeKind::Neg(a) => {
                let t = self.infer(a)?;
                let (unit, bare) = self.num(a, t)?;
                Ok(Ty::Num { unit, bare })
            }
            NodeKind::Binary { op, lhs, rhs, .. } => {
                let tl = self.infer(lhs)?;
                let tr = self.infer(rhs)?;
                self.binary(id, op, lhs, rhs, tl, tr)
            }
            NodeKind::Call { func, .. } => {
                let args: Vec<NodeId> = self.ast.call_args(id).to_vec();
                for &a in &args {
                    self.infer(a)?;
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
        tl: Ty,
        tr: Ty,
    ) -> Result<Ty, ExprError> {
        match op {
            BinOp::Add => match (tl, tr) {
                (Ty::Text, Ty::Text) => Ok(Ty::Text),
                (Ty::Text, Ty::Num { .. } | Ty::Bool) | (Ty::Num { .. } | Ty::Bool, Ty::Text)
                    if policy::TEXT_CONCAT_FORMATS_NUMBERS =>
                {
                    Ok(Ty::Text)
                }
                (Ty::Text, _) => Err(self.err(ErrorKind::UnitsDontEval, rhs)),
                (_, Ty::Text) => Err(self.err(ErrorKind::UnitsDontEval, lhs)),
                _ => {
                    let (unit, bare) = self.unify(lhs, rhs)?;
                    Ok(Ty::Num { unit, bare })
                }
            },
            BinOp::Sub | BinOp::Mod => {
                let (unit, bare) = self.unify(lhs, rhs)?;
                Ok(Ty::Num { unit, bare })
            }
            BinOp::Mul | BinOp::Div => {
                let (ua, ba) = self.num(lhs, tl)?;
                let (ub, bb) = self.num(rhs, tr)?;
                let (da, db) = (dimless(&ua), dimless(&ub));
                let unit = if op == BinOp::Mul {
                    if da && !db {
                        Some(ub)
                    } else if db && !da {
                        Some(ua)
                    } else {
                        let mut u = ua;
                        u.multiply_by(&ub).ok().map(|()| u)
                    }
                } else if db && !da {
                    Some(ua)
                } else if da && !db {
                    let mut u = ub;
                    u.invert();
                    Some(u)
                } else {
                    let mut u = ua;
                    u.divide_by(&ub).ok().map(|()| u)
                };
                let unit = match unit {
                    Some(u) => u,
                    None if da && db => ComplexUnit::UNITLESS,
                    None => return Err(self.err(ErrorKind::UnitsDontEval, id)),
                };
                for (side, other_dimensioned) in [(lhs, !db), (rhs, !da)] {
                    self.mark_offset_literal_in_compound(side, other_dimensioned);
                }
                Ok(Ty::Num {
                    unit,
                    bare: ba && bb,
                })
            }
            BinOp::Pow => self.power(id, lhs, rhs),
            BinOp::Eq | BinOp::Ne => match (tl, tr) {
                (Ty::Text, Ty::Text) | (Ty::Bool, Ty::Bool) => Ok(Ty::Bool),
                (Ty::Text, _) => Err(self.err(ErrorKind::UnitsDontEval, rhs)),
                (_, Ty::Text) => Err(self.err(ErrorKind::UnitsDontEval, lhs)),
                _ => {
                    self.unify(lhs, rhs)?;
                    Ok(Ty::Bool)
                }
            },
            BinOp::Gt | BinOp::Lt | BinOp::Ge | BinOp::Le => {
                self.unify(lhs, rhs)?;
                Ok(Ty::Bool)
            }
            BinOp::And | BinOp::Or => {
                self.condition(lhs)?;
                self.condition(rhs)?;
                Ok(Ty::Bool)
            }
        }
    }

    fn call(&mut self, id: NodeId, func: Function, args: &[NodeId]) -> Result<Ty, ExprError> {
        let first = args.first().copied();
        match func {
            f if f.is_trig() => {
                let a = args[0];
                let (u, bare) = self.num(a, self.ty(a))?;
                if dimless(&u) {
                    let angle = policy::trig_default_angle_unit(&self.opts.context);
                    self.apply_default(a, angle);
                } else if !u.dimensions().is_angle() {
                    return Err(self.err(ErrorKind::UnitsDontEval, a));
                }
                Ok(Ty::Num {
                    unit: ComplexUnit::UNITLESS,
                    bare,
                })
            }
            f if f.is_inverse_trig() => {
                let a = args[0];
                let (u, _) = self.num(a, self.ty(a))?;
                if !dimless(&u) {
                    return Err(self.err(ErrorKind::UnitsDontEval, a));
                }
                Ok(Ty::Num {
                    unit: policy::inverse_trig_result_unit(),
                    bare: false,
                })
            }
            Function::Exp | Function::Ln | Function::Log => {
                let a = args[0];
                let (u, bare) = self.num(a, self.ty(a))?;
                if !dimless(&u) {
                    return Err(self.err(ErrorKind::UnitsDontEval, a));
                }
                Ok(Ty::Num {
                    unit: ComplexUnit::UNITLESS,
                    bare,
                })
            }
            Function::Sqrt => {
                let a = args[0];
                let (u, bare) = self.num(a, self.ty(a))?;
                if dimless(&u) {
                    return Ok(Ty::Num {
                        unit: ComplexUnit::UNITLESS,
                        bare,
                    });
                }
                let unit = unit_powf_in(&u, 0.5, &self.opts.context)
                    .ok_or_else(|| self.err(ErrorKind::UnitsDontEval, id))?;
                Ok(Ty::Num { unit, bare: false })
            }
            Function::Pow => self.power(id, args[0], args[1]),
            Function::Floor | Function::Ceil | Function::Round | Function::Abs | Function::Sign => {
                let a = args[0];
                let (unit, bare) = self.num(a, self.ty(a))?;
                Ok(Ty::Num { unit, bare })
            }
            Function::Max | Function::Min => {
                let mut common: Option<ComplexUnit> = None;
                let mut bare = true;
                for &a in args {
                    let (u, b) = self.num(a, self.ty(a))?;
                    bare &= b;
                    if !dimless(&u) {
                        match common {
                            None => common = Some(u),
                            Some(c) if !c.is_dimensionally_equivalent(&u) => {
                                return Err(self.err(ErrorKind::UnitsDontEval, a));
                            }
                            Some(_) => {}
                        }
                    }
                }
                match common {
                    Some(c) => {
                        for &a in args {
                            let (u, _) = self.num(a, self.ty(a))?;
                            if dimless(&u) {
                                self.apply_default(a, c);
                            }
                        }
                        Ok(Ty::Num {
                            unit: c,
                            bare: false,
                        })
                    }
                    None => {
                        let unit = first
                            .map(|a| self.num(a, self.ty(a)).map(|(u, _)| u))
                            .transpose()?
                            .unwrap_or(ComplexUnit::UNITLESS);
                        Ok(Ty::Num { unit, bare })
                    }
                }
            }
            Function::If => {
                self.condition(args[0])?;
                let (a, b) = (args[1], args[2]);
                match (self.ty(a), self.ty(b)) {
                    (Ty::Text, Ty::Text) => Ok(Ty::Text),
                    (Ty::Bool, Ty::Bool) => Ok(Ty::Bool),
                    (Ty::Text, _) => Err(self.err(ErrorKind::UnitsDontEval, b)),
                    (_, Ty::Text) => Err(self.err(ErrorKind::UnitsDontEval, a)),
                    _ => {
                        let (unit, bare) = self.unify(a, b)?;
                        Ok(Ty::Num { unit, bare })
                    }
                }
            }
            Function::Not => {
                self.condition(args[0])?;
                Ok(Ty::Bool)
            }
            Function::Random => {
                self.has_random = true;
                Ok(Ty::Num {
                    unit: ComplexUnit::UNITLESS,
                    bare: true,
                })
            }
            _ => Err(self.err(ErrorKind::FailedToParse, id)),
        }
    }

    /// Checks the root against the expected result.
    fn root(&mut self) -> Result<ResultType, ExprError> {
        let root = self.ast.root();
        let ty = self.ty(root);
        let mismatch = || ExprError::new(ErrorKind::UnitMismatch);
        match self.opts.expected {
            Expected::Text => match ty {
                Ty::Text => Ok(ResultType::Text),
                _ => Err(mismatch()),
            },
            Expected::Any | Expected::Internal => Ok(match ty {
                Ty::Text if self.opts.expected == Expected::Internal => return Err(mismatch()),
                Ty::Text => ResultType::Text,
                Ty::Bool => ResultType::Boolean,
                Ty::Num { unit, .. } => ResultType::Number(unit),
            }),
            Expected::Unit(want) => {
                let unit = match ty {
                    Ty::Text => return Err(mismatch()),
                    Ty::Bool => ComplexUnit::UNITLESS,
                    Ty::Num { unit, .. } => unit,
                };
                if dimless(&want) {
                    if !dimless(&unit) {
                        return Err(mismatch());
                    }
                    return Ok(if ty == Ty::Bool {
                        ResultType::Boolean
                    } else {
                        ResultType::Number(unit)
                    });
                }
                if dimless(&unit) {
                    if !policy::DIMENSIONLESS_RESULT_TAKES_EXPECTED_UNIT {
                        return Err(mismatch());
                    }
                    self.apply_default(root, want);
                    return Ok(ResultType::Number(want));
                }
                if !unit.is_dimensionally_equivalent(&want) {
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
        let ann = self.ann[id as usize];
        match self.ast.node(id).kind.clone() {
            NodeKind::Number {
                value, negative, ..
            } => {
                let v = if negative { -value } else { value };
                let c = ann.literal_value(v);
                self.emit_op(Op::Const(c), 1);
            }
            NodeKind::Constant(c) => self.emit_op(Op::Const(c.value()), 1),
            NodeKind::Bool(b) => self.emit_op(Op::Const(vm::from_bool(b)), 1),
            NodeKind::Text(_) => self.emit_op(Op::Const(f64::NAN), 1),
            NodeKind::Name => match (ann.var, ann.unit_operand) {
                (Some(v), _) => self.emit_op(Op::Var(v), 1),
                (None, Some(u)) => self.emit_op(Op::Const(u.conversion_factor()), 1),
                (None, None) => self.emit_op(Op::Const(f64::NAN), 1),
            },
            NodeKind::Paren(a) => self.emit(a),
            NodeKind::Neg(a) => {
                self.emit(a);
                self.emit_op(Op::Neg, 0);
            }
            NodeKind::Binary { op, lhs, rhs, .. } => {
                self.emit(lhs);
                self.emit(rhs);
                let o = binop_code(op, ann.pow_guard);
                self.emit_op(o, -1);
            }
            NodeKind::Call { func, .. } => {
                let args: Vec<NodeId> = self.ast.call_args(id).to_vec();
                self.emit_call(id, func, &args, ann);
            }
        }
        if let Some(u) = ann.wrap {
            self.emit_op(Op::Affine(u.conversion_factor(), u.offset()), 0);
        }
    }

    fn emit_call(&mut self, _id: NodeId, func: Function, args: &[NodeId], ann: Ann) {
        match func {
            Function::Pow => {
                self.emit(args[0]);
                self.emit(args[1]);
                self.emit_op(binop_code(BinOp::Pow, ann.pow_guard), -1);
            }
            Function::Floor | Function::Ceil | Function::Round | Function::Sign => {
                self.emit(args[0]);
                let r = match func {
                    Function::Floor => Rounding::Floor,
                    Function::Ceil => Rounding::Ceil,
                    Function::Round => Rounding::Round,
                    _ => Rounding::Sign,
                };
                let (f, o) = self.rounding_factors(args[0]);
                self.emit_op(Op::RoundIn(r, f, o), 0);
            }
            Function::Max | Function::Min => {
                // Reduced pairwise, so any number of arguments needs only two stack slots more.
                let op = if func == Function::Max {
                    Op::Max
                } else {
                    Op::Min
                };
                self.emit(args[0]);
                for &a in &args[1..] {
                    self.emit(a);
                    self.emit_op(op, -1);
                }
            }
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
            }
            Function::Not => {
                self.emit(args[0]);
                self.emit_op(Op::Not, 0);
            }
            Function::Random => self.emit_op(Op::Random, 1),
            f => {
                self.emit(args[0]);
                self.emit_op(Op::F1(f1_of(f)), 0);
            }
        }
    }

    fn rounding_factors(&self, arg: NodeId) -> (f64, f64) {
        match self.ty(arg) {
            Ty::Num { unit, .. } if !unit.is_unitless() => {
                let u = policy::rounding_unit(&unit);
                (u.conversion_factor(), u.offset())
            }
            _ => (1.0, 0.0),
        }
    }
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

pub(crate) fn binop_code(op: BinOp, guard: Option<f64>) -> Op {
    match op {
        BinOp::Add => Op::Add,
        BinOp::Sub => Op::Sub,
        BinOp::Mul => Op::Mul,
        BinOp::Div => Op::Div,
        BinOp::Mod => Op::Mod,
        BinOp::Pow => guard.map_or(Op::Pow, Op::PowGuard),
        BinOp::Gt => Op::Gt,
        BinOp::Lt => Op::Lt,
        BinOp::Ge => Op::Ge,
        BinOp::Le => Op::Le,
        BinOp::Eq => Op::Eq,
        BinOp::Ne => Op::Ne,
        BinOp::And => Op::And,
        BinOp::Or => Op::Or,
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

impl Expression {
    /// Parses and compiles expression text.
    ///
    /// # Errors
    /// Any parse error (see [`parse`]); [`ErrorKind::InvalidVariable`] for an unknown name,
    /// [`ErrorKind::SameVariableUsed`] for a reference to the owning parameter,
    /// [`ErrorKind::ConfiguredVariableUsed`] for a disallowed configured parameter,
    /// [`ErrorKind::UnitsDontEval`] when units or types cannot be combined and
    /// [`ErrorKind::UnitMismatch`] when the result does not fit the expected unit.
    pub fn compile<R: VariableResolver + ?Sized>(
        src: &str,
        opts: &CompileOptions<'_>,
        resolver: &R,
    ) -> Result<Self, ExprError> {
        Self::from_ast(parse(src)?, opts, resolver)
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
        c.infer(ast.root)?;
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
            context: opts.context,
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
        self.result
    }

    /// The unit of a numeric result (`None` for text and booleans).
    #[must_use]
    pub fn unit(&self) -> Option<ComplexUnit> {
        match self.result {
            ResultType::Number(u) => Some(u),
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

    /// Whether the result's unit depends on a variable's value (a variable exponent of a
    /// dimensioned value): such an expression must be compiled again when that variable
    /// changes.
    #[must_use]
    pub fn has_value_dependent_unit(&self) -> bool {
        self.ann.iter().any(|a| a.pow_guard.is_some())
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

    /// Evaluates a numeric or boolean expression to a value in internal units (booleans are 1
    /// or 0). Does not allocate, unless text is concatenated or a number is formatted into
    /// text.
    ///
    /// # Errors
    /// [`ErrorKind::UnitMismatch`] for a text result, [`ErrorKind::NonFiniteResult`] for an
    /// infinite or NaN result, [`ErrorKind::UnitsDontEval`] when a variable exponent no longer
    /// has the value the unit was computed with.
    #[inline]
    pub fn evaluate<V: VariableValues + ?Sized>(&self, vars: &V) -> Result<f64, ExprError> {
        if self.tree_walk {
            return match crate::eval::Walker::new(self, vars, None).eval(self.ast.root)? {
                crate::eval::Val::Num(v) => check(v),
                crate::eval::Val::Bool(b) => Ok(vm::from_bool(b)),
                crate::eval::Val::Text(_) => Err(ExprError::new(ErrorKind::UnitMismatch)),
            };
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
        match crate::eval::Walker::new(self, vars, None).eval(self.ast.root)? {
            crate::eval::Val::Num(v) => check(v),
            crate::eval::Val::Bool(b) => Ok(vm::from_bool(b)),
            crate::eval::Val::Text(_) => Err(ExprError::new(ErrorKind::UnitMismatch)),
        }
    }
}

#[inline]
fn check(v: f64) -> Result<f64, ExprError> {
    if policy::NON_FINITE_IS_ERROR && !v.is_finite() {
        Err(ExprError::new(ErrorKind::NonFiniteResult))
    } else {
        Ok(v)
    }
}

impl Constant {
    /// Whether the constant carries a unit.
    #[must_use]
    pub fn has_unit(self) -> bool {
        !self.unit().is_unitless()
    }
}

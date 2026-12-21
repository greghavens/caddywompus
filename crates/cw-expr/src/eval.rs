//! Tree-walking evaluator: the reference path, and the evaluator of text expressions.

use std::borrow::Cow;

use cw_units::{ComplexUnit, DisplaySettings, FormatOptions, format_value_in};

use crate::ast::{Ast, BinOp, NodeId, NodeKind};
use crate::compile::{Ann, Expression, Ty, binop_code, f1_of};
use crate::error::{ErrorKind, ExprError};
use crate::functions::Function;
use crate::lexer::char_index;
use crate::policy;
use crate::vm::{self, Rounding, VariableValues};

/// A value during tree evaluation. Text borrows from the expression or the variables where it
/// can, so that comparing texts (`if(label == 'a'; 1; 2)`) does not allocate.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Val<'a> {
    Num(f64),
    Bool(bool),
    Text(Cow<'a, str>),
}

impl Val<'_> {
    fn num(&self) -> f64 {
        match self {
            Val::Num(v) => *v,
            Val::Bool(b) => vm::from_bool(*b),
            Val::Text(_) => f64::NAN,
        }
    }
}

pub(crate) struct Walker<'a, V: VariableValues + ?Sized> {
    pub ast: &'a Ast,
    pub ann: &'a [Ann],
    pub vars: &'a V,
    /// Display settings for numbers concatenated to text (defaults when `None`).
    pub settings: Option<&'a DisplaySettings>,
}

impl<'a, V: VariableValues + ?Sized> Walker<'a, V> {
    pub fn new(e: &'a Expression, vars: &'a V, settings: Option<&'a DisplaySettings>) -> Self {
        Self {
            ast: &e.ast,
            ann: &e.ann,
            vars,
            settings,
        }
    }

    fn err(&self, kind: ErrorKind, id: NodeId) -> ExprError {
        ExprError::at(
            kind,
            char_index(self.ast.source(), self.ast.node(id).start as usize),
        )
    }

    pub fn eval(&self, id: NodeId) -> Result<Val<'a>, ExprError> {
        let v = self.eval_inner(id)?;
        let v = match (self.ann[id as usize].wrap, v) {
            (Some(u), v) => Val::Num(v.num() * u.conversion_factor() + u.offset()),
            (None, v) => v,
        };
        // As in the bytecode machine, a non-finite intermediate fails the evaluation.
        if policy::NON_FINITE_IS_ERROR
            && let Val::Num(x) = v
            && !x.is_finite()
        {
            return Err(self.err(ErrorKind::NonFiniteResult, id));
        }
        Ok(v)
    }

    fn text_of(&self, id: NodeId, v: Val<'a>) -> Cow<'a, str> {
        match v {
            Val::Text(s) => s,
            Val::Bool(b) => Cow::Borrowed(if b { "true" } else { "false" }),
            Val::Num(x) => {
                let unit = match self.ann[id as usize].ty {
                    Ty::Num { unit, .. } => unit,
                    _ => ComplexUnit::UNITLESS,
                };
                let mut s = String::new();
                let d = DisplaySettings::default();
                format_value_in(
                    x,
                    &unit,
                    &FormatOptions::default(),
                    self.settings.unwrap_or(&d),
                    &mut s,
                );
                Cow::Owned(s)
            }
        }
    }

    fn eval_inner(&self, id: NodeId) -> Result<Val<'a>, ExprError> {
        let ann = &self.ann[id as usize];
        Ok(match &self.ast.node(id).kind {
            NodeKind::Number {
                value, negative, ..
            } => {
                let v = if *negative { -*value } else { *value };
                Val::Num(ann.literal_value(v))
            }
            NodeKind::Constant(c) => Val::Num(c.value()),
            NodeKind::Bool(b) => Val::Bool(*b),
            NodeKind::Text(s) => Val::Text(Cow::Borrowed(s)),
            NodeKind::Name => match (ann.var, ann.unit_operand) {
                (Some(v), _) => {
                    if ann.ty == Ty::Text {
                        Val::Text(Cow::Borrowed(self.vars.text(v).unwrap_or_default()))
                    } else {
                        Val::Num(self.vars.number(v))
                    }
                }
                (None, Some(u)) => Val::Num(u.conversion_factor()),
                (None, None) => return Err(self.err(ErrorKind::InvalidVariable, id)),
            },
            NodeKind::Paren(a) => self.eval(*a)?,
            NodeKind::Neg(a) => Val::Num(-self.eval(*a)?.num()),
            NodeKind::Binary { op, lhs, rhs, .. } => {
                let l = self.eval(*lhs)?;
                let r = self.eval(*rhs)?;
                self.binary(id, *op, *lhs, *rhs, l, r)?
            }
            NodeKind::Call { func, .. } => self.call(id, *func)?,
        })
    }

    fn binary(
        &self,
        id: NodeId,
        op: BinOp,
        lhs: NodeId,
        rhs: NodeId,
        l: Val<'a>,
        r: Val<'a>,
    ) -> Result<Val<'a>, ExprError> {
        if self.ann[id as usize].ty == Ty::Text {
            let mut s = self.text_of(lhs, l).into_owned();
            s.push_str(&self.text_of(rhs, r));
            return Ok(Val::Text(Cow::Owned(s)));
        }
        match (op, &l, &r) {
            (BinOp::Eq, Val::Text(a), Val::Text(b)) => return Ok(Val::Bool(a == b)),
            (BinOp::Ne, Val::Text(a), Val::Text(b)) => return Ok(Val::Bool(a != b)),
            _ => {}
        }
        let (a, b) = (l.num(), r.num());
        let guard = self.ann[id as usize].pow_guard;
        if let Some(n) = guard
            && op == BinOp::Pow
            && b != n
        {
            return Err(self.err(ErrorKind::UnitsDontEval, id));
        }
        let v = vm::apply_binary(binop_code(op, guard), a, b);
        Ok(
            if op.is_comparison() || matches!(op, BinOp::And | BinOp::Or) {
                Val::Bool(vm::truthy(v))
            } else {
                Val::Num(v)
            },
        )
    }

    fn call(&self, id: NodeId, func: Function) -> Result<Val<'a>, ExprError> {
        let args = self.ast.call_args(id);
        let num = |i: usize| -> Result<f64, ExprError> { Ok(self.eval(args[i])?.num()) };
        Ok(match func {
            Function::Pow => {
                let (a, b) = (num(0)?, num(1)?);
                if let Some(n) = self.ann[id as usize].pow_guard
                    && b != n
                {
                    return Err(self.err(ErrorKind::UnitsDontEval, id));
                }
                Val::Num(a.powf(b))
            }
            Function::Floor | Function::Ceil | Function::Round | Function::Sign => {
                let r = match func {
                    Function::Floor => Rounding::Floor,
                    Function::Ceil => Rounding::Ceil,
                    Function::Round => Rounding::Round,
                    _ => Rounding::Sign,
                };
                let (f, o) = match self.ann[args[0] as usize].ty {
                    Ty::Num { unit, .. } if !unit.is_unitless() => {
                        let u = policy::rounding_unit(&unit);
                        (u.conversion_factor(), u.offset())
                    }
                    _ => (1.0, 0.0),
                };
                Val::Num(vm::apply_rounding(r, num(0)?, f, o))
            }
            Function::Max | Function::Min => {
                let mut m = num(0)?;
                for i in 1..args.len() {
                    let v = num(i)?;
                    if (func == Function::Max && v > m) || (func == Function::Min && v < m) {
                        m = v;
                    }
                }
                Val::Num(m)
            }
            Function::If => {
                let c = vm::truthy(num(0)?);
                if policy::IF_EVALUATES_CHOSEN_BRANCH_ONLY {
                    self.eval(args[if c { 1 } else { 2 }])?
                } else {
                    let a = self.eval(args[1])?;
                    let b = self.eval(args[2])?;
                    if c { a } else { b }
                }
            }
            Function::Not => Val::Bool(!vm::truthy(num(0)?)),
            Function::Random => Val::Num(vm::next_random()),
            f => Val::Num(vm::apply_f1(f1_of(f), num(0)?)),
        })
    }
}

/// The result of evaluating an expression of any type.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    /// A number in internal units.
    Number(f64),
    /// A boolean.
    Boolean(bool),
    /// Text.
    Text(String),
}

impl Expression {
    /// Evaluates an expression of any type. Numbers concatenated to text are formatted in
    /// their unit with the given display settings.
    ///
    /// # Errors
    /// As [`Expression::evaluate`].
    pub fn evaluate_value<V: VariableValues + ?Sized>(
        &self,
        vars: &V,
        settings: &DisplaySettings,
    ) -> Result<Value, ExprError> {
        match self.result {
            crate::ResultType::Text => {
                match Walker::new(self, vars, Some(settings)).eval(self.ast.root)? {
                    Val::Text(s) => Ok(Value::Text(s.into_owned())),
                    _ => Err(ExprError::new(ErrorKind::UnitMismatch)),
                }
            }
            crate::ResultType::Boolean => Ok(Value::Boolean(vm::truthy(self.evaluate(vars)?))),
            crate::ResultType::Number(_) => Ok(Value::Number(self.evaluate(vars)?)),
        }
    }

    /// Evaluates a text expression.
    ///
    /// # Errors
    /// [`ErrorKind::UnitMismatch`] when the expression is not text.
    pub fn evaluate_text<V: VariableValues + ?Sized>(
        &self,
        vars: &V,
        settings: &DisplaySettings,
    ) -> Result<String, ExprError> {
        match self.evaluate_value(vars, settings)? {
            Value::Text(s) => Ok(s),
            _ => Err(ExprError::new(ErrorKind::UnitMismatch)),
        }
    }
}

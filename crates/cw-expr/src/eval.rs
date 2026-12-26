//! Tree-walking evaluator: the reference path, and the evaluator of text expressions.

use std::borrow::Cow;

use crate::ast::{Ast, BinOp, NodeId, NodeKind};
use crate::compile::{Ann, Expression, Ty, binop_code, f1_of, rounding_factors};
use crate::error::{ErrorKind, ExprError};
use crate::functions::Function;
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
    pub version: u32,
}

impl<'a, V: VariableValues + ?Sized> Walker<'a, V> {
    pub fn new(e: &'a Expression, vars: &'a V) -> Self {
        Self {
            ast: &e.ast,
            ann: &e.ann,
            vars,
            version: e.version,
        }
    }

    pub fn eval(&self, id: NodeId) -> Result<Val<'a>, ExprError> {
        let v = self.eval_inner(id)?;
        let v = match (self.ann[id as usize].adopt.clone(), v) {
            (Some(u), v) => Val::Num(v.num() * u.conversion_factor() + u.offset()),
            (None, v) => v,
        };
        // As in the bytecode machine, a successful result that is not finite is the
        // non-finite compute error, at every node, not a successful value.
        if let Val::Num(x) = v
            && !x.is_finite()
        {
            return Err(ExprError::new(ErrorKind::NonFiniteResult));
        }
        Ok(v)
    }

    fn fail(&self, id: NodeId) -> Result<(), ExprError> {
        match self.ann[id as usize].fail {
            Some(k) => Err(ExprError::new(k)),
            None => Ok(()),
        }
    }

    fn text_of(&self, id: NodeId, v: Val<'a>) -> Cow<'a, str> {
        match v {
            Val::Text(s) => s,
            Val::Bool(b) => Cow::Borrowed(if b { "true" } else { "false" }),
            Val::Num(x) => {
                let mut s = String::new();
                crate::format::write_concatenated_number(
                    &mut s,
                    x,
                    &self.ann[id as usize].ty.unit(),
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
            NodeKind::Name => match ann.var {
                Some(v) if ann.ty == Ty::Text => {
                    Val::Text(Cow::Borrowed(self.vars.text(v).unwrap_or_default()))
                }
                Some(v) => Val::Num(self.vars.number(v)),
                None => return Err(ExprError::new(ErrorKind::InvalidVariable)),
            },
            NodeKind::Unit { unit, .. } => Val::Num(unit.conversion_factor()),
            NodeKind::Paren(a) => self.eval(*a)?,
            NodeKind::Neg(a) => {
                let v = self.eval(*a)?;
                self.fail(id)?;
                Val::Num(-v.num())
            }
            NodeKind::Binary { op, lhs, rhs } => {
                let l = self.eval(*lhs)?;
                let r = self.eval(*rhs)?;
                self.fail(id)?;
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
        let tolerant = policy::comparisons_use_tolerance(self.version);
        let v =
            vm::apply_binary(binop_code(op, tolerant), l.num(), r.num()).map_err(ExprError::new)?;
        Ok(
            if op.is_comparison() || matches!(op, BinOp::And | BinOp::Or) {
                Val::Bool(v != 0.0)
            } else {
                Val::Num(v)
            },
        )
    }

    fn call(&self, id: NodeId, func: Function) -> Result<Val<'a>, ExprError> {
        let args = self.ast.call_args(id);
        if func == Function::If {
            let c = vm::truthy(self.eval(args[0])?.num(), true);
            return self.eval(args[if c { 1 } else { 2 }]);
        }
        if func == Function::Random {
            return Ok(Val::Num(vm::next_random()));
        }
        let mut vals = [0.0f64; 2];
        for (k, &a) in args.iter().enumerate() {
            vals[k] = self.eval(a)?.num();
        }
        self.fail(id)?;
        let x = vals[0];
        Ok(match func {
            Function::Pow => Val::Num(x.powf(vals[1])),
            Function::Floor | Function::Ceil | Function::Round => {
                let r = match func {
                    Function::Floor => Rounding::Floor,
                    Function::Ceil => Rounding::Ceil,
                    _ => Rounding::Round,
                };
                let (f, o) = rounding_factors(self.ann[args[0] as usize].ty.clone(), self.version);
                Val::Num(vm::apply_rounding(r, x, f, o, self.version))
            }
            Function::Sign => Val::Num(vm::from_bool(x > 0.0)),
            Function::Max | Function::Min => {
                let op = if func == Function::Max {
                    vm::Op::Max
                } else {
                    vm::Op::Min
                };
                Val::Num(vm::apply_binary(op, x, vals[1]).map_err(ExprError::new)?)
            }
            Function::Not => Val::Bool(!vm::truthy(x, true)),
            f => Val::Num(vm::apply_f1(f1_of(f), x).map_err(ExprError::new)?),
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
    /// Evaluates an expression of any type. Numbers joined to text are written in their own
    /// unit with fixed settings (see [`crate::format::write_concatenated_number`]).
    ///
    /// # Errors
    /// As [`Expression::evaluate`].
    pub fn evaluate_value<V: VariableValues + ?Sized>(&self, vars: &V) -> Result<Value, ExprError> {
        match self.result {
            crate::ResultType::Text => match Walker::new(self, vars).eval(self.ast.root)? {
                Val::Text(s) => Ok(Value::Text(s.into_owned())),
                _ => Err(ExprError::new(ErrorKind::UnitMismatch)),
            },
            crate::ResultType::Boolean => {
                Ok(Value::Boolean(vm::truthy(self.evaluate(vars)?, false)))
            }
            crate::ResultType::Number(_) => Ok(Value::Number(self.evaluate(vars)?)),
        }
    }

    /// Evaluates a text expression.
    ///
    /// # Errors
    /// [`ErrorKind::UnitMismatch`] when the expression is not text.
    pub fn evaluate_text<V: VariableValues + ?Sized>(&self, vars: &V) -> Result<String, ExprError> {
        match self.evaluate_value(vars)? {
            Value::Text(s) => Ok(s),
            _ => Err(ExprError::new(ErrorKind::UnitMismatch)),
        }
    }
}

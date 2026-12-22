//! Canonical expression text (the units-manager standardization entry), equations and
//! formatted values.

use core::fmt::Write as _;

use cw_units::{ComplexUnit, DisplaySettings, FormatOptions, format_value_in};

use crate::ast::{BinOp, NodeId, NodeKind};
use crate::compile::Expression;
use crate::error::ExprError;
use crate::policy;
use crate::vm::VariableValues;

/// Writes a number with [`policy::STANDARD_PRECISION`] decimals, trailing zeros hidden.
pub fn write_standard_number(out: &mut String, v: f64) {
    let settings = DisplaySettings {
        general_precision: policy::STANDARD_PRECISION,
        minimum_precision: 0,
        hide_trailing_zeros: true,
        hide_leading_zeros: false,
        scientific_notation: false,
        decimal_point_is_full_stop: true,
        ..DisplaySettings::default()
    };
    let opts = FormatOptions {
        show_units: false,
        ..FormatOptions::default()
    };
    format_value_in(v, &ComplexUnit::UNITLESS, &opts, &settings, out);
}

/// Writes the unit of a number literal after the number so that the text parses back to the
/// same quantity: ` mm`, ` m / s`, and ` / s` for a unit with only a denominator (canonical
/// unit text writes that unit as `1 / s`, and `5 1 / s` would not parse).
pub fn write_unit_after_number(out: &mut String, unit: &ComplexUnit) {
    if unit.is_unitless() {
        return;
    }
    let start = out.len();
    out.push(' ');
    let _ = unit.write_canonical(out);
    if out[start..].starts_with(" 1 / ") {
        out.replace_range(start..start + 3, " ");
    }
}

/// Writes text as a quoted literal, escaping the quote and the escape character.
pub fn write_text_literal(out: &mut String, s: &str) {
    out.push(policy::STANDARD_QUOTE);
    for c in s.chars() {
        if c == policy::STANDARD_QUOTE || c == policy::ESCAPE_CHAR {
            out.push(policy::ESCAPE_CHAR);
        }
        out.push(c);
    }
    out.push(policy::STANDARD_QUOTE);
}

impl Expression {
    /// Appends the canonical text: numbers re-printed with 7 decimals and trailing zeros
    /// hidden, units as abbreviations with the implicit unit appended to bare numbers that
    /// took one, single spaces around binary operators, `; ` between arguments, parentheses
    /// kept.
    pub fn write_standardized(&self, out: &mut String) {
        self.write_node(out, self.ast.root);
    }

    /// The canonical text (see [`Expression::write_standardized`]).
    #[must_use]
    pub fn standardized(&self) -> String {
        let mut s = String::with_capacity(self.ast.source.len() + 8);
        self.write_standardized(&mut s);
        s
    }

    fn write_node(&self, out: &mut String, id: NodeId) {
        let ann = &self.ann[id as usize];
        match &self.ast.node(id).kind {
            NodeKind::Number {
                value, negative, ..
            } => {
                if *negative {
                    out.push('-');
                }
                write_standard_number(out, *value);
                if let Some(u) = ann.literal_unit {
                    write_unit_after_number(out, &u);
                }
            }
            NodeKind::Constant(c) => out.push_str(c.name()),
            NodeKind::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
            NodeKind::Text(s) => write_text_literal(out, s),
            NodeKind::Name => match ann.unit_operand {
                Some(u) if ann.var.is_none() => {
                    let _ = u.write_canonical(out);
                }
                _ => out.push_str(self.ast.text(id)),
            },
            NodeKind::Neg(a) => {
                out.push('-');
                self.write_node(out, *a);
            }
            NodeKind::Paren(a) => {
                out.push('(');
                self.write_node(out, *a);
                out.push(')');
            }
            NodeKind::Binary {
                op,
                lhs,
                rhs,
                juxtaposed,
            } => {
                // Parentheses where the plain text would read back differently: a quantity
                // with a unit before `^` (`(2 mm) ^ 2.0`, not `2 mm ^ 2`, which is two square
                // millimetres), and a compound unit after `*`, `/` or `%` (`7 m / s % (3 m / s)`).
                let group_lhs = *op == BinOp::Pow && self.is_quantity(*lhs);
                let group_rhs = matches!(op, BinOp::Mul | BinOp::Div | BinOp::Mod)
                    && self.has_compound_literal_unit(*rhs);
                self.write_grouped(out, *lhs, group_lhs);
                if *juxtaposed {
                    out.push(' ');
                } else {
                    let sp = policy::binary_operator_spacing();
                    out.push_str(sp);
                    out.push_str(op.symbol());
                    out.push_str(sp);
                }
                self.write_grouped(out, *rhs, group_rhs);
            }
            NodeKind::Call { func, .. } => {
                out.push_str(func.name());
                out.push('(');
                for (i, &a) in self.ast.call_args(id).iter().enumerate() {
                    if i > 0 {
                        out.push_str(policy::STANDARD_ARG_SEPARATOR);
                    }
                    self.write_node(out, a);
                }
                out.push(')');
            }
        }
    }

    fn write_grouped(&self, out: &mut String, id: NodeId, group: bool) {
        if group {
            out.push('(');
            self.write_node(out, id);
            out.push(')');
        } else {
            self.write_node(out, id);
        }
    }

    /// Whether the node is written as a number with a unit, or several side by side.
    fn is_quantity(&self, id: NodeId) -> bool {
        match self.ast.node(id).kind {
            NodeKind::Number { .. } => self.ann[id as usize].literal_unit.is_some(),
            NodeKind::Binary {
                juxtaposed: true, ..
            } => true,
            _ => false,
        }
    }

    /// Whether the node is a number written with a unit of several factors or with a
    /// denominator (`3 m / s`, `5 / s`), which an operator before it would split.
    fn has_compound_literal_unit(&self, id: NodeId) -> bool {
        matches!(self.ast.node(id).kind, NodeKind::Number { .. })
            && self.ann[id as usize]
                .literal_unit
                .is_some_and(|u| u.factors().len() > 1 || u.factors().iter().any(|f| f.power < 0))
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
        match self.evaluate_value(vars, settings)? {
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

/// The equation form `name = expression` (`constructEquation`).
#[must_use]
pub fn construct_equation(name: &str, expression: &str) -> String {
    let mut s = String::with_capacity(name.len() + expression.len() + 3);
    let _ = write!(s, "{name}{}{expression}", policy::EQUATION_SEPARATOR);
    s
}

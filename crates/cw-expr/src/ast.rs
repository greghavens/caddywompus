//! Syntax tree of a parsed expression, stored as a flat node arena.

use cw_units::{ComplexUnit, UnitFactor};

use crate::functions::{Constant, Function};

/// Index of a node in an [`Ast`].
pub type NodeId = u32;

/// A binary operator.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BinOp {
    /// `+` (also text concatenation).
    Add,
    /// `-`.
    Sub,
    /// `*`.
    Mul,
    /// `/`.
    Div,
    /// `%` (modulo).
    Mod,
    /// `^` (right-associative from format version 6, left-associative in the legacy parser).
    Pow,
    /// `>`.
    Gt,
    /// `<`.
    Lt,
    /// `>=`.
    Ge,
    /// `<=`.
    Le,
    /// `==`.
    Eq,
    /// `<>`.
    Ne,
    /// `and`.
    And,
    /// `or`.
    Or,
}

impl BinOp {
    /// The operator as written.
    #[must_use]
    pub const fn symbol(self) -> &'static str {
        match self {
            BinOp::Add => "+",
            BinOp::Sub => "-",
            BinOp::Mul => "*",
            BinOp::Div => "/",
            BinOp::Mod => "%",
            BinOp::Pow => "^",
            BinOp::Gt => ">",
            BinOp::Lt => "<",
            BinOp::Ge => ">=",
            BinOp::Le => "<=",
            BinOp::Eq => "==",
            BinOp::Ne => "<>",
            BinOp::And => "and",
            BinOp::Or => "or",
        }
    }

    /// Whether the operator compares two values.
    #[must_use]
    pub const fn is_comparison(self) -> bool {
        matches!(
            self,
            BinOp::Gt | BinOp::Lt | BinOp::Ge | BinOp::Le | BinOp::Eq | BinOp::Ne
        )
    }
}

/// How a number literal was written, kept so that rebuilt text keeps the typed style.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NumberForm {
    /// Decimal digits with an optional exponent (`1.5e3` has exponent 3).
    Decimal {
        /// The typed exponent, if the literal used one.
        exponent: Option<i32>,
    },
    /// A whole number and a fraction (`1 1/2`), or a lone fraction (`1/2`, under fractional
    /// length display).
    Fraction {
        /// The whole part, if written.
        whole: Option<u64>,
        /// Numerator.
        numerator: u64,
        /// Denominator (a power of two from 2 to 128).
        denominator: u64,
    },
    /// Feet and inches (`1' 2 1/2"`), or a lone fraction of an inch closed by `"` (`1/2"`).
    FeetInches {
        /// Whole feet, if written.
        feet: Option<u64>,
        /// Whole inches, if written.
        inches: Option<u64>,
        /// Numerator of the inch fraction (0 when there is none).
        numerator: u64,
        /// Denominator of the inch fraction.
        denominator: u64,
    },
    /// Whole inches closed by `"` (`5"`).
    Inches,
    /// Degrees, minutes and optionally seconds (`30° 15' 10.5"`).
    DegreesMinutesSeconds {
        /// Degrees.
        degrees: u64,
        /// Minutes.
        minutes: u64,
        /// Seconds, if written (their typed decimals are the literal's precision minus 2).
        seconds: Option<f64>,
    },
}

impl Default for NumberForm {
    fn default() -> Self {
        NumberForm::Decimal { exponent: None }
    }
}

/// Display hints of a number literal, kept so that re-formatting keeps the typed style.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct NumericDetails {
    /// Digits typed after the decimal mark (for a fraction, the decimals of one over its
    /// denominator).
    pub precision: u16,
    /// The written form.
    pub form: NumberForm,
}

impl NumericDetails {
    /// Whether the literal used an exponent (`1.5e3`).
    #[must_use]
    pub const fn is_scientific(&self) -> bool {
        matches!(
            self.form,
            NumberForm::Decimal {
                exponent: Some(_)
            }
        )
    }
}

/// The kind of a node.
#[derive(Debug, Clone, PartialEq)]
pub enum NodeKind {
    /// A number literal, with the unit written right after it, if any. `negative` is set when a
    /// unary minus was folded into the literal (`-20 C` is minus twenty degrees Celsius).
    Number {
        /// The literal's magnitude as written.
        value: f64,
        /// Whether a unary minus applies to the literal.
        negative: bool,
        /// The unit written after the number (`10 mm`, `5"`, `10 m / s`, `mm^2`), or carried
        /// by a special form (`1' 2"` is in feet).
        unit: Option<ComplexUnit>,
        /// The unit's factors as written, in order (a negative power is in the denominator);
        /// rebuilt text writes these. Empty for a special form's unit.
        unit_factors: Box<[UnitFactor]>,
        /// Display hints.
        details: NumericDetails,
        /// Byte span of a parameter name written right after the number that lends its unit to
        /// it (expression versions 0 to 2 only: `5 d1` with `d1` in inches is five inches).
        lent_unit: Option<(u32, u32)>,
    },
    /// A named constant.
    Constant(Constant),
    /// `true` or `false`.
    Bool(bool),
    /// Quoted text.
    Text(Box<str>),
    /// A name standing alone: a parameter reference, decided when the expression is compiled.
    Name,
    /// A unit standing alone, worth one of the unit (`mm`, `m / s`).
    Unit {
        /// The unit.
        unit: ComplexUnit,
        /// Its factors as written, in order.
        factors: Box<[UnitFactor]>,
    },
    /// Unary minus.
    Neg(NodeId),
    /// Parentheses (kept so that they survive re-formatting).
    Paren(NodeId),
    /// A binary operator.
    Binary {
        /// The operator.
        op: BinOp,
        /// Left operand.
        lhs: NodeId,
        /// Right operand.
        rhs: NodeId,
    },
    /// A function call; its arguments are `args[first..first + count]` of the [`Ast`].
    Call {
        /// The function.
        func: Function,
        /// Index of the first argument in the tree's argument table (see [`Ast::call_args`]).
        first: u32,
        /// Number of arguments.
        count: u32,
    },
}

/// A node with its byte span in the source.
#[derive(Debug, Clone, PartialEq)]
pub struct Node {
    /// What the node is.
    pub kind: NodeKind,
    /// Byte offset of the node's first character.
    pub start: u32,
    /// Byte offset just past the node.
    pub end: u32,
}

/// A parsed expression: nodes in a flat arena (children before parents), call arguments in a
/// side table, and the source text.
#[derive(Debug, Clone, PartialEq)]
pub struct Ast {
    pub(crate) source: Box<str>,
    pub(crate) nodes: Vec<Node>,
    pub(crate) args: Vec<NodeId>,
    pub(crate) root: NodeId,
}

impl Ast {
    /// The source text.
    #[must_use]
    pub fn source(&self) -> &str {
        &self.source
    }

    /// All nodes.
    #[must_use]
    pub fn nodes(&self) -> &[Node] {
        &self.nodes
    }

    /// The root node.
    #[must_use]
    pub fn root(&self) -> NodeId {
        self.root
    }

    /// A node.
    #[must_use]
    pub fn node(&self, id: NodeId) -> &Node {
        &self.nodes[id as usize]
    }

    /// The arguments of a call node (empty for other nodes).
    #[must_use]
    pub fn call_args(&self, id: NodeId) -> &[NodeId] {
        match self.node(id).kind {
            NodeKind::Call { first, count, .. } => {
                &self.args[first as usize..(first + count) as usize]
            }
            _ => &[],
        }
    }

    /// The source text of a node.
    #[must_use]
    pub fn text(&self, id: NodeId) -> &str {
        let n = self.node(id);
        &self.source[n.start as usize..n.end as usize]
    }

    /// The names that stand alone in the expression (and the names lending their unit to a
    /// number), in source order, without duplicates. Units are not names; this needs no
    /// parameter table, so it serves dependency extraction before the parameters exist.
    #[must_use]
    pub fn names(&self) -> Vec<&str> {
        let mut seen = std::collections::HashSet::new();
        let mut out: Vec<(u32, &str)> = Vec::new();
        for n in &self.nodes {
            let span = match n.kind {
                NodeKind::Name => Some((n.start, n.end)),
                NodeKind::Number {
                    lent_unit: Some(s), ..
                } => Some(s),
                _ => None,
            };
            if let Some((a, b)) = span {
                let t = &self.source[a as usize..b as usize];
                if seen.insert(t) {
                    out.push((a, t));
                }
            }
        }
        out.sort_by_key(|(s, _)| *s);
        out.into_iter().map(|(_, s)| s).collect()
    }

    /// The parameter references: the same as [`Ast::names`] (units are separate nodes).
    #[must_use]
    pub fn parameter_names(&self) -> Vec<&str> {
        self.names()
    }
}

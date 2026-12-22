//! Syntax tree of a parsed expression, stored as a flat node arena.

use cw_units::UnitFactor;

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
    /// `^` (left-associative; Fusion's power-level fold shape is recorded at registry r2 item 1).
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

/// Display hints of a number literal, kept so that re-formatting keeps the typed style.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct NumericDetails {
    /// Digits typed after the decimal point.
    pub precision: u8,
    /// Whether the literal used an exponent (`1.5e3`).
    pub scientific: bool,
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
        /// The unit written after the number (`10 mm`, `5"`), with its power (`mm^2`).
        unit: Option<UnitFactor>,
        /// Display hints.
        details: NumericDetails,
    },
    /// A named constant.
    Constant(Constant),
    /// `true` or `false`.
    Bool(bool),
    /// Quoted text.
    Text(Box<str>),
    /// A name standing alone: a parameter reference or a unit (`s` in `10 m / s`), decided when
    /// the expression is compiled.
    Name,
    /// Unary minus.
    Neg(NodeId),
    /// Parentheses (kept so that they survive re-formatting).
    Paren(NodeId),
    /// A binary operator. `juxtaposed` marks a sum written as quantities side by side
    /// (`1 ft 2 in`).
    Binary {
        /// The operator.
        op: BinOp,
        /// Left operand.
        lhs: NodeId,
        /// Right operand.
        rhs: NodeId,
        /// Written without an operator.
        juxtaposed: bool,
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

    /// The names that stand alone in the expression, in source order, without duplicates.
    /// Each is a parameter reference unless it names a unit; this needs no parameter table, so
    /// it serves dependency extraction before the parameters exist.
    #[must_use]
    pub fn names(&self) -> Vec<&str> {
        let mut seen = std::collections::HashSet::new();
        let mut out: Vec<(u32, &str)> = Vec::new();
        for (i, n) in self.nodes.iter().enumerate() {
            if n.kind == NodeKind::Name {
                let t = self.text(i as NodeId);
                if seen.insert(t) {
                    out.push((n.start, t));
                }
            }
        }
        out.sort_by_key(|(s, _)| *s);
        out.into_iter().map(|(_, s)| s).collect()
    }

    /// The names that are not units: the parameter references, in source order, without
    /// duplicates.
    #[must_use]
    pub fn parameter_names(&self) -> Vec<&str> {
        self.names()
            .into_iter()
            .filter(|n| cw_units::resolve_name(n).is_none())
            .collect()
    }
}

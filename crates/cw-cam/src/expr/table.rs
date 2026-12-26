//! Parameter tables of the CAM expression language.
//!
//! A table maps names to expressions. Each entry is parsed with the unit its host gives as the
//! default unit of unit-less literals. Lookup of a bare name goes to the built-in constants
//! first, then to the table's own entries, then up the parent chain. While an entry is being
//! evaluated it sits on an evaluation stack; reading a name that is already on the stack yields
//! the circular marker (code 16) instead of recursing, so a self-reference is an error, not an
//! infinite loop.

use std::collections::BTreeMap;

use super::eval::{self, Resolver};
use super::parse::{self, Node};
use super::units::{self, Unit};
use super::value::{ExprCode, Value};

/// One table entry.
#[derive(Clone, Debug, PartialEq)]
pub struct Entry {
    /// Expression text as given.
    pub expression: String,
    /// Default unit of unit-less literals.
    pub unit: Option<Unit>,
    /// Parsed tree, or the parse error code.
    pub tree: Result<Node, ExprCode>,
    /// Change revision of the entry.
    pub revision: u64,
}

/// A parameter table.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Table {
    entries: BTreeMap<String, Entry>,
    pub(crate) flags: BTreeMap<String, bool>,
    next_revision: u64,
}

impl Table {
    /// An empty table.
    #[must_use]
    pub fn new() -> Self {
        Table::default()
    }

    /// Install a local settings snapshot for strategy expressions.
    pub fn set_feature_flags(&mut self, flags: BTreeMap<String, bool>) {
        if self.flags != flags {
            self.flags = flags;
            self.next_revision += 1;
        }
    }

    /// Sets `name` to `expression`, parsed with `unit_name` (a unit spelling, or empty for
    /// none) as the default unit. Returns the parse result code: 0 for a constant expression,
    /// 2 for a lone variable name, 1 for any other valid expression, or the error code (the
    /// entry is still stored, so its value reports the error). An unknown unit spelling is
    /// code 14. No name is refused: an entry named after a built-in constant is stored but
    /// shadowed by the constant, and an entry named `Math` or `Util` replaces that library
    /// object for this table. When the stored entry evaluates as circular the code is 16.
    pub fn set(&mut self, name: &str, expression: &str, unit_name: &str) -> ExprCode {
        let unit = if unit_name.is_empty() {
            None
        } else {
            match units::to_unit(unit_name) {
                Some(u) => Some(u),
                None => return ExprCode::UnitExists,
            }
        };
        let tree = parse::parse(expression, unit).map_err(|e| e.0);
        let code = match &tree {
            Err(code) => *code,
            Ok(Node::Name(n)) if eval::builtin_constant(n).is_none() => ExprCode::ValidVariableName,
            Ok(node) => {
                let mut names = Vec::new();
                node.names(&mut names);
                if names.iter().all(|n| eval::builtin_constant(n).is_some()) {
                    ExprCode::Constant
                } else {
                    ExprCode::Valid
                }
            }
        };
        self.next_revision += 1;
        self.entries.insert(
            name.to_string(),
            Entry {
                expression: expression.to_string(),
                unit,
                tree,
                revision: self.next_revision,
            },
        );
        if code.value() <= 2
            && value_in_chain(&[self], name).error_code() == Some(ExprCode::Circular)
        {
            return ExprCode::Circular;
        }
        code
    }

    /// Removes an entry; true when it existed.
    pub fn remove(&mut self, name: &str) -> bool {
        self.entries.remove(name).is_some()
    }

    /// The entry of `name`.
    #[must_use]
    pub fn entry(&self, name: &str) -> Option<&Entry> {
        self.entries.get(name)
    }

    /// Entry names in sorted order.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.entries.keys().map(String::as_str)
    }

    /// Number of entries.
    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// True when the table has no entries.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// The current change revision (bumped by every `set`).
    #[must_use]
    pub fn revision(&self) -> u64 {
        self.next_revision
    }

    /// The value of `name` in this table (no parents).
    #[must_use]
    pub fn value(&self, name: &str) -> Value {
        value_in_chain(&[self], name)
    }

    /// Names that the entry `name` reads.
    #[must_use]
    pub fn uses(&self, name: &str) -> Vec<String> {
        let mut out = Vec::new();
        if let Some(Entry { tree: Ok(node), .. }) = self.entries.get(name) {
            node.names(&mut out);
        }
        out.retain(|n| eval::builtin_constant(n).is_none());
        out.sort();
        out.dedup();
        out
    }

    /// Entries of this table that read `name` directly.
    #[must_use]
    pub fn used_by(&self, name: &str) -> Vec<String> {
        self.entries
            .keys()
            .filter(|k| self.uses(k).iter().any(|u| u == name))
            .cloned()
            .collect()
    }

    /// Entries in dependency order (every entry after the entries of this table it reads);
    /// entries on a cycle come last in name order.
    #[must_use]
    pub fn ordered_dependencies(&self) -> Vec<String> {
        let mut done: Vec<String> = Vec::new();
        let mut remaining: Vec<String> = self.entries.keys().cloned().collect();
        loop {
            let before = remaining.len();
            remaining.retain(|name| {
                let ready = self
                    .uses(name)
                    .iter()
                    .all(|u| !self.entries.contains_key(u) || done.contains(u));
                if ready {
                    done.push(name.clone());
                }
                !ready
            });
            if remaining.is_empty() || remaining.len() == before {
                break;
            }
        }
        done.extend(remaining);
        done
    }
}

struct ChainResolver<'a> {
    chain: &'a [&'a Table],
    /// Table index of the entry being evaluated (lookups start there).
    level: usize,
    stack: Vec<(usize, String)>,
}

impl ChainResolver<'_> {
    fn value_at(&mut self, start: usize, name: &str) -> Value {
        for idx in start..self.chain.len() {
            let Some(entry) = self.chain[idx].entries.get(name) else {
                continue;
            };
            if self.stack.iter().any(|(i, n)| *i == idx && n == name) {
                let mut names: Vec<String> = self.stack.iter().map(|(_, n)| n.clone()).collect();
                if let Some(pos) = names.iter().position(|n| n == name) {
                    names.drain(..pos);
                }
                return Value::Circular(names);
            }
            return match &entry.tree {
                Err(code) => Value::error(*code),
                Ok(node) => {
                    self.stack.push((idx, name.to_string()));
                    let saved = self.level;
                    self.level = idx;
                    let v = eval::evaluate(node, self);
                    self.level = saved;
                    self.stack.pop();
                    v
                }
            };
        }
        Value::missing(name)
    }
}

impl Resolver for ChainResolver<'_> {
    fn resolve(&mut self, name: &str) -> Value {
        let level = self.level;
        self.value_at(level, name)
    }

    fn feature_flag(&self, name: &str) -> bool {
        self.chain
            .iter()
            .find_map(|table| table.flags.get(name).copied())
            .unwrap_or_else(|| eval::default_feature_flag(name))
    }
    fn defines(&self, name: &str) -> bool {
        self.chain[self.level..]
            .iter()
            .any(|t| t.entries.contains_key(name))
    }
}

/// The value of `name` looked up through a chain of tables (`chain[0]` is the innermost,
/// later tables are its parents).
#[must_use]
pub fn value_in_chain(chain: &[&Table], name: &str) -> Value {
    if let Some(v) = eval::builtin_constant(name) {
        return v;
    }
    let mut r = ChainResolver {
        chain,
        level: 0,
        stack: Vec::new(),
    };
    r.value_at(0, name)
}

/// Evaluates a free expression against a chain of tables.
#[must_use]
pub fn evaluate_in_chain(chain: &[&Table], expression: &str, default_unit: Option<Unit>) -> Value {
    match parse::parse(expression, default_unit) {
        Err(e) => Value::error(e.0),
        Ok(node) => {
            let mut r = ChainResolver {
                chain,
                level: 0,
                stack: Vec::new(),
            };
            eval::evaluate(&node, &mut r)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn set_reports_result_codes() {
        let mut t = Table::new();
        assert_eq!(t.set("a", "2*PI", ""), ExprCode::Constant);
        assert_eq!(t.set("b", "a", ""), ExprCode::ValidVariableName);
        assert_eq!(t.set("c", "a + 1", ""), ExprCode::Valid);
        assert_eq!(t.set("d", "1 +", ""), ExprCode::SyntaxExpression);
        assert_eq!(t.set("e", "1", "furlong"), ExprCode::UnitExists);
        // Nothing is refused: a stored PI is shadowed by the constant.
        assert_eq!(t.set("PI", "3", ""), ExprCode::Constant);
        assert_eq!(t.value("PI"), Value::Double(std::f64::consts::PI));
        assert_eq!(t.set("loop", "loop + 1", ""), ExprCode::Circular);
        assert_eq!(
            t.value("nowhere").error_code(),
            Some(ExprCode::VariableExists)
        );
        assert_eq!(t.value("nowhere").missing_symbol_name(), Some("nowhere"));
        // A table entry named Math replaces the library object.
        t.set("s", "sin(0)", "");
        assert_eq!(t.value("s"), Value::Double(0.0));
        t.set("Math", "1", "");
        assert_eq!(t.value("s").error_code(), Some(ExprCode::InvalidValueData));
        t.set("s2", "Math.cos(0)", "");
        assert_eq!(t.value("s2").error_code(), Some(ExprCode::InvalidValueData));
        assert_eq!(t.value("INVALID").as_f64().map(f64::is_nan), Some(true));
        assert_eq!(t.value("d").error_code(), Some(ExprCode::SyntaxExpression));
    }

    #[test]
    fn default_unit_converts_literals() {
        let mut t = Table::new();
        t.set("len", "2", "in");
        assert_eq!(t.value("len"), Value::Double(50.8));
        t.set("len2", "2mm", "in");
        assert_eq!(t.value("len2"), Value::Int(2));
    }

    #[test]
    fn circular_references_are_errors() {
        let mut t = Table::new();
        t.set("a", "a + 1", "");
        let v = t.value("a");
        assert_eq!(v.error_code(), Some(ExprCode::Circular));
        assert_eq!(v.circular_dependencies(), ["a".to_string()]);
        t.set("x", "y", "");
        t.set("y", "z + 1", "");
        t.set("z", "x * 2", "");
        let v = t.value("x");
        assert_eq!(v.error_code(), Some(ExprCode::Circular));
        assert_eq!(v.circular_dependencies(), ["x", "y", "z"]);
    }

    #[test]
    fn dependencies_and_refresh() {
        let mut t = Table::new();
        t.set("a", "1", "");
        t.set("b", "a * 2", "");
        t.set("c", "b + a", "");
        assert_eq!(t.value("c"), Value::Int(3));
        t.set("a", "5", "");
        assert_eq!(t.value("c"), Value::Int(15));
        assert_eq!(t.uses("c"), vec!["a", "b"]);
        assert_eq!(t.used_by("a"), vec!["b", "c"]);
        assert_eq!(t.ordered_dependencies(), vec!["a", "b", "c"]);
    }

    #[test]
    fn parent_chain_and_dotted_names() {
        let mut doc = Table::new();
        doc.set("stock.xLow", "-10", "mm");
        let mut op = Table::new();
        op.set("offset", "stock.xLow + 2", "mm");
        assert_eq!(value_in_chain(&[&op, &doc], "offset"), Value::Int(-8));
        assert_eq!(op.value("offset").missing_symbol_name(), Some("stock.xLow"));
        assert_eq!(
            evaluate_in_chain(&[&op, &doc], "offset * 2", None),
            Value::Int(-16)
        );
    }
}

//! User parameter export and import as comma-separated values (design-structure.md §6.3).
//!
//! The file is UTF-8 with a header row and one row per parameter in six columns: name,
//! unit, expression, value, comment, favorite. A field containing a comma, a double
//! quote or a line break is double-quoted, with inner quotes doubled, so a comment may
//! span lines.
//!
//! Import refuses the whole file (code 3) when the name does not end in `.csv` (letter
//! case ignored), when the file cannot be read, is not UTF-8 or has an unterminated
//! quote, when it has fewer than two rows, or when the header has fewer than six
//! columns. Each data row is then validated; a row with a problem is skipped without an
//! error ([`RowStatus`]). A name that collides with an existing parameter is renamed to
//! `<name>_<k>` with the smallest free `k ≥ 1`. The remaining rows are created in file
//! order in one undo step; their expressions are then applied in dependency order, and a
//! row whose expression fails (or that references a failed row) is removed again.
//! Favourites are applied last.

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::Path;

use cw_expr::{ParameterUnit, is_valid_parameter_name, parse};

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::{Op, ParamEdit, UserParamSource};
use crate::params::{ParamOwner, ParamStore, is_text};
use crate::types::ParamKey;

/// The header row of an export (the fifth title is plural, as the reference writes it).
pub const CSV_HEADER: [&str; 6] = [
    "Name",
    "Unit",
    "Expression",
    "Value",
    "Comments",
    "Favorite",
];

/// The outcome of one imported row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RowStatus {
    /// Created (possibly under a new name).
    Imported,
    /// Every field is empty.
    EmptyRow,
    /// Fewer fields than the header's six columns.
    WrongFieldCount,
    /// The favourite field is not a boolean word.
    BadFavorite,
    /// The name field is empty.
    EmptyName,
    /// The name is not a valid parameter name.
    InvalidName,
    /// The unit is not a unit, `Text` or empty.
    InvalidUnit,
    /// Another row of the file has the same name.
    DuplicateName,
    /// The expression field is empty.
    EmptyExpression,
    /// The expression does not parse.
    InvalidExpression,
    /// The rows reference each other in a cycle.
    CyclicDependency,
    /// The expression references a parameter that exists neither in the design nor in
    /// the file.
    UnknownReference,
    /// The expression references a row that is not imported.
    ReferenceNotImported,
    /// The row was created but its expression failed to apply (or references a row
    /// whose expression failed), so it was removed again.
    ExpressionFailed,
}

/// The report of an import.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ImportReport {
    /// Per data row, in file order: the status and the name the row was created under.
    pub rows: Vec<(RowStatus, String)>,
}

/// Splits CSV text into rows of fields. `None` for an unterminated quoted field.
fn parse_csv(text: &str) -> Option<Vec<Vec<String>>> {
    parse_rows(text, false)
}

pub(crate) fn parse_rows(text: &str, skip_spaces: bool) -> Option<Vec<Vec<String>>> {
    let mut rows = Vec::new();
    let mut row = Vec::new();
    let mut field = String::new();
    let mut quoted = false;
    let mut at_field_start = true;
    let mut chars = text.chars().peekable();
    let mut any = false;
    while let Some(c) = chars.next() {
        any = true;
        if quoted {
            if c == '"' {
                if chars.peek() == Some(&'"') {
                    chars.next();
                    field.push('"');
                } else {
                    quoted = false;
                }
            } else {
                field.push(c);
            }
            continue;
        }
        match c {
            ' ' if skip_spaces && at_field_start => {}
            '"' if at_field_start => {
                quoted = true;
                at_field_start = false;
            }
            ',' => {
                row.push(std::mem::take(&mut field));
                at_field_start = true;
            }
            '\r' if chars.peek() == Some(&'\n') => {}
            '\n' => {
                row.push(std::mem::take(&mut field));
                rows.push(std::mem::take(&mut row));
                at_field_start = true;
                any = false;
            }
            _ => {
                field.push(c);
                at_field_start = false;
            }
        }
    }
    if quoted {
        return None;
    }
    if any {
        row.push(field);
        rows.push(row);
    }
    Some(rows)
}

/// Writes one CSV field.
pub(crate) fn write_field(out: &mut String, field: &str) {
    if field.contains([',', '"', '\n', '\r']) {
        out.push('"');
        out.push_str(&field.replace('"', "\"\""));
        out.push('"');
    } else {
        out.push_str(field);
    }
}

/// Reads a favourite field: a boolean word in any letter case; empty is not a favourite.
fn parse_favorite(field: &str) -> Option<bool> {
    match field.trim().to_ascii_lowercase().as_str() {
        "true" => Some(true),
        "false" | "" => Some(false),
        _ => None,
    }
}

/// Whether a unit field names a valid parameter unit.
fn valid_unit(unit: &str) -> bool {
    unit.is_empty() || unit == "Text" || cw_units::parse_unit(unit).is_ok()
}

/// One data row after field checks.
#[derive(Debug)]
struct Row {
    status: RowStatus,
    name: String,
    unit: String,
    expression: String,
    comment: String,
    favorite: bool,
    references: Vec<String>,
}

impl Design {
    /// `exportUserParameters(parameters, filename)`: writes the parameters as CSV.
    ///
    /// # Errors
    /// Code 3 for a stale parameter or a file that cannot be written.
    pub fn export_user_parameters(
        &self,
        parameters: &[ParamKey],
        path: &Path,
    ) -> DesignResult<bool> {
        api(|| {
            let store = self.param_store();
            let mut out = String::new();
            out.push_str(&CSV_HEADER.join(","));
            out.push('\n');
            for key in parameters {
                if key.design != self.state().uid {
                    return Err(DesignError::bad_call(
                        "the parameter belongs to another design",
                    ));
                }
                let p = store
                    .param(key.index)
                    .ok_or_else(|| DesignError::bad_call("the parameter no longer exists"))?;
                let value = match p.unit() {
                    ParameterUnit::Text => store
                        .table()
                        .text_value(store.record(key.index).map_or(u32::MAX, |r| r.table_id))
                        .unwrap_or_default()
                        .to_owned(),
                    ParameterUnit::Number(u) => store
                        .value(key.index)
                        .map(|v| format!("{}", u.from_internal(v)))
                        .unwrap_or_default(),
                };
                let unit = store.unit_text(key.index).unwrap_or_default();
                let fields = [
                    p.name(),
                    unit.as_str(),
                    p.expression(),
                    value.as_str(),
                    p.comment(),
                    if p.is_favorite() { "true" } else { "false" },
                ];
                for (k, f) in fields.iter().enumerate() {
                    if k > 0 {
                        out.push(',');
                    }
                    write_field(&mut out, f);
                }
                out.push('\n');
            }
            std::fs::write(path, out)
                .map_err(|e| DesignError::bad_call(format!("cannot write the file: {e}")))?;
            Ok(true)
        })
    }

    /// `importUserParameters(filename)`: creates user parameters from a CSV file. Rows with
    /// a problem are skipped without an error; see the module documentation.
    ///
    /// # Errors
    /// Code 3 for a file-level problem or a failing request.
    pub fn import_user_parameters(&mut self, path: &Path) -> DesignResult<ImportReport> {
        api(|| {
            let ext_ok = path
                .extension()
                .and_then(|e| e.to_str())
                .is_some_and(|e| e.eq_ignore_ascii_case("csv"));
            if !ext_ok {
                return Err(DesignError::bad_call(
                    "the file must have the .csv extension",
                ));
            }
            let bytes = std::fs::read(path)
                .map_err(|e| DesignError::bad_call(format!("cannot open the file: {e}")))?;
            let text = String::from_utf8(bytes)
                .map_err(|_| DesignError::bad_call("the file is not UTF-8"))?;
            let text = text.strip_prefix('\u{feff}').unwrap_or(&text);
            let table = parse_csv(text)
                .ok_or_else(|| DesignError::bad_call("the file format is not readable"))?;
            if table.len() < 2 {
                return Err(DesignError::bad_call(
                    "the file needs a header row and at least one data row",
                ));
            }
            if table[0].len() < CSV_HEADER.len() {
                return Err(DesignError::bad_call(
                    "the header row has fewer than six columns",
                ));
            }
            let mut rows = self.validate_rows(&table[1..]);
            self.fix_name_clashes(&mut rows);
            self.create_rows(&mut rows)?;
            Ok(ImportReport {
                rows: rows.into_iter().map(|r| (r.status, r.name)).collect(),
            })
        })
    }

    /// Field checks, file duplicates and reference checks.
    fn validate_rows(&self, data: &[Vec<String>]) -> Vec<Row> {
        let mut rows: Vec<Row> = data
            .iter()
            .map(|fields| {
                let f = |k: usize| fields.get(k).map_or("", |s| s.as_str()).to_owned();
                let mut row = Row {
                    status: RowStatus::Imported,
                    name: f(0).trim().to_owned(),
                    unit: f(1).trim().to_owned(),
                    expression: f(2).trim().to_owned(),
                    comment: f(4),
                    favorite: false,
                    references: Vec::new(),
                };
                row.status = if fields.iter().all(|s| s.trim().is_empty()) {
                    RowStatus::EmptyRow
                } else if fields.len() < CSV_HEADER.len() {
                    RowStatus::WrongFieldCount
                } else if let Some(fav) = parse_favorite(&f(5)) {
                    row.favorite = fav;
                    if row.name.is_empty() {
                        RowStatus::EmptyName
                    } else if !is_valid_parameter_name(&row.name) {
                        RowStatus::InvalidName
                    } else if !valid_unit(&row.unit) {
                        RowStatus::InvalidUnit
                    } else if row.expression.is_empty() {
                        RowStatus::EmptyExpression
                    } else {
                        match parse(&row.expression) {
                            Ok(ast) => {
                                row.references = ast
                                    .parameter_names()
                                    .into_iter()
                                    .map(str::to_owned)
                                    .collect();
                                RowStatus::Imported
                            }
                            Err(_) => RowStatus::InvalidExpression,
                        }
                    }
                } else {
                    RowStatus::BadFavorite
                };
                row
            })
            .collect();
        // Names duplicated within the file: every occurrence is refused.
        let mut counts: HashMap<String, usize> = HashMap::new();
        for r in rows.iter().filter(|r| r.status == RowStatus::Imported) {
            *counts.entry(r.name.clone()).or_default() += 1;
        }
        for r in &mut rows {
            if r.status == RowStatus::Imported && counts[&r.name] > 1 {
                r.status = RowStatus::DuplicateName;
            }
        }
        let store = self.param_store();
        let file_rows: HashMap<String, usize> = rows
            .iter()
            .enumerate()
            .filter(|(_, r)| !r.name.is_empty())
            .map(|(k, r)| (r.name.clone(), k))
            .collect();
        for row in rows.iter_mut() {
            if row.status != RowStatus::Imported {
                continue;
            }
            let unknown = row
                .references
                .iter()
                .any(|n| store.index_by_name(n).is_none() && !file_rows.contains_key(n));
            if unknown {
                row.status = RowStatus::UnknownReference;
            }
        }
        // Cycles among file rows (references resolve to file rows by name first).
        let edges = |rows: &[Row], k: usize| -> Vec<usize> {
            rows[k]
                .references
                .iter()
                .filter_map(|n| file_rows.get(n).copied())
                .collect()
        };
        for k in 0..rows.len() {
            if rows[k].status != RowStatus::Imported {
                continue;
            }
            let mut stack = edges(&rows, k);
            let mut seen = BTreeSet::new();
            while let Some(n) = stack.pop() {
                if n == k {
                    rows[k].status = RowStatus::CyclicDependency;
                    break;
                }
                if seen.insert(n) {
                    stack.extend(edges(&rows, n));
                }
            }
        }
        // A reference to a row that is not imported refuses the row, transitively.
        loop {
            let mut changed = false;
            for k in 0..rows.len() {
                if rows[k].status != RowStatus::Imported {
                    continue;
                }
                if edges(&rows, k)
                    .iter()
                    .any(|n| rows[*n].status != RowStatus::Imported)
                {
                    rows[k].status = RowStatus::ReferenceNotImported;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        rows
    }

    /// Renames rows whose name an existing parameter already has.
    fn fix_name_clashes(&self, rows: &mut [Row]) {
        let store = self.param_store();
        let taken = |rows: &[Row], name: &str, me: usize| {
            store.index_by_name(name).is_some()
                || rows
                    .iter()
                    .enumerate()
                    .any(|(j, r)| j != me && r.status == RowStatus::Imported && r.name == name)
        };
        for k in 0..rows.len() {
            if rows[k].status != RowStatus::Imported || store.index_by_name(&rows[k].name).is_none()
            {
                continue;
            }
            let base = rows[k].name.clone();
            let mut n = 1u64;
            while taken(rows, &format!("{base}_{n}"), k) {
                n += 1;
            }
            rows[k].name = format!("{base}_{n}");
        }
    }

    /// Creates the imported rows, applies their expressions in dependency order, removes
    /// the rows whose expression fails and applies the favourites, in one transaction.
    fn create_rows(&mut self, rows: &mut [Row]) -> DesignResult<()> {
        let base = self.state().next_index;
        let mut probe: ParamStore = self.param_store().clone();
        let mut ops = Vec::new();
        let mut index_of: BTreeMap<usize, u64> = BTreeMap::new();
        let mut next = base;
        for (k, r) in rows.iter().enumerate() {
            if r.status != RowStatus::Imported {
                continue;
            }
            let source = if r.unit == "Text" {
                let mut lit = String::new();
                cw_expr::format::write_text_literal(&mut lit, "");
                UserParamSource::Expression(lit)
            } else {
                UserParamSource::Value(0.0)
            };
            probe
                .add_user(next, 0, &r.name, &source, &r.unit, &r.comment)
                .map_err(|e| DesignError::bad_call(e.to_string()))?;
            ops.push(Op::AddUserParameter {
                name: r.name.clone(),
                source,
                unit: r.unit.clone(),
                comment: r.comment.clone(),
            });
            index_of.insert(k, next);
            next += 1;
        }
        if index_of.is_empty() {
            return Ok(());
        }
        // Second pass: settle rows once every file row they reference is settled.
        let refs: BTreeMap<usize, Vec<usize>> = index_of
            .keys()
            .map(|k| {
                let deps = rows[*k]
                    .references
                    .iter()
                    .filter_map(|n| {
                        index_of
                            .keys()
                            .copied()
                            .find(|j| rows[*j].name == *n && j != k)
                    })
                    .collect();
                (*k, deps)
            })
            .collect();
        let mut pending: BTreeSet<usize> = index_of.keys().copied().collect();
        let mut failed: BTreeSet<usize> = BTreeSet::new();
        while !pending.is_empty() {
            let ready: Vec<usize> = pending
                .iter()
                .copied()
                .filter(|k| refs[k].iter().all(|d| !pending.contains(d)))
                .collect();
            if ready.is_empty() {
                // Only reachable through references the cycle check could not see; the
                // rest cannot settle.
                failed.extend(pending.iter().copied());
                break;
            }
            for k in ready {
                pending.remove(&k);
                if refs[&k].iter().any(|d| failed.contains(d)) {
                    failed.insert(k);
                    continue;
                }
                let edit = (
                    index_of[&k],
                    ParamEdit::Expression(rows[k].expression.clone()),
                );
                if probe.modify(std::slice::from_ref(&edit)).is_ok() {
                    ops.push(Op::ModifyParameters(vec![edit]));
                } else {
                    failed.insert(k);
                }
            }
        }
        for k in failed.iter().rev() {
            rows[*k].status = RowStatus::ExpressionFailed;
            ops.push(Op::DeleteParameter(index_of[k]));
        }
        for (k, i) in &index_of {
            if !failed.contains(k) && rows[*k].favorite {
                ops.push(Op::SetParameterFavorite(*i, true));
            }
        }
        self.commit_ops("import parameters", ops)
    }

    /// Whether every listed parameter is a user parameter of this design.
    #[must_use]
    pub fn are_user_parameters(&self, parameters: &[ParamKey]) -> bool {
        parameters.iter().all(|k| {
            k.design == self.state().uid
                && matches!(
                    self.param_store().record(k.index).map(|r| &r.owner),
                    Some(ParamOwner::User)
                )
        })
    }

    /// Whether a parameter is a text parameter.
    #[must_use]
    pub fn is_text_parameter(&self, key: ParamKey) -> bool {
        key.design == self.state().uid && self.param_store().param(key.index).is_some_and(is_text)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csv_parsing_handles_quotes_and_line_breaks() {
        let rows = parse_csv("a,b\r\n\"x,1\",\"multi\nline \"\"q\"\"\"\n").unwrap();
        assert_eq!(rows, vec![vec!["a", "b"], vec!["x,1", "multi\nline \"q\""]]);
        assert!(parse_csv("\"open").is_none());
        let mut s = String::new();
        write_field(&mut s, "a\"b,c");
        assert_eq!(s, "\"a\"\"b,c\"");
    }

    #[test]
    fn favorite_words_ignore_case() {
        assert_eq!(parse_favorite("TRUE"), Some(true));
        assert_eq!(parse_favorite("False"), Some(false));
        assert_eq!(parse_favorite("yes"), None);
    }
}

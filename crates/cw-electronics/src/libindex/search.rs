//! Library search: the SQL a search input turns into, and its result page.
//!
//! A search is one `SELECT` over `components_v1` (one row per component and
//! library, its best device first) or `packages_v1`, scored by how well the
//! words match, filtered, ordered and paged. The statement without the total
//! count is kept with the page so it can be run again with `execute_query`.

use super::qtnum::format_g;
use super::quantity::parse_quantity;
use super::query::{QueryResult, QueryValue, execute_query};
use super::views::{DesignLibraries, ViewScope};
use super::{LibraryError, LibraryErrorCode};

/// Search target: components.
pub const TARGET_COMPONENTS: i32 = 0;
/// Search target: packages.
pub const TARGET_PACKAGES: i32 = 1;

/// Every text field of a component search.
pub const ALL_TEXT_FIELDS: u32 = 0x7f;
/// The text fields a package search can use (name, description, library,
/// package).
pub const PACKAGE_TEXT_FIELDS: u32 = 0x0f;

/// Attribute comparisons.
pub mod comparison {
    /// Equal (several values allowed).
    pub const EQUAL: i32 = 0;
    /// Not equal.
    pub const NOT_EQUAL: i32 = 1;
    /// Less than (quantity).
    pub const LESS: i32 = 2;
    /// Less or equal (quantity).
    pub const LESS_EQUAL: i32 = 3;
    /// Greater than (quantity).
    pub const GREATER: i32 = 4;
    /// Greater or equal (quantity).
    pub const GREATER_EQUAL: i32 = 5;
    /// Contains.
    pub const CONTAINS: i32 = 6;
    /// Wildcard match.
    pub const LIKE: i32 = 7;
    /// The attribute exists.
    pub const EXISTS: i32 = 8;
}

/// The names whose values the value search compares.
pub const VALUE_ATTRIBUTES: [&str; 4] = ["VALUE", "RESISTANCE", "CAPACITANCE", "INDUCTANCE"];

/// Largest search statement, in UTF-8 bytes.
pub const MAX_SEARCH_SQL: usize = 100_000;

/// One attribute filter.
#[derive(Clone, Debug, PartialEq)]
pub struct AttributeFilter {
    /// Attribute name (compared case-insensitively).
    pub name: String,
    /// The comparison, see [`comparison`].
    pub op: i32,
    /// Values; several only with Equal.
    pub values: Vec<String>,
}

/// What to search for. Fields hold raw values; they are checked when the
/// search runs.
#[derive(Clone, Debug, PartialEq)]
pub struct SearchInput {
    /// 0 components, 1 packages.
    pub target: i32,
    /// The search text.
    pub text: String,
    /// 0 all words, 1 any word, 2 phrase, 3 wildcard.
    pub text_match: i32,
    /// Text fields (flags).
    pub text_fields: u32,
    /// Library types (flags: 1 local, 2 managed, 4 hub).
    pub library_types: u32,
    /// Only libraries in use.
    pub active_only: bool,
    /// Package name pattern (`*`, `?`).
    pub package_name: String,
    /// 0 any, 1 SMD, 2 through-hole, 3 mixed, 4 no pads.
    pub mount_type: i32,
    /// Only components with a 3D model.
    pub requires_3d_model: bool,
    /// Quantity matched against the value attributes.
    pub value: String,
    /// 0 relevance, 1 name, 2 library, 3 package.
    pub sort_by: i32,
    /// Ascending (ignored for relevance).
    pub sort_ascending: bool,
    /// First hit.
    pub offset: i32,
    /// Hits per page.
    pub limit: i32,
    /// Libraries by URN or path (any of them).
    pub libraries: Vec<String>,
    /// Attribute filters (all of them).
    pub attribute_filters: Vec<AttributeFilter>,
    /// Only libraries of the design.
    pub in_design: bool,
    /// Libraries of the design first.
    pub prefer_design: bool,
    /// The design both refer to.
    pub design: Option<DesignLibraries>,
}

impl SearchInput {
    /// A new input with the defaults.
    pub fn new(text: &str) -> Self {
        Self {
            target: TARGET_COMPONENTS,
            text: text.to_string(),
            text_match: 0,
            text_fields: ALL_TEXT_FIELDS,
            library_types: 7,
            active_only: false,
            package_name: String::new(),
            mount_type: 0,
            requires_3d_model: false,
            value: String::new(),
            sort_by: 0,
            sort_ascending: true,
            offset: 0,
            limit: 50,
            libraries: Vec::new(),
            attribute_filters: Vec::new(),
            in_design: false,
            prefer_design: false,
            design: None,
        }
    }

    /// Adds a filter.
    pub fn add_attribute_filter(&mut self, name: &str, op: i32, value: &str) {
        self.attribute_filters.push(AttributeFilter {
            name: name.into(),
            op,
            values: vec![value.into()],
        });
    }

    /// Adds an Equal filter matching any of `values`.
    pub fn add_attribute_any_of(&mut self, name: &str, values: &[&str]) {
        self.attribute_filters.push(AttributeFilter {
            name: name.into(),
            op: comparison::EQUAL,
            values: values.iter().map(|v| v.to_string()).collect(),
        });
    }
}

fn invalid(m: impl Into<String>) -> LibraryError {
    LibraryError {
        code: LibraryErrorCode::InvalidArgument,
        message: m.into(),
    }
}

fn validate_filter(f: &AttributeFilter) -> Result<(), LibraryError> {
    if !(0..=8).contains(&f.op) {
        return Err(invalid("Unknown comparison."));
    }
    if f.name.trim().is_empty() {
        return Err(invalid("An attribute filter needs a name."));
    }
    if f.op == comparison::EXISTS {
        return Ok(());
    }
    if f.values.is_empty() {
        return Err(invalid(format!(
            "The attribute filter on {} needs a value.",
            f.name
        )));
    }
    if f.values.len() >= 2 && f.op != comparison::EQUAL {
        return Err(invalid("Several values are only allowed with Equal."));
    }
    if (comparison::LESS..=comparison::GREATER_EQUAL).contains(&f.op)
        && parse_quantity(&f.values[0]).is_none()
    {
        return Err(invalid(format!(
            "{} is not a quantity; numeric comparison needs one such as 10k or 1%.",
            f.values[0]
        )));
    }
    Ok(())
}

/// Checks a search input.
pub fn validate(input: &SearchInput) -> Result<(), LibraryError> {
    if !(0..2).contains(&input.target) {
        return Err(invalid("target is not a known target."));
    }
    if !(0..4).contains(&input.text_match) {
        return Err(invalid("textMatch is not a known text match."));
    }
    if !(0..5).contains(&input.mount_type) {
        return Err(invalid("mountType is not a known mount type."));
    }
    if !(0..4).contains(&input.sort_by) {
        return Err(invalid("sortBy is not a known sort field."));
    }
    if !(1..=500).contains(&input.limit) {
        return Err(invalid("limit must be between 1 and 500."));
    }
    if input.offset < 0 {
        return Err(invalid("offset must not be negative."));
    }
    if (input.in_design || input.prefer_design) && input.design.is_none() {
        return Err(invalid("inDesign and preferDesign need a design."));
    }
    if input.library_types & 7 == 0 {
        return Err(invalid("libraryTypes selects no library type."));
    }
    let packages = input.target == TARGET_PACKAGES;
    if packages && (!input.value.is_empty() || !input.attribute_filters.is_empty()) {
        return Err(invalid(
            "value and attribute filters apply to component searches only.",
        ));
    }
    let mask = if packages {
        PACKAGE_TEXT_FIELDS
    } else {
        ALL_TEXT_FIELDS
    };
    if !input.text.trim().is_empty() && input.text_fields & mask == 0 {
        return Err(invalid(if packages {
            "textFields selects no field a package search can match."
        } else {
            "textFields selects no field."
        }));
    }
    if !input.value.trim().is_empty() && parse_quantity(&input.value).is_none() {
        return Err(invalid(format!(
            "{} is not a quantity such as 10k or 100nF.",
            input.value
        )));
    }
    for f in &input.attribute_filters {
        validate_filter(f)?;
    }
    Ok(())
}

/// Quotes an SQL string literal.
pub fn quote(s: &str) -> String {
    format!("'{}'", s.replace('\'', "''"))
}

/// Escapes `%`, `_` and `\` for a LIKE pattern.
pub fn escape_like(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        if matches!(c, '%' | '_' | '\\') {
            out.push('\\');
        }
        out.push(c);
    }
    out
}

/// Turns `*` and `?` into LIKE wildcards, escaping the rest.
pub fn wildcard_like(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '*' => out.push('%'),
            '?' => out.push('_'),
            '%' | '_' | '\\' => {
                out.push('\\');
                out.push(c);
            }
            c => out.push(c),
        }
    }
    out
}

fn like(field: &str, pattern: &str) -> String {
    format!("{field} LIKE {} ESCAPE '\\'", quote(pattern))
}

fn attr_exists(cond: &str) -> String {
    format!(
        "COALESCE(c.technology_id IN (SELECT a.technology_id FROM attributes_v1 a WHERE {cond}), 0)"
    )
}

fn unit_clause(unit: &str) -> String {
    if unit.is_empty() {
        String::new()
    } else {
        format!(" AND (a.value_unit = {} OR a.value_unit = '')", quote(unit))
    }
}

/// The numeric match of a quantity: equal within one part in 10⁹, and the
/// same unit or none.
fn value_condition(value: f64, unit: &str) -> String {
    format!(
        "(abs(a.value_num - {}) <= {}{})",
        format_g(value, 17),
        format_g(value.abs() * 1e-9, 17),
        unit_clause(unit)
    )
}

fn value_match(input: &SearchInput) -> String {
    let names: Vec<String> = VALUE_ATTRIBUTES.iter().map(|n| quote(n)).collect();
    let q = parse_quantity(&input.value);
    let cond = q
        .map(|q| value_condition(q.value, &q.unit))
        .unwrap_or_default();
    attr_exists(&format!(
        "a.name COLLATE NOCASE IN ({}) AND {cond}",
        names.join(", ")
    ))
}

const GENERIC: &str = "(c.is_generic = 1 AND c.package_id IS NOT NULL)";

/// The words of the text, as escaped LIKE fragments, and whether any word
/// suffices.
fn words(input: &SearchInput) -> (Vec<String>, bool) {
    let raw: Vec<String> = if input.text_match == 2 {
        let t = input.text.trim();
        if t.is_empty() {
            Vec::new()
        } else {
            vec![t.to_string()]
        }
    } else {
        input
            .text
            .split(|c: char| c.is_whitespace())
            .filter(|w| !w.is_empty())
            .map(str::to_string)
            .collect()
    };
    let words = raw
        .iter()
        .map(|w| {
            if input.text_match == 3 {
                wildcard_like(w)
            } else {
                escape_like(w)
            }
        })
        .collect();
    (words, input.text_match == 1)
}

fn word_fields(input: &SearchInput, word: &str) -> Vec<String> {
    let p = format!("%{word}%");
    let f = input.text_fields;
    let mut out = Vec::new();
    if input.target == TARGET_COMPONENTS {
        for (bit, field) in [
            (1, "c.component"),
            (2, "c.description"),
            (4, "c.library"),
            (8, "c.package"),
            (0x10, "c.device"),
            (0x20, "c.technology"),
        ] {
            if f & bit != 0 {
                out.push(like(field, &p));
            }
        }
        if f & 0x40 != 0 {
            out.push(attr_exists(&like("a.value", &p)));
        }
    } else {
        if f & 1 != 0 || f & 8 != 0 {
            out.push(like("c.package", &p));
        }
        if f & 2 != 0 {
            out.push(like("c.description", &p));
        }
        if f & 4 != 0 {
            out.push(like("c.library", &p));
        }
    }
    out
}

fn library_filter(input: &SearchInput) -> String {
    let mut conds = Vec::new();
    if input.library_types & 7 != 7 {
        let mut types = Vec::new();
        for (bit, t) in [(1, "'local'"), (2, "'managed'"), (4, "'hub'")] {
            if input.library_types & bit != 0 {
                types.push(t);
            }
        }
        conds.push(format!("type IN ({})", types.join(", ")));
    }
    if !input.libraries.is_empty() {
        let list: Vec<String> = input.libraries.iter().map(|l| quote(l)).collect();
        let list = list.join(", ");
        conds.push(format!("(urn IN ({list}) OR path IN ({list}))"));
    }
    if input.active_only {
        conds.push("is_active = 1".into());
    }
    if conds.is_empty() {
        String::new()
    } else {
        format!(
            "c.library_id IN (SELECT library_id FROM libraries_v1 WHERE {})",
            conds.join(" AND ")
        )
    }
}

fn attribute_filter(f: &AttributeFilter) -> String {
    let name = format!("a.name = {} COLLATE NOCASE", quote(&f.name));
    if f.op == comparison::EXISTS {
        return attr_exists(&name);
    }
    let first = f.values.first().cloned().unwrap_or_default();
    let eq = |v: &str| format!("a.value = {} COLLATE NOCASE", quote(v));
    let expr = match f.op {
        comparison::EQUAL => {
            let parts: Vec<String> = f
                .values
                .iter()
                .map(|v| match parse_quantity(v) {
                    Some(q) => format!("({} OR {})", value_condition(q.value, &q.unit), eq(v)),
                    None => eq(v),
                })
                .collect();
            parts.join(" OR ")
        }
        comparison::NOT_EQUAL => {
            let inner = match parse_quantity(&first) {
                Some(q) => format!("{} OR {}", value_condition(q.value, &q.unit), eq(&first)),
                None => eq(&first),
            };
            format!("NOT COALESCE({inner}, 0)")
        }
        comparison::LESS..=comparison::GREATER_EQUAL => {
            let op = match f.op {
                comparison::LESS => "<",
                comparison::LESS_EQUAL => "<=",
                comparison::GREATER => ">",
                _ => ">=",
            };
            let q = parse_quantity(&first).unwrap_or(super::quantity::Quantity {
                value: 0.0,
                unit: String::new(),
            });
            format!(
                "a.value_num {op} {}{}",
                format_g(q.value, 17),
                unit_clause(&q.unit)
            )
        }
        comparison::CONTAINS => like("a.value", &format!("%{}%", escape_like(&first))),
        _ => like("a.value", &wildcard_like(&first)),
    };
    attr_exists(&format!("{name} AND ({expr})"))
}

/// The WHERE condition of a search.
pub fn where_clause(input: &SearchInput) -> String {
    let (ws, any) = words(input);
    let mut parts = Vec::new();
    if !ws.is_empty() {
        let per_word: Vec<String> = ws
            .iter()
            .map(|w| format!("({})", word_fields(input, w).join(" OR ")))
            .collect();
        parts.push(format!(
            "({})",
            per_word.join(if any { " OR " } else { " AND " })
        ));
    }
    let lib = library_filter(input);
    if !lib.is_empty() {
        parts.push(lib);
    }
    if input.in_design {
        parts.push("c.library_id IN (SELECT library_id FROM design_libraries_v1)".into());
    }
    if !input.package_name.trim().is_empty() {
        parts.push(like("c.package", &wildcard_like(input.package_name.trim())));
    }
    match input.mount_type {
        1 => parts.push("c.has_smds = 1 AND c.has_pads = 0".into()),
        2 => parts.push("c.has_pads = 1 AND c.has_smds = 0".into()),
        3 => parts.push("c.has_pads = 1 AND c.has_smds = 1".into()),
        4 => parts.push("c.has_pads = 0 AND c.has_smds = 0".into()),
        _ => {}
    }
    if input.requires_3d_model {
        parts.push("c.has_3d_model = 1".into());
    }
    if !input.value.trim().is_empty() {
        parts.push(format!("{} OR {GENERIC}", value_match(input)));
    }
    for f in &input.attribute_filters {
        parts.push(attribute_filter(f));
    }
    if parts.is_empty() {
        "1".into()
    } else {
        format!("({})", parts.join(") AND ("))
    }
}

fn grade(field: &str, w: &str, top: &str) -> String {
    format!(
        "CASE WHEN {} THEN 100 WHEN {} THEN 60 WHEN {} THEN 40 ELSE 0 END",
        like(field, w),
        like(field, &format!("{w}%")),
        like(field, top)
    )
}

/// The score expression of a search.
pub fn score_expression(input: &SearchInput) -> String {
    let (ws, _) = words(input);
    let f = input.text_fields;
    let mut terms = Vec::new();
    for w in &ws {
        let p = format!("%{w}%");
        if input.target == TARGET_COMPONENTS {
            if f & 1 != 0 {
                terms.push(grade("c.component", w, &p));
            }
            if f & 0x40 != 0 {
                terms.push(format!(
                    "CASE WHEN {} THEN 30 ELSE 0 END",
                    attr_exists(&like("a.value", w))
                ));
            }
            let mut mid = Vec::new();
            if f & 8 != 0 {
                mid.push(like("c.package", &p));
            }
            if f & 0x10 != 0 {
                mid.push(like("c.device", &p));
            }
            if !mid.is_empty() {
                terms.push(format!("CASE WHEN {} THEN 20 ELSE 0 END", mid.join(" OR ")));
            }
        } else if f & 1 != 0 || f & 8 != 0 {
            terms.push(grade("c.package", w, &p));
        }
        if f & 2 != 0 {
            terms.push(format!(
                "CASE WHEN {} THEN 10 ELSE 0 END",
                like("c.description", &p)
            ));
        }
        if f & 4 != 0 {
            terms.push(format!(
                "CASE WHEN {} THEN 5 ELSE 0 END",
                like("c.library", &p)
            ));
        }
    }
    if terms.is_empty() {
        "0".into()
    } else {
        terms.join(" + ")
    }
}

/// The ORDER BY list of a search.
pub fn order_by(input: &SearchInput) -> String {
    let dir = if input.sort_ascending { "ASC" } else { "DESC" };
    let packages = input.target == TARGET_PACKAGES;
    let name = if packages { "package" } else { "component" };
    let mut s = String::new();
    if input.prefer_design {
        s.push_str(
            "CASE WHEN library_id IN (SELECT library_id FROM design_libraries_v1) THEN 0 ELSE 1 END, ",
        );
    }
    s.push_str("library_priority, is_active DESC, score DESC, ");
    match input.sort_by {
        1 => s = format!("{name} COLLATE NOCASE {dir}, "),
        2 => s = format!("library COLLATE NOCASE {dir}, "),
        3 => s = format!("package COLLATE NOCASE {dir}, "),
        _ => {}
    }
    s.push_str(if packages {
        "package, library_id, package_ref"
    } else {
        "component, device, technology, ref"
    });
    s
}

const TOTAL_COUNT: &str = "total_count";
const UNMATCHED_GENERIC: &str = "unmatched_generic";

/// The search statement. With `counted`, it also carries the total count
/// and, for a value search, the generic-component flags.
pub fn search_sql(input: &SearchInput, counted: bool) -> String {
    let score = score_expression(input);
    let wh = where_clause(input);
    let order = order_by(input);
    let page = format!(" LIMIT {} OFFSET {}", input.limit, input.offset);
    let count = if counted {
        format!(", count(*) OVER () AS {TOTAL_COUNT}")
    } else {
        String::new()
    };
    if input.target == TARGET_PACKAGES {
        return format!(
            "WITH scored AS (SELECT {score} AS score, c.package_ref AS package_ref, c.library_id AS library_id, c.library_priority AS library_priority, c.library_is_active AS is_active, c.package AS package, c.library AS library FROM packages_v1 c WHERE {wh}) SELECT score, NULL AS ref, NULL AS component, NULL AS device, NULL AS technology, package_ref, library_id{count} FROM scored ORDER BY {order}{page}"
        );
    }
    let generic = counted && !input.value.trim().is_empty();
    let (extra, flag) = if generic {
        (
            format!(
                ", CASE WHEN {GENERIC} THEN 1 ELSE 0 END AS is_generic, ({}) AS value_match",
                value_match(input)
            ),
            format!(
                ", CASE WHEN is_generic = 1 AND value_match = 0 THEN 1 ELSE 0 END AS {UNMATCHED_GENERIC}"
            ),
        )
    } else {
        (String::new(), String::new())
    };
    format!(
        "WITH scored AS (SELECT {score} AS score, c.ref AS ref, c.component AS component, c.device AS device, c.technology AS technology, c.package_ref AS package_ref, c.library_id AS library_id, c.library_priority AS library_priority, c.library_is_active AS is_active, c.library AS library, c.package AS package{extra} FROM components_v1 c WHERE {wh}), ranked AS (SELECT scored.*, ROW_NUMBER() OVER (PARTITION BY library_id, component ORDER BY score DESC, device, technology) AS rn FROM scored) SELECT score, ref, component, device, technology, package_ref, library_id{flag}{count} FROM ranked WHERE rn = 1 ORDER BY {order}{page}"
    )
}

/// The statement that counts all hits.
pub fn count_sql(input: &SearchInput) -> String {
    let wh = where_clause(input);
    if input.target == TARGET_PACKAGES {
        format!("SELECT count(*) AS total FROM packages_v1 c WHERE {wh}")
    } else {
        format!(
            "SELECT count(*) AS total FROM (SELECT 1 FROM components_v1 c WHERE {wh} GROUP BY c.library_id, c.component)"
        )
    }
}

/// One hit.
#[derive(Clone, Debug, PartialEq)]
pub struct SearchHit {
    /// Score (no fixed scale).
    pub score: f64,
    /// Component reference; `None` for a package search.
    pub reference: Option<String>,
    /// Component (device set) name.
    pub component: Option<String>,
    /// Best device (package variant).
    pub device: Option<String>,
    /// Its technology.
    pub technology: Option<String>,
    /// Package reference.
    pub package_ref: Option<String>,
    /// Library id.
    pub library_id: i64,
}

/// One page of hits.
#[derive(Clone, Debug, PartialEq)]
pub struct SearchPage {
    /// Hits in order.
    pub hits: Vec<SearchHit>,
    /// All hits of the search.
    pub total_count: i32,
    /// The statement that produced the page (without the total count).
    pub sql: String,
    /// Warning codes.
    pub warnings: Vec<String>,
    /// The input, for the next page.
    pub input: SearchInput,
}

impl SearchPage {
    /// Number of hits on the page.
    pub fn count(&self) -> usize {
        self.hits.len()
    }

    /// The input of the next page (offset advanced by the limit); `None`
    /// when this page reaches the total count.
    pub fn next_page_input(&self) -> Option<SearchInput> {
        if self.input.limit < 1
            || self.total_count as i64 <= self.hits.len() as i64 + self.input.offset as i64
        {
            return None;
        }
        let mut i = self.input.clone();
        i.offset = self.input.offset + self.input.limit;
        Some(i)
    }
}

fn take_column(r: &mut QueryResult, name: &str) -> Option<Vec<QueryValue>> {
    let i = r.columns.iter().position(|c| c == name)?;
    r.columns.remove(i);
    Some(r.rows.iter_mut().map(|row| row.remove(i)).collect())
}

fn to_int(v: &QueryValue) -> i64 {
    match v {
        QueryValue::Integer(i) => *i,
        QueryValue::Real(r) => *r as i64,
        QueryValue::Text(t) => t.trim().parse().unwrap_or(0),
        _ => 0,
    }
}

fn opt_text(v: &QueryValue) -> Option<String> {
    match v {
        QueryValue::Null => None,
        other => Some(other.to_text()),
    }
}

/// Runs a search.
pub fn search(
    db_path: Option<&std::path::Path>,
    scope: &ViewScope,
    input: &SearchInput,
) -> Result<SearchPage, LibraryError> {
    validate(input)?;
    let sql = search_sql(input, true);
    if sql.len() > MAX_SEARCH_SQL {
        return Err(invalid(
            "The search is too large. Use fewer words or attribute values.",
        ));
    }
    let plain = search_sql(input, false);
    let design = input.design.as_ref();
    let mut r = execute_query(db_path, &sql, input.limit, 2.0, scope, design)?;
    let totals = take_column(&mut r, TOTAL_COUNT);
    let mut total = 0i32;
    if r.rows.is_empty() {
        if input.offset > 0 {
            let c = execute_query(db_path, &count_sql(input), 1, 2.0, scope, design)?;
            total = c.rows.first().and_then(|row| row.first()).map_or(0, to_int) as i32;
        }
    } else if let Some(t) = totals.as_ref().and_then(|t| t.first()) {
        total = to_int(t) as i32;
    }
    let mut warnings = Vec::new();
    if let Some(flags) = take_column(&mut r, UNMATCHED_GENERIC)
        && flags.iter().any(|v| to_int(v) != 0)
    {
        warnings.push("valueNotMatched".to_string());
    }
    let col = |name: &str| r.columns.iter().position(|c| c == name);
    let (cs, cr, cc, cd, ct, cp, cl) = (
        col("score"),
        col("ref"),
        col("component"),
        col("device"),
        col("technology"),
        col("package_ref"),
        col("library_id"),
    );
    let get = |row: &Vec<QueryValue>, i: Option<usize>| {
        i.and_then(|i| row.get(i))
            .cloned()
            .unwrap_or(QueryValue::Null)
    };
    let hits = r
        .rows
        .iter()
        .map(|row| SearchHit {
            score: get(row, cs).to_double(),
            reference: opt_text(&get(row, cr)),
            component: opt_text(&get(row, cc)),
            device: opt_text(&get(row, cd)),
            technology: opt_text(&get(row, ct)),
            package_ref: opt_text(&get(row, cp)),
            library_id: to_int(&get(row, cl)),
        })
        .collect();
    Ok(SearchPage {
        hits,
        total_count: total,
        sql: plain,
        warnings,
        input: input.clone(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn like_patterns() {
        assert_eq!(escape_like("10%_a\\"), "10\\%\\_a\\\\");
        assert_eq!(wildcard_like("SOT*?_"), "SOT%_\\_");
        assert_eq!(quote("it's"), "'it''s'");
    }

    #[test]
    fn validation_order() {
        let mut i = SearchInput::new("");
        i.limit = 0;
        i.offset = -1;
        assert_eq!(
            validate(&i).unwrap_err().message,
            "limit must be between 1 and 500."
        );
        let mut i = SearchInput::new("x");
        i.text_fields = 0x40;
        i.target = TARGET_PACKAGES;
        assert_eq!(
            validate(&i).unwrap_err().message,
            "textFields selects no field a package search can match."
        );
        let mut i = SearchInput::new("");
        i.add_attribute_filter("R", comparison::LESS, "abc");
        assert!(
            validate(&i)
                .unwrap_err()
                .message
                .starts_with("abc is not a quantity")
        );
    }

    #[test]
    fn empty_where_is_true() {
        assert_eq!(where_clause(&SearchInput::new("")), "1");
        assert_eq!(score_expression(&SearchInput::new("")), "0");
    }
}

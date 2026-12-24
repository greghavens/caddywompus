//! Read-only queries over the published views of the library index.
//!
//! A query runs twice: first against an in-memory database holding empty
//! tables with the views' names and columns (so unknown tables and functions
//! are caught without touching the index), then against the index itself,
//! opened read-only, with temporary views that apply the library filter. An
//! authorizer refuses everything but reads of the published views, a progress
//! handler enforces the time limit, and rows stop at `max_rows` or when the
//! result would exceed 64 MiB.

use std::collections::HashSet;
use std::ffi::{CStr, c_char, c_int, c_void};
use std::path::Path;
use std::time::{Duration, Instant};

use rusqlite::functions::FunctionFlags;
use rusqlite::limits::Limit;
use rusqlite::types::ValueRef;
use rusqlite::{Connection, OpenFlags, config::DbConfig, ffi};

use super::quantity::parse_quantity;
use super::refs::percent_encode;
use super::views::{
    DesignLibraries, VIEW_LIST, ViewScope, check_statements, is_published, view_statements,
};
use super::{LibraryError, LibraryErrorCode};

/// The largest `max_rows`.
pub const MAX_ROWS: i32 = 10_000;
/// The largest timeout, in seconds.
pub const MAX_TIMEOUT_SECONDS: f64 = 5.0;
/// Rows stop once the result would grow past this many bytes (16 per column
/// plus the bytes of text and blob values).
pub const RESULT_SIZE_LIMIT: usize = 0x400_0000;

/// The functions a query may call.
pub const ALLOWED_FUNCTIONS: [&str; 76] = [
    "abs",
    "avg",
    "char",
    "coalesce",
    "concat",
    "concat_ws",
    "count",
    "format",
    "glob",
    "group_concat",
    "hex",
    "ifnull",
    "iif",
    "if",
    "instr",
    "length",
    "like",
    "likelihood",
    "likely",
    "lower",
    "ltrim",
    "max",
    "min",
    "nullif",
    "octet_length",
    "printf",
    "quote",
    "random",
    "replace",
    "round",
    "rtrim",
    "sign",
    "substr",
    "substring",
    "sum",
    "total",
    "trim",
    "typeof",
    "unhex",
    "unicode",
    "unlikely",
    "upper",
    "date",
    "time",
    "datetime",
    "julianday",
    "strftime",
    "unixepoch",
    "timediff",
    "row_number",
    "rank",
    "dense_rank",
    "percent_rank",
    "cume_dist",
    "ntile",
    "lag",
    "lead",
    "first_value",
    "last_value",
    "nth_value",
    "ceil",
    "ceiling",
    "floor",
    "trunc",
    "sqrt",
    "pow",
    "power",
    "ln",
    "log",
    "log10",
    "log2",
    "exp",
    "mod",
    "pi",
    "value_num",
    "value_unit",
];

/// Functions whose absence is reported as a refusal rather than a syntax
/// error.
const REFUSED_FUNCTIONS: [&str; 5] = [
    "load_extension",
    "readfile",
    "writefile",
    "edit",
    "fts3_tokenizer",
];

/// One value of a query result.
#[derive(Clone, Debug, PartialEq)]
pub enum QueryValue {
    /// SQL NULL.
    Null,
    /// An integer.
    Integer(i64),
    /// A floating-point number.
    Real(f64),
    /// Text.
    Text(String),
    /// A blob.
    Blob(Vec<u8>),
}

impl QueryValue {
    /// The value as text: integers in decimal, reals in the shortest general
    /// form, blobs as their bytes, NULL as empty.
    pub fn to_text(&self) -> String {
        match self {
            Self::Null => String::new(),
            Self::Integer(i) => i.to_string(),
            Self::Real(r) => super::qtnum::format_shortest(*r),
            Self::Text(s) => s.clone(),
            Self::Blob(b) => String::from_utf8_lossy(b).into_owned(),
        }
    }

    /// The value as a number: text is parsed (surrounding blanks allowed);
    /// 0 for NULL and for text that is not a number.
    pub fn to_double(&self) -> f64 {
        match self {
            Self::Null => 0.0,
            Self::Integer(i) => *i as f64,
            Self::Real(r) => *r,
            Self::Text(s) => s.trim().parse::<f64>().unwrap_or(0.0),
            Self::Blob(b) => std::str::from_utf8(b)
                .ok()
                .and_then(|s| s.trim().parse::<f64>().ok())
                .unwrap_or(0.0),
        }
    }
}

/// The rows of a query.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct QueryResult {
    /// Column names in order.
    pub columns: Vec<String>,
    /// Rows, each with one value per column.
    pub rows: Vec<Vec<QueryValue>>,
    /// More rows existed than `max_rows`, or the size limit was reached.
    pub truncated: bool,
}

fn json_string(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{8}' => out.push_str("\\b"),
            '\u{c}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

impl QueryResult {
    /// Number of columns.
    pub fn column_count(&self) -> usize {
        self.columns.len()
    }

    /// Number of rows.
    pub fn row_count(&self) -> usize {
        self.rows.len()
    }

    /// Name of column `i`; `None` for an invalid index.
    pub fn column_name(&self, i: usize) -> Option<&str> {
        self.columns.get(i).map(String::as_str)
    }

    /// Index of the column with this exact name; −1 if none.
    pub fn column_index(&self, name: &str) -> i64 {
        self.columns
            .iter()
            .position(|c| c == name)
            .map_or(-1, |i| i as i64)
    }

    fn value(&self, row: usize, col: usize) -> Option<&QueryValue> {
        self.rows.get(row).and_then(|r| r.get(col))
    }

    /// Whether the value is NULL; true also for invalid indices.
    pub fn is_null(&self, row: usize, col: usize) -> bool {
        self.value(row, col).is_none_or(|v| *v == QueryValue::Null)
    }

    /// The value as text; `None` for an invalid index.
    pub fn string_value(&self, row: usize, col: usize) -> Option<String> {
        self.value(row, col).map(QueryValue::to_text)
    }

    /// The value as a number; `None` for an invalid index.
    pub fn double_value(&self, row: usize, col: usize) -> Option<f64> {
        self.value(row, col).map(QueryValue::to_double)
    }

    /// The rows as a JSON array of objects, keys in column order; integers
    /// and reals as numbers, NULL as null, everything else as strings.
    pub fn to_json(&self) -> String {
        let mut out = String::from("[");
        for (ri, row) in self.rows.iter().enumerate() {
            if ri > 0 {
                out.push(',');
            }
            out.push('{');
            for (ci, v) in row.iter().enumerate() {
                if ci > 0 {
                    out.push(',');
                }
                out.push_str(&json_string(&self.columns[ci]));
                out.push(':');
                match v {
                    QueryValue::Null => out.push_str("null"),
                    QueryValue::Integer(i) => out.push_str(&i.to_string()),
                    QueryValue::Real(r) if r.is_finite() => {
                        out.push_str(&super::qtnum::format_shortest(*r))
                    }
                    QueryValue::Real(_) => out.push_str("null"),
                    other => out.push_str(&json_string(&other.to_text())),
                }
            }
            out.push('}');
        }
        out.push(']');
        out
    }
}

fn error(code: LibraryErrorCode, message: impl Into<String>) -> LibraryError {
    LibraryError {
        code,
        message: message.into(),
    }
}

/// The refusal of `what`.
pub fn not_allowed(what: &str) -> LibraryError {
    error(
        LibraryErrorCode::NotAllowed,
        format!(
            "{what} is not allowed. Only SELECT over the published views is allowed: {VIEW_LIST}."
        ),
    )
}

/// SQLite's own text of a real (`%!.15g`): fifteen significant digits,
/// trailing zeros dropped, `.0` kept.
fn sqlite_real_text(v: f64) -> String {
    if v == 0.0 {
        return "0.0".into();
    }
    if !v.is_finite() {
        return if v.is_nan() {
            String::new()
        } else if v > 0.0 {
            "Inf".into()
        } else {
            "-Inf".into()
        };
    }
    let s = format!("{v:.14e}");
    let (mant, exp) = s.split_once('e').unwrap_or((&s, "0"));
    let exp: i32 = exp.parse().unwrap_or(0);
    let neg = mant.starts_with('-');
    let digits: String = mant.chars().filter(char::is_ascii_digit).collect();
    let digits = digits.trim_end_matches('0');
    let digits = if digits.is_empty() { "0" } else { digits };
    let mut out = String::new();
    if neg {
        out.push('-');
    }
    if !(-4..15).contains(&exp) {
        out.push_str(&digits[..1]);
        out.push('.');
        out.push_str(if digits.len() > 1 { &digits[1..] } else { "0" });
        out.push('e');
        out.push(if exp < 0 { '-' } else { '+' });
        out.push_str(&format!("{:02}", exp.abs()));
    } else if exp < 0 {
        out.push_str("0.");
        out.push_str(&"0".repeat((-exp - 1) as usize));
        out.push_str(digits);
    } else {
        let int_len = exp as usize + 1;
        if digits.len() <= int_len {
            out.push_str(digits);
            out.push_str(&"0".repeat(int_len - digits.len()));
            out.push_str(".0");
        } else {
            out.push_str(&digits[..int_len]);
            out.push('.');
            out.push_str(&digits[int_len..]);
        }
    }
    out
}

/// The text SQLite gives for a value; `None` for NULL.
fn value_text(v: ValueRef<'_>) -> Option<String> {
    match v {
        ValueRef::Null => None,
        ValueRef::Integer(i) => Some(i.to_string()),
        ValueRef::Real(r) => Some(sqlite_real_text(r)),
        ValueRef::Text(t) | ValueRef::Blob(t) => Some(String::from_utf8_lossy(t).into_owned()),
    }
}

/// Registers `value_num`, `value_unit` and `lsref` on a connection.
pub fn register_functions(c: &Connection) -> rusqlite::Result<()> {
    let flags = FunctionFlags::SQLITE_UTF8
        | FunctionFlags::SQLITE_DETERMINISTIC
        | FunctionFlags::SQLITE_INNOCUOUS;
    c.create_scalar_function("value_num", 1, flags, |ctx| {
        let text = value_text(ctx.get_raw(0));
        Ok(text.and_then(|t| parse_quantity(&t)).map(|q| q.value))
    })?;
    c.create_scalar_function("value_unit", 1, flags, |ctx| {
        let text = value_text(ctx.get_raw(0));
        Ok(text.and_then(|t| parse_quantity(&t)).map(|q| q.unit))
    })?;
    c.create_scalar_function("lsref", -1, flags, |ctx| {
        let args: Vec<String> = (0..ctx.len())
            .map(|i| value_text(ctx.get_raw(i)).unwrap_or_default())
            .collect();
        let prefix = match (args.first().map(String::as_str), args.len()) {
            (Some("c"), 6) => "c1:",
            (Some("p"), 4) => "p1:",
            _ => return Ok(None),
        };
        let enc: Vec<String> = args[1..].iter().map(|a| percent_encode(a)).collect();
        Ok(Some(format!("{prefix}{}", enc.join("|"))))
    })?;
    Ok(())
}

/// What the authorizer knows and what it refused first.
struct AuthState {
    /// Checking against the empty stand-in tables: every read is allowed.
    check: bool,
    /// Lower-case names of the index's base tables.
    base_tables: HashSet<String>,
    /// The first refusal, as the subject of the not-allowed message.
    message: String,
}

fn action_name(code: c_int) -> &'static str {
    match code {
        1..=8 | 29 => "CREATE",
        9 => "DELETE from",
        10..=17 | 30 => "DROP",
        18 => "INSERT into",
        19 => "PRAGMA",
        20 => "read of",
        22 => "transaction statement",
        23 => "UPDATE of",
        24 => "ATTACH",
        25 => "DETACH",
        26 => "ALTER TABLE",
        27 => "REINDEX",
        28 => "ANALYZE",
        31 => "function",
        32 => "SAVEPOINT",
        _ => "operation",
    }
}

const SQLITE_DELETE: c_int = 9;
const SQLITE_INSERT: c_int = 18;
const SQLITE_PRAGMA: c_int = 19;
const SQLITE_READ: c_int = 20;
const SQLITE_SELECT: c_int = 21;
const SQLITE_TRANSACTION: c_int = 22;
const SQLITE_UPDATE: c_int = 23;
const SQLITE_FUNCTION: c_int = 31;
const SQLITE_RECURSIVE: c_int = 33;

impl AuthState {
    fn decide(&mut self, code: c_int, arg1: &str, arg2: &str, accessor: Option<&str>) -> c_int {
        let in_view = accessor.is_some_and(is_published);
        match code {
            SQLITE_READ | SQLITE_SELECT => {
                if !arg1.is_empty() && is_published(arg1) {
                    return ffi::SQLITE_OK;
                }
                if !arg1.starts_with("sqlite_") && !arg1.starts_with("pragma_") {
                    if self.check {
                        return ffi::SQLITE_OK;
                    }
                    let base = self.base_tables.contains(&arg1.to_lowercase());
                    if !(base && !arg2.is_empty() && !in_view) {
                        return ffi::SQLITE_OK;
                    }
                }
            }
            SQLITE_RECURSIVE => return ffi::SQLITE_OK,
            SQLITE_FUNCTION => {
                let allowed = ALLOWED_FUNCTIONS.contains(&arg2.to_lowercase().as_str());
                let lsref_in_view = in_view && arg2.eq_ignore_ascii_case("lsref");
                if allowed || lsref_in_view {
                    return ffi::SQLITE_OK;
                }
                if self.message.is_empty() {
                    self.message = format!("function {arg2}");
                }
                return ffi::SQLITE_DENY;
            }
            _ => {}
        }
        if !self.message.is_empty() {
            return ffi::SQLITE_DENY;
        }
        let schema_table = [
            "sqlite_master",
            "sqlite_temp_master",
            "sqlite_schema",
            "sqlite_temp_schema",
        ]
        .iter()
        .any(|t| t.eq_ignore_ascii_case(arg1));
        self.message =
            if matches!(code, SQLITE_DELETE | SQLITE_INSERT | SQLITE_UPDATE) && schema_table {
                "schema changes (CREATE, DROP, ALTER)".into()
            } else if code == SQLITE_PRAGMA {
                format!("PRAGMA {arg1}")
            } else if code == SQLITE_TRANSACTION {
                if arg1.is_empty() {
                    "transaction statement".into()
                } else {
                    arg1.into()
                }
            } else if arg1.is_empty() {
                action_name(code).into()
            } else {
                format!("{} {arg1}", action_name(code))
            };
        ffi::SQLITE_DENY
    }
}

fn cstr(p: *const c_char) -> String {
    if p.is_null() {
        String::new()
    } else {
        // SAFETY: SQLite passes NUL-terminated strings that live for the call.
        unsafe { CStr::from_ptr(p) }.to_string_lossy().into_owned()
    }
}

unsafe extern "C" fn authorizer(
    data: *mut c_void,
    code: c_int,
    arg1: *const c_char,
    arg2: *const c_char,
    _db: *const c_char,
    accessor: *const c_char,
) -> c_int {
    // SAFETY: `data` is the `AuthState` installed with this callback; it
    // outlives every statement prepared while installed.
    let state = unsafe { &mut *data.cast::<AuthState>() };
    let acc = (!accessor.is_null()).then(|| cstr(accessor));
    state.decide(code, &cstr(arg1), &cstr(arg2), acc.as_deref())
}

struct Progress {
    deadline: Instant,
    timed_out: bool,
}

unsafe extern "C" fn progress(data: *mut c_void) -> c_int {
    // SAFETY: `data` is the `Progress` installed with this callback.
    let p = unsafe { &mut *data.cast::<Progress>() };
    if Instant::now() > p.deadline {
        p.timed_out = true;
        1
    } else {
        0
    }
}

/// A prepared statement that finalizes itself.
struct Stmt(*mut ffi::sqlite3_stmt);

impl Drop for Stmt {
    fn drop(&mut self) {
        if !self.0.is_null() {
            // SAFETY: the statement was prepared and not yet finalized.
            unsafe { ffi::sqlite3_finalize(self.0) };
        }
    }
}

fn errmsg(db: *mut ffi::sqlite3) -> String {
    // SAFETY: a valid connection handle.
    cstr(unsafe { ffi::sqlite3_errmsg(db) })
}

/// Prepares the first statement of `sql`; returns the statement (null when
/// the text holds none), the byte offset of the rest, and the result code.
fn prepare(db: *mut ffi::sqlite3, sql: &[u8]) -> (Stmt, usize, c_int) {
    let mut stmt = std::ptr::null_mut();
    let mut tail: *const c_char = std::ptr::null();
    let ptr = sql.as_ptr().cast::<c_char>();
    // SAFETY: `sql` is valid for `len` bytes; out-pointers are valid.
    let rc = unsafe { ffi::sqlite3_prepare_v2(db, ptr, sql.len() as c_int, &mut stmt, &mut tail) };
    let off = if tail.is_null() {
        sql.len()
    } else {
        // SAFETY: `tail` points into `sql`.
        (unsafe { tail.offset_from(ptr) }) as usize
    };
    (Stmt(stmt), off, rc)
}

fn configure(c: &Connection) -> rusqlite::Result<()> {
    c.set_db_config(DbConfig::SQLITE_DBCONFIG_DEFENSIVE, true)?;
    c.set_db_config(DbConfig::SQLITE_DBCONFIG_TRUSTED_SCHEMA, false)?;
    c.set_limit(Limit::SQLITE_LIMIT_ATTACHED, 0)?;
    Ok(())
}

/// Runs one read-only query over the published views of the index at
/// `db_path` (`None`: no index is available).
pub fn execute_query(
    db_path: Option<&Path>,
    sql: &str,
    max_rows: i32,
    timeout_seconds: f64,
    scope: &ViewScope,
    design: Option<&DesignLibraries>,
) -> Result<QueryResult, LibraryError> {
    if !(1..=MAX_ROWS).contains(&max_rows) {
        return Err(error(
            LibraryErrorCode::InvalidArgument,
            format!("maxRows must be between 1 and {MAX_ROWS}."),
        ));
    }
    if timeout_seconds <= 0.0 || timeout_seconds > MAX_TIMEOUT_SECONDS || timeout_seconds.is_nan() {
        return Err(error(
            LibraryErrorCode::InvalidArgument,
            "timeoutSeconds must be greater than 0 and at most 5.",
        ));
    }
    let unavailable = |m: String| error(LibraryErrorCode::DatabaseUnavailable, m);
    let Some(path) = db_path else {
        return Err(unavailable(
            "The library index is not available. Sign in and wait for libraries to sync.".into(),
        ));
    };
    let conn = Connection::open_with_flags(
        path,
        OpenFlags::SQLITE_OPEN_READ_ONLY | OpenFlags::SQLITE_OPEN_NO_MUTEX,
    )
    .map_err(|e| unavailable(format!("The library index cannot be opened: {e}")))?;
    let _ = conn.busy_timeout(Duration::from_millis((timeout_seconds * 1000.0) as u64));
    let _ = configure(&conn);
    let _ = conn.set_limit(Limit::SQLITE_LIMIT_LENGTH, 1_000_000);
    let _ = conn.set_limit(Limit::SQLITE_LIMIT_SQL_LENGTH, 100_000);
    register_functions(&conn)
        .map_err(|_| unavailable("The query functions could not be registered.".into()))?;
    for s in view_statements(scope, design) {
        conn.execute_batch(&s)
            .map_err(|e| unavailable(format!("The library index could not be read: {e}")))?;
    }
    conn.execute_batch("PRAGMA query_only = 1;")
        .map_err(|_| unavailable("The library index could not be opened read-only.".into()))?;
    let sql_bytes = sql.as_bytes().to_vec();

    // Check against empty stand-in tables.
    {
        let check_failed = || unavailable("The query could not be checked.".into());
        let check = Connection::open_with_flags(
            ":memory:",
            OpenFlags::SQLITE_OPEN_READ_WRITE
                | OpenFlags::SQLITE_OPEN_MEMORY
                | OpenFlags::SQLITE_OPEN_NO_MUTEX,
        )
        .map_err(|_| check_failed())?;
        register_functions(&check).map_err(|_| check_failed())?;
        let _ = configure(&check);
        let _ = check.set_limit(Limit::SQLITE_LIMIT_SQL_LENGTH, 100_000);
        for s in check_statements() {
            check.execute_batch(&s).map_err(|_| check_failed())?;
        }
        let mut state = Box::new(AuthState {
            check: true,
            base_tables: HashSet::new(),
            message: String::new(),
        });
        // SAFETY: the handle is valid; `state` outlives the prepare below and
        // the authorizer is removed before it is dropped.
        let db = unsafe { check.handle() };
        unsafe {
            ffi::sqlite3_set_authorizer(db, Some(authorizer), (&raw mut *state).cast());
        }
        let (_stmt, _, rc) = prepare(db, &sql_bytes);
        let msg = errmsg(db);
        drop(_stmt);
        // SAFETY: removes the callback installed above.
        unsafe { ffi::sqlite3_set_authorizer(db, None, std::ptr::null_mut()) };
        if rc != ffi::SQLITE_OK {
            if !state.message.is_empty() {
                return Err(not_allowed(&state.message));
            }
            if let Some(name) = msg.strip_prefix("no such function: ")
                && REFUSED_FUNCTIONS.contains(&name.to_lowercase().as_str())
            {
                return Err(not_allowed(&format!("function {name}")));
            }
            if let Some(name) = msg.strip_prefix("no such table: ") {
                let bare = name.rsplit('.').next().unwrap_or(name).to_string();
                let exists = conn
                    .query_row(
                        "SELECT 1 FROM sqlite_master WHERE name = ?1 COLLATE NOCASE",
                        [&bare],
                        |_| Ok(()),
                    )
                    .is_ok();
                if exists {
                    return Err(not_allowed(&format!("read of {bare}")));
                }
                return Err(error(
                    LibraryErrorCode::SyntaxError,
                    format!("{msg} Query the published views: {VIEW_LIST}."),
                ));
            }
            if msg.contains("cannot modify") || msg.contains("readonly") {
                return Err(not_allowed(&msg));
            }
            return Err(error(LibraryErrorCode::SyntaxError, msg));
        }
    }

    // Base tables of the index, for the authorizer.
    let mut base_tables = HashSet::new();
    {
        let mut st = conn
            .prepare("SELECT lower(name) FROM main.sqlite_master WHERE type = 'table'")
            .map_err(|_| unavailable("The library index could not be read.".into()))?;
        let rows = st
            .query_map([], |r| r.get::<_, String>(0))
            .map_err(|_| unavailable("The library index could not be read.".into()))?;
        for n in rows.flatten() {
            base_tables.insert(n);
        }
    }
    let mut state = Box::new(AuthState {
        check: false,
        base_tables,
        message: String::new(),
    });
    let mut prog = Box::new(Progress {
        deadline: Instant::now() + Duration::from_secs_f64(timeout_seconds),
        timed_out: false,
    });
    // SAFETY: the handle is valid for the life of `conn`; both callbacks are
    // removed below before `state` and `prog` are dropped.
    let db = unsafe { conn.handle() };
    unsafe {
        ffi::sqlite3_set_authorizer(db, Some(authorizer), (&raw mut *state).cast());
        ffi::sqlite3_progress_handler(db, 1000, Some(progress), (&raw mut *prog).cast());
    }
    let result = run(db, &sql_bytes, max_rows, &state, &prog);
    // SAFETY: removes the callbacks installed above.
    unsafe {
        ffi::sqlite3_set_authorizer(db, None, std::ptr::null_mut());
        ffi::sqlite3_progress_handler(db, 0, None, std::ptr::null_mut());
    }
    result
}

fn timeout_error() -> LibraryError {
    error(
        LibraryErrorCode::Timeout,
        "The query took too long. Add LIMIT or narrower filters.",
    )
}

fn run(
    db: *mut ffi::sqlite3,
    sql: &[u8],
    max_rows: i32,
    state: &AuthState,
    prog: &Progress,
) -> Result<QueryResult, LibraryError> {
    let (stmt, tail, rc) = prepare(db, sql);
    if rc != ffi::SQLITE_OK {
        if prog.timed_out {
            return Err(timeout_error());
        }
        if !state.message.is_empty() {
            return Err(not_allowed(&state.message));
        }
        return Err(error(LibraryErrorCode::SyntaxError, errmsg(db)));
    }
    if stmt.0.is_null() {
        return Err(error(
            LibraryErrorCode::SyntaxError,
            "The statement is empty.",
        ));
    }
    let (rest, _, rc2) = prepare(db, &sql[tail..]);
    if rc2 != ffi::SQLITE_OK || !rest.0.is_null() {
        return Err(error(
            LibraryErrorCode::SyntaxError,
            "Only one statement is allowed per call.",
        ));
    }
    drop(rest);
    // SAFETY: a prepared statement.
    if unsafe { ffi::sqlite3_stmt_readonly(stmt.0) } == 0 {
        let text = String::from_utf8_lossy(sql);
        let word: String = text
            .trim()
            .chars()
            .take_while(|c| c.is_alphabetic())
            .collect();
        return Err(not_allowed(&word.to_uppercase()));
    }
    // SAFETY: a prepared statement; column indices are below the count.
    let ncols = unsafe { ffi::sqlite3_column_count(stmt.0) };
    let mut out = QueryResult::default();
    for i in 0..ncols {
        out.columns
            .push(cstr(unsafe { ffi::sqlite3_column_name(stmt.0, i) }));
    }
    let mut size = 0usize;
    loop {
        // SAFETY: a prepared statement.
        let rc = unsafe { ffi::sqlite3_step(stmt.0) };
        if rc == ffi::SQLITE_DONE {
            break;
        }
        if rc != ffi::SQLITE_ROW {
            if rc == ffi::SQLITE_INTERRUPT || prog.timed_out {
                return Err(timeout_error());
            }
            if rc == ffi::SQLITE_BUSY || rc == ffi::SQLITE_LOCKED {
                return Err(error(
                    LibraryErrorCode::Timeout,
                    "The library index is busy. Try again.",
                ));
            }
            return Err(error(LibraryErrorCode::SyntaxError, errmsg(db)));
        }
        if out.rows.len() >= max_rows as usize {
            out.truncated = true;
            break;
        }
        let mut row_size = 16 * ncols as usize;
        for i in 0..ncols {
            // SAFETY: valid column of the current row.
            let t = unsafe { ffi::sqlite3_column_type(stmt.0, i) };
            if t == ffi::SQLITE_TEXT || t == ffi::SQLITE_BLOB {
                row_size += unsafe { ffi::sqlite3_column_bytes(stmt.0, i) } as usize;
            }
        }
        if !out.rows.is_empty() && size + row_size > RESULT_SIZE_LIMIT {
            out.truncated = true;
            break;
        }
        let mut row = Vec::with_capacity(ncols as usize);
        for i in 0..ncols {
            // SAFETY: valid column of the current row; text and blob pointers
            // are read before the next step.
            let v = unsafe {
                match ffi::sqlite3_column_type(stmt.0, i) {
                    ffi::SQLITE_INTEGER => {
                        QueryValue::Integer(ffi::sqlite3_column_int64(stmt.0, i))
                    }
                    ffi::SQLITE_FLOAT => QueryValue::Real(ffi::sqlite3_column_double(stmt.0, i)),
                    ffi::SQLITE_TEXT => {
                        let p = ffi::sqlite3_column_text(stmt.0, i);
                        let n = ffi::sqlite3_column_bytes(stmt.0, i) as usize;
                        let b = if p.is_null() {
                            &[][..]
                        } else {
                            std::slice::from_raw_parts(p, n)
                        };
                        QueryValue::Text(String::from_utf8_lossy(b).into_owned())
                    }
                    ffi::SQLITE_BLOB => {
                        let p = ffi::sqlite3_column_blob(stmt.0, i).cast::<u8>();
                        let n = ffi::sqlite3_column_bytes(stmt.0, i) as usize;
                        let b = if p.is_null() {
                            &[][..]
                        } else {
                            std::slice::from_raw_parts(p, n)
                        };
                        QueryValue::Blob(b.to_vec())
                    }
                    _ => QueryValue::Null,
                }
            };
            row.push(v);
        }
        size += row_size;
        out.rows.push(row);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sqlite_reals() {
        assert_eq!(sqlite_real_text(10000.0), "10000.0");
        assert_eq!(sqlite_real_text(1e-7), "1.0e-07");
        assert_eq!(sqlite_real_text(0.5), "0.5");
        assert_eq!(sqlite_real_text(4.7e3), "4700.0");
        assert_eq!(sqlite_real_text(1e15), "1.0e+15");
    }
}

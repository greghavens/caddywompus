//! The generator input record and the errors a generator step can raise.
//!
//! A generator works on one keyed record (the dialog values plus the package
//! type). Reading a key that is absent, or a value of the wrong kind, stops
//! the step with an error instead of guessing a value.

use super::py::{Num, Value};

/// Why a generator step stopped.
#[derive(Clone, Debug, PartialEq)]
pub enum GenError {
    /// A required key is absent from the record.
    MissingKey(String),
    /// A value has the wrong kind for its use.
    WrongKind(String),
    /// A value is out of the range the step accepts.
    BadValue(String),
    /// Division by zero.
    DivisionByZero,
    /// A list position past the end.
    Index(String),
    /// The package type has no generator.
    UnknownType(String),
}

impl std::fmt::Display for GenError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MissingKey(k) => write!(f, "missing input value '{k}'"),
            Self::WrongKind(m) => write!(f, "wrong kind of value: {m}"),
            Self::BadValue(m) => write!(f, "bad value: {m}"),
            Self::DivisionByZero => f.write_str("division by zero"),
            Self::Index(m) => write!(f, "position out of range: {m}"),
            Self::UnknownType(t) => write!(f, "no generator for package type '{t}'"),
        }
    }
}

impl std::error::Error for GenError {}

/// Result of a generator step.
pub type GenResult<T> = Result<T, GenError>;

/// An ordered keyed record (insertion order kept; setting an existing key
/// keeps its position).
#[derive(Clone, Debug, PartialEq, Default)]
pub struct Record(pub Vec<(String, Value)>);

impl Record {
    /// An empty record.
    pub fn new() -> Self {
        Self::default()
    }

    /// The record of a keyed value (`None` when the value is not a record).
    pub fn from_value(v: &Value) -> Option<Self> {
        match v {
            Value::Map(m) => Some(Self(m.clone())),
            _ => None,
        }
    }

    /// The record as a value.
    pub fn to_value(&self) -> Value {
        Value::Map(self.0.clone())
    }

    /// The value of a key.
    pub fn get(&self, k: &str) -> Option<&Value> {
        self.0.iter().find(|(n, _)| n == k).map(|(_, v)| v)
    }

    /// True when the key is present.
    pub fn has(&self, k: &str) -> bool {
        self.get(k).is_some()
    }

    /// Sets a key.
    pub fn set(&mut self, k: &str, v: impl Into<Value>) {
        let v = v.into();
        match self.0.iter_mut().find(|(n, _)| n == k) {
            Some(slot) => slot.1 = v,
            None => self.0.push((k.into(), v)),
        }
    }

    /// Removes a key.
    pub fn remove(&mut self, k: &str) -> Option<Value> {
        let i = self.0.iter().position(|(n, _)| n == k)?;
        Some(self.0.remove(i).1)
    }

    /// The value of a required key.
    pub fn req(&self, k: &str) -> GenResult<&Value> {
        self.get(k).ok_or_else(|| GenError::MissingKey(k.into()))
    }

    /// A required number.
    pub fn n(&self, k: &str) -> GenResult<Num> {
        self.req(k)?
            .as_num()
            .ok_or_else(|| GenError::WrongKind(format!("'{k}' is not a number")))
    }

    /// A required number as a decimal.
    pub fn f(&self, k: &str) -> GenResult<f64> {
        Ok(self.n(k)?.f())
    }

    /// A required whole number (decimals are refused, as list positions are).
    pub fn i(&self, k: &str) -> GenResult<i64> {
        match self.req(k)? {
            Value::Int(v) => Ok(*v),
            Value::Bool(b) => Ok(i64::from(*b)),
            _ => Err(GenError::WrongKind(format!("'{k}' is not a whole number"))),
        }
    }

    /// A required value's truth.
    pub fn b(&self, k: &str) -> GenResult<bool> {
        Ok(self.req(k)?.truthy())
    }

    /// A required text.
    pub fn s(&self, k: &str) -> GenResult<&str> {
        self.req(k)?
            .as_str()
            .ok_or_else(|| GenError::WrongKind(format!("'{k}' is not text")))
    }

    /// True when the required value equals the text (a value of another kind
    /// is simply unequal).
    pub fn is(&self, k: &str, text: &str) -> GenResult<bool> {
        Ok(self.req(k)?.as_str() == Some(text))
    }
}

/// Picks entry `i` of a three-level table (density levels), refusing
/// positions past the end; negative positions count from the end.
pub fn pick<T: Copy>(table: &[T], i: i64) -> GenResult<T> {
    let n = table.len() as i64;
    let j = if i < 0 { i + n } else { i };
    if j < 0 || j >= n {
        return Err(GenError::Index(format!("{i} of {n}")));
    }
    Ok(table[j as usize])
}

/// Python `int()` of a decimal: truncation toward zero; refuses NaN and
/// infinities.
pub fn int_of(v: f64) -> GenResult<i64> {
    if !v.is_finite() {
        return Err(GenError::BadValue(format!(
            "cannot convert {v} to a whole number"
        )));
    }
    Ok(v.trunc() as i64)
}

/// Decimal division that reports division by zero.
pub fn div(a: f64, b: f64) -> GenResult<f64> {
    if b == 0.0 {
        Err(GenError::DivisionByZero)
    } else {
        Ok(a / b)
    }
}

/// Square root that refuses negative input (as the reference math does).
pub fn sqrt(v: f64) -> GenResult<f64> {
    if v < 0.0 {
        Err(GenError::BadValue("math domain error".into()))
    } else {
        Ok(v.sqrt())
    }
}

/// Arc sine that refuses input outside −1..1.
pub fn asin(v: f64) -> GenResult<f64> {
    if !(-1.0..=1.0).contains(&v) {
        Err(GenError::BadValue("math domain error".into()))
    } else {
        Ok(v.asin())
    }
}

/// Arc cosine that refuses input outside −1..1.
pub fn acos(v: f64) -> GenResult<f64> {
    if !(-1.0..=1.0).contains(&v) {
        Err(GenError::BadValue("math domain error".into()))
    } else {
        Ok(v.acos())
    }
}

//! Bus specifications (§9.3, §10.3).
//!
//! A bus specification names a set of nets: `D[0..7]`, `A,B,C`, mixtures such as
//! `D[0..3],CLK`, optionally led by an alias, `DATA:D[0..7]`. The grammar, checked
//! in this order:
//!
//! - the whole text is upper-cased (full Unicode upper-casing; it is not trimmed);
//!   empty text is refused;
//! - splitting on `:` gives one part (no alias) or two (alias, then the member list);
//!   with three or more the second `:` is refused;
//! - an alias is not empty, does not start with a digit and holds no `,`, `[` or `]`;
//!   nothing else is checked (spaces and `;` are allowed in an alias);
//! - a `;` anywhere in the member list is refused;
//! - members are separated by `,`; empty items are skipped and the list may end up
//!   empty (`A:` and `,` are accepted with no members);
//! - an item without `[` is a scalar name: refused only for a space or `]`;
//! - an item with a name before `[` is a range: a `]` must follow, nothing may follow
//!   the first `]`, the name must not end in a digit and must hold no space or `]`;
//!   the bracket holds `n` or `n..m` of decimal digits (leading zeros allowed), each
//!   index at most 511, never descending;
//! - an item starting with `[` must be longer than two characters and end with `]`:
//!   `[NAME]` (inner text starting with a letter) refers to another bus, anything
//!   else is a nameless range (`[3..5]` stands for the nets `3`, `4`, `5`).
//!
//! Members with identical text are kept once. The nets expand in the order written,
//! ranges ascending. The canonical text sorts the members by a numeric collation
//! that ignores punctuation and joins them with `,`, led by `ALIAS:`.

use std::cmp::Ordering;

use crate::error::EcadError;

/// The largest bus index (§9.3: indices run 0..=511).
pub const MAX_BUS_INDEX: u32 = 511;

/// One member of a bus specification.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum BusMember {
    /// A single net name.
    Net(String),
    /// A range `name[lo..hi]` (`name[n]` is the range `n..n`); the name is empty for
    /// a nameless range `[lo..hi]`.
    Range {
        /// The base name (does not end in a digit; may be empty).
        name: String,
        /// First index.
        lo: u32,
        /// Last index (≥ `lo`).
        hi: u32,
    },
    /// A reference `[NAME]` to another bus; it stands for no nets of its own.
    SubBus(String),
}

impl BusMember {
    /// The member as written in canonical form (`D[0..7]`, `D[3]`, `CLK`, `[SUB]`).
    #[must_use]
    pub fn text(&self) -> String {
        match self {
            Self::Net(n) => n.clone(),
            Self::Range { name, lo, hi } if lo == hi => format!("{name}[{lo}]"),
            Self::Range { name, lo, hi } => format!("{name}[{lo}..{hi}]"),
            Self::SubBus(n) => format!("[{n}]"),
        }
    }

    /// The net names the member stands for (`D[0..2]` → `D0`, `D1`, `D2`).
    #[must_use]
    pub fn nets(&self) -> Vec<String> {
        match self {
            Self::Net(n) => vec![n.clone()],
            Self::Range { name, lo, hi } => (*lo..=*hi).map(|i| format!("{name}{i}")).collect(),
            Self::SubBus(_) => Vec::new(),
        }
    }
}

/// A parsed bus specification.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BusSpec {
    alias: Option<String>,
    /// Members in the order written, identical texts kept once.
    written: Vec<BusMember>,
    /// The same members in canonical order.
    members: Vec<BusMember>,
}

fn unexpected(c: char, text: &str) -> EcadError {
    EcadError::caller(format!(
        "unexpected character {c:?} in the bus specification {text:?}"
    ))
}

impl BusSpec {
    /// Parses a bus specification; the error names what is wrong.
    pub fn parse(text: &str) -> Result<Self, EcadError> {
        let upper = text.to_uppercase();
        if upper.is_empty() {
            return Err(EcadError::caller("a bus specification must not be empty"));
        }
        let parts: Vec<&str> = upper.split(':').collect();
        let (alias, list) = match parts.as_slice() {
            [list] => (None, *list),
            [alias, list] => {
                if alias.is_empty() {
                    return Err(EcadError::caller("a bus alias must not be empty"));
                }
                if alias.starts_with(|c: char| c.is_ascii_digit()) {
                    return Err(EcadError::caller(format!(
                        "the bus alias {alias:?} must not start with a digit"
                    )));
                }
                if let Some(c) = alias.chars().find(|c| matches!(c, ',' | '[' | ']')) {
                    return Err(unexpected(c, &upper));
                }
                (Some((*alias).to_owned()), *list)
            }
            _ => return Err(unexpected(':', &upper)),
        };
        if list.contains(';') {
            return Err(EcadError::caller(
                "a bus specification must not contain ';'",
            ));
        }
        let mut written: Vec<BusMember> = Vec::new();
        for item in list.split(',').filter(|s| !s.is_empty()) {
            let member = parse_member(item)?;
            if !written.iter().any(|m| m.text() == member.text()) {
                written.push(member);
            }
        }
        let mut members = written.clone();
        members.sort_by(|a, b| numeric_collate(&a.text(), &b.text()));
        Ok(Self {
            alias,
            written,
            members,
        })
    }

    /// The alias, if the specification has one.
    #[must_use]
    pub fn alias(&self) -> Option<&str> {
        self.alias.as_deref()
    }

    /// The members in canonical order.
    #[must_use]
    pub fn members(&self) -> &[BusMember] {
        &self.members
    }

    /// The members in the order written.
    #[must_use]
    pub fn written_members(&self) -> &[BusMember] {
        &self.written
    }

    /// Every net name the specification stands for, members in the order written,
    /// ranges ascending, de-duplicated.
    #[must_use]
    pub fn nets(&self) -> Vec<String> {
        let mut out: Vec<String> = Vec::new();
        for m in &self.written {
            for n in m.nets() {
                if !out.contains(&n) {
                    out.push(n);
                }
            }
        }
        out
    }

    /// The member list in canonical form, without the alias (`A,D[0..7]`).
    #[must_use]
    pub fn member_text(&self) -> String {
        self.members
            .iter()
            .map(BusMember::text)
            .collect::<Vec<_>>()
            .join(",")
    }

    /// The full canonical text including the alias prefix (`DATA:D[0..7]`).
    #[must_use]
    pub fn text(&self) -> String {
        match &self.alias {
            Some(a) => format!("{a}:{}", self.member_text()),
            None => self.member_text(),
        }
    }

    /// True when the specification stands for more than one net.
    #[must_use]
    pub fn is_multi_net(&self) -> bool {
        self.nets().len() > 1
    }
}

fn parse_member(item: &str) -> Result<BusMember, EcadError> {
    let Some(open) = item.find('[') else {
        if let Some(c) = item.chars().find(|c| *c == ' ' || *c == ']') {
            return Err(unexpected(c, item));
        }
        return Ok(BusMember::Net(item.to_owned()));
    };
    if open == 0 {
        if item.chars().count() <= 2 || !item.ends_with(']') {
            let c = item.chars().last().unwrap_or('[');
            return Err(unexpected(c, item));
        }
        let inner = &item[1..item.len() - 1];
        if inner.starts_with(char::is_alphabetic) {
            if let Some(c) = inner.chars().find(|c| matches!(c, ',' | '[' | ']')) {
                return Err(unexpected(c, item));
            }
            return Ok(BusMember::SubBus(inner.to_owned()));
        }
        let (lo, hi) = parse_range(inner, item)?;
        return Ok(BusMember::Range {
            name: String::new(),
            lo,
            hi,
        });
    }
    let name = &item[..open];
    let rest = &item[open + 1..];
    let Some(close) = rest.find(']') else {
        return Err(EcadError::caller(format!(
            "']' expected in the bus member {item:?}"
        )));
    };
    if let Some(c) = rest[close + 1..].chars().next() {
        return Err(unexpected(c, item));
    }
    if name.ends_with(|c: char| c.is_ascii_digit()) {
        return Err(EcadError::caller(format!(
            "the bus name {name:?} must not end with a digit"
        )));
    }
    if let Some(c) = name.chars().find(|c| *c == ' ' || *c == ']') {
        return Err(unexpected(c, item));
    }
    let (lo, hi) = parse_range(&rest[..close], item)?;
    Ok(BusMember::Range {
        name: name.to_owned(),
        lo,
        hi,
    })
}

/// Parses the text between the brackets: `n` or `n..m`.
fn parse_range(inner: &str, item: &str) -> Result<(u32, u32), EcadError> {
    if inner.is_empty() {
        return Err(unexpected(']', item));
    }
    let mut numbers: Vec<String> = vec![String::new()];
    let mut dots = 0;
    for c in inner.chars() {
        if c.is_ascii_digit() {
            if dots == 1 {
                return Err(unexpected(c, item));
            }
            if let Some(n) = numbers.last_mut() {
                n.push(c);
            }
        } else if c == '.' {
            dots += 1;
            if dots > 2 || numbers[0].is_empty() {
                return Err(unexpected(c, item));
            }
            if dots == 2 {
                numbers.push(String::new());
            }
        } else {
            return Err(unexpected(c, item));
        }
    }
    if dots == 1 {
        return Err(EcadError::caller(format!(
            "the bus range in {item:?} is incomplete"
        )));
    }
    let index = |s: &str| -> Result<u32, EcadError> {
        if s.is_empty() {
            return Err(EcadError::caller(format!(
                "a bus index is missing in {item:?}"
            )));
        }
        let digits = s.trim_start_matches('0');
        match digits.parse::<u32>() {
            Ok(v) if v <= MAX_BUS_INDEX => Ok(v),
            Err(_) if digits.is_empty() => Ok(0),
            _ => Err(EcadError::caller(format!(
                "the bus index {s} in {item:?} is too large (at most {MAX_BUS_INDEX})"
            ))),
        }
    };
    let lo = index(&numbers[0])?;
    let hi = match numbers.get(1) {
        Some(h) => index(h)?,
        None => lo,
    };
    if lo > hi {
        return Err(EcadError::caller(format!(
            "the low bus index must not exceed the high one in {item:?}"
        )));
    }
    Ok((lo, hi))
}

/// Numeric collation: punctuation and symbols are ignored first (digit runs compare
/// by value, letters by character); strings equal under that compare by the same
/// rule with punctuation included.
#[must_use]
pub fn numeric_collate(a: &str, b: &str) -> Ordering {
    let strip = |s: &str| -> String { s.chars().filter(|c| c.is_alphanumeric()).collect() };
    collate_plain(&strip(a), &strip(b)).then_with(|| collate_plain(a, b))
}

fn collate_plain(a: &str, b: &str) -> Ordering {
    let (mut ai, mut bi) = (a.chars().peekable(), b.chars().peekable());
    loop {
        match (ai.peek().copied(), bi.peek().copied()) {
            (None, None) => return Ordering::Equal,
            (None, Some(_)) => return Ordering::Less,
            (Some(_), None) => return Ordering::Greater,
            (Some(x), Some(y)) if x.is_ascii_digit() && y.is_ascii_digit() => {
                let mut na = String::new();
                while let Some(c) = ai.peek().copied().filter(char::is_ascii_digit) {
                    na.push(c);
                    ai.next();
                }
                let mut nb = String::new();
                while let Some(c) = bi.peek().copied().filter(char::is_ascii_digit) {
                    nb.push(c);
                    bi.next();
                }
                let ta = na.trim_start_matches('0');
                let tb = nb.trim_start_matches('0');
                let ord = ta.len().cmp(&tb.len()).then_with(|| ta.cmp(tb));
                if ord != Ordering::Equal {
                    return ord;
                }
            }
            (Some(x), Some(y)) => {
                if x != y {
                    return x.cmp(&y);
                }
                ai.next();
                bi.next();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn canon(s: &str) -> String {
        BusSpec::parse(s).unwrap().text()
    }

    #[test]
    fn ranges_lists_and_alias() {
        let s = BusSpec::parse("data:d[0..3],clk").unwrap();
        assert_eq!(s.alias(), Some("DATA"));
        // Nets expand in the order written; the canonical text is sorted.
        assert_eq!(s.nets(), ["D0", "D1", "D2", "D3", "CLK"]);
        assert_eq!(s.text(), "DATA:CLK,D[0..3]");
        assert!(s.is_multi_net());
        assert_eq!(BusSpec::parse("C,A,B").unwrap().nets(), ["C", "A", "B"]);
        assert_eq!(canon("C,A,B"), "A,B,C");
        assert_eq!(canon("BUS:C,A,B"), "BUS:A,B,C");
        assert_eq!(canon("NET[0..3],CLK"), "CLK,NET[0..3]");
        assert_eq!(canon("net[0..3]"), "NET[0..3]");
        assert_eq!(canon("NET[0..0]"), "NET[0]");
        assert_eq!(BusSpec::parse("NET[5]").unwrap().nets(), ["NET5"]);
        assert_eq!(
            BusSpec::parse("NET[007..9]").unwrap().nets(),
            ["NET7", "NET8", "NET9"]
        );
        assert_eq!(canon("NET[007..9]"), "NET[7..9]");
    }

    #[test]
    fn scalar_members_allow_punctuation_and_digits() {
        let s = BusSpec::parse("+5V,N$1,/RST,A-B,!EN,NET1,42,A\tB").unwrap();
        assert_eq!(s.nets().len(), 8);
    }

    #[test]
    fn empty_items_are_skipped_and_duplicates_dropped() {
        assert_eq!(canon("A,,B,A,"), "A,B");
        assert_eq!(canon("A,B,A"), "A,B");
        assert!(BusSpec::parse(",").unwrap().members().is_empty());
        let a = BusSpec::parse("A:").unwrap();
        assert_eq!((a.alias(), a.members().len()), (Some("A"), 0));
        // Overlapping members with different text are both kept.
        assert_eq!(canon("NET2,NET[0..3]").split(',').count(), 2);
    }

    #[test]
    fn upper_casing_is_full_unicode_and_alias_is_free_text() {
        assert_eq!(BusSpec::parse("straße").unwrap().nets(), ["STRASSE"]);
        assert_eq!(BusSpec::parse("MY BUS:A").unwrap().alias(), Some("MY BUS"));
        // The ';' check covers only the member list.
        assert_eq!(BusSpec::parse("X;Y:A").unwrap().alias(), Some("X;Y"));
    }

    #[test]
    fn sub_bus_and_nameless_ranges() {
        let s = BusSpec::parse("[SUB]").unwrap();
        assert_eq!(s.members(), [BusMember::SubBus("SUB".into())]);
        assert!(s.nets().is_empty());
        assert_eq!(s.text(), "[SUB]");
        assert_eq!(BusSpec::parse("[3..5]").unwrap().nets(), ["3", "4", "5"]);
        assert!(BusSpec::parse("[]").is_err());
        assert!(BusSpec::parse("[A").is_err());
    }

    #[test]
    fn canonical_order_is_numeric_and_ignores_punctuation() {
        assert_eq!(canon("Z10,Z2,Z1"), "Z1,Z2,Z10");
        assert_eq!(canon("B,$A"), "$A,B");
    }

    #[test]
    fn refusals() {
        for bad in [
            "",
            "A;B",
            "A:B:C",
            ":A",
            "1X:A",
            "A,B:C",
            "A, B",
            "A ",
            "A [0..3]",
            "NET[",
            "NET[]",
            "NET1[0..5]",
            "NET[5..3]",
            "NET[0..512]",
            "NET[-1]",
            "NET[+1]",
            "NET[0 ..3]",
            "NET[1.2]",
            "NET[1.]",
            "NET[1..]",
            "NET[0...3]",
            "A[1]B",
            "A[[1]]",
            "A]",
        ] {
            assert!(BusSpec::parse(bad).is_err(), "{bad:?} should be refused");
        }
        assert!(BusSpec::parse("D[511]").is_ok());
        assert!(BusSpec::parse("NET1").is_ok());
    }

    #[test]
    fn collation() {
        assert_eq!(numeric_collate("A2", "A10"), Ordering::Less);
        assert_eq!(numeric_collate("A10", "A10"), Ordering::Equal);
        assert_eq!(numeric_collate("B", "A10"), Ordering::Greater);
        assert_eq!(numeric_collate("A-1", "A1"), Ordering::Less);
    }
}

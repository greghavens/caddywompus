//! Bus specifications (§9.3, §10.3).
//!
//! A bus specification names a set of nets: `D[0..7]`, `A,B,C`, mixtures such as
//! `D[0..3],CLK`, optionally led by an alias, `DATA:D[0..7]`. The grammar:
//!
//! - the whole text is upper-cased first (it is not trimmed); empty text and any `;`
//!   are refused;
//! - splitting on `:` gives either one part (no alias) or two (alias, then the member
//!   list); three or more parts are refused;
//! - an alias is not empty, does not start with a digit and holds no `,`, `[` or `]`
//!   (spaces are allowed in an alias);
//! - members are separated by `,`; empty items between commas are skipped, but at
//!   least one member must remain;
//! - a scalar member is any text without `,`, `[`, `]` or space (`+5V`, `N$1`, `/RST`
//!   are all fine);
//! - a ranged member is a name followed by `[n]` or `[lo..hi]`, digits only, each
//!   index 0..=511, `lo <= hi`; the `]` ends the member and the name must not end in a
//!   digit (`D1[0..3]` is refused, it would be ambiguous with `D10`).
//!
//! The canonical form de-duplicates the members and sorts them in numeric collation
//! order (`Z1`, `Z2`, `Z10`).

use std::cmp::Ordering;

use crate::error::EcadError;

/// The largest bus index (§9.3: indices run 0..=511).
pub const MAX_BUS_INDEX: u32 = 511;

/// One member of a bus specification.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum BusMember {
    /// A single net name.
    Net(String),
    /// A range `name[lo..hi]` (`name[n]` is the range `n..n`).
    Range {
        /// The base name (does not end in a digit).
        name: String,
        /// First index.
        lo: u32,
        /// Last index (≥ `lo`).
        hi: u32,
    },
}

impl BusMember {
    /// The member as written in canonical form (`D[0..7]`, `D[3]`, `CLK`).
    #[must_use]
    pub fn text(&self) -> String {
        match self {
            Self::Net(n) => n.clone(),
            Self::Range { name, lo, hi } if lo == hi => format!("{name}[{lo}]"),
            Self::Range { name, lo, hi } => format!("{name}[{lo}..{hi}]"),
        }
    }

    /// The net names the member stands for (`D[0..2]` → `D0`, `D1`, `D2`).
    #[must_use]
    pub fn nets(&self) -> Vec<String> {
        match self {
            Self::Net(n) => vec![n.clone()],
            Self::Range { name, lo, hi } => (*lo..=*hi).map(|i| format!("{name}{i}")).collect(),
        }
    }
}

/// A parsed bus specification.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BusSpec {
    alias: Option<String>,
    members: Vec<BusMember>,
}

impl BusSpec {
    /// Parses a bus specification; the error names what is wrong.
    pub fn parse(text: &str) -> Result<Self, EcadError> {
        let upper = text.to_ascii_uppercase();
        if upper.is_empty() {
            return Err(EcadError::caller("a bus specification must not be empty"));
        }
        if upper.contains(';') {
            return Err(EcadError::caller(
                "a bus specification must not contain ';'",
            ));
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
                if alias.contains([',', '[', ']']) {
                    return Err(EcadError::caller(format!(
                        "the bus alias {alias:?} must not contain ',', '[' or ']'"
                    )));
                }
                (Some((*alias).to_owned()), *list)
            }
            _ => {
                return Err(EcadError::caller(
                    "a bus specification holds at most one ':' (alias separator)",
                ));
            }
        };
        let mut members = Vec::new();
        for item in list.split(',').filter(|s| !s.is_empty()) {
            let member = parse_member(item)?;
            if !members.contains(&member) {
                members.push(member);
            }
        }
        if members.is_empty() {
            return Err(EcadError::caller(
                "a bus specification needs at least one member",
            ));
        }
        members.sort_by(|a, b| numeric_collate(&a.text(), &b.text()));
        Ok(Self { alias, members })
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

    /// Every net name the specification stands for, in member order, de-duplicated.
    #[must_use]
    pub fn nets(&self) -> Vec<String> {
        let mut out: Vec<String> = Vec::new();
        for m in &self.members {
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
    if item.contains(' ') {
        return Err(EcadError::caller(format!(
            "the bus member {item:?} must not contain a space"
        )));
    }
    let Some(open) = item.find('[') else {
        if item.contains(']') {
            return Err(EcadError::caller(format!(
                "the bus member {item:?} has ']' without '['"
            )));
        }
        return Ok(BusMember::Net(item.to_owned()));
    };
    let name = &item[..open];
    let rest = &item[open + 1..];
    let Some(inner) = rest.strip_suffix(']') else {
        return Err(EcadError::caller(format!(
            "the bus member {item:?} must end with ']'"
        )));
    };
    if name.is_empty() {
        return Err(EcadError::caller(format!(
            "the bus member {item:?} has no name before '['"
        )));
    }
    if name.ends_with(|c: char| c.is_ascii_digit()) {
        return Err(EcadError::caller(format!(
            "the ranged bus member name {name:?} must not end in a digit"
        )));
    }
    let index = |s: &str| -> Result<u32, EcadError> {
        if s.is_empty() || !s.bytes().all(|b| b.is_ascii_digit()) {
            return Err(EcadError::caller(format!(
                "the bus index {s:?} in {item:?} must be a decimal number"
            )));
        }
        match s.parse::<u32>() {
            Ok(v) if v <= MAX_BUS_INDEX => Ok(v),
            _ => Err(EcadError::caller(format!(
                "the bus index {s} in {item:?} is outside 0..{MAX_BUS_INDEX}"
            ))),
        }
    };
    let (lo, hi) = match inner.split_once("..") {
        Some((l, h)) => (index(l)?, index(h)?),
        None => {
            let v = index(inner)?;
            (v, v)
        }
    };
    if lo > hi {
        return Err(EcadError::caller(format!(
            "the bus range in {item:?} must not descend"
        )));
    }
    Ok(BusMember::Range {
        name: name.to_owned(),
        lo,
        hi,
    })
}

/// Numeric collation: digit runs compare by value, everything else by character.
#[must_use]
pub fn numeric_collate(a: &str, b: &str) -> Ordering {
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

    #[test]
    fn ranges_lists_and_alias() {
        let s = BusSpec::parse("data:d[0..3],clk").unwrap();
        assert_eq!(s.alias(), Some("DATA"));
        assert_eq!(s.nets(), ["CLK", "D0", "D1", "D2", "D3"]);
        assert_eq!(s.text(), "DATA:CLK,D[0..3]");
        assert!(s.is_multi_net());
        let single = BusSpec::parse("D[3]").unwrap();
        assert_eq!(single.nets(), ["D3"]);
        assert!(!single.is_multi_net());
        assert_eq!(BusSpec::parse("D[0..0]").unwrap().nets(), ["D0"]);
    }

    #[test]
    fn scalar_members_allow_punctuation() {
        let s = BusSpec::parse("+5V,N$1,/RST,A-B,!EN").unwrap();
        assert_eq!(s.nets().len(), 5);
    }

    #[test]
    fn empty_items_are_skipped_and_duplicates_dropped() {
        let s = BusSpec::parse("A,,B,A,").unwrap();
        assert_eq!(s.member_text(), "A,B");
    }

    #[test]
    fn canonical_order_is_numeric() {
        let s = BusSpec::parse("Z10,Z2,Z1").unwrap();
        assert_eq!(s.member_text(), "Z1,Z2,Z10");
    }

    #[test]
    fn refusals() {
        for bad in [
            "",
            "A;B",
            "A:B:C",
            ":D[0..3]",
            "1X:D[0..3]",
            "A,B:C",
            "D[3..1]",
            "D[0..512]",
            "D1[0..3]",
            "D[0..3",
            "D[a]",
            "D[0...3]",
            "A B",
            "[0..3]",
            ",,",
            "A]",
        ] {
            assert!(BusSpec::parse(bad).is_err(), "{bad:?} should be refused");
        }
        // The alias may contain a space.
        assert!(BusSpec::parse("MY BUS:A,B").is_ok());
        assert!(BusSpec::parse("D[511]").is_ok());
    }

    #[test]
    fn collation() {
        assert_eq!(numeric_collate("A2", "A10"), Ordering::Less);
        assert_eq!(numeric_collate("A10", "A10"), Ordering::Equal);
        assert_eq!(numeric_collate("B", "A10"), Ordering::Greater);
    }
}

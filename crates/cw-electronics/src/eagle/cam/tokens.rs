//! File-name tokens of CAM outputs (`%N`, `%PREFIX`, `%FROM`, …).
//!
//! A replacer maps tokens to values. A fresh replacer maps the fourteen base
//! tokens to themselves, so a token nobody set stays in the name; sections add
//! their own tokens (`%ASSEMBLYPREFIX`, `%IMAGEEXTENSIONTYPE`) when they set
//! them. Expansion works on a copy of the map that also carries the four clock
//! tokens (`%DATE`, `%TIME` local, `%DATEUTC`, `%TIMEUTC` UTC, as `yyyyMMdd` and
//! `HHmmss`):
//!
//! 1. `%%` is protected as a tab (it stands for a literal `%`);
//! 2. every token is replaced, longest token first and tokens of equal length in
//!    UTF-16 code-unit order, so `%NAME` is replaced before `%N` and `%DATEUTC`
//!    before `%DATE`; matching is case-sensitive and replaces every occurrence;
//! 3. every tab becomes `%` (a tab already in the format becomes `%` too);
//! 4. every `//` becomes `/` in one left-to-right pass (`///` becomes `//`).

/// The tokens a fresh replacer holds, each mapped to itself.
pub const BASE_TOKENS: [&str; 14] = [
    "%NAME",
    "%E",
    "%N",
    "%DRAWINGPREFIX",
    "%DRILLPREFIX",
    "%PREFIX",
    "%IMAGEPREFIX",
    "%FF",
    "%FROM",
    "%TO",
    "%BOARDSIDE",
    "%TEAMHUBNAME",
    "%PROJECTNAME",
    "%FOLDERCONTAINER",
];

/// The clock values expansion uses.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Clock {
    /// Local date, `yyyyMMdd`.
    pub date: String,
    /// Local time, `HHmmss`.
    pub time: String,
    /// UTC date, `yyyyMMdd`.
    pub date_utc: String,
    /// UTC time, `HHmmss`.
    pub time_utc: String,
}

impl Clock {
    pub fn now() -> Self {
        let utc = chrono::Utc::now();
        let local = utc.with_timezone(&chrono::Local);
        Self {
            date: local.format("%Y%m%d").to_string(),
            time: local.format("%H%M%S").to_string(),
            date_utc: utc.format("%Y%m%d").to_string(),
            time_utc: utc.format("%H%M%S").to_string(),
        }
    }
}
/// A token-to-value map.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Replacer {
    /// Entries in replacement order.
    entries: Vec<(String, String)>,
}

impl Default for Replacer {
    fn default() -> Self {
        Self::new()
    }
}

fn utf16(s: &str) -> Vec<u16> {
    s.encode_utf16().collect()
}

fn sort(entries: &mut [(String, String)]) {
    entries.sort_by(|a, b| {
        let (la, lb) = (utf16(&a.0), utf16(&b.0));
        lb.len().cmp(&la.len()).then_with(|| la.cmp(&lb))
    });
}

impl Replacer {
    /// The base tokens mapped to themselves.
    pub fn new() -> Self {
        let mut entries: Vec<(String, String)> = BASE_TOKENS
            .iter()
            .map(|t| ((*t).to_string(), (*t).to_string()))
            .collect();
        sort(&mut entries);
        Self { entries }
    }

    /// Sets the value of a token, adding the token when it is not held.
    pub fn set(&mut self, token: &str, value: &str) {
        if let Some(e) = self.entries.iter_mut().find(|e| e.0 == token) {
            e.1 = value.to_string();
            return;
        }
        self.entries.push((token.to_string(), value.to_string()));
        sort(&mut self.entries);
    }

    /// Expands a file-name format at the given time.
    pub fn expand_at(&self, format: &str, clock: &Clock) -> String {
        let mut map = self.clone();
        map.set("%DATEUTC", &clock.date_utc);
        map.set("%TIMEUTC", &clock.time_utc);
        map.set("%DATE", &clock.date);
        map.set("%TIME", &clock.time);
        let mut out = format.replace("%%", "\t");
        for (k, v) in &map.entries {
            out = out.replace(k.as_str(), v);
        }
        out = out.replace('\t', "%");
        out.replace("//", "/")
    }
}
#[cfg(test)]
mod tests {
    use super::*;

    fn clock() -> Clock {
        Clock {
            date: "20240102".into(),
            time: "030405".into(),
            date_utc: "20240101".into(),
            time_utc: "230405".into(),
        }
    }

    #[test]
    fn longest_tokens_first_and_slashes_collapse_once() {
        let mut r = Replacer::new();
        r.set("%N", "board");
        r.set("%NAME", "Top");
        r.set("%TEAMHUBNAME", "");
        r.set("%PROJECTNAME", "");
        r.set("%PREFIX", "CAM/G");
        let c = clock();
        assert_eq!(
            r.expand_at("%TEAMHUBNAME/%PROJECTNAME/%PREFIX/%N_%NAME.gbr", &c),
            "/CAM/G/board_Top.gbr"
        );
        assert_eq!(r.expand_at("a%%N///b", &c), "a%N//b");
        assert_eq!(r.expand_at("%FROM_%TO", &c), "%FROM_%TO");
        assert_eq!(
            r.expand_at("%DATEUTC-%DATE-%TIMEUTC-%TIME", &c),
            "20240101-20240102-230405-030405"
        );
        // A token no section set stays.
        assert_eq!(r.expand_at("%ASSEMBLYPREFIX", &c), "%ASSEMBLYPREFIX");
    }
}

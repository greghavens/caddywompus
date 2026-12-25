//! Regular expressions as the simulation code writes them: Perl-compatible
//! patterns where `\w`, `\s` and `\d` are ASCII classes, and where a
//! lookaround with a repeat count that allows zero repetitions never changes
//! whether a pattern matches (such a lookaround is left out; one that must
//! repeat at least once is kept once).
//!
//! Two kinds of matching are used: a search anywhere in a text
//! ([`Pattern::find`]) and an exact match of a whole line
//! ([`Pattern::matches_exactly`]).

use fancy_regex::Regex;

/// `\w` as a class body.
const WORD: &str = "0-9A-Za-z_";
/// `\s` as a class body.
const SPACE: &str = "\\t\\n\\x0B\\x0C\\r ";
/// `\d` as a class body.
const DIGIT: &str = "0-9";

/// A compiled pattern.
#[derive(Clone, Debug)]
pub struct Pattern {
    search: Regex,
    exact: Regex,
}

impl Pattern {
    /// Compiles a pattern (case-sensitive).
    pub fn new(pattern: &str) -> Result<Pattern, fancy_regex::Error> {
        Pattern::with_case(pattern, false)
    }

    /// Compiles a pattern that ignores case.
    pub fn new_case_insensitive(pattern: &str) -> Result<Pattern, fancy_regex::Error> {
        Pattern::with_case(pattern, true)
    }

    fn with_case(pattern: &str, ignore_case: bool) -> Result<Pattern, fancy_regex::Error> {
        let body = translate(pattern);
        let flags = if ignore_case { "(?i)" } else { "" };
        Ok(Pattern {
            search: Regex::new(&format!("{flags}{body}"))?,
            exact: Regex::new(&format!("{flags}\\A(?:{body})\\z"))?,
        })
    }

    /// Where the first match in `text` starts (in characters), if any.
    pub fn find(&self, text: &str) -> Option<usize> {
        let m = self.search.find(text).ok()??;
        Some(text[..m.start()].chars().count())
    }

    /// The whole of `text` matches.
    pub fn matches_exactly(&self, text: &str) -> bool {
        self.exact.is_match(text).unwrap_or(false)
    }

    /// The index of the first item of `items` the pattern matches exactly.
    pub fn index_in<S: AsRef<str>>(&self, items: &[S]) -> Option<usize> {
        items.iter().position(|s| self.matches_exactly(s.as_ref()))
    }
}

/// Rewrites a pattern into the syntax the matcher understands, with the
/// meaning described in the module documentation.
pub fn translate(pattern: &str) -> String {
    let chars: Vec<char> = pattern.chars().collect();
    let mut out = String::new();
    // Output position of each open group, and whether it is a lookaround.
    let mut groups: Vec<(usize, bool)> = Vec::new();
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        if c == '\\' && i + 1 < chars.len() {
            out.push_str(&escape_outside(chars[i + 1]));
            i += 2;
            continue;
        }
        if c == '[' {
            i = copy_class(&chars, i, &mut out);
            continue;
        }
        if c == '(' {
            let rest: String = chars[i + 1..chars.len().min(i + 4)].iter().collect();
            let look = rest.starts_with("?=")
                || rest.starts_with("?!")
                || rest.starts_with("?<=")
                || rest.starts_with("?<!");
            groups.push((out.len(), look));
            out.push(c);
            i += 1;
            continue;
        }
        if c == ')' {
            out.push(c);
            i += 1;
            if let Some((start, look)) = groups.pop()
                && look
                && let Some((min, len)) = quantifier(&chars, i)
            {
                if min == 0 {
                    out.truncate(start);
                }
                i += len;
            }
            continue;
        }
        out.push(c);
        i += 1;
    }
    out
}

/// An escape outside a character class.
fn escape_outside(c: char) -> String {
    match c {
        'w' => format!("[{WORD}]"),
        's' => format!("[{SPACE}]"),
        'd' => format!("[{DIGIT}]"),
        'W' => format!("[^{WORD}]"),
        'S' => format!("[^{SPACE}]"),
        'D' => format!("[^{DIGIT}]"),
        _ => format!("\\{c}"),
    }
}

/// Copies the character class starting at `start` (`[`), returning the
/// index after it.
fn copy_class(chars: &[char], start: usize, out: &mut String) -> usize {
    let mut i = start + 1;
    let mut body = String::new();
    let mut negated = false;
    if chars.get(i) == Some(&'^') {
        negated = true;
        i += 1;
    }
    // A `]` right after the opening bracket is a literal.
    if chars.get(i) == Some(&']') {
        body.push_str("\\]");
        i += 1;
    }
    // Negated shorthand classes inside a class are kept as written (they
    // have no ASCII range form inside another class).
    while i < chars.len() && chars[i] != ']' {
        let c = chars[i];
        if c == '\\' && i + 1 < chars.len() {
            match chars[i + 1] {
                'w' => body.push_str(WORD),
                's' => body.push_str(SPACE),
                'd' => body.push_str(DIGIT),
                e => {
                    body.push('\\');
                    body.push(e);
                }
            }
            i += 2;
            continue;
        }
        if c == '[' {
            // A literal bracket inside a class.
            body.push_str("\\[");
        } else {
            body.push(c);
        }
        i += 1;
    }
    out.push('[');
    if negated {
        out.push('^');
    }
    out.push_str(&body);
    out.push(']');
    i + 1
}

/// The repeat count at `i`: its minimum and its length in characters
/// (including a trailing lazy or possessive mark).
fn quantifier(chars: &[char], i: usize) -> Option<(u32, usize)> {
    let (min, mut len) = match chars.get(i)? {
        '*' => (0, 1),
        '?' => (0, 1),
        '+' => (1, 1),
        '{' => {
            let close = chars[i..].iter().position(|&c| c == '}')?;
            let inner: String = chars[i + 1..i + close].iter().collect();
            let first = inner.split(',').next()?.trim();
            let min = first.parse::<u32>().ok()?;
            (min, close + 1)
        }
        _ => return None,
    };
    if matches!(chars.get(i + len), Some('?') | Some('+')) {
        len += 1;
    }
    Some((min, len))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ascii_classes() {
        assert_eq!(translate(r"\w+"), "[0-9A-Za-z_]+");
        assert_eq!(translate(r"[\w\+]"), r"[0-9A-Za-z_\+]");
        let p = Pattern::new(r"^\w+$").unwrap();
        assert!(p.matches_exactly("abc_1"));
        assert!(!p.matches_exactly("ab\u{e9}"));
    }

    #[test]
    fn optional_lookarounds_are_left_out() {
        assert_eq!(translate(r"a(?!b)*c"), "ac");
        assert_eq!(translate(r"a(?=b)+b"), "a(?=b)b");
        let p = Pattern::new(r"[\s]*[\w]+(?!([\s]+([\w]+){1})*$)*[\s]*[\w]+").unwrap();
        assert_eq!(p.find("n1 n2 m"), Some(0));
    }

    #[test]
    fn exact_matches_need_the_whole_text() {
        let p = Pattern::new(r"^TRAN[\s]+.*").unwrap();
        assert!(p.matches_exactly("TRAN 1e-05 0.005"));
        assert!(!p.matches_exactly("xTRAN 1"));
        let q = Pattern::new(r"DIG_N1 ").unwrap();
        assert!(!q.matches_exactly("X_D1 N1 DIG_N1 "));
        assert_eq!(q.index_in(&["a", "DIG_N1 "]), Some(1));
    }

    #[test]
    fn search_positions_count_characters() {
        let p = Pattern::new("b").unwrap();
        assert_eq!(p.find("\u{e9}ab"), Some(2));
    }
}

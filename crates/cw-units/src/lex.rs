//! The tokenizer shared by unit strings and expressions.
//!
//! At every position (after blanks) the operators are tried first (`<=`, `<>`, `<`, `>=`, `>`,
//! `==`, `=`, `%`, `(`, `)`, `*`, `+`, `-`, `/`, `;`, `^`), and the lowercase words `and` / `or`
//! when a blank, `(` or the end of the text follows. Otherwise the longest of these wins, the
//! earlier one on a tie: a decimal number, a whole number with a fraction (`1 1/2"`), the
//! feet-and-inches form (`1' 2"`), whole inches (`5"`), the degrees-minutes-seconds form
//! (`30° 15'`), a name, a single-quoted text. When nothing matches, the rest of the text is one
//! unknown token.

/// How a number literal was written, kept so that rebuilt text keeps the typed style.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NumberForm {
    /// Decimal digits with an optional exponent (`1.5e3` has exponent 3).
    Decimal {
        /// The typed exponent, if the literal used one.
        exponent: Option<i32>,
    },
    /// A whole number and a fraction (`1 1/2`), or a lone fraction (`1/2`, under fractional
    /// length display).
    Fraction {
        /// The whole part, if written.
        whole: Option<u64>,
        /// Numerator.
        numerator: u64,
        /// Denominator (a power of two from 2 to 128).
        denominator: u64,
    },
    /// Feet and inches (`1' 2 1/2"`), or a lone fraction of an inch closed by `"` (`1/2"`).
    FeetInches {
        /// Whole feet, if written.
        feet: Option<u64>,
        /// Whole inches, if written.
        inches: Option<u64>,
        /// Numerator of the inch fraction (0 when there is none).
        numerator: u64,
        /// Denominator of the inch fraction.
        denominator: u64,
    },
    /// Whole inches closed by `"` (`5"`).
    Inches,
    /// Degrees, minutes and optionally seconds (`30° 15' 10.5"`).
    DegreesMinutesSeconds {
        /// Degrees.
        degrees: u64,
        /// Minutes.
        minutes: u64,
        /// Seconds, if written (their typed decimals are the literal's precision minus 2).
        seconds: Option<f64>,
    },
}

impl Default for NumberForm {
    fn default() -> Self {
        NumberForm::Decimal { exponent: None }
    }
}

/// Display hints of a number literal, kept so that re-formatting keeps the typed style.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct NumericDetails {
    /// Digits typed after the decimal mark (for a fraction, the decimals of one over its
    /// denominator).
    pub precision: u16,
    /// The written form.
    pub form: NumberForm,
}

impl NumericDetails {
    /// Whether the literal used an exponent (`1.5e3`).
    #[must_use]
    pub const fn is_scientific(&self) -> bool {
        matches!(self.form, NumberForm::Decimal { exponent: Some(_) })
    }
}

/// Escape character inside single-quoted text (`\'`, `\\`, `\n`, `\t`).
pub const ESCAPE_CHAR: char = '\\';

/// Characters that count as name characters although they are punctuation.
const NAME_PUNCTUATION: [char; 5] = ['_', '°', '$', 'µ', '"'];

/// Whether a character is punctuation for the name rules: ASCII punctuation, and any other
/// visible character that is neither a letter nor a digit, except `_`, `°`, `$`, `µ` and `"`.
#[inline]
#[must_use]
pub fn is_punctuation(c: char) -> bool {
    if NAME_PUNCTUATION.contains(&c) {
        return false;
    }
    if c.is_ascii() {
        c.is_ascii_punctuation()
    } else {
        !c.is_alphanumeric() && !c.is_whitespace() && !c.is_control()
    }
}

/// Whether a character may start a name: not a blank, a digit or punctuation.
#[inline]
#[must_use]
pub fn is_name_start(c: char) -> bool {
    !c.is_whitespace() && !c.is_ascii_digit() && !is_punctuation(c)
}

/// Whether a character may continue a name: not a blank or punctuation.
#[inline]
#[must_use]
pub fn is_name_continue(c: char) -> bool {
    !c.is_whitespace() && !is_punctuation(c)
}

/// A token kind.
#[derive(Debug, Clone, PartialEq)]
pub enum Tok {
    /// A non-negative number literal; `unit` is the unit a special form carries (inches after a
    /// fraction, feet for the feet-and-inches form, degrees for degrees-minutes-seconds).
    Num {
        /// The value.
        value: f64,
        /// How the literal was written.
        details: NumericDetails,
        /// The unit a special form carries.
        unit: Option<SpecialUnit>,
    },
    /// A name: parameter, unit, function, constant or `true` / `false`.
    Name,
    /// `+`.
    Plus,
    /// `-`.
    Minus,
    /// `%`.
    Modulo,
    /// `*`.
    Star,
    /// `/`.
    Slash,
    /// `^`.
    Caret,
    /// `>`.
    Gt,
    /// `<`.
    Lt,
    /// `>=`.
    Ge,
    /// `<=`.
    Le,
    /// `==`.
    EqEq,
    /// `<>`.
    Ne,
    /// `=`.
    Assign,
    /// `and`.
    And,
    /// `or`.
    Or,
    /// `(`.
    LParen,
    /// `)`.
    RParen,
    /// `;`.
    Semi,
    /// Single-quoted text, unescaped.
    Text(Box<str>),
    /// Text that no rule reads; it runs to the end of the input.
    Unknown,
    /// The end of the text.
    End,
}

/// The unit a special number form carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpecialUnit {
    /// Inches.
    Inch,
    /// Feet.
    Foot,
    /// Degrees.
    Degree,
}

/// A token with its byte span.
#[derive(Debug, Clone, PartialEq)]
pub struct Token {
    /// The kind.
    pub tok: Tok,
    /// Byte offset of the first character.
    pub start: u32,
    /// Byte offset after the last character.
    pub end: u32,
}

/// Index, in UTF-16 code units, of a byte offset: error positions count UTF-16 code units.
pub fn utf16_index(s: &str, byte: usize) -> usize {
    s[..byte.min(s.len())].encode_utf16().count()
}

/// Options of the tokenizer.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct LexOptions {
    /// Lengths are displayed as fractions: a lone `N/D` (with N not above D) is one number.
    pub fractional_lengths: bool,
}

fn digits(b: &[u8], mut i: usize) -> usize {
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    i
}

fn blanks(s: &str, mut i: usize) -> usize {
    while let Some(c) = s[i..].chars().next() {
        if !c.is_whitespace() {
            break;
        }
        i += c.len_utf8();
    }
    i
}

/// A decimal number at the start of `s`: digits, an optional `.` or `,` with digits, an optional
/// exponent. Returns its length, value and details; `None` when no number starts here (also
/// when an exponent marker is not followed by what it needs).
pub fn scan_decimal(s: &str) -> Option<(usize, f64, NumericDetails)> {
    let b = s.as_bytes();
    let int_end = digits(b, 0);
    let mut i = int_end;
    let mut decimals = 0usize;
    if i < b.len() && (b[i] == b'.' || b[i] == b',') {
        let f = digits(b, i + 1);
        if int_end == 0 && f == i + 1 {
            return None;
        }
        decimals = f - i - 1;
        i = f;
    }
    if i == 0 {
        return None;
    }
    let mantissa_end = i;
    let mut exponent = None;
    if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
        let j = i + 1;
        if j == b.len() {
            return None;
        }
        if b[j] == b'+' || b[j] == b'-' {
            if j + 1 == b.len() {
                // A sign at the very end: the number ends after the marker.
                i = j;
            } else if b[j + 1].is_ascii_digit() {
                let e = digits(b, j + 1);
                exponent = Some((j, e));
                i = e;
            } else {
                return None;
            }
        } else if b[j].is_ascii_digit() {
            let e = digits(b, j);
            exponent = Some((j, e));
            i = e;
        } else {
            return None;
        }
    }
    let mut text: String = s[..mantissa_end].replace(',', ".");
    let mut exp_value = None;
    if let Some((from, to)) = exponent {
        text.push('e');
        text.push_str(&s[from..to]);
        exp_value = Some(s[from..to].parse::<i32>().unwrap_or(i32::MAX));
    }
    let value: f64 = text.parse().ok()?;
    Some((
        i,
        value,
        NumericDetails {
            precision: decimals.min(u16::MAX as usize) as u16,
            form: NumberForm::Decimal {
                exponent: exp_value,
            },
        },
    ))
}

/// Whether `d` is a fraction denominator the language reads: 2, 4, 8, 16, 32, 64 or 128.
fn fraction_denominator(d: u64) -> bool {
    matches!(d, 2 | 4 | 8 | 16 | 32 | 64 | 128)
}

/// Decimals of `1 / d` for a fraction denominator.
fn fraction_precision(d: u64) -> u16 {
    d.trailing_zeros() as u16
}

fn parse_digits(s: &str) -> Option<u64> {
    s.parse::<u64>().ok()
}

/// `N/D` at `i` (blanks allowed around `/`). Returns the end, N and D.
fn scan_fraction(s: &str, i: usize) -> Option<(usize, u64, u64)> {
    let b = s.as_bytes();
    let n_end = digits(b, i);
    if n_end == i {
        return None;
    }
    let j = blanks(s, n_end);
    if b.get(j) != Some(&b'/') {
        return None;
    }
    let k = blanks(s, j + 1);
    let d_end = digits(b, k);
    if d_end == k {
        return None;
    }
    let n = parse_digits(&s[i..n_end])?;
    let d = parse_digits(&s[k..d_end])?;
    fraction_denominator(d).then_some((d_end, n, d))
}

/// An inch marker after optional blanks: `inch`, `in` or `"` (prefix match, case-sensitive).
fn scan_inch_suffix(s: &str, i: usize) -> Option<usize> {
    let j = blanks(s, i);
    ["inch", "in", "\""]
        .into_iter()
        .find(|m| s[j..].starts_with(m))
        .map(|m| j + m.len())
}

/// The whole-and-fraction form `W N/D` with an optional inch marker; with fractional length
/// display also a lone `N/D` with N not above D.
fn scan_whole_fraction(s: &str, opts: LexOptions) -> Option<(usize, Tok)> {
    let b = s.as_bytes();
    let w_end = digits(b, 0);
    if w_end == 0 {
        return None;
    }
    let lone = |s: &str| -> Option<(usize, u64, u64)> {
        let (end, n, d) = scan_fraction(s, 0)?;
        (n <= d).then_some((end, n, d))
    };
    let (end, whole, n, d) = match blanks(s, w_end) {
        j if j > w_end => match scan_fraction(s, j) {
            Some((end, n, d)) => (end, Some(parse_digits(&s[..w_end])?), n, d),
            None if opts.fractional_lengths => {
                let (end, n, d) = lone(s)?;
                (end, None, n, d)
            }
            None => return None,
        },
        _ if opts.fractional_lengths => {
            let (end, n, d) = lone(s)?;
            (end, None, n, d)
        }
        _ => return None,
    };
    let (end, unit) = match scan_inch_suffix(s, end) {
        Some(e) => (e, Some(SpecialUnit::Inch)),
        None => (end, None),
    };
    let value = whole.unwrap_or(0) as f64 + n as f64 / d as f64;
    Some((
        end,
        Tok::Num {
            value,
            details: NumericDetails {
                precision: fraction_precision(d),
                form: NumberForm::Fraction {
                    whole,
                    numerator: n,
                    denominator: d,
                },
            },
            unit,
        },
    ))
}

/// The feet-and-inches form: `F'` optionally followed by inches `I`, `I N/D` or `N/D` closed by
/// `"` (a `-` may separate feet and inches), or a lone `N/D"` with N not above D.
fn scan_feet_inches(s: &str) -> Option<(usize, Tok)> {
    let b = s.as_bytes();
    let f_end = digits(b, 0);
    if f_end == 0 {
        return None;
    }
    let tok = |end: usize, feet: Option<u64>, inches: Option<(u64, u64, u64)>| {
        let (i, n, d) = inches.unwrap_or((0, 0, 1));
        let total_inches = i as f64 + n as f64 / d as f64;
        let value = feet.unwrap_or(0) as f64 + total_inches / 12.0;
        Some((
            end,
            Tok::Num {
                value,
                details: NumericDetails {
                    precision: if n == 0 { 8 } else { fraction_precision(d) },
                    form: NumberForm::FeetInches {
                        feet,
                        inches: inches.map(|(i, _, _)| i),
                        numerator: n,
                        denominator: d,
                    },
                },
                unit: Some(SpecialUnit::Foot),
            },
        ))
    };
    let after_feet = blanks(s, f_end);
    if b.get(after_feet) != Some(&b'\'') {
        // A lone `N/D"`.
        let (end, n, d) = scan_fraction(s, 0)?;
        if n > d {
            return None;
        }
        let close = blanks(s, end);
        if b.get(close) != Some(&b'"') {
            return None;
        }
        return tok(close + 1, None, Some((0, n, d)));
    }
    let feet = parse_digits(&s[..f_end])?;
    let feet_end = after_feet + 1;
    // The inches part counts only when it is complete up to its closing `"`.
    let inches = (|| {
        let mut j = blanks(s, feet_end);
        if b.get(j) == Some(&b'-') {
            j = blanks(s, j + 1);
        }
        let (end, whole, n, d) = if let Some((end, n, d)) = scan_fraction(s, j) {
            (end, 0, n, d)
        } else {
            let i_end = digits(b, j);
            if i_end == j {
                return None;
            }
            let whole = parse_digits(&s[j..i_end])?;
            let k = blanks(s, i_end);
            match (k > i_end).then(|| scan_fraction(s, k)).flatten() {
                Some((end, n, d)) => (end, whole, n, d),
                None => (i_end, whole, 0, 1),
            }
        };
        let close = blanks(s, end);
        (b.get(close) == Some(&b'"')).then_some((close + 1, (whole, n, d)))
    })();
    match inches {
        Some((end, i)) => tok(end, Some(feet), Some(i)),
        None => tok(feet_end, Some(feet), None),
    }
}

/// The inches-only form: whole inches closed by `"` (`5"`).
fn scan_inches_only(s: &str) -> Option<(usize, Tok)> {
    let b = s.as_bytes();
    let i_end = digits(b, 0);
    if i_end == 0 {
        return None;
    }
    let close = blanks(s, i_end);
    if b.get(close) != Some(&b'"') {
        return None;
    }
    Some((
        close + 1,
        Tok::Num {
            value: parse_digits(&s[..i_end])? as f64,
            details: NumericDetails {
                precision: 8,
                form: NumberForm::Inches,
            },
            unit: Some(SpecialUnit::Inch),
        },
    ))
}

/// The degrees-minutes-seconds form: whole degrees, then `degree`, `deg` or `°`, then whole
/// minutes and `'`, optionally seconds (decimals allowed) closed by `"`.
fn scan_dms(s: &str) -> Option<(usize, Tok)> {
    let b = s.as_bytes();
    let d_end = digits(b, 0);
    if d_end == 0 {
        return None;
    }
    let j = blanks(s, d_end);
    let marker = ["degree", "deg", "°"]
        .into_iter()
        .find(|m| s[j..].starts_with(m))?;
    let m_start = blanks(s, j + marker.len());
    let m_end = digits(b, m_start);
    if m_end == m_start {
        return None;
    }
    let q = blanks(s, m_end);
    if b.get(q) != Some(&b'\'') {
        return None;
    }
    let mut end = q + 1;
    let degrees = parse_digits(&s[..d_end])?;
    let minutes = parse_digits(&s[m_start..m_end])?;
    let mut seconds = None;
    let mut precision = 1u16;
    let s_start = blanks(s, end);
    if let Some((n, v, details)) = scan_decimal(&s[s_start..])
        && matches!(details.form, NumberForm::Decimal { exponent: None })
    {
        let close = blanks(s, s_start + n);
        if b.get(close) == Some(&b'"') {
            seconds = Some((v, details.precision));
            precision = 2 + details.precision;
            end = close + 1;
        }
    }
    let value = degrees as f64 + minutes as f64 / 60.0 + seconds.map_or(0.0, |(v, _)| v) / 3600.0;
    Some((
        end,
        Tok::Num {
            value,
            details: NumericDetails {
                precision,
                form: NumberForm::DegreesMinutesSeconds {
                    degrees,
                    minutes,
                    seconds: seconds.map(|(v, _)| v),
                },
            },
            unit: Some(SpecialUnit::Degree),
        },
    ))
}

/// Length of a name at the start of `s` (0 when no name starts here).
pub fn scan_name(s: &str) -> usize {
    let mut cs = s.chars();
    match cs.next() {
        Some(c) if is_name_start(c) => {}
        _ => return 0,
    }
    s.char_indices()
        .find(|&(i, c)| i > 0 && !is_name_continue(c))
        .map_or(s.len(), |(i, _)| i)
}

/// Scans a single-quoted text starting at its opening quote. Returns the unescaped text and the
/// byte length including both quotes; `None` when the text is not closed.
pub fn scan_text(s: &str) -> Option<(String, usize)> {
    let mut out = String::new();
    let mut it = s.char_indices().skip(1);
    while let Some((i, c)) = it.next() {
        if c == ESCAPE_CHAR {
            let (_, n) = it.next()?;
            match n {
                '\'' => out.push('\''),
                '\\' => out.push('\\'),
                'n' => out.push('\n'),
                't' => out.push('\t'),
                _ => {
                    out.push(c);
                    out.push(n);
                }
            }
        } else if c == '\'' {
            return Some((out, i + 1));
        } else {
            out.push(c);
        }
    }
    None
}

/// An operator at the start of `s`.
fn scan_operator(s: &str) -> Option<(Tok, usize)> {
    let two = s.get(..2);
    let t = match two {
        Some("<=") => (Tok::Le, 2),
        Some("<>") => (Tok::Ne, 2),
        Some(">=") => (Tok::Ge, 2),
        Some("==") => (Tok::EqEq, 2),
        _ => match s.as_bytes().first()? {
            b'<' => (Tok::Lt, 1),
            b'>' => (Tok::Gt, 1),
            b'=' => (Tok::Assign, 1),
            b'%' => (Tok::Modulo, 1),
            b'(' => (Tok::LParen, 1),
            b')' => (Tok::RParen, 1),
            b'*' => (Tok::Star, 1),
            b'+' => (Tok::Plus, 1),
            b'-' => (Tok::Minus, 1),
            b'/' => (Tok::Slash, 1),
            b';' => (Tok::Semi, 1),
            b'^' => (Tok::Caret, 1),
            _ => {
                for (word, tok) in [("and", Tok::And), ("or", Tok::Or)] {
                    if let Some(rest) = s.strip_prefix(word)
                        && rest
                            .chars()
                            .next()
                            .is_none_or(|c| c.is_whitespace() || c == '(')
                    {
                        return Some((tok, word.len()));
                    }
                }
                return None;
            }
        },
    };
    Some(t)
}

/// The longest token among numbers, special forms, names and text at the start of `s`.
fn scan_longest(s: &str, opts: LexOptions) -> Option<(Tok, usize)> {
    let mut best: Option<(Tok, usize)> = None;
    let mut offer = |t: Option<(usize, Tok)>| {
        if let Some((n, tok)) = t
            && n > 0
            && best.as_ref().is_none_or(|(_, m)| n > *m)
        {
            best = Some((tok, n));
        }
    };
    offer(scan_decimal(s).map(|(n, value, details)| {
        (
            n,
            Tok::Num {
                value,
                details,
                unit: None,
            },
        )
    }));
    offer(scan_whole_fraction(s, opts));
    offer(scan_feet_inches(s));
    offer(scan_inches_only(s));
    offer(scan_dms(s));
    let n = scan_name(s);
    offer((n > 0).then_some((n, Tok::Name)));
    if s.starts_with('\'') {
        offer(scan_text(s).map(|(t, n)| (n, Tok::Text(t.into()))));
    }
    best
}

/// Tokenizes an expression. The last token is always [`Tok::End`]; text that no rule reads
/// becomes one [`Tok::Unknown`] token running to the end.
pub fn tokenize(src: &str, opts: LexOptions) -> Vec<Token> {
    // Reserve for typical text only: huge text (mostly blanks) must not reserve gigabytes.
    let mut toks: Vec<Token> = Vec::with_capacity((src.len() / 2 + 2).min(4096));
    // Token spans are 32-bit byte offsets; longer text is one unknown token.
    if u32::try_from(src.len()).is_err() {
        toks.push(Token {
            tok: Tok::Unknown,
            start: 0,
            end: 0,
        });
        toks.push(Token {
            tok: Tok::End,
            start: 0,
            end: 0,
        });
        return toks;
    }
    let mut pos = blanks(src, 0);
    while pos < src.len() {
        let rest = &src[pos..];
        let (tok, len) = scan_operator(rest)
            .or_else(|| scan_longest(rest, opts))
            .unwrap_or((Tok::Unknown, rest.len()));
        toks.push(Token {
            tok,
            start: pos as u32,
            end: (pos + len) as u32,
        });
        pos = blanks(src, pos + len);
    }
    toks.push(Token {
        tok: Tok::End,
        start: src.len() as u32,
        end: src.len() as u32,
    });
    toks
}

//! The text-command line tokenizer.
//!
//! A line is read in these steps:
//!
//! 1. Trailing white space is removed.
//! 2. **Raw mode.** When the first word (up to the first space) names a command that wants
//!    its parameter raw, the line is exactly two tokens: that word as the command and the
//!    rest of the line after the space as one parameter. Nothing else is parsed.
//! 3. **Protected spans** keep their spaces. Scanning left to right, the first of these that
//!    starts at a position wins: `"""…"""` with no `"` inside, `'"…"'`, a double-quoted
//!    string in which a backslash escapes the next character, and a parenthesised group
//!    `(…)`; each ends at its first possible closing. The spans are kept verbatim: quotes,
//!    backslashes and parentheses stay in the token text.
//! 4. **Splitting** outside the spans is on space, tab and carriage return; empty pieces are
//!    dropped.
//! 5. **Classification**, token by token:
//!    - the first token, unless it starts with `-`, is the command; text after its first `/`
//!      is a flag of the line;
//!    - `/name` opens a flag; the plain tokens after it are the flag's parameters until the
//!      next flag or command;
//!    - `>file` or `>` followed by a token names the output file;
//!    - `-name` or `--name`: `output` (any case) makes the next token the output file,
//!      `input` inserts a command `Run`, a digit right after a single `-` makes the token a
//!      plain value (a negative number), and any other name starts a further command;
//!    - anything else is a positional parameter, or a parameter of the open flag.

/// The kind of a token.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TokenKind {
    /// A parameter (positional, or of the flag before it).
    Parameter,
    /// A command name.
    Command,
    /// A flag (`/name`).
    Flag,
    /// The output file (`> file`, `--output file`).
    OutputFile,
}

/// One token of a line.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Token {
    /// The kind.
    pub kind: TokenKind,
    /// The text (a flag's name without its `/`, a command's name without its dashes).
    pub text: String,
    /// For a parameter: the index of the flag token it belongs to, if any.
    pub flag: Option<usize>,
}

impl Token {
    fn new(kind: TokenKind, text: impl Into<String>) -> Self {
        Self {
            kind,
            text: text.into(),
            flag: None,
        }
    }
}

/// The tokens of one line, in order.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Tokens {
    /// The tokens.
    pub tokens: Vec<Token>,
}

impl Tokens {
    /// The command tokens' names, in order.
    #[must_use]
    pub fn commands(&self) -> Vec<&str> {
        self.of_kind(TokenKind::Command)
    }

    /// The first command name.
    #[must_use]
    pub fn command(&self) -> Option<&str> {
        self.commands().first().copied()
    }

    /// The parameters (positional and of flags) in order of appearance.
    #[must_use]
    pub fn parameters(&self) -> Vec<&str> {
        self.of_kind(TokenKind::Parameter)
    }

    /// The output file, if the line names one (the last one wins).
    #[must_use]
    pub fn output_file(&self) -> Option<&str> {
        self.of_kind(TokenKind::OutputFile).last().copied()
    }

    /// Whether the line has the flag `name` (compared without regard to case).
    #[must_use]
    pub fn has_flag(&self, name: &str) -> bool {
        self.tokens
            .iter()
            .any(|t| t.kind == TokenKind::Flag && t.text.eq_ignore_ascii_case(name))
    }

    /// The parameters of the first flag `name`.
    #[must_use]
    pub fn flag_parameters(&self, name: &str) -> Vec<&str> {
        let Some(index) = self
            .tokens
            .iter()
            .position(|t| t.kind == TokenKind::Flag && t.text.eq_ignore_ascii_case(name))
        else {
            return Vec::new();
        };
        self.tokens
            .iter()
            .filter(|t| t.kind == TokenKind::Parameter && t.flag == Some(index))
            .map(|t| t.text.as_str())
            .collect()
    }

    fn of_kind(&self, kind: TokenKind) -> Vec<&str> {
        self.tokens
            .iter()
            .filter(|t| t.kind == kind)
            .map(|t| t.text.as_str())
            .collect()
    }
}

/// Whether `c` separates tokens (space, tab, carriage return).
const fn is_separator(c: char) -> bool {
    matches!(c, ' ' | '\t' | '\r')
}

/// The length in bytes of the protected span starting at the beginning of `text`, if one
/// starts there (alternatives tried in order; each ends at its first possible closing).
fn protected_span(text: &str) -> Option<usize> {
    // `"""…"""`, no `"` inside.
    if let Some(rest) = text.strip_prefix("\"\"\"") {
        let inner = rest.find('"').unwrap_or(rest.len());
        if rest[inner..].starts_with("\"\"\"") {
            return Some(3 + inner + 3);
        }
    }
    // `'"…"'`, any character but a line break inside.
    if let Some(rest) = text.strip_prefix("'\"") {
        let mut offset = 0;
        while offset <= rest.len() {
            if rest[offset..].starts_with("\"'") {
                return Some(2 + offset + 2);
            }
            let Some(c) = rest[offset..].chars().next() else {
                break;
            };
            if is_line_break(c) {
                break;
            }
            offset += c.len_utf8();
        }
    }
    // A double-quoted string; a backslash escapes the next character.
    if let Some(rest) = text.strip_prefix('"') {
        let mut chars = rest.char_indices();
        while let Some((i, c)) = chars.next() {
            match c {
                '"' => return Some(1 + i + 1),
                '\\' => match chars.next() {
                    Some((_, escaped)) if !is_line_break(escaped) => {}
                    _ => break,
                },
                _ => {}
            }
        }
    }
    // A parenthesised group up to its first `)`.
    if let Some(rest) = text.strip_prefix('(') {
        for (i, c) in rest.char_indices() {
            if c == ')' {
                return Some(1 + i + 1);
            }
            if is_line_break(c) {
                break;
            }
        }
    }
    None
}

/// The characters `.` does not match in the span patterns.
const fn is_line_break(c: char) -> bool {
    matches!(c, '\n' | '\r' | '\u{2028}' | '\u{2029}')
}

/// Splits `line` into its pieces: protected spans stay whole, the rest splits on the
/// separators.
#[must_use]
pub fn split(line: &str) -> Vec<String> {
    let mut pieces = Vec::new();
    let mut current = String::new();
    let mut offset = 0;
    while offset < line.len() {
        let rest = &line[offset..];
        if let Some(length) = protected_span(rest) {
            current.push_str(&rest[..length]);
            offset += length;
            continue;
        }
        let c = rest.chars().next().unwrap_or(' ');
        if is_separator(c) {
            if !current.is_empty() {
                pieces.push(std::mem::take(&mut current));
            }
        } else {
            current.push(c);
        }
        offset += c.len_utf8();
    }
    if !current.is_empty() {
        pieces.push(current);
    }
    pieces
}

/// Tokenizes `line`; `wants_raw` says whether a command name wants its parameter raw.
pub fn parse(line: &str, wants_raw: &dyn Fn(&str) -> bool) -> Tokens {
    let line = line.trim_end();
    let first_word = line.split(' ').next().unwrap_or("");
    if !first_word.is_empty() && !first_word.starts_with('-') && wants_raw(first_word) {
        let mut tokens = vec![Token::new(TokenKind::Command, first_word)];
        if let Some((_, rest)) = line.split_once(' ') {
            tokens.push(Token::new(TokenKind::Parameter, rest));
        }
        return Tokens { tokens };
    }
    classify(split(line))
}

fn classify(pieces: Vec<String>) -> Tokens {
    let mut tokens: Vec<Token> = Vec::new();
    let mut open_flag: Option<usize> = None;
    let mut next_is_output = false;
    for (index, piece) in pieces.into_iter().enumerate() {
        if next_is_output {
            tokens.push(Token::new(TokenKind::OutputFile, piece));
            next_is_output = false;
            continue;
        }
        if index == 0 && !piece.starts_with('-') {
            match piece.split_once('/') {
                Some((command, flag)) => {
                    tokens.push(Token::new(TokenKind::Command, command));
                    tokens.push(Token::new(TokenKind::Flag, flag));
                    open_flag = Some(tokens.len() - 1);
                }
                None => tokens.push(Token::new(TokenKind::Command, piece)),
            }
            continue;
        }
        if let Some(flag) = piece.strip_prefix('/') {
            tokens.push(Token::new(TokenKind::Flag, flag));
            open_flag = Some(tokens.len() - 1);
            continue;
        }
        if let Some(file) = piece.strip_prefix('>') {
            if file.is_empty() {
                next_is_output = true;
            } else {
                tokens.push(Token::new(TokenKind::OutputFile, file));
            }
            continue;
        }
        if let Some(after) = piece.strip_prefix('-') {
            if after.starts_with(|c: char| c.is_ascii_digit()) {
                tokens.push(Token {
                    kind: TokenKind::Parameter,
                    text: piece.clone(),
                    flag: open_flag,
                });
                continue;
            }
            let name = after.strip_prefix('-').unwrap_or(after);
            if name.eq_ignore_ascii_case("output") {
                next_is_output = true;
            } else if name.eq_ignore_ascii_case("input") {
                tokens.push(Token::new(TokenKind::Command, "Run"));
                open_flag = None;
            } else {
                tokens.push(Token::new(TokenKind::Command, name));
                open_flag = None;
            }
            continue;
        }
        tokens.push(Token {
            kind: TokenKind::Parameter,
            text: piece,
            flag: open_flag,
        });
    }
    Tokens { tokens }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plain(line: &str) -> Tokens {
        parse(line, &|_| false)
    }

    #[test]
    fn splits_on_space_tab_and_carriage_return() {
        assert_eq!(split("a  b\tc\rd\ne"), ["a", "b", "c", "d\ne"]);
        assert!(split("   ").is_empty());
    }

    #[test]
    fn protected_spans_keep_spaces_and_their_quotes() {
        assert_eq!(split(r#"x "a b" y"#), ["x", r#""a b""#, "y"]);
        assert_eq!(split(r#"x "a \" b" y"#), ["x", r#""a \" b""#, "y"]);
        assert_eq!(split(r#"x """a b""" y"#), ["x", r#""""a b""""#, "y"]);
        assert_eq!(
            split(r#"x '"{"a": "b"}"' y"#),
            ["x", r#"'"{"a": "b"}"'"#, "y"]
        );
        assert_eq!(split("x (a b) y"), ["x", "(a b)", "y"]);
        assert_eq!(split(r#"x{"a": "b"}"#), [r#"x{"a":"#, r#""b"}"#]);
        assert_eq!(split(r#"{"a": "b"}"#), [r#"{"a":"#, r#""b"}"#]);
    }

    #[test]
    fn an_unclosed_quote_splits_normally() {
        assert_eq!(split(r#"a "b c"#), ["a", "\"b", "c"]);
        assert_eq!(split("a (b c"), ["a", "(b", "c"]);
    }

    #[test]
    fn classifies_commands_flags_parameters_and_output() {
        let tokens = plain("Area.Cmd p1 /flag f1 f2 /other > out.txt");
        assert_eq!(tokens.command(), Some("Area.Cmd"));
        assert_eq!(tokens.parameters(), ["p1", "f1", "f2"]);
        assert!(tokens.has_flag("FLAG"));
        assert_eq!(tokens.flag_parameters("flag"), ["f1", "f2"]);
        assert!(tokens.flag_parameters("other").is_empty());
        assert_eq!(tokens.output_file(), Some("out.txt"));
        assert_eq!(plain("A.B >f").output_file(), Some("f"));
        assert_eq!(plain("A.B --OUTPUT f").output_file(), Some("f"));
        assert_eq!(plain("A.B -output f").output_file(), Some("f"));
    }

    #[test]
    fn dashes_start_commands_except_before_a_digit() {
        let tokens = plain("A.B -5 --C.D x -input y");
        assert_eq!(tokens.commands(), ["A.B", "C.D", "Run"]);
        assert_eq!(tokens.parameters(), ["-5", "x", "y"]);
        let tokens = plain("-x");
        assert_eq!(tokens.commands(), ["x"]);
    }

    #[test]
    fn a_slash_in_the_first_token_is_a_flag() {
        let tokens = plain("A.B/run p");
        assert_eq!(tokens.command(), Some("A.B"));
        assert!(tokens.has_flag("run"));
        assert_eq!(tokens.flag_parameters("run"), ["p"]);
    }

    #[test]
    fn raw_mode_keeps_the_rest_of_the_line() {
        let tokens = parse("A.Raw  x \"y  z   ", &|name| name == "A.Raw");
        assert_eq!(tokens.command(), Some("A.Raw"));
        assert_eq!(tokens.parameters(), [" x \"y  z"]);
        let tokens = parse("A.Raw", &|name| name == "A.Raw");
        assert!(tokens.parameters().is_empty());
    }
}

//! The IGES 5.3 file structure: the start, global, directory-entry and parameter-data
//! sections and the terminate record, written in fixed 80-column records and parsed
//! back.

use crate::error::{FileErrorCode, Result, TranslatorError};

/// A parameter value.
#[derive(Clone, Debug, PartialEq)]
pub enum Param {
    /// An integer.
    Int(i64),
    /// A real.
    Real(f64),
    /// A string (written as a Hollerith constant).
    Str(String),
    /// A pointer to the entity with this index (written as its directory-entry number).
    Ptr(usize),
    /// A defaulted (empty) parameter.
    Null,
}

impl Param {
    /// The value as a real (integers widen).
    #[must_use]
    pub fn real(&self) -> Option<f64> {
        match self {
            Self::Real(r) => Some(*r),
            Self::Int(i) => Some(*i as f64),
            _ => None,
        }
    }

    /// The value as an integer (reals with no fraction narrow).
    #[must_use]
    pub fn int(&self) -> Option<i64> {
        match self {
            Self::Int(i) => Some(*i),
            Self::Real(r) if r.fract() == 0.0 => Some(*r as i64),
            _ => None,
        }
    }
}

/// The colour field of a directory entry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Colour {
    /// Not set (blank).
    #[default]
    Unset,
    /// A colour number (1 black ... 8 white).
    Number(i64),
    /// A colour-definition entity (314), written as a negative pointer.
    Entity(usize),
}

/// The status number of a directory entry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Status {
    /// 0 visible, 1 blanked.
    pub blank: u8,
    /// 0 independent, 1 physically dependent, 2 logically dependent, 3 both.
    pub subordinate: u8,
    /// The entity use flag (0 geometry, 5 2D parametric, ...).
    pub use_flag: u8,
    /// The hierarchy flag.
    pub hierarchy: u8,
}

impl Status {
    /// The eight-digit form.
    #[must_use]
    pub fn digits(&self) -> String {
        format!(
            "{:02}{:02}{:02}{:02}",
            self.blank, self.subordinate, self.use_flag, self.hierarchy
        )
    }
}

/// One entity: its directory entry and parameters.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Entity {
    /// The entity type number.
    pub kind: i64,
    /// The form number.
    pub form: i64,
    /// The parameters after the type number.
    pub params: Vec<Param>,
    /// The status number.
    pub status: Status,
    /// The transformation matrix entity (124), when any.
    pub transform: Option<usize>,
    /// The colour.
    pub colour: Colour,
    /// The level, when set.
    pub level: Option<i64>,
    /// The property entities (names, 406 form 15) attached by back pointers.
    pub properties: Vec<usize>,
    /// The entity label (up to 8 characters).
    pub label: String,
    /// The entity subscript.
    pub subscript: i64,
}

impl Entity {
    /// An entity of a type and form with parameters.
    #[must_use]
    pub fn new(kind: i64, form: i64, params: Vec<Param>) -> Self {
        Self {
            kind,
            form,
            params,
            ..Self::default()
        }
    }

    /// Parameter `i` (0 is the first parameter after the type number).
    #[must_use]
    pub fn p(&self, i: usize) -> Option<&Param> {
        self.params.get(i)
    }

    /// Parameter `i` as a real.
    #[must_use]
    pub fn real(&self, i: usize) -> Option<f64> {
        self.p(i).and_then(Param::real)
    }

    /// Parameter `i` as an integer.
    #[must_use]
    pub fn int(&self, i: usize) -> Option<i64> {
        self.p(i).and_then(Param::int)
    }

    /// Parameter `i` as an entity pointer.
    #[must_use]
    pub fn ptr(&self, i: usize) -> Option<usize> {
        match self.p(i)? {
            Param::Ptr(p) => Some(*p),
            _ => None,
        }
    }
}

/// The global section's values (the fields this crate reads and writes).
#[derive(Clone, Debug, PartialEq)]
pub struct Global {
    /// 3: the sending system's product id.
    pub sender_id: String,
    /// 4: the file name.
    pub file_name: String,
    /// 5: the native system id.
    pub native_system: String,
    /// 6: the preprocessor version.
    pub preprocessor: String,
    /// 12: the receiving system's product id.
    pub receiver_id: String,
    /// 13: the model-space scale.
    pub scale: f64,
    /// 14: the unit flag.
    pub unit_flag: i64,
    /// 15: the unit name.
    pub unit_name: String,
    /// 18: the file's date and time (`YYYYMMDD.HHMMSS`).
    pub date: String,
    /// 19: the minimum resolution.
    pub resolution: f64,
    /// 20: the largest coordinate value.
    pub max_coordinate: f64,
    /// 21: the author.
    pub author: String,
    /// 22: the organisation.
    pub organization: String,
    /// 25: the model's creation date.
    pub created: String,
}

impl Default for Global {
    fn default() -> Self {
        Self {
            sender_id: String::new(),
            file_name: String::new(),
            native_system: "unknown".into(),
            preprocessor: "unknown".into(),
            receiver_id: String::new(),
            scale: 1.0,
            unit_flag: 10,
            unit_name: "CM".into(),
            date: String::new(),
            resolution: 0.001,
            max_coordinate: 10000.0,
            author: "unknown".into(),
            organization: "unknown".into(),
            created: String::new(),
        }
    }
}

/// An IGES file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct IgesFile {
    /// The start-section text.
    pub start: String,
    /// The global section.
    pub global: Global,
    /// The entities, in directory order.
    pub entities: Vec<Entity>,
}

/// A real as the writer prints it: 15 significant digits, in exponent form for powers
/// below -4 or above 14 (a `D` exponent without plus sign or leading zeros), plain
/// otherwise with a point always present; zero and non-finite values print as `0.`.
#[must_use]
pub fn real(v: f64) -> String {
    if v == 0.0 || !v.is_finite() {
        return "0.".into();
    }
    let exp = v.abs().log10().floor() as i32;
    if (-4..15).contains(&exp) {
        let decimals = usize::try_from(14 - exp).unwrap_or(0);
        let s = format!("{v:.decimals$}");
        if s.contains('.') {
            s.trim_end_matches('0').to_string()
        } else {
            format!("{s}.")
        }
    } else {
        let m = format!("{v:.14e}");
        let (mant, e) = m.split_once('e').unwrap_or((&m, "0"));
        let mut mant = mant.to_string();
        if mant.contains('.') {
            mant = mant.trim_end_matches('0').trim_end_matches('.').to_string();
        }
        let e: i32 = e.parse().unwrap_or(0);
        format!("{mant}D{e}")
    }
}

/// A Hollerith constant.
#[must_use]
pub fn hollerith(s: &str) -> String {
    format!("{}H{s}", s.chars().count())
}

/// Lays parameter tokens into records of `width` columns: a token that does not fit
/// moves to the next record; a Hollerith string longer than a record is split.
fn lay_out(tokens: &[String], width: usize) -> Vec<String> {
    let mut lines = Vec::new();
    let mut cur = String::new();
    for t in tokens {
        if cur.chars().count() + t.chars().count() <= width {
            cur.push_str(t);
            continue;
        }
        if !cur.is_empty() {
            lines.push(std::mem::take(&mut cur));
        }
        let mut rest = t.as_str();
        while let Some((cut, _)) = rest.char_indices().nth(width) {
            lines.push(rest[..cut].to_string());
            rest = &rest[cut..];
        }
        cur.push_str(rest);
    }
    if !cur.is_empty() {
        lines.push(cur);
    }
    lines
}

fn field(v: impl std::fmt::Display) -> String {
    format!("{v:>8}")
}

impl IgesFile {
    /// The directory-entry number of entity `i`.
    #[must_use]
    pub const fn de(i: usize) -> usize {
        2 * i + 1
    }

    fn param_token(p: &Param) -> String {
        match p {
            Param::Int(i) => i.to_string(),
            Param::Real(r) => real(*r),
            Param::Str(s) => hollerith(s),
            Param::Ptr(i) => Self::de(*i).to_string(),
            Param::Null => String::new(),
        }
    }

    /// The file text (records end in a line feed).
    #[must_use]
    pub fn write(&self) -> String {
        let mut out = String::new();
        let rec = |out: &mut String, data: &str, section: char, seq: usize| {
            out.push_str(&format!("{data:<72}{section}{seq:>7}\n"));
        };
        // Start.
        let start: Vec<String> = if self.start.is_empty() {
            vec![String::new()]
        } else {
            let printable: String = self
                .start
                .chars()
                .map(|c| {
                    if c.is_ascii_graphic() || c == ' ' {
                        c
                    } else {
                        ' '
                    }
                })
                .collect();
            let tokens = vec![printable];
            lay_out(&tokens, 72)
        };
        for (k, l) in start.iter().enumerate() {
            rec(&mut out, l, 'S', k + 1);
        }
        // Global.
        let g = &self.global;
        let gp = [
            String::new(),
            String::new(),
            hollerith(&g.sender_id),
            hollerith(&g.file_name),
            hollerith(&g.native_system),
            hollerith(&g.preprocessor),
            "32".into(),
            "38".into(),
            "7".into(),
            "99".into(),
            "15".into(),
            if g.receiver_id.is_empty() {
                String::new()
            } else {
                hollerith(&g.receiver_id)
            },
            real(g.scale),
            g.unit_flag.to_string(),
            hollerith(&g.unit_name),
            "1".into(),
            real(0.08),
            hollerith(&g.date),
            real(g.resolution),
            real(g.max_coordinate),
            hollerith(&g.author),
            hollerith(&g.organization),
            "11".into(),
            "0".into(),
            if g.created.is_empty() {
                String::new()
            } else {
                hollerith(&g.created)
            },
        ];
        let last = gp.len() - 1;
        let gtokens: Vec<String> = gp
            .iter()
            .enumerate()
            .map(|(k, t)| format!("{t}{}", if k == last { ';' } else { ',' }))
            .collect();
        let glines = lay_out(&gtokens, 72);
        for (k, l) in glines.iter().enumerate() {
            rec(&mut out, l, 'G', k + 1);
        }
        // Parameter data first (the directory needs the pointers and counts).
        let mut pd_lines: Vec<(String, usize)> = Vec::new();
        let mut pd_at = Vec::new();
        for (i, e) in self.entities.iter().enumerate() {
            let mut tokens = vec![e.kind.to_string()];
            tokens.extend(e.params.iter().map(Self::param_token));
            if !e.properties.is_empty() {
                tokens.push("0".into());
                tokens.push(e.properties.len().to_string());
                tokens.extend(e.properties.iter().map(|p| Self::de(*p).to_string()));
            }
            let n = tokens.len();
            let tokens: Vec<String> = tokens
                .into_iter()
                .enumerate()
                .map(|(k, t)| format!("{t}{}", if k + 1 == n { ';' } else { ',' }))
                .collect();
            let lines = lay_out(&tokens, 64);
            pd_at.push((pd_lines.len() + 1, lines.len()));
            pd_lines.extend(lines.into_iter().map(|l| (l, Self::de(i))));
        }
        for (k, e) in self.entities.iter().enumerate() {
            let (ptr, count) = pd_at[k];
            let seq = Self::de(k);
            let blank = || " ".repeat(8);
            let transform = e.transform.map_or_else(blank, |t| field(Self::de(t)));
            let level = e.level.map_or_else(blank, field);
            let l1 = format!(
                "{}{}{}{}{}{}{}{}{}",
                field(e.kind),
                field(ptr),
                blank(),
                blank(),
                level,
                blank(),
                transform,
                blank(),
                e.status.digits()
            );
            rec(&mut out, &l1, 'D', seq);
            let colour = match e.colour {
                Colour::Unset => blank(),
                Colour::Number(n) => field(n),
                Colour::Entity(c) => field(-i64::try_from(Self::de(c)).unwrap_or(0)),
            };
            let label: String = e.label.chars().take(8).collect();
            let l2 = format!(
                "{}{}{}{}{}{}{}{:>8}{}",
                field(e.kind),
                field(0),
                colour,
                field(count),
                field(e.form),
                blank(),
                blank(),
                label,
                field(e.subscript)
            );
            rec(&mut out, &l2, 'D', seq + 1);
        }
        for (k, (l, de)) in pd_lines.iter().enumerate() {
            out.push_str(&format!("{l:<64} {de:>7}P{:>7}\n", k + 1));
        }
        let t = format!(
            "S{:>7}G{:>7}D{:>7}P{:>7}",
            start.len(),
            glines.len(),
            self.entities.len() * 2,
            pd_lines.len()
        );
        rec(&mut out, &t, 'T', 1);
        out
    }
}

fn bad(msg: impl Into<String>) -> TranslatorError {
    TranslatorError::file(FileErrorCode::InvalidFile, msg)
}

/// Splits free-format parameter text into values (Hollerith strings kept whole).
fn tokens(text: &str, pd: char, rd: char) -> Result<Vec<Option<String>>> {
    let b: Vec<char> = text.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    let mut cur = String::new();
    let mut have = false;
    while i < b.len() {
        let c = b[i];
        if c == pd || c == rd {
            out.push(
                have.then(|| {
                    if cur.starts_with('\u{1}') {
                        cur.clone()
                    } else {
                        cur.trim().to_string()
                    }
                })
                .filter(|s| !s.is_empty()),
            );
            cur.clear();
            have = false;
            i += 1;
            if c == rd {
                break;
            }
            continue;
        }
        if (c == 'H' || c == 'h') && have {
            let t = cur.trim();
            if !t.is_empty() && t.chars().all(|d| d.is_ascii_digit()) {
                let n: usize = t.parse().map_err(|_| bad("Hollerith length"))?;
                let s: String = b.iter().skip(i + 1).take(n).collect();
                if s.chars().count() < n {
                    return Err(bad("Hollerith string cut short"));
                }
                // Consume the delimiter padding separately from the string:
                // trailing spaces before the Hollerith boundary are data.
                cur = format!("\u{1}{s}");
                i += 1 + n;
                while b.get(i).is_some_and(|c| c.is_whitespace()) {
                    i += 1;
                }
                continue;
            }
        }
        if !c.is_whitespace() || have {
            cur.push(c);
            have = true;
        }
        i += 1;
    }
    if have && !cur.trim().is_empty() {
        out.push(Some(cur.trim().to_string()));
    }
    Ok(out)
}

/// One parsed token as a parameter (strings carry a leading marker; integers that are
/// directory pointers are resolved by the caller).
fn value(t: Option<&String>) -> Param {
    let Some(t) = t else {
        return Param::Null;
    };
    if let Some(s) = t.strip_prefix('\u{1}') {
        return Param::Str(s.to_string());
    }
    if let Ok(i) = t.parse::<i64>() {
        return Param::Int(i);
    }
    let r = t.replace(['D', 'd'], "E");
    match r.parse::<f64>() {
        Ok(v) => Param::Real(v),
        Err(_) => Param::Str(t.clone()),
    }
}

/// The type given to an entity that states a number no reader can make out.
pub const UNREADABLE: i64 = -1;

/// Parses IGES text. Directory-entry pointers in parameters stay integers; use
/// [`resolve`] to turn a pointer into an entity index.
///
/// # Errors
/// Text without a global section (file error 4).
pub fn parse(text: &[u8]) -> Result<(IgesFile, Vec<Vec<Param>>)> {
    let text = String::from_utf8_lossy(text);
    let mut start = Vec::new();
    let mut global = String::new();
    let mut de: Vec<String> = Vec::new();
    let mut pd: Vec<(usize, String)> = Vec::new();
    for line in text.lines() {
        let line = line.trim_end_matches('\r');
        let chars: Vec<char> = line.chars().collect();
        if chars.len() < 73 {
            continue;
        }
        let data: String = chars[..72].iter().collect();
        match chars[72] {
            'S' => start.push(data.trim_end().to_string()),
            'G' => global.push_str(&data),
            'D' => de.push(data),
            'P' => {
                let body: String = chars[..64].iter().collect();
                let ptr: String = chars[64..72].iter().collect();
                // A line that names no entity adds to none: the one it was for then lacks
                // values, which is found out.
                if let Ok(ptr) = ptr.trim().parse::<usize>() {
                    pd.push((ptr, body));
                }
            }
            _ => {}
        }
    }
    if global.trim().is_empty() {
        return Err(bad("the file has no global section"));
    }
    // Delimiters: "1Hc" in fields 1 and 2 set them.
    let mut pdelim = ',';
    let mut rdelim = ';';
    let gtrim = global.trim_start();
    let gchars: Vec<char> = gtrim.chars().collect();
    let mut gtext = gtrim.to_string();
    if gchars.len() >= 3 && gchars[0] == '1' && (gchars[1] == 'H' || gchars[1] == 'h') {
        pdelim = gchars[2];
        // Field 2 follows the delimiter.
        if gchars.len() >= 7 && gchars[4] == '1' && (gchars[5] == 'H' || gchars[5] == 'h') {
            rdelim = gchars[6];
        }
    }
    if gchars.first() == Some(&pdelim) {
        // ",," or ",1H;," forms: nothing to change.
        gtext = gtrim.to_string();
    }
    let gt = tokens(&gtext, pdelim, rdelim)?;
    let gs = |k: usize| match value(gt.get(k).and_then(Option::as_ref)) {
        Param::Str(s) => s,
        _ => String::new(),
    };
    // A number that is left out has a default; text in its place has none.
    let gn = |k: usize| match value(gt.get(k).and_then(Option::as_ref)) {
        Param::Null => Ok(None),
        v => v
            .real()
            .filter(|r| r.is_finite())
            .map(|_| Some(v))
            .ok_or_else(|| {
                bad(format!(
                    "field {} of the global section is not a number",
                    k + 1
                ))
            }),
    };
    let gr = |k: usize, d: f64| -> Result<f64> {
        Ok(gn(k)?.as_ref().and_then(Param::real).unwrap_or(d))
    };
    let global = Global {
        sender_id: gs(2),
        file_name: gs(3),
        native_system: gs(4),
        preprocessor: gs(5),
        receiver_id: gs(11),
        scale: gr(12, 1.0)?,
        unit_flag: match gn(13)? {
            None => 1,
            Some(v) => v
                .int()
                .ok_or_else(|| bad("the unit flag is not a whole number"))?,
        },
        unit_name: gs(14),
        date: gs(17),
        resolution: gr(18, 0.0)?,
        max_coordinate: gr(19, 0.0)?,
        author: gs(20),
        organization: gs(21),
        created: gs(24),
    };
    // Directory entries: two records each.
    let mut entities = Vec::new();
    let mut raw = Vec::new();
    let num = |s: &str| -> i64 { s.trim().parse().unwrap_or(0) };
    for pair in de.chunks(2) {
        let [l1, l2] = pair else {
            break;
        };
        let f = |l: &str, k: usize| -> String { l.chars().skip(8 * k).take(8).collect() };
        // A directory field that is there and is not a number leaves the entity unread.
        let numeric = [(l1, 0), (l1, 4), (l1, 6), (l2, 2), (l2, 4)]
            .iter()
            .all(|(l, k)| {
                let t = f(l, *k);
                t.trim().is_empty() || t.trim().parse::<i64>().is_ok()
            });
        let status = f(l1, 8);
        let coded = status.chars().all(|c| c.is_ascii_digit() || c == ' ');
        let kind = if numeric && coded {
            num(&f(l1, 0))
        } else {
            UNREADABLE
        };
        let transform = num(&f(l1, 6));
        let sd = |k: usize| -> u8 {
            status
                .get(2 * k..2 * k + 2)
                .and_then(|x| x.trim().parse().ok())
                .unwrap_or(0)
        };
        let colour = num(&f(l2, 2));
        let level = num(&f(l1, 4));
        let form = num(&f(l2, 4));
        let label = f(l2, 7).trim().to_string();
        let subscript = num(&f(l2, 8));
        let de_no = 2 * entities.len() + 1;
        let body: String = pd
            .iter()
            .filter(|(p, _)| *p == de_no)
            .map(|(_, b)| b.as_str())
            .collect();
        let toks = tokens(&body, pdelim, rdelim)?;
        let params: Vec<Param> = toks.iter().skip(1).map(|t| value(t.as_ref())).collect();
        raw.push(params.clone());
        entities.push(Entity {
            kind,
            form,
            params,
            status: Status {
                blank: sd(0),
                subordinate: sd(1),
                use_flag: sd(2),
                hierarchy: sd(3),
            },
            // A pointer to no entity's first line leads outside the file.
            transform: (transform != 0).then(|| {
                usize::try_from(transform)
                    .ok()
                    .filter(|t| t % 2 == 1)
                    .map_or(usize::MAX, |t| t / 2)
            }),
            colour: match colour {
                0 => Colour::Unset,
                c if c < 0 => Colour::Entity((usize::try_from(-c).unwrap_or(1) - 1) / 2),
                c => Colour::Number(c),
            },
            level: (level != 0).then_some(level),
            properties: Vec::new(),
            label,
            subscript,
        });
    }
    Ok((
        IgesFile {
            start: start.join("\n").trim_end().to_string(),
            global,
            entities,
        },
        raw,
    ))
}

/// The entity index of a directory-entry pointer parameter.
#[must_use]
pub fn resolve(p: Option<&Param>, count: usize) -> Option<usize> {
    if let Some(Param::Ptr(i)) = p {
        return (*i < count).then_some(*i);
    }
    let d = p?.int()?;
    let d = usize::try_from(d).ok()?;
    if d == 0 || d % 2 == 0 {
        return None;
    }
    let i = (d - 1) / 2;
    (i < count).then_some(i)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reals() {
        assert_eq!(real(2.0), "2.");
        assert_eq!(real(0.0), "0.");
        assert_eq!(real(f64::NAN), "0.");
        assert_eq!(real(1e-5), "1D-5");
        assert_eq!(real(1e-4), "0.0001");
        assert_eq!(real(1.5e20), "1.5D20");
        assert_eq!(real(-0.25), "-0.25");
        assert_eq!(real(123.456), "123.456");
        assert_eq!(real(0.1), "0.1");
        assert_eq!(real(1e15), "1D15");
        assert_eq!(real(123_456_789_012_345.0), "123456789012345.");
    }

    #[test]
    fn records_round_trip() {
        let mut f = IgesFile {
            start: "made by a test".into(),
            ..IgesFile::default()
        };
        f.global.sender_id = "Part 1".into();
        f.global.file_name = "part".into();
        f.global.date = "20261222.101500".into();
        let long = "x".repeat(150);
        f.entities.push(Entity::new(
            110,
            0,
            vec![
                Param::Real(0.0),
                Param::Real(1.5),
                Param::Real(-2.0),
                Param::Real(1e-5),
                Param::Real(3.0),
                Param::Real(4.0),
            ],
        ));
        let mut name = Entity::new(406, 15, vec![Param::Int(1), Param::Str(long.clone())]);
        name.status.subordinate = 1;
        f.entities.push(name);
        f.entities[0].properties.push(1);
        f.entities[0].colour = Colour::Number(3);
        let text = f.write();
        for l in text.lines() {
            assert_eq!(l.len(), 80, "{l}");
        }
        assert!(text.starts_with(&format!("{:<72}S      1\n", "made by a test")));
        // The name's directory entry: type 406 with its parameters from record 2.
        assert!(text.contains(&format!(
            "{:>8}{:>8}{}00010000D      3\n",
            406,
            2,
            " ".repeat(48)
        )));
        let (back, _) = parse(text.as_bytes()).unwrap();
        assert_eq!(back.start, "made by a test");
        assert_eq!(back.global.sender_id, "Part 1");
        assert_eq!(back.global.unit_flag, 10);
        assert_eq!(back.global.date, "20261222.101500");
        assert_eq!(back.entities.len(), 2);
        let e = &back.entities[0];
        assert_eq!(e.kind, 110);
        assert_eq!(e.real(1), Some(1.5));
        assert_eq!(e.real(3), Some(1e-5));
        assert_eq!(e.colour, Colour::Number(3));
        // The back pointers follow the six coordinates: no associativities, one property.
        assert_eq!(e.int(6), Some(0));
        assert_eq!(e.int(7), Some(1));
        assert_eq!(resolve(e.p(8), 2), Some(1));
        let n = &back.entities[1];
        assert_eq!(n.form, 15);
        assert_eq!(n.p(1), Some(&Param::Str(long)));
        assert_eq!(n.status.subordinate, 1);
        assert!(parse(b"garbage").is_err());
    }
}

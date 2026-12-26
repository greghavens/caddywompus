//! Boundary scan descriptions for library component generation.
//! Only the entity interface and physical pin maps are needed here.
//! Boundary register data and test instructions are left uninterpreted.

use std::collections::{BTreeMap, BTreeSet};

/// One physical package choice.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Package {
    /// Name of the PIN_MAP_STRING constant.
    pub name: String,
    /// Physical pad to expanded port name.
    pub pins: BTreeMap<String, String>,
}

/// Interface shared by the package choices.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Device {
    /// Entity name.
    pub name: String,
    /// Expanded signal names and EAGLE pin directions.
    pub ports: BTreeMap<String, String>,
    /// Physical alternatives in declaration order.
    pub packages: Vec<Package>,
}

// Keep quoted fragments intact, including punctuation and comment markers.
fn tokens(source: &str) -> Result<Vec<String>, String> {
    let mut out = Vec::new();
    for line in source.lines() {
        let mut rest = line.trim_start();
        while !rest.is_empty() && !rest.starts_with("--") {
            if let Some(s) = rest.strip_prefix('"') {
                let (value, tail) = s.split_once('"').ok_or("unterminated string")?;
                out.push(format!("\"{}", value.to_ascii_uppercase()));
                rest = tail;
            } else {
                let n = rest
                    .bytes()
                    .take_while(|b| b.is_ascii_alphanumeric() || *b == b'_')
                    .count();
                let (word, tail) = rest.split_at(if n == 0 {
                    rest.chars().next().unwrap().len_utf8()
                } else {
                    n
                });
                out.push(word.to_ascii_uppercase());
                rest = tail;
            }
            rest = rest.trim_start();
        }
    }
    Ok(out)
}
fn take<'a>(input: &mut &'a [String]) -> Result<&'a str, String> {
    let (word, tail) = input.split_first().ok_or("incomplete declaration")?;
    *input = tail;
    Ok(word)
}
fn expect(input: &mut &[String], word: &str) -> Result<(), String> {
    if take(input)? != word {
        return Err(format!("expected {word}"));
    }
    Ok(())
}
fn identifier(s: &str) -> Result<&str, String> {
    if s.is_empty() || s.len() > 255 || !s.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_') {
        return Err(format!("invalid identifier {s}"));
    }
    Ok(s)
}
type Groups = BTreeMap<String, Vec<String>>;
fn interface(mut input: &[String], ports: &mut BTreeMap<String, String>) -> Result<Groups, String> {
    expect(&mut input, "(")?;
    let mut groups = Groups::new();
    while input.first().is_some_and(|x| x != ")") {
        let mut names = Vec::new();
        loop {
            names.push(identifier(take(&mut input)?)?);
            match take(&mut input)? {
                ":" => break,
                "," => (),
                _ => return Err("expected port direction".into()),
            }
        }
        let direction = match take(&mut input)? {
            "IN" => "in",
            "OUT" | "BUFFER" => "out",
            "LINKAGE" => "pwr",
            "INOUT" => "io",
            _ => return Err("unknown port direction".into()),
        };
        let indices = match take(&mut input)? {
            "BIT" | "STD_LOGIC" => vec![String::new()],
            "BIT_VECTOR" | "STD_LOGIC_VECTOR" => {
                expect(&mut input, "(")?;
                let index = |s: &str| s.parse::<u16>().map_err(|_| "invalid vector index");
                let start = index(take(&mut input)?)?;
                let way = take(&mut input)?;
                let end = index(take(&mut input)?)?;
                expect(&mut input, ")")?;
                match way {
                    "TO" if start <= end => (start..=end).map(|i| i.to_string()).collect(),
                    "DOWNTO" if start >= end => {
                        (end..=start).rev().map(|i| i.to_string()).collect()
                    }
                    _ => return Err("invalid port range".into()),
                }
            }
            _ => return Err("unsupported port type".into()),
        };
        for name in names {
            if ports.len() + indices.len() > 65536 {
                return Err("too many ports".into());
            }
            let mut signals = Vec::new();
            for index in &indices {
                let signal = format!("{name}{index}");
                if ports.insert(signal.clone(), direction.into()).is_some() {
                    return Err(format!("duplicate port {signal}"));
                }
                signals.push(signal);
            }
            if groups.insert(name.to_string(), signals).is_some() {
                return Err(format!("duplicate group {name}"));
            }
        }
        match take(&mut input)? {
            ")" => return Ok(groups),
            ";" => (),
            _ => return Err("invalid port delimiter".into()),
        }
    }
    expect(&mut input, ")")?;
    Ok(groups)
}

fn pad_name(s: &str) -> String {
    let i = s.trim_end_matches(|c: char| c.is_ascii_digit()).len();
    let (row, col) = s.split_at(i);
    if col.is_empty() {
        return row.into();
    }
    let n = col.trim_start_matches('0');
    format!("{row}{}", if n.is_empty() { "0" } else { n })
}
fn mapping(
    name: &str,
    body: &str,
    groups: &Groups,
    ports: &BTreeMap<String, String>,
) -> Result<Package, String> {
    let words = tokens(body)?;
    let mut input = words.as_slice();
    let mut pins = BTreeMap::new();
    let mut seen = BTreeSet::new();
    while !input.is_empty() {
        let key = identifier(take(&mut input)?)?;
        let list = if input.first().is_some_and(|x| x == "(") {
            take(&mut input)?;
            let i = take(&mut input)?
                .parse::<u16>()
                .map_err(|_| "expected pin index")?;
            expect(&mut input, ")")?;
            vec![format!("{key}{i}")]
        } else if let Some(group) = groups.get(key) {
            if seen.contains(&group[0]) {
                return Err(format!("repeated port {key}"));
            }
            group.clone()
        } else {
            vec![key.to_string()]
        };
        expect(&mut input, ":")?;
        let bracketed = input.first().is_some_and(|x| x == "(");
        if bracketed {
            take(&mut input)?;
        }
        for (i, signal) in list.into_iter().enumerate() {
            if i != 0 {
                expect(&mut input, ",")?
            }
            if !ports.contains_key(&signal) || !seen.insert(signal.clone()) {
                return Err(format!("unknown or repeated port {signal}"));
            }
            let pad = pad_name(identifier(take(&mut input)?)?);
            if pins.insert(pad.clone(), signal).is_some() {
                return Err(format!("duplicate pad {pad}"));
            }
        }
        if bracketed {
            expect(&mut input, ")")?
        }
        if !input.is_empty() {
            expect(&mut input, ",")?
        }
    }
    if pins.is_empty() {
        return Err("empty pin map".into());
    }
    Ok(Package {
        name: name.into(),
        pins,
    })
}

impl Device {
    /// Read a BSDL entity with one or more literal physical pin maps.
    pub fn parse(source: &str) -> Result<Self, String> {
        let words = tokens(source)?;
        let start = words
            .windows(3)
            .position(|w| w[0] == "ENTITY" && w[2] == "IS")
            .ok_or("missing entity")?;
        let name = identifier(&words[start + 1])?.to_string();
        let body = &words[start + 3..];
        let pos = body
            .iter()
            .position(|w| w == "PORT")
            .ok_or("missing ports")?;
        let mut ports = BTreeMap::new();
        let groups = interface(&body[pos + 1..], &mut ports)?;
        let mut packages = Vec::new();
        let mut names = BTreeSet::new();
        for statement in body.split(|w| w == ";") {
            let [kw, id, colon, ty, assign, eq, rest @ ..] = statement else {
                continue;
            };
            if kw != "CONSTANT" || colon != ":" || ty != "PIN_MAP_STRING" {
                continue;
            }
            if assign != ":" || eq != "=" || !names.insert(identifier(id)?) {
                return Err(format!("invalid pin map {id}"));
            }
            let mut text = String::new();
            for (i, t) in rest.iter().enumerate() {
                if i % 2 == 0 {
                    text.push_str(t.strip_prefix('"').ok_or("expected pin map string")?)
                } else if t != "&" {
                    return Err("expected string concatenation".into());
                }
            }
            packages.push(mapping(id, &text, &groups, &ports)?);
        }
        if packages.is_empty() {
            return Err("missing pin map".into());
        }
        Ok(Self {
            name,
            ports,
            packages,
        })
    }
}

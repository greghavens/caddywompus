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

use crate::eagle::{
    EagleFile,
    xml::{Element, XmlDocument},
};
use crate::layers::{DocumentKind, Layers, palette_index};
use crate::pkggen::footprint::{Elem, package_xml};

fn mm(mils: i64) -> String {
    (mils as f64 * 254. / 10000.).to_string()
}
impl Device {
    /// Make a library for the chosen map and a calculated footprint. Unmapped
    /// lands (e.g. an exposed thermal pad) remain on the package. The split
    /// applies to sorted signal names, each side proceeding top to bottom.
    pub fn library(
        &self,
        package_name: &str,
        footprint: &[Elem],
        left_count: usize,
    ) -> Result<EagleFile, String> {
        let map = self
            .packages
            .iter()
            .find(|p| p.name.eq_ignore_ascii_case(package_name))
            .ok_or("unknown package")?;
        let package = XmlDocument::parse(&package_xml(&map.name, "", footprint))
            .map_err(|e| e.to_string())?
            .root;
        let mut pads = BTreeMap::new();
        for land in package
            .elements()
            .filter(|e| matches!(e.name.as_str(), "smd" | "pad"))
        {
            let name = land.attr("name").ok_or("unnamed pad")?;
            if pads
                .insert(pad_name(&name.to_ascii_uppercase()), name)
                .is_some()
            {
                return Err(format!("ambiguous pad {name}"));
            }
        }
        let mut connects = Element::new("connects");
        let mut signals = BTreeSet::new();
        for (key, signal) in &map.pins {
            let pad = pads
                .get(key)
                .ok_or_else(|| format!("missing footprint pad {key}"))?;
            signals.insert(signal);
            connects = connects.with_child(
                Element::new("connect")
                    .with_attr("gate", "G$1")
                    .with_attr("pin", signal)
                    .with_attr("pad", *pad),
            );
        }
        if left_count > signals.len() || signals.is_empty() {
            return Err("invalid pin split".into());
        }
        let pins = signals.into_iter().collect::<Vec<_>>();
        let (left, right) = pins.split_at(left_count);
        let longest = |p: &[&String]| p.iter().map(|s| s.len()).max().unwrap_or(0) as i64;
        let width = ((longest(left) + longest(right)) * 75 + 399) / 100 * 100;
        let bottom = -700 - 100 * left.len().max(right.len()) as i64;
        let mut symbol = Element::new("symbol").with_attr("name", &self.name);
        for (a, b, c, d) in [
            (0, 0, width, 0),
            (width, 0, width, bottom),
            (width, bottom, 0, bottom),
            (0, bottom, 0, 0),
        ] {
            symbol = symbol.with_child(
                Element::new("wire")
                    .with_attr("x1", mm(a))
                    .with_attr("y1", mm(b))
                    .with_attr("x2", mm(c))
                    .with_attr("y2", mm(d))
                    .with_attr("width", mm(10))
                    .with_attr("layer", "94"),
            );
        }
        for (side, x, rot) in [(left, -200, "R0"), (right, width + 200, "R180")] {
            for (i, &pin) in side.iter().enumerate() {
                let direction = self.ports.get(pin).ok_or("missing pin direction")?;
                symbol = symbol.with_child(
                    Element::new("pin")
                        .with_attr("name", pin)
                        .with_attr("x", mm(x))
                        .with_attr("y", mm(-400 - 100 * i as i64))
                        .with_attr("length", "middle")
                        .with_attr("direction", direction)
                        .with_attr("rot", rot),
                );
            }
        }
        for (tag, layer, y) in [(">NAME", "95", 10), (">VALUE", "96", bottom - 100)] {
            symbol = symbol.with_child(
                Element::new("text")
                    .with_attr("x", "0")
                    .with_attr("y", mm(y))
                    .with_attr("size", mm(70))
                    .with_attr("font", "proportional")
                    .with_attr("ratio", "8")
                    .with_attr("layer", layer)
                    .with_text(tag),
            );
        }
        let gate = Element::new("gate")
            .with_attr("name", "G$1")
            .with_attr("symbol", &self.name)
            .with_attr("x", "0")
            .with_attr("y", "0");
        let device = Element::new("device")
            .with_attr("name", "")
            .with_attr("package", &map.name)
            .with_child(connects)
            .with_child(
                Element::new("technologies")
                    .with_child(Element::new("technology").with_attr("name", "")),
            );
        let set = Element::new("deviceset")
            .with_attr("name", &self.name)
            .with_child(Element::new("gates").with_child(gate))
            .with_child(Element::new("devices").with_child(device));
        let library = Element::new("library")
            .with_child(Element::new("packages").with_child(package))
            .with_child(Element::new("symbols").with_child(symbol))
            .with_child(Element::new("devicesets").with_child(set));
        let mut layers = Element::new("layers");
        for l in Layers::new(DocumentKind::Library).iter() {
            layers = layers.with_child(
                Element::new("layer")
                    .with_attr("number", l.number().to_string())
                    .with_attr("name", l.name())
                    .with_attr("color", palette_index(l.number()).to_string())
                    .with_attr("fill", (l.fill() as i32).to_string())
                    .with_attr("visible", if l.visible() { "yes" } else { "no" }),
            );
        }
        let drawing = Element::new("drawing")
            .with_child(layers)
            .with_child(library);
        Ok(EagleFile {
            doc: XmlDocument::new(
                Element::new("eagle")
                    .with_attr("version", "9.7.0")
                    .with_child(drawing),
            ),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pkggen::footprint::Smd;
    const EXAMPLE: &str = r#"entity Bus_Probe is
      generic (PHYSICAL_PIN_MAP : string := "MINI");
      port (d: inout bit_vector(2 downto 1);
            a: out bit_vector(0 to 1);
            clk, rst: in bit; gnd: linkage bit);
      constant ignored : string := "unused";
      constant mini : PIN_MAP_STRING :=
        "D: (1,2), A:(3,4), " & -- additional pins
        "clk:5, rst:6, GND:7";
      constant GRID:pin_map_string:="D:(A01,A02),A:(B1,B2),CLK:C1,RST:C2,GND:C3";
    end Bus_Probe;"#;
    #[test]
    fn vector_order_and_alternatives() {
        let d = Device::parse(EXAMPLE).unwrap();
        assert_eq!(d.packages.len(), 2);
        assert_eq!(d.packages[0].pins["1"], "D2");
        assert_eq!(d.packages[1].pins["A2"], "D1");
        assert_eq!(d.packages[1].pins["B1"], "A0");
        assert_eq!(d.ports["GND"], "pwr");
        assert_eq!(d.ports["RST"], "in");
        for bad in ["(1,1)", "(1)", "(1,2,3)"] {
            assert!(Device::parse(&EXAMPLE.replace("(1,2)", bad)).is_err())
        }
        assert!(Device::parse(&EXAMPLE.replace("clk:5", "lost:5")).is_err());
    }
    #[test]
    fn library_maps_real_pad_names_and_round_trips() {
        let d = Device::parse(EXAMPLE).unwrap();
        let pads: Vec<Elem> = (1..=7)
            .map(|i| {
                let mut p = Smd::new(i as f64 * 0.1, 0., 0.05, 0.08);
                p.name = format!("{i:02}");
                p.into()
            })
            .collect();
        assert!(d.library("mini", &pads[..6], 4).is_err());
        let file = d.library("mini", &pads, 4).unwrap();
        let read = EagleFile::parse(&file.to_text("\n")).unwrap();
        let lib = read.library().unwrap();
        let symbol = lib.path(&["symbols", "symbol"]).unwrap();
        assert_eq!(symbol.children_named("pin").count(), 7);
        assert_eq!(
            symbol.children_named("pin").nth(4).unwrap().attr("rot"),
            Some("R180")
        );
        let links = lib
            .path(&["devicesets", "deviceset", "devices", "device", "connects"])
            .unwrap();
        let first = links.child("connect").unwrap();
        assert_eq!(first.attr("pad"), Some("01"));
        assert_eq!(first.attr("pin"), Some("D2"));
    }
}

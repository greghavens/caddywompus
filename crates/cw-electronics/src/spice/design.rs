//! What the SPICE netlist reads from a schematic file: parts, their library
//! definitions, attributes, SPICE pin mappings, nets, probes and sheet texts.
//!
//! The schematic is read straight from its XML element tree. Parts are looked
//! up by name; a part's deviceset is found in the library with the part's
//! library name (and URN, when the part names one).

use std::path::{Path, PathBuf};

use crate::eagle::xml::Element;

/// Pin direction of supply pins.
const SUPPLY_DIRECTION: &str = "sup";

/// The digital model types (code models of the simulator's digital
/// library).
pub const DIGITAL_MODEL_TYPES: [&str; 21] = [
    "d_buffer",
    "d_inverter",
    "d_and",
    "d_nand",
    "d_or",
    "d_nor",
    "d_xor",
    "d_xnor",
    "d_tristate",
    "d_pullup",
    "d_pulldown",
    "d_dff",
    "d_jkff",
    "d_tff",
    "d_srff",
    "d_dlatch",
    "d_srlatch",
    "d_state",
    "d_fdiv",
    "d_ram",
    "d_source",
];

/// The SPICE description of a deviceset or a part: its pin mapping and model.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SpiceInfo {
    /// The model is given by the part's attributes rather than by this
    /// description (`isusermap`).
    pub is_user_map: bool,
    /// The mapping applies to the whole device (`iddevicewide`).
    pub is_device_wide: bool,
    /// Model name.
    pub model_name: String,
    /// Model text.
    pub model_text: String,
    /// Element-letter prefix (`spiceprefix`).
    pub prefix: String,
    /// `(gate, pin, order)` in file order.
    pub pinmap: Vec<(String, String, i32)>,
}

impl SpiceInfo {
    /// Reads a `<spice>` element.
    pub fn read(e: &Element) -> SpiceInfo {
        let mut info = SpiceInfo {
            is_device_wide: true,
            ..SpiceInfo::default()
        };
        if let Some(pm) = e.child("pinmapping") {
            info.is_user_map = pm.attr("isusermap") == Some("yes");
            info.is_device_wide = pm.attr("iddevicewide") != Some("no");
            info.prefix = pm.attr("spiceprefix").unwrap_or("").to_string();
            for m in pm.children_named("pinmap") {
                let order = m
                    .attr("pinorder")
                    .and_then(|v| v.trim().parse::<i32>().ok())
                    .unwrap_or(0);
                info.pinmap.push((
                    m.attr("gate").unwrap_or("").to_string(),
                    m.attr("pin").unwrap_or("").to_string(),
                    order,
                ));
            }
        }
        if let Some(model) = e.child("model") {
            info.model_name = model.attr("name").unwrap_or("").to_string();
            info.model_text = model.text();
        }
        info
    }

    /// A usable pin mapping: not empty, every gate/pin pair and every order
    /// given once.
    pub fn is_valid(&self) -> bool {
        if self.pinmap.is_empty() {
            return false;
        }
        for (i, a) in self.pinmap.iter().enumerate() {
            for b in &self.pinmap[i + 1..] {
                if (a.0 == b.0 && a.1 == b.1) || a.2 == b.2 {
                    return false;
                }
            }
        }
        true
    }

    /// The order of a gate's pin, or −1 when the mapping does not list it.
    pub fn order_of(&self, gate: &str, pin: &str) -> i32 {
        self.pinmap
            .iter()
            .find(|(g, p, _)| g == gate && p == pin)
            .map(|m| m.2)
            .unwrap_or(-1)
    }
}

/// A probe placed on a net segment.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Probe {
    /// The net the probe sits on.
    pub net: String,
    /// 0 voltage, 1 phase, 2 current, 3 digital.
    pub probe_type: i32,
    /// The value shown next to the probe after a simulation; never stored
    /// in the file.
    pub value: Option<String>,
}

impl Probe {
    /// The probe's expression: `V(net)`, `Vp(net)`, `I(net)` or `DIG(net)`,
    /// followed by the shown value when there is one.
    pub fn text(&self) -> String {
        let mut s = self.net.clone();
        if s.is_empty() {
            return s;
        }
        match self.probe_type {
            0 => s = format!("V({s})"),
            3 => s = format!("DIG({s})"),
            1 => s = format!("Vp({s})"),
            2 => s = format!("I({s})"),
            _ => {}
        }
        if let Some(v) = &self.value {
            if self.probe_type == 3 {
                let t = v.strip_suffix('V').unwrap_or(v);
                let high = super::number::parse_float(t).is_some_and(|x| x >= 0.5);
                s.push_str(if high { " = 1" } else { " = 0" });
            } else {
                s.push_str(" = ");
                s.push_str(v);
            }
        }
        s
    }
}

/// A schematic read for netlisting.
#[derive(Debug)]
pub struct SpiceDesign<'a> {
    /// The `<schematic>` element.
    pub schematic: &'a Element,
    /// Folder of the schematic file (for model files and digital sources).
    pub drawing_dir: Option<PathBuf>,
    current_variant: Option<String>,
}

impl<'a> SpiceDesign<'a> {
    /// Reads the schematic of an EAGLE document root (`<eagle>`).
    pub fn new(eagle: &'a Element, drawing_dir: Option<PathBuf>) -> Option<SpiceDesign<'a>> {
        let schematic = eagle.path(&["drawing", "schematic"])?;
        let current_variant = schematic
            .child("variantdefs")
            .and_then(|v| {
                v.children_named("variantdef")
                    .find(|d| d.attr("current") == Some("yes"))
            })
            .and_then(|d| d.attr("name"))
            .map(str::to_string);
        Some(SpiceDesign {
            schematic,
            drawing_dir,
            current_variant,
        })
    }

    /// Parts in file order.
    pub fn parts(&self) -> Vec<&'a Element> {
        self.schematic
            .child("parts")
            .map(|p| p.children_named("part").collect())
            .unwrap_or_default()
    }

    /// A part by name.
    pub fn part(&self, name: &str) -> Option<&'a Element> {
        self.parts()
            .into_iter()
            .find(|p| p.attr("name") == Some(name))
    }

    /// Sheets in file order.
    pub fn sheets(&self) -> Vec<&'a Element> {
        self.schematic
            .child("sheets")
            .map(|s| s.children_named("sheet").collect())
            .unwrap_or_default()
    }

    /// The library a part comes from.
    pub fn library(&self, part: &Element) -> Option<&'a Element> {
        let name = part.attr("library")?;
        let urn = part.attr("library_urn").unwrap_or("");
        let libs = self.schematic.child("libraries")?;
        let mut by_name = libs
            .children_named("library")
            .filter(|l| l.attr("name") == Some(name));
        if urn.is_empty() {
            return by_name.next();
        }
        let all: Vec<&Element> = by_name.collect();
        all.iter()
            .find(|l| l.attr("urn").unwrap_or("") == urn)
            .or_else(|| all.first())
            .copied()
    }

    /// The deviceset of a part.
    pub fn deviceset(&self, part: &Element) -> Option<&'a Element> {
        let lib = self.library(part)?;
        let name = part.attr("deviceset")?;
        lib.child("devicesets")?
            .children_named("deviceset")
            .find(|d| d.attr("name") == Some(name))
    }

    /// The device of a part.
    pub fn device(&self, part: &Element) -> Option<&'a Element> {
        let ds = self.deviceset(part)?;
        let name = part.attr("device").unwrap_or("");
        ds.child("devices")?
            .children_named("device")
            .find(|d| d.attr("name").unwrap_or("") == name)
    }

    /// The part's variant entry for the current assembly variant.
    fn variant(&self, part: &'a Element) -> Option<&'a Element> {
        let current = self.current_variant.as_deref()?;
        part.children_named("variant")
            .find(|v| v.attr("name") == Some(current))
    }

    /// The technology in use: the current variant's, else the part's.
    pub fn technology_name(&self, part: &'a Element) -> String {
        if let Some(t) = self.variant(part).and_then(|v| v.attr("technology")) {
            return t.to_string();
        }
        part.attr("technology").unwrap_or("").to_string()
    }

    /// The part's value (`value`; a part without one shows its deviceset
    /// and device name).
    pub fn value(&self, part: &Element) -> String {
        if let Some(v) = part.attr("value") {
            return v.to_string();
        }
        format!(
            "{}{}",
            part.attr("deviceset").unwrap_or(""),
            part.attr("device").unwrap_or("")
        )
    }

    fn technology_attribute(&self, part: &'a Element, name: &str) -> Option<String> {
        let tech = self.technology_name(part);
        let device = self.device(part)?;
        let t = device
            .child("technologies")?
            .children_named("technology")
            .find(|t| t.attr("name").unwrap_or("") == tech)?;
        attribute_in(t, name)
    }

    /// An attribute of a part: the part's own, then the schematic's global
    /// attributes, then the attributes of the part's technology.
    pub fn attribute(&self, part: &'a Element, name: &str) -> Option<String> {
        if let Some(v) = attribute_in(part, name) {
            return Some(v);
        }
        if let Some(v) = self
            .schematic
            .child("attributes")
            .and_then(|a| attribute_in(a, name))
        {
            return Some(v);
        }
        self.technology_attribute(part, name)
    }

    /// [`attribute`](Self::attribute) with empty text for a missing one.
    pub fn attribute_text(&self, part: &'a Element, name: &str) -> String {
        self.attribute(part, name).unwrap_or_default()
    }

    /// The part is a SPICE ground (it has a `SPICEGROUND` attribute).
    pub fn is_spice_ground(&self, part: &'a Element) -> bool {
        self.attribute(part, "SPICEGROUND").is_some()
    }

    /// The part's element-letter prefix: from its SPICE description (its
    /// own when valid, else the deviceset's), or its `SPICEPREFIX` attribute
    /// when that description maps the model to attributes. Empty without a
    /// description.
    pub fn prefix(&self, part: &'a Element) -> String {
        match self.spice_or_device(part) {
            None => String::new(),
            Some(s) if s.is_user_map => self.attribute_text(part, "SPICEPREFIX"),
            Some(s) => s.prefix,
        }
    }

    /// The sources a DC sweep can step, as the simulation settings list
    /// them: every part with a valid SPICE description whose prefix is
    /// exactly `V` or `I`, as `(part name, netlist name)`, the netlist name
    /// being `<prefix>_<part>`. A name already listed is not listed again.
    pub fn dc_sources(&self) -> Vec<(String, String)> {
        let mut out: Vec<(String, String)> = Vec::new();
        for part in self.parts() {
            if self.spice(part).is_none() {
                continue;
            }
            let prefix = self.prefix(part);
            if prefix != "V" && prefix != "I" {
                continue;
            }
            let name = part.attr("name").unwrap_or_default().to_string();
            if out.iter().any(|(n, _)| *n == name) {
                continue;
            }
            let data = format!("{prefix}_{name}");
            out.push((name, data));
        }
        out
    }

    /// The netlist name a stored DC source setting selects: the listed
    /// source whose part name equals it, ignoring case; empty when none
    /// does (the setting then selects nothing).
    pub fn dc_source_netlist_name(&self, stored: &str) -> String {
        self.dc_sources()
            .into_iter()
            .find(|(n, _)| n.to_lowercase() == stored.to_lowercase())
            .map(|(_, d)| d)
            .unwrap_or_default()
    }

    /// The SPICE description of a part: the part's own when its mapping is
    /// valid, else the deviceset's when valid, else none.
    pub fn spice(&self, part: &'a Element) -> Option<SpiceInfo> {
        if let Some(s) = self.part_spice(part) {
            return Some(s);
        }
        self.device_spice(part).filter(SpiceInfo::is_valid)
    }

    /// The part's own SPICE description when its mapping is valid.
    fn part_spice(&self, part: &'a Element) -> Option<SpiceInfo> {
        part.child("spice")
            .map(SpiceInfo::read)
            .filter(SpiceInfo::is_valid)
    }

    /// The deviceset's SPICE description, valid or not.
    fn device_spice(&self, part: &'a Element) -> Option<SpiceInfo> {
        self.deviceset(part)?.child("spice").map(SpiceInfo::read)
    }

    /// The part's own description when valid, else the deviceset's (valid
    /// or not).
    fn spice_or_device(&self, part: &'a Element) -> Option<SpiceInfo> {
        self.part_spice(part).or_else(|| self.device_spice(part))
    }

    /// The part's model text: `SPICEMODELTEXT` with `\n` escapes turned
    /// into line breaks; else the model text of its SPICE description, the
    /// deviceset's when the description maps the model to attributes.
    pub fn model_text(&self, part: &'a Element) -> String {
        let text = self.attribute_text(part, "SPICEMODELTEXT");
        if !text.is_empty() {
            return text.replace("\\n", "\n");
        }
        let s = match self.spice_or_device(part) {
            Some(s) if !s.is_user_map => Some(s),
            _ => self.device_spice(part),
        };
        s.map(|s| s.model_text).unwrap_or_default()
    }

    /// The part's model name: its SPICE description's, or `SPICEMODEL` when
    /// the description maps the model to attributes.
    pub fn model_name(&self, part: &'a Element) -> String {
        match self.spice_or_device(part) {
            None => String::new(),
            Some(s) if !s.is_user_map => s.model_name,
            Some(_) => self.attribute_text(part, "SPICEMODEL"),
        }
    }

    /// A symbol of the part's library.
    pub fn symbol(&self, part: &Element, name: &str) -> Option<&'a Element> {
        self.library(part)?
            .child("symbols")?
            .children_named("symbol")
            .find(|s| s.attr("name") == Some(name))
    }

    /// The gates of the part's deviceset with their symbols.
    pub fn gates(&self, part: &Element) -> Vec<(&'a Element, Option<&'a Element>)> {
        let Some(ds) = self.deviceset(part) else {
            return Vec::new();
        };
        ds.child("gates")
            .map(|g| {
                g.children_named("gate")
                    .map(|gate| (gate, self.symbol(part, gate.attr("symbol").unwrap_or(""))))
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The part's symbols have at least one pin.
    pub fn has_pins(&self, part: &Element) -> bool {
        self.gates(part)
            .iter()
            .any(|(_, s)| s.is_some_and(|s| s.children_named("pin").next().is_some()))
    }

    /// A supply symbol part that is not a ground: one gate, a deviceset
    /// without packages whose symbol has a supply pin, and no `GND` in the
    /// part name, symbol name or pin name.
    pub fn is_supply(&self, part: &Element) -> bool {
        let gates = self.gates(part);
        if gates.len() != 1 {
            return false;
        }
        let Some(ds) = self.deviceset(part) else {
            return false;
        };
        let packaged = ds.child("devices").is_some_and(|d| {
            d.children_named("device")
                .any(|d| d.attr("package").is_some())
        });
        let Some(symbol) = gates[0].1 else {
            return false;
        };
        let supply_pin = symbol
            .children_named("pin")
            .any(|p| p.attr("direction") == Some(SUPPLY_DIRECTION));
        if packaged || !supply_pin {
            return false;
        }
        let gnd = |s: &str| s.to_ascii_uppercase().contains("GND");
        if gnd(part.attr("name").unwrap_or("")) || gnd(symbol.attr("name").unwrap_or("")) {
            return false;
        }
        !symbol
            .children_named("pin")
            .any(|p| gnd(p.attr("name").unwrap_or("")))
    }

    /// The lower-case model text the digital tests read, for parts with a
    /// valid SPICE description: the model text; for an empty one or a
    /// mapping to attributes, the model file of the model name when it can
    /// be read.
    fn digital_test_text(&self, part: &'a Element, model_dirs: &[PathBuf]) -> String {
        if self.spice(part).is_none() {
            return String::new();
        }
        let mut text = self.model_text(part).to_lowercase();
        let user_map = self.spice_or_device(part).is_some_and(|s| s.is_user_map);
        if text.is_empty() || user_map {
            let name = self.model_name(part);
            if let Some(path) = self.find_model_file(&name, model_dirs)
                && let Ok(bytes) = std::fs::read(&path)
            {
                text = String::from_utf8_lossy(&bytes).to_lowercase();
            }
        }
        text
    }

    /// The part is a digital source: its model text has a `.model … d_source
    /// … (input_file=…` line.
    pub fn is_digital_source(&self, part: &'a Element, model_dirs: &[PathBuf]) -> bool {
        let text = self.digital_test_text(part, model_dirs);
        text.split('\n').any(digital_source_line)
    }

    /// The part is digital: its model text has a `.model` line of one of the
    /// digital model types.
    pub fn is_digital(&self, part: &'a Element, model_dirs: &[PathBuf]) -> bool {
        let text = self.digital_test_text(part, model_dirs);
        if text.is_empty() {
            return false;
        }
        DIGITAL_MODEL_TYPES.iter().any(|t| {
            let re = fancy_regex::Regex::new(&format!(r"(?i)^\.model[\s\w]+{t}.*$"))
                .expect("valid pattern");
            text.split('\n')
                .any(|line| re.is_match(line).unwrap_or(false))
        })
    }

    /// The data file of a digital source: `<part>.dsource.txt` when the
    /// part carries its data, else the file it names.
    pub fn digital_source_file(&self, part: &'a Element) -> String {
        if !self
            .attribute_text(part, "EAGLE_DIGITAL_SOURCE_DATA")
            .is_empty()
        {
            return format!(
                "{}.dsource.txt",
                part.attr("name").unwrap_or("").to_lowercase()
            );
        }
        self.attribute_text(part, "EAGLE_DIGITAL_SOURCE_FILE")
    }

    /// The model file `<name>.mdl`: next to the schematic, else in the model
    /// folders in order.
    pub fn find_model_file(&self, name: &str, model_dirs: &[PathBuf]) -> Option<PathBuf> {
        let file = format!("{name}.mdl");
        let mut dirs: Vec<&Path> = Vec::new();
        if let Some(d) = &self.drawing_dir {
            dirs.push(d);
        }
        dirs.extend(model_dirs.iter().map(PathBuf::as_path));
        dirs.into_iter()
            .map(|d| d.join(&file))
            .find(|p| p.is_file())
    }

    /// Every probe of every sheet, in sheet, net and segment order.
    pub fn probes(&self) -> Vec<Probe> {
        let mut out = Vec::new();
        for sheet in self.sheets() {
            for net in nets_of(sheet) {
                let name = net.attr("name").unwrap_or("");
                for seg in net.children_named("segment") {
                    for p in seg.children_named("probe") {
                        out.push(Probe {
                            net: name.to_string(),
                            probe_type: p
                                .attr("probetype")
                                .and_then(|v| v.trim().parse().ok())
                                .unwrap_or(0),
                            value: None,
                        });
                    }
                }
            }
        }
        out
    }
}

/// The nets of a sheet.
pub fn nets_of(sheet: &Element) -> Vec<&Element> {
    sheet
        .child("nets")
        .map(|n| n.children_named("net").collect())
        .unwrap_or_default()
}

/// `^\.model[\s\w]+d_source.*\(input_file=.*$` on one line of the
/// lower-case model text.
fn digital_source_line(line: &str) -> bool {
    static RE: std::sync::OnceLock<fancy_regex::Regex> = std::sync::OnceLock::new();
    RE.get_or_init(|| {
        fancy_regex::Regex::new(r"(?i)^\.model[\s\w]+d_source.*\(input_file=.*$")
            .expect("valid pattern")
    })
    .is_match(line)
    .unwrap_or(false)
}

/// An attribute's value in an element's `<attribute>` children (names are
/// compared without regard to case).
fn attribute_in(e: &Element, name: &str) -> Option<String> {
    e.children_named("attribute")
        .find(|a| a.attr("name").is_some_and(|n| n.eq_ignore_ascii_case(name)))
        .map(|a| a.attr("value").unwrap_or("").to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn digital_source_lines() {
        assert!(digital_source_line(
            ".model d_source4 d_source (input_file=\"dsource.txt\")"
        ));
        assert!(!digital_source_line(".model dmod d (is=1e-14)"));
        assert!(!digital_source_line("* .model x d_source (input_file=a)"));
    }

    #[test]
    fn probe_texts() {
        let p = |t| Probe {
            net: "N".into(),
            probe_type: t,
            value: None,
        };
        assert_eq!(p(0).text(), "V(N)");
        assert_eq!(p(1).text(), "Vp(N)");
        assert_eq!(p(2).text(), "I(N)");
        assert_eq!(p(3).text(), "DIG(N)");
        let mut q = p(3);
        q.value = Some("2.5V".into());
        assert_eq!(q.text(), "DIG(N) = 1");
    }

    fn pm(prefix: &str, user: bool) -> String {
        format!(
            "<spice><pinmapping spiceprefix=\"{prefix}\"{}>\
             <pinmap gate=\"G$1\" pin=\"+\" pinorder=\"1\"/>\
             <pinmap gate=\"G$1\" pin=\"-\" pinorder=\"2\"/>\
             </pinmapping></spice>",
            if user { " isusermap=\"yes\"" } else { "" }
        )
    }

    #[test]
    fn dc_sources_list_v_and_i_parts_by_netlist_name() {
        let text = format!(
            "<eagle><drawing><schematic><libraries><library name=\"L\"><devicesets>\
             <deviceset name=\"VOLTAGE\">{}</deviceset>\
             <deviceset name=\"CURRENT\">{}</deviceset>\
             <deviceset name=\"R\">{}</deviceset>\
             <deviceset name=\"USER\">{}</deviceset>\
             <deviceset name=\"PLAIN\"/>\
             </devicesets></library></libraries><parts>\
             <part name=\"V1\" library=\"L\" deviceset=\"VOLTAGE\" device=\"\"/>\
             <part name=\"R1\" library=\"L\" deviceset=\"R\" device=\"\"/>\
             <part name=\"I1\" library=\"L\" deviceset=\"CURRENT\" device=\"\"/>\
             <part name=\"U1\" library=\"L\" deviceset=\"USER\" device=\"\">\
             <attribute name=\"SPICEPREFIX\" value=\"V\"/></part>\
             <part name=\"P1\" library=\"L\" deviceset=\"PLAIN\" device=\"\"/>\
             <part name=\"V1\" library=\"L\" deviceset=\"CURRENT\" device=\"\"/>\
             </parts></schematic></drawing></eagle>",
            pm("V", false),
            pm("I", false),
            pm("R", false),
            pm("X", true)
        );
        let doc = crate::eagle::xml::XmlDocument::parse(&text).unwrap();
        let design = SpiceDesign::new(&doc.root, None).unwrap();
        let s = |a: &str, b: &str| (a.to_string(), b.to_string());
        assert_eq!(
            design.dc_sources(),
            vec![s("V1", "V_V1"), s("I1", "I_I1"), s("U1", "V_U1")]
        );
        assert_eq!(design.dc_source_netlist_name("v1"), "V_V1");
        assert_eq!(design.dc_source_netlist_name("I1"), "I_I1");
        assert_eq!(design.dc_source_netlist_name("R1"), "");
        assert_eq!(design.dc_source_netlist_name(""), "");
    }
}

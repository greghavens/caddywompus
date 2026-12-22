//! Legacy `.machine` XML machine configurations (namespace
//! `http://www.hsmworks.com/xml/2009/machine`), read into a post [`MachineConfiguration`].

use super::axis::{Axis, Preference, ResetMode};
use super::config::MachineConfiguration;
use super::range::{Actuator, Range};
use crate::xml::{self, Element};

/// The machine namespace.
pub const NAMESPACE: &str = "http://www.hsmworks.com/xml/2009/machine";
/// Inheritance depth limit (UNCERTAIN.md item 24).
pub const MAX_INHERIT_DEPTH: usize = 16;

/// A load failure with its reason.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MachineXmlError(pub String);

impl std::fmt::Display for MachineXmlError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for MachineXmlError {}

type R<T> = Result<T, MachineXmlError>;

fn err<T>(m: impl Into<String>) -> R<T> {
    Err(MachineXmlError(m.into()))
}

/// Machine capabilities from the `machining` element.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MachiningCapabilities {
    /// Milling.
    pub milling: bool,
    /// Turning.
    pub turning: bool,
    /// Jet.
    pub jet: bool,
    /// Additive.
    pub additive: bool,
    /// Inspection.
    pub inspection: bool,
    /// Wire.
    pub wire: bool,
}

/// A legacy machine file read into a configuration and its extra data.
#[derive(Clone, Debug, PartialEq)]
pub struct LegacyMachine {
    /// The post configuration.
    pub configuration: MachineConfiguration,
    /// UUID.
    pub uuid: Option<String>,
    /// Format version.
    pub version: String,
    /// Capabilities.
    pub capabilities: MachiningCapabilities,
    /// Controller name (`control`).
    pub control: String,
    /// Home position.
    pub home: Option<[f64; 3]>,
    /// Post processor reference.
    pub post_processor: Option<String>,
    /// Maximum feedrate (mm/min).
    pub maximum_feedrate: Option<f64>,
    /// Number of work offsets.
    pub work_offsets: Option<u32>,
}

/// Splits a value into its number and unit suffix.
fn split_unit(s: &str) -> (&str, &str) {
    let s = s.trim();
    let end = s
        .char_indices()
        .find(|(i, c)| {
            !(c.is_ascii_digit()
                || *c == '.'
                || ((*c == '-' || *c == '+') && (*i == 0 || matches!(s.as_bytes()[i - 1], b'e' | b'E')))
                || ((*c == 'e' || *c == 'E') && *i > 0))
        })
        .map_or(s.len(), |(i, _)| i);
    (&s[..end], s[end..].trim())
}

/// Parses a number with an optional suffix from `allowed` (empty suffix always allowed);
/// lengths in `in` are converted to mm.
fn number(s: &str, allowed: &[&str], what: &str) -> R<f64> {
    let (num, unit) = split_unit(s);
    let v: f64 = num
        .parse()
        .map_err(|_| MachineXmlError(format!("invalid {what}")))?;
    if !unit.is_empty() && !allowed.contains(&unit) {
        return err(format!("invalid {what}"));
    }
    Ok(match unit {
        "in" => v * 25.4,
        "in/min" => v * 25.4,
        _ => v,
    })
}

fn non_negative(e: &Element, key: &str, allowed: &[&str], what: &str) -> R<Option<f64>> {
    match e.get(key) {
        None => Ok(None),
        Some(s) => {
            let v = number(s, allowed, what)?;
            if v < 0.0 {
                return err(format!("negative {what}"));
            }
            Ok(Some(v))
        }
    }
}

fn yes_no(e: &Element, key: &str, what: &str) -> R<Option<bool>> {
    match e.get(key) {
        None => Ok(None),
        Some("yes") | Some("true") => Ok(Some(true)),
        Some("no") | Some("false") => Ok(Some(false)),
        Some(_) => err(format!("invalid {what} option")),
    }
}

fn numbers(s: &str, n: usize, what: &str) -> R<Vec<f64>> {
    let parts: Vec<&str> = s.split_whitespace().collect();
    if parts.len() > n {
        return err(format!("too many components in {what}"));
    }
    if parts.len() < n {
        return err(format!("invalid {what}"));
    }
    parts
        .iter()
        .map(|p| number(p, &["mm", "in", "deg"], what))
        .collect()
}

const LENGTH: &[&str] = &["mm", "in"];
const FEED: &[&str] = &["mm/min", "in/min", "deg/min"];

struct AxisSpec {
    id: char,
    axis: Axis,
}

fn read_axis(e: &Element) -> R<AxisSpec> {
    let id = e.get("id").unwrap_or("");
    let idc = match id {
        "X" | "Y" | "Z" | "U" | "V" | "W" => id.chars().next().unwrap_or('X'),
        _ => return err(format!("invalid axis '{id}'")),
    };
    let actuator = match e.get("actuator") {
        Some("linear") => Actuator::Linear,
        Some("rotational") => Actuator::Rotational,
        None if "XYZ".contains(idc) => Actuator::Linear,
        None => Actuator::Rotational,
        Some(_) => return err(format!("invalid actuator of axis {id}")),
    };
    let vector = match e.get("axis") {
        Some(s) => {
            let v = numbers(s, 3, &format!("axis vector of axis {id}"))?;
            [v[0], v[1], v[2]]
        }
        None => match idc {
            'X' | 'U' => [1.0, 0.0, 0.0],
            'Y' | 'V' => [0.0, 1.0, 0.0],
            _ => [0.0, 0.0, 1.0],
        },
    };
    let offset = match e.get("offset") {
        Some(s) => {
            let v = numbers(s, 3, &format!("offset vector of axis {id}"))?;
            [v[0], v[1], v[2]]
        }
        None => [0.0; 3],
    };
    let coordinate = match e.get("coordinate") {
        None => match idc {
            'X' => 0,
            'Y' => 1,
            'Z' => 2,
            _ => dominant(vector),
        },
        Some("0") | Some("X") => 0,
        Some("1") | Some("Y") => 1,
        Some("2") | Some("Z") => 2,
        Some("unbound") | Some("unspecified") => -1,
        Some(_) => return err(format!("invalid coordinate of axis {id}")),
    };
    let table = match e.get("link") {
        None | Some("table") => true,
        Some("head") => false,
        Some(_) => return err(format!("invalid link of axis {id}")),
    };
    let rotary = actuator == Actuator::Rotational;
    let to_internal = |v: f64| if rotary { v.to_radians() } else { v };
    let range = match e.get("range") {
        Some(s) => {
            let v = numbers(s, 2, &format!("range of axis {id}"))?;
            if v[0] > v[1] {
                return err(format!("invalid range of axis {id}"));
            }
            Some(Range::new(to_internal(v[0]), to_internal(v[1]), actuator))
        }
        None => None,
    };
    let mut axis = Axis::new(actuator, table, vector, offset, coordinate, range);
    axis.name = e.get("name").unwrap_or(id).to_string();
    if let Some(r) = non_negative(e, "resolution", &["mm", "in", "deg"], &format!("resolution of axis {id}"))? {
        axis.resolution = to_internal(r);
    }
    if let Some(f) = non_negative(e, "maximumFeed", FEED, &format!("maximum feed of axis {id}"))? {
        axis.maximum_feed = f;
    }
    if let Some(f) = non_negative(e, "rapidFeed", FEED, &format!("rapid feed of axis {id}"))? {
        axis.rapid_feed = f;
    }
    if let Some(h) = e.get("homePosition") {
        axis.home = Some(to_internal(number(h, &["mm", "in", "deg"], &format!("home position of axis {id}"))?));
    }
    if let Some(d) = e.get("displacement") {
        number(d, LENGTH, &format!("displacement of axis {id}"))?;
    }
    axis.preference = match e.get("preference") {
        None | Some("dont care") | Some("none") => Preference::None,
        Some("positive") => Preference::Positive,
        Some("negative") => Preference::Negative,
        Some(_) => return err(format!("invalid preference of axis {id}")),
    };
    axis.reset = match e.get("reset") {
        None | Some("previous") => ResetMode::Disabled,
        Some("operation") => ResetMode::Operation,
        Some("rewind") => ResetMode::Rewind,
        Some("both") => ResetMode::Both,
        Some(_) => return err(format!("invalid reset of axis {id}")),
    };
    if let Some(c) = yes_no(e, "cyclic", &format!("cyclic of axis {id}"))? {
        axis.cyclic = c;
    }
    if !axis.is_valid() {
        return err(format!("invalid axis {id}: {}", axis.status_description()));
    }
    Ok(AxisSpec { id: idc, axis })
}

fn dominant(d: [f64; 3]) -> i32 {
    for (i, c) in d.iter().enumerate() {
        if (c.abs() - 1.0).abs() <= 1e-6 {
            return i as i32;
        }
    }
    -1
}

/// Reads a legacy machine document; `resolve` returns the text of an inherited configuration
/// by name.
///
/// # Errors
/// The first load failure.
pub fn read_machine_xml(
    text: &str,
    resolve: &dyn Fn(&str) -> Option<String>,
) -> R<LegacyMachine> {
    read_depth(text, resolve, 0)
}

fn read_depth(text: &str, resolve: &dyn Fn(&str) -> Option<String>, depth: usize) -> R<LegacyMachine> {
    let root = xml::parse(text).map_err(|e| MachineXmlError(format!("invalid XML: {e}")))?;
    if root.name != "machine" || root.namespace.as_deref().is_some_and(|n| n != NAMESPACE) {
        return err("the document is not a machine configuration");
    }
    let mut m = match root.get("inherit") {
        Some(base) => {
            if depth >= MAX_INHERIT_DEPTH {
                return err("machine configuration inheritance is nested too deeply");
            }
            let t = resolve(base).ok_or_else(|| MachineXmlError(format!("file not found: {base}")))?;
            read_depth(&t, resolve, depth + 1)?
        }
        None => LegacyMachine {
            configuration: MachineConfiguration::default(),
            uuid: None,
            version: String::new(),
            capabilities: MachiningCapabilities::default(),
            control: String::new(),
            home: None,
            post_processor: None,
            maximum_feedrate: None,
            work_offsets: None,
        },
    };
    match root.get("version") {
        Some(v) if v.parse::<f64>().is_ok_and(|x| (1.0..2.0).contains(&x)) => {
            m.version = v.to_string();
        }
        Some(v) => return err(format!("unsupported machine configuration version '{v}'")),
        None if root.get("inherit").is_some() => {}
        None => return err("the machine configuration has no version"),
    }
    if let Some(u) = root.get("uuid") {
        m.uuid = Some(u.to_string());
    }
    apply(&root, &mut m)?;
    Ok(m)
}

fn apply(root: &Element, m: &mut LegacyMachine) -> R<()> {
    let c = &mut m.configuration;
    for (tag, slot) in [
        ("vendor", &mut c.vendor),
        ("model", &mut c.model),
        ("description", &mut c.description),
        ("control", &mut m.control),
    ] {
        if let Some(e) = root.find(tag) {
            *slot = e.text.trim().to_string();
        }
    }
    if let Some(e) = root.find("machining") {
        let caps = &mut m.capabilities;
        for (key, slot) in [
            ("milling", &mut caps.milling),
            ("turning", &mut caps.turning),
            ("jet", &mut caps.jet),
            ("additive", &mut caps.additive),
            ("inspection", &mut caps.inspection),
            ("wire", &mut caps.wire),
        ] {
            if let Some(v) = yes_no(e, key, &format!("{key} capability"))? {
                *slot = v;
            }
        }
    }
    for tag in ["dimensions", "capacities"] {
        if let Some(e) = root.find(tag) {
            for (i, key) in ["width", "depth", "height", "weight"].iter().enumerate() {
                let units: &[&str] = if *key == "weight" { &["kg", "lb"] } else { LENGTH };
                if let Some(v) = non_negative(e, key, units, &format!("{tag} {key}"))? {
                    if tag == "dimensions" {
                        c.dimensions[i] = v;
                    }
                }
            }
        }
    }
    if let Some(e) = root.find("tooling") {
        if let Some(v) = yes_no(e, "toolChanger", "tool changer")? {
            c.tool_changer = v;
        }
        if let Some(v) = yes_no(e, "toolPreload", "tool preload")? {
            c.tool_preload = v;
        }
        if let Some(n) = e.get("numberOfTools") {
            c.number_of_tools = n
                .trim()
                .parse()
                .map_err(|_| MachineXmlError("invalid number of tools".into()))?;
        }
        non_negative(e, "maximumToolDiameter", LENGTH, "maximum tool diameter")?;
        non_negative(e, "maximumToolLength", LENGTH, "maximum tool length")?;
        non_negative(e, "maximumToolWeight", &["kg", "lb"], "maximum tool weight")?;
    }
    if let Some(e) = root.find("machiningTime") {
        if let Some(r) = non_negative(e, "ratio", &[], "feed ratio")? {
            c.feedrate_ratio = r;
        }
        if let Some(t) = non_negative(e, "toolChangeTime", &["s"], "tool change time")? {
            c.tool_change_time = t;
        }
    }
    if let Some(e) = root.find("home") {
        let mut h = [0.0; 3];
        for (i, k) in ["x", "y", "z"].iter().enumerate() {
            if let Some(v) = e.get(k) {
                h[i] = number(v, LENGTH, "home position")?;
            }
        }
        m.home = Some(h);
    }
    if let Some(e) = root.find("capabilities") {
        m.maximum_feedrate = non_negative(e, "maximumFeedrate", FEED, "maximum feed")?;
        non_negative(e, "maximumCuttingFeedrate", FEED, "maximum cutting feed")?;
        non_negative(e, "maximumBlockProcessingSpeed", &[], "block processing speed")?;
        m.work_offsets = non_negative(e, "workOffsets", &[], "number of work offsets")?.map(|v| v as u32);
    }
    if let Some(e) = root.find("simulation") {
        if let Some(v) = yes_no(e, "retractOnIndexing", "retract on indexing")? {
            c.retract_on_indexing = v;
        }
        if let Some(v) = yes_no(e, "shortestAngularRotation", "shortest angular rotation")? {
            c.shortest_angular_rotation = v;
        }
        if let Some(w) = e.get("wcs") {
            numbers(w, 3, "simulation WCS")?;
        }
    }
    if let Some(e) = root.find("coolant") {
        const ALL: [&str; 8] = [
            "FLOOD",
            "MIST",
            "THROUGH_TOOL",
            "AIR",
            "AIR_THROUGH_TOOL",
            "SUCTION",
            "FLOOD_MIST",
            "FLOOD_THROUGH_TOOL",
        ];
        c.coolants.clear();
        for o in e.get("options").unwrap_or("").split_whitespace() {
            if !ALL.contains(&o) {
                return err(format!("invalid coolant option '{o}'"));
            }
            c.coolants.push(o.to_ascii_lowercase());
        }
    }
    if let Some(e) = root.find("spindle") {
        if let Some(a) = e.get("axis") {
            let v = numbers(a, 3, "spindle axis")?;
            if v.iter().all(|x| *x == 0.0) {
                return err("invalid spindle axis");
            }
            c.spindle_axis = [v[0], v[1], v[2]];
        }
        if let Some(v) = non_negative(e, "maximumSpeed", &["rpm"], "maximum spindle speed")? {
            c.maximum_spindle_speed = v;
        }
        non_negative(e, "minimumSpeed", &["rpm"], "minimum spindle speed")?;
        non_negative(e, "maximumPower", &["kW", "W", "hp"], "maximum spindle power")?;
    }
    if let Some(e) = root.find("multiAxis") {
        for key in [
            "maximumFeedrate",
            "outputTolerance",
            "bpwRatio",
            "safeRetractDistance",
            "safeRetractFeedrate",
            "safePlungeFeedrate",
            "cone",
            "angle",
            "tolerance",
            "linearizationTolerance",
        ] {
            non_negative(e, key, &["mm", "in", "deg", "mm/min", "in/min", "deg/min"], &format!("multi-axis {key}"))?;
        }
        if let Some(m) = e.get("method") {
            if !["off", "linearize linear", "linearize rotary"].contains(&m) {
                return err("invalid singularity method");
            }
        }
        if let Some(t) = e.get("feedrateType") {
            if !["standard", "combination", "inverse time"].contains(&t) {
                return err("invalid multi-axis feedrate type");
            }
        }
        yes_no(e, "adjust", "singularity adjust")?;
        yes_no(e, "virtualToolTip", "multi-axis virtual tool tip")?;
        yes_no(e, "reconfigure", "reconfigure")?;
        if let Some(s) = e.get("stockExpansion") {
            numbers(s, 3, "stock expansion")?;
        }
    }
    let axes: Vec<&Element> = root.find_all("axis").collect();
    if !axes.is_empty() {
        let specs = axes.into_iter().map(read_axis).collect::<R<Vec<_>>>()?;
        if specs.len() > 6 {
            return err("too many axes");
        }
        let mut seen = String::new();
        for s in &specs {
            if seen.contains(s.id) {
                return err(format!("axis {} is defined twice", s.id));
            }
            seen.push(s.id);
        }
        if seen.contains('V') && !seen.contains('U') {
            return err("axis V is defined without axis U");
        }
        if seen.contains('W') && !seen.contains('V') {
            return err("axis W is defined without axis V");
        }
        if !specs.iter().any(|s| s.axis.actuator == Actuator::Linear) {
            return err("too few axes");
        }
        for (i, a) in specs.iter().enumerate() {
            if a.axis.coordinate >= 0
                && specs[..i].iter().any(|b| {
                    b.axis.actuator == a.axis.actuator && b.axis.coordinate == a.axis.coordinate
                })
            {
                return err(format!("coordinate of axis {} is used by more than one axis", a.id));
            }
        }
        let mut cfg = MachineConfiguration::empty();
        let mut ordered: Vec<AxisSpec> = specs;
        ordered.sort_by_key(|s| "XYZUVW".find(s.id));
        for s in ordered {
            cfg.add_axis(s.axis)
                .map_err(|e| MachineXmlError(e.to_string()))?;
        }
        c.linear = cfg.linear;
        c.rotary = cfg.rotary;
    }
    if let Some(p) = root.find("post").and_then(|p| p.find("postProcessor")) {
        m.post_processor = Some(p.text.trim().to_string());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const BASE: &str = r#"<?xml version="1.0"?>
<machine xmlns="http://www.hsmworks.com/xml/2009/machine" version="1.0" uuid="u-1">
  <vendor>Acme</vendor><model>Trunnion</model><description>five axis</description>
  <machining milling="yes" turning="no" jet="no"/>
  <dimensions width="1200mm" depth="800mm" height="2000mm" weight="3000kg"/>
  <tooling toolChanger="yes" toolPreload="no" numberOfTools="24" maximumToolDiameter="80mm"/>
  <machiningTime ratio="1" toolChangeTime="7s"/>
  <coolant options="FLOOD THROUGH_TOOL"/>
  <spindle axis="0 0 1" maximumSpeed="15000rpm" maximumPower="11kW"/>
  <axis id="X" actuator="linear" axis="1 0 0" coordinate="X" link="table" range="-300 300" maximumFeed="20000mm/min"/>
  <axis id="Y" actuator="linear" axis="0 1 0" coordinate="1" link="table" range="-200 200"/>
  <axis id="Z" actuator="linear" axis="0 0 1" coordinate="2" link="head" range="-400 0"/>
  <axis id="U" actuator="rotational" axis="1 0 0" coordinate="0" link="table" range="-120 120" preference="negative"/>
  <axis id="V" actuator="rotational" axis="0 0 1" coordinate="2" link="table" preference="dont care" reset="rewind"/>
  <post><postProcessor>generic.cps</postProcessor></post>
</machine>"#;

    fn none(_: &str) -> Option<String> {
        None
    }

    #[test]
    fn reads_a_machine() {
        let m = read_machine_xml(BASE, &none).unwrap();
        let c = &m.configuration;
        assert_eq!(c.vendor, "Acme");
        assert_eq!(c.number_of_tools, 24);
        assert_eq!(c.tool_change_time, 7.0);
        assert_eq!(c.coolants, vec!["flood", "through_tool"]);
        assert_eq!(c.maximum_spindle_speed, 15000.0);
        assert!(m.capabilities.milling && !m.capabilities.turning);
        let u = c.rotary[0].as_ref().unwrap();
        assert_eq!(u.preference, Preference::Negative);
        assert!((u.range.max - 120f64.to_radians()).abs() < 1e-12);
        assert_eq!(c.rotary[1].as_ref().unwrap().reset, ResetMode::Rewind);
        assert!(!c.linear[2].as_ref().unwrap().table);
        assert_eq!(c.linear[0].as_ref().unwrap().maximum_feed, 20000.0);
        assert_eq!(m.post_processor.as_deref(), Some("generic.cps"));
        assert_eq!(c.dimensions, [1200.0, 800.0, 2000.0, 3000.0]);
    }

    fn fails(from: &str, to: &str, needle: &str) {
        assert!(BASE.contains(from), "{from}");
        let e = read_machine_xml(&BASE.replace(from, to), &none).unwrap_err();
        assert!(e.0.contains(needle), "{} lacks {needle}", e.0);
    }

    #[test]
    fn validation() {
        fails("version=\"1.0\" uuid", "uuid", "no version");
        fails("version=\"1.0\" uuid", "version=\"7\" uuid", "unsupported");
        let lathe = BASE.replace("<machine xmlns", "<lathe xmlns").replace("</machine>", "</lathe>");
        assert!(read_machine_xml(&lathe, &none).unwrap_err().0.contains("not a machine"));
        fails("id=\"V\"", "id=\"W\"", "W is defined without axis V");
        fails("id=\"U\"", "id=\"V\"", "defined twice");
        fails("coordinate=\"1\"", "coordinate=\"0\"", "more than one axis");
        fails("range=\"-200 200\"", "range=\"200 -200\"", "invalid range");
        fails("axis=\"0 1 0\"", "axis=\"0 1 0 0\"", "too many components");
        fails("link=\"head\"", "link=\"arm\"", "invalid link");
        fails("maximumFeed=\"20000mm/min\"", "maximumFeed=\"-1mm/min\"", "negative");
        fails("preference=\"negative\"", "preference=\"sideways\"", "invalid preference");
        fails("reset=\"rewind\"", "reset=\"sometimes\"", "invalid reset");
        fails("milling=\"yes\"", "milling=\"maybe\"", "milling capability");
        fails("weight=\"3000kg\"", "weight=\"-3kg\"", "negative");
        fails("toolChangeTime=\"7s\"", "toolChangeTime=\"7parsecs\"", "tool change time");
        fails("axis=\"0 0 1\" maximumSpeed", "axis=\"0 0 0\" maximumSpeed", "spindle axis");
        fails("FLOOD THROUGH_TOOL", "FLOOD LAVA", "coolant");
        fails("numberOfTools=\"24\"", "numberOfTools=\"many\"", "number of tools");
    }

    #[test]
    fn inheritance() {
        let child = r#"<machine xmlns="http://www.hsmworks.com/xml/2009/machine" inherit="base"><model>Derived</model></machine>"#;
        let resolve = |n: &str| (n == "base").then(|| BASE.to_string());
        let m = read_machine_xml(child, &resolve).unwrap();
        assert_eq!(m.configuration.model, "Derived");
        assert_eq!(m.configuration.vendor, "Acme");
        assert!(m.configuration.rotary[1].is_some());
        let looped = r#"<machine xmlns="http://www.hsmworks.com/xml/2009/machine" inherit="self"/>"#;
        let selfish = |_: &str| Some(looped.to_string());
        assert!(read_machine_xml(looped, &selfish).unwrap_err().0.contains("too deeply"));
        assert!(read_machine_xml(child, &none).unwrap_err().0.contains("not found"));
    }
}

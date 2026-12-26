//! The SPICE netlist of a schematic (`EXPORT SPICENETLIST`, and the netlist a
//! simulation starts from).
//!
//! Layout:
//!
//! ```text
//! * SpiceNetList
//! *
//! * Exported from <name>.sch at <date>
//! *
//! * <program>
//! *
//! .TEMP=<temperature>
//! * --------- .OPTIONS ---------
//! * --------- .PARAMS ---------
//! .PARAM <line>                      one per parameter line of a sheet text
//!                                    whose first line names .PARAM
//! (blank)
//! * --------- devices ---------
//! <prefix>_<part> <node> … <fields>  one per part with connected pins
//! (blank)
//! * --------- models ---------       when a part names a model
//! * model file: <path> / * (model found in library) / * ERROR: …
//! (blank)
//! * --------- simulation ---------
//! .print DC|AC|TRAN <probes>
//! .END
//! ```
//!
//! Devices come in the order their parts are first met (sheet, net,
//! segment, pin reference; then implicit power pins). Nets connected to a
//! `SPICEGROUND` part become node `0`; `$` in node names becomes `_` and `!`
//! becomes `not`.

use std::collections::HashMap;
use std::path::PathBuf;

use super::design::{SpiceDesign, nets_of};
use crate::eagle::xml::Element;

/// Pin direction of implicitly connected power pins.
const POWER_DIRECTION: &str = "pwr";

/// What the netlist needs besides the schematic.
#[derive(Clone, Debug)]
pub struct NetlistContext {
    /// `.TEMP` value (the simulation temperature setting).
    pub temperature: String,
    /// The selected analysis (`OP`, `DC`, `AC`, `TRAN`): with `OP`, nets with
    /// `$` in their names are probed by default as well.
    pub analysis: String,
    /// Folders searched for `<model>.mdl` after the schematic's own folder.
    pub model_dirs: Vec<PathBuf>,
}

impl Default for NetlistContext {
    fn default() -> Self {
        NetlistContext {
            temperature: "25.0".into(),
            analysis: "OP".into(),
            model_dirs: Vec::new(),
        }
    }
}

/// The comment header of an exported netlist.
#[derive(Clone, Debug)]
pub struct ExportHeader {
    /// The schematic's file name (`<name>.sch`).
    pub schematic: String,
    /// Export date and time as shown (`12/23/2026 5:56 PM`).
    pub exported_at: String,
    /// The program line.
    pub program: String,
}

impl ExportHeader {
    /// The header text.
    pub fn text(&self) -> String {
        format!(
            "* SpiceNetList\n* \n* Exported from {} at {}\n* \n* {}\n* \n",
            self.schematic, self.exported_at, self.program
        )
    }
}

/// Short US date and time (`M/d/yyyy h:mm AM|PM`), as the export header
/// prints it.
pub fn short_date_time(year: i32, month: u32, day: u32, hour: u32, minute: u32) -> String {
    let (h12, ap) = match hour {
        0 => (12, "AM"),
        1..=11 => (hour, "AM"),
        12 => (12, "PM"),
        _ => (hour - 12, "PM"),
    };
    format!("{month}/{day}/{year} {h12}:{minute:02} {ap}")
}

/// A renamed copy of a digital-source model for one part.
#[derive(Clone, Debug)]
struct Renamed {
    model: String,
    new_name: String,
    source: String,
}

/// A part's pin in the netlist: `(pin, order, node)`.
type PinNode = (String, i32, String);

/// Netlisting state, filled pin by pin.
#[derive(Default)]
struct Lister {
    /// Part → `(pin, order, node)` in visit order.
    pins: Vec<(String, Vec<PinNode>)>,
    /// Part → `(prefix, model, extra)` (first visit).
    first: HashMap<String, (String, String, String)>,
    used_models: Vec<String>,
    models: Vec<String>,
    renamed: HashMap<String, Renamed>,
    parts: Vec<String>,
    flags_a: Vec<bool>,
    flags_b: Vec<bool>,
    model_text: HashMap<String, String>,
    /// Current-probe key → expressions, in first-visit order.
    currents: Vec<(String, Vec<String>)>,
    vname: HashMap<String, String>,
    value: HashMap<String, String>,
    ic: HashMap<String, String>,
    /// Every net name met, in visit order.
    nets: Vec<String>,
    /// Probe expressions, de-duplicated.
    probes: Vec<String>,
    /// A pin of a `SPICEGROUND` part is connected.
    ground_connected: bool,
    /// A connected part is digital.
    digital_connected: bool,
}

impl Lister {
    fn pins_of(&mut self, part: &str) -> &mut Vec<PinNode> {
        if let Some(i) = self.pins.iter().position(|(p, _)| p == part) {
            &mut self.pins[i].1
        } else {
            self.pins.push((part.to_string(), Vec::new()));
            &mut self.pins.last_mut().expect("just pushed").1
        }
    }

    fn note_net(&mut self, net: &str) {
        if !self.nets.iter().any(|n| n == net) {
            self.nets.push(net.to_string());
        }
    }
}

/// A new name `<model>_<n>` not yet among the listed models.
fn fresh_model_name(models: &[String], model: &str) -> String {
    let mut n = 1;
    loop {
        let name = format!("{model}_{n}");
        if !models.contains(&name) {
            return name;
        }
        n += 1;
    }
}

/// The node of a net: `0` when a net of that name (on any sheet) reaches a
/// `SPICEGROUND` part, else the net name.
fn node_name(design: &SpiceDesign<'_>, net: &str) -> String {
    for sheet in design.sheets() {
        for n in nets_of(sheet) {
            if n.attr("name") != Some(net) {
                continue;
            }
            for seg in n.children_named("segment") {
                for pr in seg.children_named("pinref") {
                    if let Some(part) = pr.attr("part").and_then(|p| design.part(p))
                        && design.is_spice_ground(part)
                    {
                        return "0".into();
                    }
                }
            }
        }
    }
    net.to_string()
}

/// Records one connected pin of a part.
fn add_pin<'a>(
    lister: &mut Lister,
    design: &SpiceDesign<'a>,
    ctx: &NetlistContext,
    part: &'a Element,
    gate: Option<&str>,
    pin: &str,
    node: &str,
) {
    if design.is_spice_ground(part) {
        return;
    }
    let name = part.attr("name").unwrap_or("").to_string();
    let spice = design.spice(part);
    let mut model = String::new();
    let mut prefix = String::new();
    let mut extra = String::new();
    let mut flag_a = true;
    let flag_b;
    let mut text = design
        .attribute_text(part, "SPICEMODELTEXT")
        .replace("\\n", "\n");
    if text.is_empty() {
        flag_b = false;
        if let Some(s) = &spice {
            flag_a = s.is_user_map;
            if !flag_a {
                model = s.model_name.clone();
                prefix = s.prefix.clone();
                text = s.model_text.clone();
                extra = design.attribute_text(part, "SPICEEXTRA");
            } else {
                model = design.attribute_text(part, "SPICEMODEL");
                prefix = design.attribute_text(part, "SPICEPREFIX");
                extra = design.attribute_text(part, "SPICEEXTRA");
            }
        }
    } else {
        flag_b = true;
        model = design.attribute_text(part, "SPICEMODEL");
        prefix = design.attribute_text(part, "SPICEPREFIX");
        extra = design.attribute_text(part, "SPICEEXTRA");
    }
    let mut order = 1;
    if let (Some(s), Some(g)) = (&spice, gate) {
        let o = s.order_of(g, pin);
        if o != -1 {
            order = o;
        }
    }
    lister
        .pins_of(&name)
        .push((pin.to_string(), order, node.to_string()));

    if !lister.first.contains_key(&name) {
        if !model.is_empty() {
            let digital = design.is_digital_source(part, &ctx.model_dirs);
            if !lister.used_models.contains(&model) || digital {
                let source = design.digital_source_file(part);
                if !digital || source.is_empty() {
                    lister.models.push(model.clone());
                } else {
                    let new_name = fresh_model_name(&lister.models, &model);
                    lister.renamed.insert(
                        name.clone(),
                        Renamed {
                            model: model.clone(),
                            new_name: new_name.clone(),
                            source,
                        },
                    );
                    lister.models.push(new_name);
                }
                lister.used_models.push(model.clone());
                lister.parts.push(name.clone());
                lister.flags_a.push(flag_a);
                lister.flags_b.push(flag_b);
                let library_text =
                    spice.as_ref().is_some_and(|s| !s.is_user_map) && !text.is_empty();
                if (flag_b || library_text) && !lister.model_text.contains_key(&model) {
                    lister.model_text.insert(model.clone(), text.clone());
                }
            }
        }
        lister
            .first
            .insert(name.clone(), (prefix.clone(), model.clone(), extra.clone()));
        if prefix == "V" || prefix == "B" || prefix == "H" || name.contains("VCUR_") {
            let key = format!("{prefix}_{name}");
            if !lister.currents.iter().any(|(k, _)| *k == key) {
                lister
                    .currents
                    .push((key, vec![format!("I({prefix}_{name})")]));
            }
        }
    }
    let vname = design.attribute_text(part, "VNAME");
    if !vname.is_empty() {
        lister.vname.insert(name.clone(), vname);
    }
    lister
        .value
        .entry(name.clone())
        .or_insert_with(|| design.value(part));
    let ic = design.attribute_text(part, "SPICEINITCOND");
    if !ic.is_empty() {
        lister.ic.entry(name).or_insert(ic);
    }
}

/// Visits every pin reference of every net segment (probes first in each
/// segment), then the unconnected power pins.
fn visit<'a>(lister: &mut Lister, design: &SpiceDesign<'a>, ctx: &NetlistContext) {
    let mut referenced: Vec<(String, String, String)> = Vec::new();
    for sheet in design.sheets() {
        for net in nets_of(sheet) {
            let net_name = net.attr("name").unwrap_or("").to_string();
            lister.note_net(&net_name);
            for seg in net.children_named("segment") {
                for p in seg.children_named("probe") {
                    let probe = super::design::Probe {
                        net: net_name.clone(),
                        probe_type: p
                            .attr("probetype")
                            .and_then(|v| v.trim().parse().ok())
                            .unwrap_or(0),
                        value: None,
                    };
                    let t = probe.text();
                    if !lister.probes.contains(&t) {
                        lister.probes.push(t);
                    }
                }
                for pr in seg.children_named("pinref") {
                    let (Some(pname), Some(gate), Some(pin)) =
                        (pr.attr("part"), pr.attr("gate"), pr.attr("pin"))
                    else {
                        continue;
                    };
                    referenced.push((pname.into(), gate.into(), pin.into()));
                    let Some(part) = design.part(pname) else {
                        continue;
                    };
                    if design.is_digital(part, &ctx.model_dirs) {
                        lister.digital_connected = true;
                    }
                    if design.is_spice_ground(part) {
                        lister.ground_connected = true;
                        continue;
                    }
                    if design.is_supply(part) {
                        continue;
                    }
                    let node = node_name(design, &net_name);
                    add_pin(lister, design, ctx, part, Some(gate), pin, &node);
                }
            }
        }
    }
    // Power pins with no pin reference connect to the net named after the
    // pin (without an `@` suffix).
    for part in design.parts() {
        if design.is_spice_ground(part) || design.is_supply(part) {
            continue;
        }
        let pname = part.attr("name").unwrap_or("");
        for (gate, symbol) in design.gates(part) {
            let gname = gate.attr("name").unwrap_or("");
            let Some(symbol) = symbol else { continue };
            for pin in symbol.children_named("pin") {
                if pin.attr("direction") != Some(POWER_DIRECTION) {
                    continue;
                }
                let pin_name = pin.attr("name").unwrap_or("");
                if referenced
                    .iter()
                    .any(|(p, g, n)| p == pname && g == gname && n == pin_name)
                {
                    continue;
                }
                let net = pin_name.split('@').next().unwrap_or(pin_name);
                lister.note_net(net);
                let node = node_name(design, net);
                add_pin(lister, design, ctx, part, Some(gname), pin_name, &node);
            }
        }
    }
}

/// `$` → `_`, `!` → `not`.
fn node_text(s: &str) -> String {
    s.replace('$', "_").replace('!', "not")
}

/// The `.PARAM` lines of the sheet texts.
fn params(design: &SpiceDesign<'_>, out: &mut String) {
    out.push_str("* --------- .PARAMS ---------\n");
    let re = fancy_regex::Regex::new(r"(\w)+(\s\t)*[=]{1}(\s\t)*(.)+").expect("valid pattern");
    for sheet in design.sheets() {
        let Some(plain) = sheet.child("plain") else {
            continue;
        };
        for t in plain.children_named("text") {
            let text = t.text();
            let lines: Vec<&str> = text.split('\n').filter(|l| !l.is_empty()).collect();
            if !lines.first().is_some_and(|l| l.contains(".PARAM")) {
                continue;
            }
            for line in &lines[1..] {
                if re.is_match(line).unwrap_or(false) {
                    out.push_str(&format!(".PARAM {line}\n"));
                }
            }
        }
    }
}

/// The device lines; returns them joined (each followed by a line break) for
/// the default probe test.
fn devices(lister: &Lister, out: &mut String) -> String {
    if lister.pins.is_empty() {
        return String::new();
    }
    out.push_str("\n* --------- devices ---------\n");
    let mut all = String::new();
    for (part, pins) in &lister.pins {
        let (prefix, mut model, extra) = lister.first.get(part).cloned().unwrap_or_default();
        if let Some(r) = lister.renamed.get(part) {
            model = r.new_name.clone();
        }
        let value = if model.is_empty() {
            lister.value.get(part).cloned().unwrap_or_default()
        } else {
            String::new()
        };
        let mut by_order: Vec<(i32, String)> = Vec::new();
        for (_, order, node) in pins {
            let node = node_text(node);
            if let Some(e) = by_order.iter_mut().find(|(o, _)| *o == *order) {
                e.1 = node;
            } else {
                by_order.push((*order, node));
            }
        }
        if prefix.to_uppercase() == "M" && pins.len() == 3 {
            let third = by_order.iter().find(|(o, _)| *o == 3).map(|e| e.1.clone());
            if let Some(n) = third {
                if let Some(e) = by_order.iter_mut().find(|(o, _)| *o == 4) {
                    e.1 = n;
                } else {
                    by_order.push((4, n));
                }
            }
        }
        let mut line = format!("{prefix}_{part} ");
        let mut i = 1;
        while let Some((_, n)) = by_order.iter().find(|(o, _)| *o == i) {
            line.push_str(n);
            line.push(' ');
            i += 1;
        }
        out.push_str(&line);
        all.push_str(&line);
        let mut tail = String::new();
        let vname = lister.vname.get(part).cloned().unwrap_or_default();
        for f in [&vname, &value, &model, &extra] {
            if !f.is_empty() {
                tail.push_str(f);
                tail.push(' ');
            }
        }
        if let Some(ic) = lister.ic.get(part) {
            tail.push_str(&format!("IC={ic} "));
        }
        out.push_str(&tail);
        all.push_str(&tail);
        all.push('\n');
        out.push('\n');
    }
    all
}

/// The text of a model file: every non-empty line.
fn model_file(path: &std::path::Path, out: &mut String) -> bool {
    let Ok(text) = std::fs::read_to_string(path) else {
        return false;
    };
    out.push_str(&format!("\n* model file: {}\n", path.display()));
    for line in text.lines() {
        if !line.is_empty() {
            out.push_str(line);
            out.push('\n');
        }
    }
    out.push('\n');
    true
}

/// A digital-source model copied under its part's new name, its input file
/// pointing into the schematic's folder.
fn renamed_model(
    design: &SpiceDesign<'_>,
    ctx: &NetlistContext,
    r: &Renamed,
    part: &str,
    out: &mut String,
) -> bool {
    let mut base = r.model.clone();
    let mut text = design
        .find_model_file(&r.model, &ctx.model_dirs)
        .and_then(|p| std::fs::read_to_string(p).ok())
        .unwrap_or_default();
    if text.is_empty() {
        if let Some(p) = design.part(part) {
            text = design.spice(p).map(|s| s.model_text).unwrap_or_default();
        }
        let lower = text.to_lowercase();
        if let Some(at) = lower.find(".ends ") {
            let rest = &text[at + 6..];
            if let Some(first) = rest.split_whitespace().next() {
                base = first.to_string();
            }
        }
    }
    let dir = design
        .drawing_dir
        .as_ref()
        .map(|d| d.display().to_string())
        .unwrap_or_default();
    // input_file="…" → input_file="<schematic folder>/<source>"
    let key = "input_file=\"";
    if let Some(at) = text.to_lowercase().find(key) {
        let from = at + key.len();
        if let Some(close) = text[from..].find('"') {
            let rest = text[from + close..].to_string();
            text = format!("{}{}/{}{}", &text[..from], dir, r.source, rest);
        }
    }
    text = text
        .replace("\n+", " ")
        .replace("  ", " ")
        .replace("\n\n", "\n");
    text = replace_ci(
        &text,
        &format!(".SUBCKT {base}"),
        &format!(".SUBCKT {}", r.new_name),
    );
    text = replace_ci(
        &text,
        &format!(".ENDS {base}"),
        &format!(".ENDS {}", r.new_name),
    );
    if text.is_empty() {
        return false;
    }
    out.push_str(&format!(
        "\n* model file: Base: {dir}/{base}.mdl, {}\n",
        r.new_name
    ));
    for line in text.split('\n').filter(|l| !l.is_empty()) {
        out.push_str(line);
        out.push('\n');
    }
    out.push('\n');
    true
}

/// Replaces every occurrence of `from` (ASCII case ignored) with `to`.
fn replace_ci(text: &str, from: &str, to: &str) -> String {
    if from.is_empty() {
        return text.to_string();
    }
    let lower = text.to_ascii_lowercase();
    let pat = from.to_ascii_lowercase();
    let mut out = String::new();
    let mut i = 0;
    while let Some(k) = lower[i..].find(&pat) {
        out.push_str(&text[i..i + k]);
        out.push_str(to);
        i += k + pat.len();
    }
    out.push_str(&text[i..]);
    out
}

/// The models section.
fn models(design: &SpiceDesign<'_>, ctx: &NetlistContext, lister: &Lister, out: &mut String) {
    if lister.models.is_empty() {
        return;
    }
    out.push_str("\n* --------- models ---------\n");
    for (i, model) in lister.models.iter().enumerate() {
        let part = lister.parts.get(i).cloned().unwrap_or_default();
        let flag_a = lister.flags_a.get(i).copied().unwrap_or(false);
        let flag_b = lister.flags_b.get(i).copied().unwrap_or(false);
        let failed = if let Some(r) = lister.renamed.get(&part) {
            !renamed_model(design, ctx, r, &part, out)
        } else if !flag_b && flag_a {
            match design.find_model_file(model, &ctx.model_dirs) {
                None => true,
                Some(path) => !model_file(&path, out),
            }
        } else {
            match lister.model_text.get(model).filter(|t| !t.is_empty()) {
                None => true,
                Some(text) => {
                    out.push_str("\n* (model found in library)\n");
                    for line in text.split('\n').filter(|l| !l.is_empty()) {
                        out.push_str(line);
                        out.push('\n');
                    }
                    out.push('\n');
                    false
                }
            }
        };
        if failed {
            out.push_str(&format!("\n* ERROR: could not find model {model}\n"));
        }
    }
}

/// The simulation section.
fn simulation(ctx: &NetlistContext, lister: &Lister, device_text: &str, out: &mut String) {
    out.push_str("\n* --------- simulation ---------\n");
    let mut probes = lister.probes.clone();
    if probes.is_empty() {
        let upper = device_text.to_uppercase();
        let op = ctx.analysis.eq_ignore_ascii_case("OP");
        for net in &lister.nets {
            if net == "0" {
                continue;
            }
            if upper.contains(&net.to_uppercase()) && (op || !net.contains('$')) {
                probes.push(format!("V({})", net.replace('$', "_").replace('!', "NOT")));
            }
        }
    }
    for (_, values) in &lister.currents {
        probes.extend(values.iter().cloned());
    }
    let probes: Vec<String> = probes.iter().map(|p| node_text(p)).collect();
    let joined = probes.join(" ");
    out.push_str(&format!(".print DC {joined}\n"));
    out.push_str(&format!(".print AC {joined}\n"));
    out.push_str(&format!(".print TRAN {joined}\n"));
}

/// A written netlist and what the writing found out.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Netlist {
    /// The netlist text.
    pub text: String,
    /// A net reaches a `SPICEGROUND` part (the netlist has a ground node).
    pub ground_connected: bool,
    /// A connected part has a digital model.
    pub digital_connected: bool,
}

/// The netlist body (everything after the header).
pub fn netlist_body(design: &SpiceDesign<'_>, ctx: &NetlistContext) -> Netlist {
    let mut lister = Lister::default();
    visit(&mut lister, design, ctx);
    let text = body_text(design, ctx, &lister);
    Netlist {
        text,
        ground_connected: lister.ground_connected,
        digital_connected: lister.digital_connected,
    }
}

fn body_text(design: &SpiceDesign<'_>, ctx: &NetlistContext, lister: &Lister) -> String {
    let mut out = String::new();
    out.push_str(&format!(".TEMP={}\n", ctx.temperature));
    out.push_str("* --------- .OPTIONS ---------\n");
    params(design, &mut out);
    let device_text = devices(lister, &mut out);
    models(design, ctx, lister, &mut out);
    simulation(ctx, lister, &device_text, &mut out);
    out.push_str(".END\n\n\n\n\n\n\n\n\n\n\n");
    out
}

/// The exported netlist file text (line breaks `\n`).
pub fn export_netlist(
    design: &SpiceDesign<'_>,
    ctx: &NetlistContext,
    header: &ExportHeader,
) -> Netlist {
    let mut netlist = netlist_body(design, ctx);
    netlist.text.insert_str(0, &header.text());
    netlist
}

//! Exchange exports are converted on a copy so that editing may continue in
//! the source format.
use super::{
    DrawingKind, EagleFile,
    number::mm_text_to_units,
    xml::{Element, Node, XmlDocument},
};
use crate::{
    error::{EcadError, EngineStatus},
    layers::palette_index,
};
use std::{
    collections::{BTreeMap, BTreeSet},
    path::PathBuf,
};

/// Export manager for a loaded electronics drawing.
pub struct ExportManager<'a>(&'a EagleFile);
/// The destination is validated at execution time.
#[derive(Debug, Clone)]
pub struct EagleExportOptions {
    /// Full path of the destination.
    pub output_path: PathBuf,
    kind: DrawingKind,
}
impl EagleFile {
    /// Access the export manager without modifying the document.
    pub fn export_manager(&self) -> ExportManager<'_> {
        ExportManager(self)
    }
}
impl ExportManager<'_> {
    fn options(&self, kind: DrawingKind, path: impl Into<PathBuf>) -> Option<EagleExportOptions> {
        (self.0.kind() == Some(kind)).then(|| EagleExportOptions {
            kind,
            output_path: path.into(),
        })
    }
    /// Create board export settings for a board.
    pub fn create_eagle_brd_export_options(
        &self,
        path: impl Into<PathBuf>,
    ) -> Option<EagleExportOptions> {
        self.options(DrawingKind::Board, path)
    }
    /// Create schematic export settings for a schematic.
    pub fn create_eagle_sch_export_options(
        &self,
        path: impl Into<PathBuf>,
    ) -> Option<EagleExportOptions> {
        self.options(DrawingKind::Schematic, path)
    }
    /// Create library export settings for a library.
    pub fn create_eagle_lbr_export_options(
        &self,
        path: impl Into<PathBuf>,
    ) -> Option<EagleExportOptions> {
        self.options(DrawingKind::Library, path)
    }
    /// Write an EAGLE exchange file with LF line breaks.
    pub fn execute(&self, options: &EagleExportOptions) -> Result<bool, EcadError> {
        if self.0.kind() != Some(options.kind) || options.output_path.as_os_str().is_empty() {
            return Err(EcadError::validation(
                "invalid EAGLE export destination or drawing type",
            ));
        }
        let doc = converted(self.0, options.kind)?;
        let text = doc.write("\n");
        std::fs::write(&options.output_path, text).map_err(|e| {
            EcadError::engine(EngineStatus::GenericException as i32, Some(&e.to_string()))
        })?;
        Ok(true)
    }
}
fn remove(e: &mut Element, tags: &[&str]) {
    e.children
        .retain(|n| !matches!(n,Node::Element(c) if tags.contains(&c.name.as_str())))
}
fn layer_name(n: usize) -> Option<&'static str> {
    const LEGACY: [&str; 24] = [
        "Dimension",
        "tPlace",
        "bPlace",
        "tOrigins",
        "bOrigins",
        "tNames",
        "bNames",
        "tValues",
        "bValues",
        "tStop",
        "bStop",
        "tCream",
        "bCream",
        "tFinish",
        "bFinish",
        "tGlue",
        "bGlue",
        "tTest",
        "bTest",
        "tKeepout",
        "bKeepout",
        "tRestrict",
        "bRestrict",
        "vRestrict",
    ];
    match n {
        16 => Some("Bottom"),
        20..=43 => Some(LEGACY[n - 20]),
        51 => Some("tDocu"),
        52 => Some("bDocu"),
        _ => None,
    }
}
fn layers(e: &mut Element) {
    let extended = e
        .children_named("layer")
        .any(|l| l.attr("number") == Some("304"));
    if extended {
        e.children.retain(|n|!matches!(n,Node::Element(c) if c.attr("number").and_then(|v|v.parse::<usize>().ok()).is_some_and(|v|v==16||v>255&&v!=304)));
    }
    for layer in e.elements_mut() {
        let Some(mut n) = layer.attr("number").and_then(|v| v.parse::<usize>().ok()) else {
            continue;
        };
        if n == 304 {
            n = 16;
            layer.set_attr("number", "16")
        }
        if layer.attr("blackcolor").is_none() {
            continue;
        }
        if let Some(name) = layer_name(n) {
            layer.set_attr("name", name)
        }
        layer.attrs.retain(|(k, _)| {
            !matches!(
                k.as_str(),
                "blackcolor"
                    | "whitecolor"
                    | "coloredcolor"
                    | "blackhighlight"
                    | "whitehighlight"
                    | "coloredhighlight"
                    | "locked"
                    | "color"
            )
        });
        let at = layer.attrs.len().min(2);
        layer
            .attrs
            .insert(at, ("color".into(), palette_index(n).to_string()));
    }
    if extended {
        e.children.sort_by_key(|n| match n {
            Node::Element(e) => e
                .attr("number")
                .and_then(|v| v.parse::<usize>().ok())
                .unwrap_or_default(),
            _ => 0,
        })
    }
}
fn values(e: &Element, base: &BTreeMap<String, String>) -> BTreeMap<String, String> {
    let mut out = base.clone();
    for a in e
        .child("att_values")
        .unwrap_or(e)
        .children_named("att_value")
    {
        if let Some(name) = a.attr("name") {
            out.insert(
                name.to_owned(),
                a.attr("value").unwrap_or_default().to_owned(),
            );
        }
    }
    out
}
fn library(lib: &mut Element) {
    let Some(decls) = lib.child("atts") else {
        return;
    };
    let names: Vec<String> = decls
        .children_named("att")
        .filter_map(|a| a.attr("name").map(str::to_owned))
        .collect();
    let defaults = values(lib, &BTreeMap::new());
    remove(lib, &["atts", "att_values"]);
    let Some(sets) = lib.child_mut("devicesets") else {
        return;
    };
    for set in sets.elements_mut() {
        let inherited = values(set, &defaults);
        remove(set, &["att_values"]);
        let Some(devices) = set.child_mut("devices") else {
            continue;
        };
        for dev in devices.elements_mut() {
            let base = values(dev, &inherited);
            let mut techs = Element::new("technologies");
            if let Some(variants) = dev.child("att_sets") {
                for variant in variants.children_named("att_set") {
                    let all = values(variant, &base);
                    let mut tech = Element::new("technology")
                        .with_attr("name", variant.attr("name").unwrap_or_default());
                    for name in &names {
                        tech = tech.with_child(
                            Element::new("attribute")
                                .with_attr("name", name)
                                .with_attr("value", all.get(name).cloned().unwrap_or_default())
                                .with_attr("constant", "no"),
                        );
                    }
                    techs = techs.with_child(tech);
                }
            }
            remove(dev, &["att_sets", "att_values"]);
            if !techs.children.is_empty() {
                dev.children.push(Node::Element(techs))
            }
        }
    }
}
fn convert_nodes(e: &mut Element, stop: i32) -> Result<(), EcadError> {
    if e.attr("layer") == Some("304") {
        e.set_attr("layer", "16")
    }
    if e.attr("layer")
        .and_then(|v| v.parse::<u32>().ok())
        .is_some_and(|n| n > 255)
    {
        return Err(EcadError::caller(
            "drawing uses a layer outside the EAGLE layer range",
        ));
    }
    match e.name.as_str() {
        "library" => {
            e.remove_attr("urn_id");
            e.remove_attr("version");
            library(e)
        }
        "package" | "symbol" | "deviceset" | "package3d" => {
            e.remove_attr("use_placeholder");
            e.remove_attr("wip_urn");
        }
        "polygonshape" => {
            let Some(points) = e
                .child("polygonoutlinesegments")
                .or_else(|| e.child("polygonoutlineobjects"))
            else {
                return Err(EcadError::caller("missing polygon boundary"));
            };
            let mut p = Element::new("polygon")
                .with_attr("width", e.attr("width").unwrap_or("0.1524"))
                .with_attr("layer", e.attr("layer").unwrap_or("0"))
                .with_attr("pour", "solid");
            p.children.clone_from(&points.children);
            *e = p;
        }
        "polygon" if e.attr("pour").is_none() => e.set_attr("pour", "solid"),
        "via"
            if e.attr("alwaysstop").is_none()
                && e.attr("drill")
                    .and_then(mm_text_to_units)
                    .is_some_and(|d| d > stop) =>
        {
            e.set_attr("alwaysstop", "yes")
        }
        _ => {}
    }
    for child in e.elements_mut() {
        convert_nodes(child, stop)?
    }
    Ok(())
}
fn drill_table(board: &Element) -> Element {
    let mut table = Element::new("drillsymbolsettings")
        .with_attr("symboldiameter", "650240")
        .with_attr("symbolwidth", "8128");
    let defaults: Vec<_> = (4..=21).filter(|v| *v != 19).map(|v| v * 16000).collect();
    let mut extra = BTreeSet::new();
    for e in board.descendants() {
        if let Some(d) = e.attr("drill").and_then(mm_text_to_units)
            && d > 0
            && !defaults.contains(&d)
        {
            extra.insert(d);
        }
    }
    for d in defaults.into_iter().chain(extra) {
        table = table.with_child(Element::new("drill").with_attr("diameter", d.to_string()))
    }
    table
}
fn converted(src: &EagleFile, kind: DrawingKind) -> Result<XmlDocument, EcadError> {
    let mut doc = XmlDocument::new(src.doc.root.clone());
    doc.root.set_attr("version", "9.7.0");
    let d = doc
        .root
        .child_mut("drawing")
        .ok_or_else(|| EcadError::validation("missing drawing"))?;
    if let Some(l) = d.child_mut("layers") {
        layers(l)
    }
    let table = d.child("board").map(drill_table);
    if let Some(settings) = d.child_mut("settings") {
        if !settings
            .elements()
            .any(|a| a.attr("verticaltext").is_some())
        {
            settings.children.push(Node::Element(
                Element::new("setting").with_attr("verticaltext", "up"),
            ))
        }
        if let Some(table) = table
            && settings.child("drillsymbolsettings").is_none()
        {
            settings.children.push(Node::Element(table))
        }
    }
    let mut stop = 0;
    if kind == DrawingKind::Board
        && let Some(rules) = d.path_mut(&["board", "designrules"])
    {
        let param = |name| {
            rules
                .children_named("param")
                .find(|e| e.attr("name") == Some(name))
                .and_then(|e| e.attr("value"))
        };
        if let Some(v) = param("mlViaStopLimit") {
            stop = if let Some(m) = v.strip_suffix("mil") {
                (m.parse::<f64>().unwrap_or_default() * 8128.).round() as i32
            } else {
                mm_text_to_units(v.trim_end_matches("mm")).unwrap_or_default()
            };
        }
        if param("flattenRefDes").is_none() {
            let at = rules
                .children
                .iter()
                .position(|n| matches!(n,Node::Element(p) if p.attr("name")==Some("maxErrors")))
                .unwrap_or(rules.children.len());
            rules.children.insert(
                at,
                Node::Element(
                    Element::new("param")
                        .with_attr("name", "flattenRefDes")
                        .with_attr("value", "0"),
                ),
            );
        }
    }
    convert_nodes(d, stop)?;
    Ok(doc)
}

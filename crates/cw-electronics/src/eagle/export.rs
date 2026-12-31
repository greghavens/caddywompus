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
#[derive(Debug, Clone, Copy)]
pub struct ExportManager<'a>(pub(super) &'a EagleFile);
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
    /// Write a drawing using its exchange or print settings.
    pub fn execute(&self, options: &impl ExportOptions) -> Result<bool, EcadError> {
        options.write(self.0)?;
        Ok(true)
    }
}
/// A drawing export accepted by the export manager.
pub trait ExportOptions {
    /// Write the selected format to the destination.
    fn write(&self, file: &EagleFile) -> Result<(), EcadError>;
}
impl ExportOptions for EagleExportOptions {
    fn write(&self, file: &EagleFile) -> Result<(), EcadError> {
        let options = self;
        if file.kind() != Some(options.kind) || options.output_path.as_os_str().is_empty() {
            return Err(EcadError::validation(
                "invalid EAGLE export destination or drawing type",
            ));
        }
        let doc = converted(file, options.kind)?;
        let text = doc
            .write("\n")
            .split_inclusive('\n')
            .map(|line| {
                if line.starts_with("<drill diameter=") && line.ends_with("/>\n") {
                    line.replace("/>", " />")
                } else {
                    line.to_owned()
                }
            })
            .collect::<String>();
        std::fs::write(&options.output_path, text).map_err(|e| {
            EcadError::engine(EngineStatus::GenericException as i32, Some(&e.to_string()))
        })?;
        Ok(())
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
fn layers(e: &mut Element, legacy: bool) {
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
        if legacy && matches!(n, 2..=15 | 18 | 20 | 29 | 30 | 49 | 50) {
            if n == 49 && layer.attr("name") == Some("ReferenceLC") {
                layer.set_attr("name", "Reference")
            }
            layer.set_attr("color", palette_index(n).to_string());
            layer.set_attr(
                "fill",
                match n {
                    29 => "3",
                    30 => "6",
                    _ => "1",
                },
            );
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
        if !e.elements().any(|l| l.attr("number") == Some("255")) {
            e.children.push(Node::Element(
                Element::new("layer")
                    .with_attr("number", "255")
                    .with_attr("name", "Undefined")
                    .with_attr("color", "7")
                    .with_attr("fill", "1")
                    .with_attr("visible", "yes")
                    .with_attr("active", "yes"),
            ));
        }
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
// A polygon shape stores the outer boundary, whereas the exchange polygon
// is drawn with a finite stroke centred on its vertices.
fn inset_stroke(p: &mut Element) -> Result<(), EcadError> {
    use super::number::units_to_mm_text;
    use crate::clipper::{ClipType, Clipper, IntPoint, PolyFillType, PolyType};
    let bad = || EcadError::validation("cannot represent polygon as a single stroked boundary");
    let width = p.attr("width").and_then(mm_text_to_units).ok_or_else(bad)?;
    if width <= 0 {
        return Ok(());
    }
    let path = p
        .children_named("vertex")
        .map(|v| {
            let read = |k| {
                v.attr(k)
                    .and_then(mm_text_to_units)
                    .map(i64::from)
                    .ok_or_else(bad)
            };
            Ok(IntPoint::new(read("x")?, read("y")?))
        })
        .collect::<Result<Vec<_>, EcadError>>()?;
    if path.len() < 3 {
        return Err(bad());
    }
    let mut clip = Clipper::new(0);
    // Align each circular cap with its segment. A single pen orientation
    // changes the stroke width on diagonal edges.
    let pair = |q: IntPoint| -> Result<(i32, i32), EcadError> {
        let safe = |v: i64| {
            i32::try_from(v)
                .ok()
                .filter(|v| v.unsigned_abs() < (i32::MAX - width) as u32)
                .ok_or_else(bad)
        };
        Ok((safe(q.x)?, safe(q.y)?))
    };
    for (&a, &b) in path.iter().zip(path.iter().cycle().skip(1)) {
        if a == b {
            continue;
        }
        if (a.x - b.x).abs() > i64::from(i32::MAX) || (a.y - b.y).abs() > i64::from(i32::MAX) {
            return Err(bad());
        }
        let stroke = crate::outline::thick_line(pair(a)?, pair(b)?, width, 0, 3, -4);
        let ring = stroke
            .points
            .into_iter()
            .map(|(x, y)| IntPoint::new(x.into(), y.into()))
            .collect();
        clip.add_path(&ring, PolyType::Subject, true)
            .map_err(|_| bad())?;
    }
    let paths = clip
        .execute(
            ClipType::Union,
            PolyFillType::NonZero,
            PolyFillType::NonZero,
        )
        .map_err(|_| bad())?
        .ok_or_else(bad)?;
    let mut rings = paths
        .into_iter()
        .filter(|p| !crate::clipper::orientation(p));
    let mut inner = rings.next().ok_or_else(bad)?;
    if rings.next().is_some() {
        return Err(bad());
    }
    // Preserve the first point of the inner contour when reversing winding.
    inner[1..].reverse();
    p.children.clear();
    for q in inner {
        let mm = |v| i32::try_from(v).map(units_to_mm_text).map_err(|_| bad());
        p.children.push(Node::Element(
            Element::new("vertex")
                .with_attr("x", mm(q.x)?)
                .with_attr("y", mm(q.y)?),
        ));
    }
    Ok(())
}
fn convert_nodes(e: &mut Element) -> Result<(), EcadError> {
    if e.attr("layer") == Some("304") {
        e.set_attr("layer", "16")
    }
    if e.attr("layer")
        .and_then(|v| v.parse::<u32>().ok())
        .is_some_and(|n| n > 255)
    {
        return Err(EcadError::validation(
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
            e.remove_attr("footprint_synced");
            if e.name == "deviceset" {
                e.attrs.sort_by_key(|(k, _)| match k.as_str() {
                    "name" => 0,
                    "urn" => 1,
                    _ => 2,
                });
            }
        }
        "polygonshape" => {
            let Some(points) = e
                .child("polygonoutlinesegments")
                .or_else(|| e.child("polygonoutlineobjects"))
            else {
                return Err(EcadError::validation("missing polygon boundary"));
            };
            let mut p = Element::new("polygon")
                .with_attr("width", e.attr("width").unwrap_or("0.1524"))
                .with_attr("layer", e.attr("layer").unwrap_or("0"))
                .with_attr("pour", "solid");
            p.children.clone_from(&points.children);
            if p.children.len() > 1 && p.children.first() == p.children.last() {
                p.children.pop();
            }
            if points.name == "polygonoutlinesegments" {
                inset_stroke(&mut p)?
            }
            *e = p;
        }
        _ => {}
    }
    for child in e.elements_mut() {
        convert_nodes(child)?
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
fn angle(e: &Element) -> f64 {
    e.attr("rot")
        .and_then(|r| r.split_once('R'))
        .and_then(|(_, angle)| angle.parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .unwrap_or(0.)
}
fn coord(e: &Element, k: &str) -> f64 {
    e.attr(k).and_then(mm_text_to_units).unwrap_or_default() as f64
}
fn place_labels(item: &mut Element, shape: &Element) {
    use super::number::units_to_mm_text;
    let rotation = angle(item);
    let (s, c) = rotation.to_radians().sin_cos();
    let mirror = item.attr("rot").is_some_and(|r| r.contains('M'));
    let sign = if mirror { -1. } else { 1. };
    item.set_attr("smashed", "yes");
    for t in shape.children_named("text") {
        let text = t.text();
        let Some(name) = text.strip_prefix('>') else {
            continue;
        };
        if !matches!(name, "NAME" | "VALUE")
            || item
                .children_named("attribute")
                .any(|v| v.attr("name") == Some(name))
        {
            continue;
        }
        let (x, y) = (coord(t, "x"), coord(t, "y"));
        let mut label = Element::new("attribute")
            .with_attr("name", name)
            .with_attr(
                "x",
                units_to_mm_text((coord(item, "x") + sign * (c * x - s * y)).round() as i32),
            )
            .with_attr(
                "y",
                units_to_mm_text((coord(item, "y") + s * x + c * y).round() as i32),
            );
        for (k, v) in &t.attrs {
            if matches!(k.as_str(), "x" | "y" | "rot") {
                continue;
            }
            if k == "layer"
                && mirror
                && let Ok(n @ 21..=42) = v.parse::<usize>()
            {
                label.set_attr(k, if n % 2 == 1 { n + 1 } else { n - 1 }.to_string());
            } else {
                label.set_attr(k, v)
            }
        }
        let own = t.attr("rot").unwrap_or("");
        let reflected = mirror ^ own.contains('M');
        let degrees = (angle(t)
            + if own.contains('M') {
                -rotation
            } else {
                rotation
            })
        .rem_euclid(360.);
        let spin = own.contains('S');
        if degrees != 0. || reflected || spin {
            label.set_attr(
                "rot",
                format!(
                    "{}{}R{degrees}",
                    if spin { "S" } else { "" },
                    if reflected { "M" } else { "" }
                ),
            );
        }
        item.children.push(Node::Element(label));
    }
}
fn legacy_labels(source: &Element, target: &mut Element) {
    let Some(libs) = source.child("libraries") else {
        return;
    };
    let mut packages = BTreeMap::new();
    let mut gates = BTreeMap::new();
    let mut parts = BTreeMap::new();
    for lib in libs.children_named("library") {
        let key = lib.attr("name");
        if let Some(list) = lib.child("packages") {
            for package in list.children_named("package") {
                packages.insert((key, package.attr("name")), package);
            }
        }
        if let (Some(symbols), Some(sets)) = (lib.child("symbols"), lib.child("devicesets")) {
            let symbols: BTreeMap<_, _> = symbols
                .children_named("symbol")
                .map(|v| (v.attr("name"), v))
                .collect();
            for set in sets.children_named("deviceset") {
                if let Some(list) = set.child("gates") {
                    for gate in list.children_named("gate") {
                        if let Some(&symbol) = symbols.get(&gate.attr("symbol")) {
                            gates.insert((key, set.attr("name"), gate.attr("name")), symbol);
                        }
                    }
                }
            }
        }
    }
    if let Some(list) = source.child("parts") {
        for part in list.children_named("part") {
            parts.insert(
                part.attr("name"),
                (part.attr("library"), part.attr("deviceset")),
            );
        }
    }
    if let Some(list) = target.child_mut("elements") {
        for item in list.elements_mut() {
            if item.attr("smashed") != Some("yes")
                && let Some(&pkg) = packages.get(&(item.attr("library"), item.attr("package")))
            {
                place_labels(item, pkg)
            }
        }
    }
    if let Some(sheets) = target.child_mut("sheets") {
        for sheet in sheets.elements_mut() {
            if let Some(list) = sheet.child_mut("instances") {
                for item in list.elements_mut() {
                    if item.attr("smashed") != Some("yes")
                        && let Some(&(lib, set)) = parts.get(&item.attr("part"))
                        && let Some(&symbol) = gates.get(&(lib, set, item.attr("gate")))
                    {
                        place_labels(item, symbol)
                    }
                }
            }
        }
    }
    if let Some(signals) = target.child_mut("signals") {
        for signal in signals.elements_mut() {
            for p in signal.elements_mut().filter(|v| v.name == "polygon") {
                if p.attr("spacing").is_none() {
                    p.set_attr("spacing", "1.27")
                }
                if p.attr("thermals").is_none() {
                    p.set_attr("thermals", "yes")
                }
            }
        }
    }
}
fn converted(src: &EagleFile, kind: DrawingKind) -> Result<XmlDocument, EcadError> {
    let mut doc = XmlDocument::new(src.doc.root.clone());
    doc.root.set_attr("version", "9.7.0");
    let d = doc
        .root
        .child_mut("drawing")
        .ok_or_else(|| EcadError::validation("missing drawing"))?;
    let legacy = src
        .version()
        .split('.')
        .next()
        .and_then(|v| v.parse::<u32>().ok())
        .is_some_and(|v| v < 8);
    if legacy
        && let Some(source) = src.board().or_else(|| src.schematic())
        && let Some(target) = d.child_mut(&source.name)
    {
        legacy_labels(source, target)
    }
    if kind == DrawingKind::Library
        && let Some(grid) = d.child_mut("grid")
    {
        for (k, v) in [
            ("distance", "0.1"),
            ("unitdist", "inch"),
            ("unit", "inch"),
            ("style", "lines"),
            ("multiple", "1"),
            ("display", "no"),
            ("altdistance", "0.01"),
            ("altunitdist", "inch"),
            ("altunit", "inch"),
        ] {
            grid.set_attr(k, v);
        }
    }
    if let Some(l) = d.child_mut("layers") {
        layers(l, legacy)
    }
    let table = d.child("board").map(drill_table);
    if let Some(settings) = d.child_mut("settings") {
        settings
            .children
            .retain(|n| !matches!(n,Node::Element(c) if c.attr("extendedlayers").is_some()));
        if legacy {
            for item in settings.elements_mut() {
                if item.attr("alwaysvectorfont").is_some() {
                    item.set_attr("alwaysvectorfont", "no")
                }
            }
            if !settings
                .elements()
                .any(|e| e.attr("keepoldvectorfont").is_some())
            {
                settings.children.push(Node::Element(
                    Element::new("setting").with_attr("keepoldvectorfont", "yes"),
                ));
            }
        }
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
        if legacy {
            rules.children.retain(|n|!matches!(n,Node::Element(e) if matches!(e.attr("name"),Some("checkGrid"|"checkFont"))));
            for (name, v) in [
                ("checkStop", "0"),
                ("checkValues", "0"),
                ("checkNames", "1"),
                ("checkWireStubs", "1"),
                ("checkPolygonWidth", "0"),
            ] {
                if !rules.elements().any(|p| p.attr("name") == Some(name)) {
                    let at = rules
                        .children
                        .iter()
                        .position(
                            |n| matches!(n,Node::Element(e) if e.attr("name")==Some("useDiameter")),
                        )
                        .unwrap_or(rules.children.len());
                    rules.children.insert(
                        at,
                        Node::Element(
                            Element::new("param")
                                .with_attr("name", name)
                                .with_attr("value", v),
                        ),
                    );
                }
            }
        }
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
    if let Some(board) = d.child_mut("board")
        && board.child("mfgpreviewcolors").is_none()
    {
        let mut colors = Element::new("mfgpreviewcolors");
        for (name, color) in [
            ("soldermaskcolor", "0xC8008000"),
            ("silkscreencolor", "0xFFFEFEFE"),
            ("backgroundcolor", "0xFF282828"),
            ("coppercolor", "0xFFFFBF00"),
            ("substratecolor", "0xFF786E46"),
        ] {
            colors = colors.with_child(
                Element::new("mfgpreviewcolor")
                    .with_attr("name", name)
                    .with_attr("color", color),
            );
        }
        let at = board
            .children
            .iter()
            .position(|n| matches!(n,Node::Element(e) if e.name=="errors"))
            .unwrap_or(board.children.len());
        board.children.insert(at, Node::Element(colors));
    }
    super::spline::write_as_wires(d);
    convert_nodes(d)?;
    super::canon::canonical(d, stop);
    let source = doc.root.child("compatibility").cloned();
    doc.root
        .children
        .retain(|n| !matches!(n, Node::Element(e) if e.name == "compatibility"));
    if let Some(notes) = super::canon::notes(&doc.root, source.as_ref()) {
        let at = doc
            .root
            .children
            .iter()
            .position(|n| matches!(n, Node::Element(e) if e.name == "drawing"))
            .map_or(doc.root.children.len(), |i| i + 1);
        doc.root.children.insert(at, Node::Element(notes));
    }
    Ok(doc)
}

#[cfg(test)]
mod tests {
    use super::*;
    fn drawing(body: &str) -> EagleFile {
        EagleFile::parse(&format!(
            r#"<eagle version="7.1.0"><drawing><settings/><layers/>{body}</drawing></eagle>"#
        ))
        .unwrap()
    }
    #[test]
    fn a_board_is_exported_with_its_splines_as_wires() {
        let file = drawing(
            r#"<board><plain><spline width="200" layer="21"><vertex x="80" y="3"/><vertex x="81" y="4"/><vertex x="82" y="3"/><vertex x="83" y="4"/></spline><text x="1" y="1" size="1" layer="25">T</text></plain></board>"#,
        );
        let doc = converted(&file, DrawingKind::Board).unwrap();
        let plain = doc.root.path(&["drawing", "board", "plain"]).unwrap();
        let wires: Vec<_> = plain.children_named("wire").collect();
        assert_eq!(wires.len(), 12);
        assert!(plain.child("spline").is_none());
        assert_eq!(plain.elements().last().unwrap().name, "text");
        assert_eq!(
            wires[0].attrs,
            [
                ("x1", "80"),
                ("y1", "3"),
                ("x2", "80.1875"),
                ("y2", "3.165040625"),
                ("width", "200"),
                ("layer", "20")
            ]
            .map(|(k, v)| (k.to_string(), v.to_string()))
        );
        // The file itself keeps its spline.
        assert!(file.board().unwrap().path(&["plain", "spline"]).is_some());
    }

    #[test]
    fn board_manager_defers_validation_and_exports_a_copy() {
        let file = drawing(
            r#"<board><designrules><param name="mlViaStopLimit" value="5mil"/><param name="maxErrors" value="30"/></designrules><signals><signal name="X"><via drill="0.81"/><via drill="0.127"/><via drill="-1"/></signal></signals></board>"#,
        );
        let manager = file.export_manager();
        assert!(manager.create_eagle_sch_export_options("x").is_none());
        let mut options = manager.create_eagle_brd_export_options("").unwrap();
        assert_eq!(manager.execute(&options).unwrap_err().code(), 2);
        options.output_path = std::env::temp_dir().join(format!(
            "exchange-{}-{}.brd",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        assert!(manager.execute(&options).unwrap());
        let out = EagleFile::load(&options.output_path).unwrap();
        std::fs::remove_file(&options.output_path).unwrap();
        assert_eq!(out.version(), "9.7.0");
        assert_eq!(file.version(), "7.1.0");
        let settings = out
            .drawing()
            .unwrap()
            .path(&["settings", "drillsymbolsettings"])
            .unwrap();
        assert!(
            settings
                .children_named("drill")
                .any(|n| n.attr("diameter") == Some("259200"))
        );
        // A via whose drill the reader did not take has drill 0, which is listed too,
        // before the larger drills.
        let extra: Vec<_> = settings
            .children_named("drill")
            .skip(17)
            .filter_map(|n| n.attr("diameter"))
            .collect();
        assert_eq!(extra, ["0", "40640", "259200"]);
        let vias: Vec<_> = out
            .board()
            .unwrap()
            .path(&["signals", "signal"])
            .unwrap()
            .children_named("via")
            .map(|v| v.attr("alwaysstop"))
            .collect();
        assert_eq!(vias, [Some("yes"), None, None]);
        assert!(!file.to_text("\n").contains("alwaysstop"));
    }
    #[test]
    fn library_attributes_and_stroke_centre() {
        let file = drawing(
            r#"<library><packages><package name="PAD"><polygonshape layer="39"><polygonoutlinesegments>
 <vertex x="0" y="0"/><vertex x="2" y="0"/><vertex x="2" y="1"/><vertex x="0" y="1"/><vertex x="0" y="0"/>
 </polygonoutlinesegments></polygonshape></package></packages>
 <atts><att name="PART"/><att name="SIZE"/></atts><att_values><att_value name="PART" value="C"/></att_values>
 <devicesets><deviceset name="A"><att_values><att_value name="SIZE" value="large"/></att_values>
 <devices><device name="Z"><att_sets><att_set name="X"><att_value name="SIZE" value="small"/></att_set></att_sets></device></devices>
 </deviceset></devicesets></library>"#,
        );
        let doc = converted(&file, DrawingKind::Library).unwrap();
        let poly = doc
            .root
            .path(&["drawing", "library", "packages", "package", "polygon"])
            .unwrap();
        let points: Vec<_> = poly
            .elements()
            .map(|p| (p.attr("x").unwrap(), p.attr("y").unwrap()))
            .collect();
        assert_eq!(
            points,
            [
                ("0.0762", "0.0762"),
                ("1.9238", "0.0762"),
                ("1.9238", "0.9238"),
                ("0.0762", "0.9238")
            ]
        );
        let attrs: Vec<_> = doc
            .root
            .descendants()
            .into_iter()
            .filter(|v| v.name == "attribute")
            .map(|v| v.attr("value"))
            .collect();
        assert_eq!(attrs, [Some("C"), Some("small")]);
    }
    #[test]
    fn legacy_schematic_labels_follow_the_gate() {
        let file = drawing(
            r#"<schematic><libraries><library name="L"><symbols><symbol name="S"><text x="1" y="2" size="1" layer="95">&gt;NAME</text></symbol></symbols>
 <devicesets><deviceset name="D"><gates><gate name="G" symbol="S"/></gates></deviceset></devicesets></library></libraries>
 <parts><part name="R" library="L" deviceset="D"/></parts><sheets><sheet><instances><instance part="R" gate="G" x="5" y="3" rot="MR90"/></instances></sheet></sheets></schematic>"#,
        );
        let doc = converted(&file, DrawingKind::Schematic).unwrap();
        let a = doc
            .root
            .path(&[
                "drawing",
                "schematic",
                "sheets",
                "sheet",
                "instances",
                "instance",
                "attribute",
            ])
            .unwrap();
        assert_eq!(
            (a.attr("x"), a.attr("y"), a.attr("rot")),
            (Some("7"), Some("4"), Some("MR90"))
        );
    }
}

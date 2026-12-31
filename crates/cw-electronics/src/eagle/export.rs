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
        let text = super::written(&doc, "\n");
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
fn layers(e: &mut Element, legacy: bool, extended_setting: bool) {
    // An extended-layer bottom (304) is written as layer 16, in place of any layer 16.
    let bottom = e
        .children_named("layer")
        .any(|l| l.attr("number") == Some("304"));
    let extended = extended_setting || bottom;
    if bottom {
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
type Xy = (i32, i32);

fn bad_polygon() -> EcadError {
    EcadError::validation("cannot represent polygon as a single stroked boundary")
}

fn units(v: &Element, k: &str) -> Result<i32, EcadError> {
    v.attr(k).and_then(mm_text_to_units).ok_or_else(bad_polygon)
}

/// A run of points made into a contour the way the outline engine stores one:
/// each point appended by [`crate::outline::push_point`], then closed.
fn contour(points: impl IntoIterator<Item = Xy>) -> Option<crate::outline::Contour> {
    let mut run = Vec::new();
    for q in points {
        crate::outline::push_point(&mut run, q);
    }
    crate::outline::finish(run)
}

fn path(points: impl IntoIterator<Item = Xy>) -> crate::clipper::Path {
    points
        .into_iter()
        .map(|(x, y)| crate::clipper::IntPoint::new(x.into(), y.into()))
        .collect()
}

fn xy(q: crate::clipper::IntPoint) -> Result<Xy, EcadError> {
    Ok((
        i32::try_from(q.x).map_err(|_| bad_polygon())?,
        i32::try_from(q.y).map_err(|_| bad_polygon())?,
    ))
}

/// The boundary a drawn polygon is stored as when it is read: its edges (a
/// curved edge as the points of its arc) are walked into one closed run, each
/// edge turned round when its far end lies nearer the run so far; the run is
/// turned counter-clockwise and grown outwards by half the pen width with
/// mitred corners, and the first contour of the simplified result is kept.
/// `None` when nothing is left.
fn read_outline(vs: &[(Xy, i32)], width: i32) -> Result<Option<Vec<Xy>>, EcadError> {
    use crate::clipper::{ClipperOffset, EndType, JoinType, PolyFillType};
    let mut run: Vec<Xy> = Vec::new();
    for (i, &(p, cu)) in vs.iter().enumerate() {
        let (q, _) = vs[(i + 1) % vs.len()];
        let mut edge: Vec<Xy> = if cu == 0 {
            vec![p, q]
        } else {
            super::cam::board_dxf::arc_points(p, q, cu)
                .into_iter()
                .map(xy)
                .collect::<Result<_, _>>()?
        };
        if let Some(&(lx, ly)) = run.last() {
            let d = |(x, y): Xy| {
                ((f64::from(ly) - f64::from(y)).powi(2) + (f64::from(lx) - f64::from(x)).powi(2))
                    .sqrt()
            };
            if d(edge[0]) > d(edge[edge.len() - 1]) {
                edge.reverse();
            }
        }
        for e in edge {
            if run.last() != Some(&e) {
                run.push(e);
            }
        }
    }
    if let (Some(&first), Some(&last)) = (run.first(), run.last())
        && first != last
    {
        run.push(first);
    }
    let mut ring = path(run);
    if !crate::clipper::orientation(&ring) {
        ring.reverse();
    }
    let mut off = ClipperOffset::new(2.0, 0.25);
    off.add_path(&ring, JoinType::Miter, EndType::ClosedPolygon);
    let grown = off
        .execute(f64::from(width) * 0.5)
        .map_err(|_| bad_polygon())?;
    let simple = crate::clipper::simplify_polygons(&grown, PolyFillType::NonZero)
        .map_err(|_| bad_polygon())?;
    let Some(first) = simple.into_iter().next() else {
        return Ok(None);
    };
    Ok(Some(first.into_iter().map(xy).collect::<Result<_, _>>()?))
}

/// The pen line a stored boundary is written as: every edge is stroked with a
/// round-ended line as wide as the pen, the strokes are merged, and of the
/// merged contours (largest area first) the second, the inner edge of the
/// stroke, is taken when there is more than one; it is written
/// counter-clockwise from its own first point.
fn inset(outline: &[Xy], width: i32) -> Result<Option<Vec<Xy>>, EcadError> {
    use crate::clipper::{ClipType, Clipper, PolyFillType, PolyType};
    let pen = 2 * (width / 2);
    let mut clip = Clipper::new(0);
    for (i, &a) in outline.iter().enumerate() {
        let b = outline[(i + 1) % outline.len()];
        let mut stroke = crate::outline::thick_line(a, b, pen, 0, 3, -4);
        if stroke.clockwise {
            stroke.points[1..].reverse();
        }
        let Some(c) = contour(stroke.points) else {
            continue;
        };
        let mut ring = path(c.points.iter().copied().chain(c.points.first().copied()));
        if !crate::clipper::orientation(&ring) {
            ring.reverse();
        }
        clip.add_path(&ring, PolyType::Subject, true)
            .map_err(|_| bad_polygon())?;
    }
    let merged = clip
        .execute(
            ClipType::Union,
            PolyFillType::NonZero,
            PolyFillType::NonZero,
        )
        .map_err(|_| bad_polygon())?
        .unwrap_or_default();
    let mut rings = Vec::new();
    for p in merged {
        if let Some(c) = contour(p.into_iter().map(xy).collect::<Result<Vec<_>, _>>()?) {
            rings.push(c);
        }
    }
    let area =
        |c: &crate::outline::Contour| crate::clipper::area(&path(c.points.iter().copied())).abs();
    crate::stdsort::sort_by(&mut rings, |a, b| area(a) > area(b));
    let pick = if rings.len() > 1 { 1 } else { 0 };
    let Some(mut c) = rings.into_iter().nth(pick) else {
        return Ok(None);
    };
    if c.clockwise {
        c.points[1..].reverse();
    }
    Ok(Some(c.points))
}

fn set_vertices(p: &mut Element, points: &[Xy]) {
    use super::number::units_to_mm_text;
    p.children.clear();
    for &(x, y) in points {
        p.children.push(Node::Element(
            Element::new("vertex")
                .with_attr("x", units_to_mm_text(x))
                .with_attr("y", units_to_mm_text(y)),
        ));
    }
}

/// A polygon (a signal pour or a drawn shape) is kept as the boundary it is read as and
/// written back as a pen line inside it. `false` when it does not survive.
fn shape(p: &mut Element) -> Result<bool, EcadError> {
    let width = p.attr("width").map_or(Ok(0), |_| units(p, "width"))?;
    let mut vs: Vec<(Xy, i32)> = Vec::new();
    for v in p.children_named("vertex") {
        let at = (units(v, "x")?, units(v, "y")?);
        let cu = v
            .attr("curve")
            .and_then(|c| c.parse::<f64>().ok())
            .map_or(0, |c| crate::outline::round(c * 1e6));
        vs.push((at, cu));
    }
    // An edge of no length that is not curved is dropped first.
    let n = vs.len();
    let kept: Vec<(Xy, i32)> = (0..n)
        .filter(|&i| vs[i].1 != 0 || vs[i].0 != vs[(i + 1) % n].0)
        .map(|i| vs[i])
        .collect();
    if kept.len() < 3 && !(kept.len() > 1 && kept.iter().any(|v| v.1 != 0)) {
        return Ok(false);
    }
    let Some(outline) = read_outline(&kept, width)? else {
        return Ok(false);
    };
    let Some(line) = inset(&outline, width)? else {
        return Ok(false);
    };
    set_vertices(p, &line);
    Ok(true)
}

/// Converts `e` in place; `false` when it is not written at all.
fn convert_nodes(e: &mut Element) -> Result<bool, EcadError> {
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
    // Signal pours and drawn shapes alike are read as a boundary.
    if e.name == "polygon" && !shape(e)? {
        return Ok(false);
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
                let width = units(&p, "width")?;
                let outline = p
                    .children_named("vertex")
                    .map(|v| Ok((units(v, "x")?, units(v, "y")?)))
                    .collect::<Result<Vec<_>, EcadError>>()?;
                if outline.len() < 3 {
                    return Err(bad_polygon());
                }
                let line = inset(&outline, width)?.ok_or_else(bad_polygon)?;
                set_vertices(&mut p, &line);
            }
            *e = p;
        }
        _ => {}
    }
    let mut err = None;
    e.children.retain_mut(|n| match n {
        Node::Element(c) if err.is_none() => match convert_nodes(c) {
            Ok(keep) => keep,
            Err(x) => {
                err = Some(x);
                true
            }
        },
        _ => true,
    });
    err.map_or(Ok(true), Err)
}
/// How many of [`RULE_ORDER`] are written ahead of the descriptions.
const RULES_FIRST: usize = 15;
/// The design-rule parameters in the order the writer emits them.
const RULE_ORDER: [&str; 72] = [
    "mdWireWire",
    "mdWirePad",
    "mdWireVia",
    "mdPadPad",
    "mdPadVia",
    "mdViaVia",
    "mdSmdPad",
    "mdSmdVia",
    "mdSmdSmd",
    "mdCopperDimension",
    "mdDrill",
    "msWidth",
    "msDrill",
    "dpMaxLengthDifference",
    "dpGapFactor",
    "layerSetup",
    "mtCopper",
    "mtIsolate",
    "mdViaViaSameLayer",
    "mnLayersViaInSmd",
    "mdSmdStop",
    "msMicroVia",
    "msBlindViaRatio",
    "rvPadTop",
    "rvPadInner",
    "rvPadBottom",
    "rvViaOuter",
    "rvViaInner",
    "rvMicroViaOuter",
    "rvMicroViaInner",
    "rlMinPadTop",
    "rlMaxPadTop",
    "rlMinPadInner",
    "rlMaxPadInner",
    "rlMinPadBottom",
    "rlMaxPadBottom",
    "rlMinViaOuter",
    "rlMaxViaOuter",
    "rlMinViaInner",
    "rlMaxViaInner",
    "rlMinMicroViaOuter",
    "rlMaxMicroViaOuter",
    "rlMinMicroViaInner",
    "rlMaxMicroViaInner",
    "psTop",
    "psBottom",
    "psFirst",
    "psElongationLong",
    "psElongationOffset",
    "mvStopFrame",
    "mvCreamFrame",
    "mlMinStopFrame",
    "mlMaxStopFrame",
    "mlMinCreamFrame",
    "mlMaxCreamFrame",
    "mlViaStopLimit",
    "srRoundness",
    "srMinRoundness",
    "srMaxRoundness",
    "slThermalIsolate",
    "slThermalsForVias",
    "checkAngle",
    "checkRestrict",
    "checkStop",
    "checkValues",
    "checkNames",
    "checkWireStubs",
    "checkPolygonWidth",
    "useDiameter",
    "removeAnnularRing",
    "flattenRefDes",
    "maxErrors",
];
/// A pass: its name, the pass it refers to, and the parameters it changes.
type Pass = (
    &'static str,
    Option<&'static str>,
    &'static [(&'static str, &'static str)],
);

/// The autorouter passes a board without its own setup is written with: the first
/// pass with every parameter, each later one with what it changes from the pass it
/// refers to.
const AUTOROUTER: &[Pass] = &[
    ("Default", None, &[]),
    ("Follow-me", Some("Default"), &[]),
    (
        "Busses",
        Some("Default"),
        &[
            ("cfNonPref", "4"),
            ("cfBusImpact", "4"),
            ("cfHugging", "0"),
            ("mnVias", "0"),
        ],
    ),
    ("Route", Some("Default"), &[]),
    (
        "Optimize1",
        Some("Default"),
        &[
            ("cfVia", "99"),
            ("cfExtdStep", "10"),
            ("cfHugging", "1"),
            ("mnExtdSteps", "1"),
            ("mnRipupLevel", "0"),
        ],
    ),
    (
        "Optimize2",
        Some("Optimize1"),
        &[
            ("cfNonPref", "0"),
            ("cfChangeDir", "6"),
            ("cfExtdStep", "0"),
            ("cfBonusStep", "2"),
            ("cfMalusStep", "2"),
            ("cfPadImpact", "2"),
            ("cfSmdImpact", "2"),
            ("cfHugging", "0"),
        ],
    ),
    (
        "Optimize3",
        Some("Optimize2"),
        &[
            ("cfChangeDir", "8"),
            ("cfPadImpact", "0"),
            ("cfSmdImpact", "0"),
        ],
    ),
    ("Optimize4", Some("Optimize3"), &[("cfChangeDir", "25")]),
];

/// The default autorouter setup, for the sixteen signal layers: any direction on the
/// outer layers and none on the inner ones, inner layers costing one more. With extended
/// layers the bottom is not layer 16, which is set up as an inner layer.
fn autorouter(extended: bool) -> Element {
    let outer = |l: usize| l == 1 || (l == 16 && !extended);
    let param = |name: String, value: &str| {
        Element::new("param")
            .with_attr("name", name)
            .with_attr("value", value)
    };
    let mut first = Element::new("pass").with_attr("name", "Default");
    for (k, v) in [
        ("RoutingGrid", "50mil"),
        ("AutoGrid", "1"),
        ("Efforts", "0"),
        ("TopRouterVariant", "1"),
        ("tpViaShape", "round"),
    ] {
        first = first.with_child(param(k.into(), v));
    }
    for l in 1..=16 {
        let v = if outer(l) { "a" } else { "0" };
        first = first.with_child(param(format!("PrefDir.{l}"), v));
    }
    for (k, v) in [
        ("cfVia", "8"),
        ("cfNonPref", "5"),
        ("cfChangeDir", "2"),
        ("cfOrthStep", "2"),
        ("cfDiagStep", "3"),
        ("cfExtdStep", "0"),
        ("cfBonusStep", "1"),
        ("cfMalusStep", "1"),
        ("cfPadImpact", "4"),
        ("cfSmdImpact", "4"),
        ("cfBusImpact", "0"),
        ("cfHugging", "3"),
        ("cfAvoid", "4"),
        ("cfPolygon", "10"),
    ] {
        first = first.with_child(param(k.into(), v));
    }
    for l in 1..=16 {
        let v = if outer(l) { "0" } else { "1" };
        first = first.with_child(param(format!("cfBase.{l}"), v));
    }
    for (k, v) in [
        ("mnVias", "20"),
        ("mnSegments", "9999"),
        ("mnExtdSteps", "9999"),
        ("mnRipupLevel", "10"),
        ("mnRipupSteps", "100"),
        ("mnRipupTotal", "100"),
    ] {
        first = first.with_child(param(k.into(), v));
    }
    let mut out = Element::new("autorouter").with_child(first);
    for (name, refer, changes) in &AUTOROUTER[1..] {
        let mut pass = Element::new("pass")
            .with_attr("name", *name)
            .with_attr("refer", refer.unwrap_or_default())
            .with_attr("active", "yes");
        for (k, v) in *changes {
            pass = pass.with_child(param((*k).into(), v));
        }
        // A pass is written open and closed even when it changes nothing.
        pass.open_close = true;
        out = out.with_child(pass);
    }
    out
}

fn drill_table(board: &Element) -> Element {
    let mut table = Element::new("drillsymbolsettings")
        .with_attr("symboldiameter", "650240")
        .with_attr("symbolwidth", "8128");
    let defaults: Vec<_> = (4..=21).filter(|v| *v != 19).map(|v| v * 16000).collect();
    let mut extra = BTreeSet::new();
    // Drills of the objects that are drilled; a net class's drill is a rule, not a hole.
    for e in board
        .descendants()
        .into_iter()
        .filter(|e| matches!(e.name.as_str(), "via" | "pad" | "hole"))
    {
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
/// A yes/no setting of the drawing as a reader takes it: each `setting` attribute of that
/// name in turn, matched exactly; a value other than `yes` or `no` leaves it as it was.
fn setting_flag(d: &Element, name: &str) -> bool {
    let mut on = false;
    for s in d
        .children_named("settings")
        .flat_map(|s| s.children_named("setting"))
    {
        for (k, v) in &s.attrs {
            if k == name {
                match v.as_str() {
                    "yes" => on = true,
                    "no" => on = false,
                    _ => {}
                }
            }
        }
    }
    on
}

/// Whether a file version (`major.minor...`) comes before `(major, minor)`.
fn before(version: &str, (major, minor): (u32, u32)) -> bool {
    let mut parts = version
        .split('.')
        .map(|p| p.trim().parse::<u32>().unwrap_or(0));
    let v = (parts.next().unwrap_or(0), parts.next().unwrap_or(0));
    v < (major, minor)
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
    let extended = setting_flag(d, "extendedlayers");
    if let Some(l) = d.child_mut("layers") {
        layers(l, legacy, extended)
    }
    let table = d.child("board").map(drill_table);
    // The settings are written from the drawing's own: the vector font and text direction
    // the program holds, the old vector font kept when the file asked for it or predates
    // 8.3; nothing else the file set is written back.
    let keep_old = setting_flag(d, "keepoldvectorfont") || before(src.version(), (8, 3));
    if d.child("settings").is_none() {
        let at = d
            .children
            .iter()
            .position(|n| matches!(n, Node::Element(_)))
            .unwrap_or(d.children.len());
        d.children
            .insert(at, Node::Element(Element::new("settings")));
    }
    if let Some(settings) = d.child_mut("settings") {
        settings
            .children
            .retain(|n| !matches!(n, Node::Element(c) if c.name == "setting"));
        let mut written = vec![("alwaysvectorfont", "no")];
        if keep_old {
            written.push(("keepoldvectorfont", "yes"));
        }
        written.push(("verticaltext", "up"));
        for (i, (k, v)) in written.into_iter().enumerate() {
            settings
                .children
                .insert(i, Node::Element(Element::new("setting").with_attr(k, v)));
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
        // The rules are written in one fixed order, and only those the writer knows.
        let rank = |n: &Node| match n {
            Node::Element(p) if p.name == "param" => p
                .attr("name")
                .and_then(|k| RULE_ORDER.iter().position(|o| *o == k)),
            _ => Some(usize::MAX),
        };
        rules.children.retain(|n| rank(n).is_some());
        let mut params: Vec<Node> = Vec::new();
        let mut rest: Vec<Node> = Vec::new();
        for n in rules.children.drain(..) {
            if rank(&n) == Some(usize::MAX) {
                rest.push(n);
            } else {
                params.push(n);
            }
        }
        params.sort_by_key(|n| rank(n));
        // The clearance and size rules come before the descriptions, the rest after.
        let after = params.split_off(params.partition_point(|n| rank(n) < Some(RULES_FIRST)));
        rules.children = params;
        rules.children.extend(rest);
        rules.children.extend(after);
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
    if kind == DrawingKind::Board
        && let Some(board) = d.child_mut("board")
        && board.child("autorouter").is_none()
    {
        let at = board
            .children
            .iter()
            .position(|n| matches!(n, Node::Element(e) if e.name == "designrules"))
            .map(|i| i + 1)
            .or_else(|| {
                board.children.iter().position(|n| {
                    matches!(n, Node::Element(e) if matches!(e.name.as_str(),
                        "elements" | "signals" | "mfgpreviewcolors" | "errors"))
                })
            })
            .unwrap_or(board.children.len());
        board
            .children
            .insert(at, Node::Element(autorouter(extended)));
    }
    super::spline::write_as_wires(d);
    // Opening a board pours its polygons, and the signals poured have their airwires
    // worked out again.
    if kind == DrawingKind::Board
        && let Some(board) = d.child_mut("board")
    {
        super::ratsnest::update(&src.doc, board);
    }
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
            r#"<board><designrules><param name="mlViaStopLimit" value="5mil"/><param name="maxErrors" value="30"/></designrules><classes><class number="0" name="default" width="0" drill="0.5"/></classes><signals><signal name="X"><via drill="0.81"/><via drill="0.127"/><via drill="-1"/></signal></signals></board>"#,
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
        // before the larger drills. A net class's drill is not listed.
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
    fn vertices(p: &Element) -> Vec<(&str, &str)> {
        p.elements()
            .map(|v| (v.attr("x").unwrap(), v.attr("y").unwrap()))
            .collect()
    }
    #[test]
    fn a_drawn_polygon_is_grown_by_half_its_pen_and_written_as_the_pen_line_inside() {
        let file = drawing(
            r#"<library><packages><package name="P"><polygon width="0.1016" layer="51">
 <vertex x="-1.149996875" y="-0.800003125"/><vertex x="-0.85" y="-1.1"/><vertex x="-0.85" y="1.1"/>
 <vertex x="-1.149996875" y="0.800003125"/><vertex x="-1.35" y="0.299996875"/><vertex x="-1.35" y="-0.299996875"/>
 </polygon><polygon width="0.2032" layer="21"><vertex x="-2.15" y="2.1"/>
 <vertex x="-2.15" y="-2.1" curve="-41.039434"/><vertex x="-3" y="0.1" curve="-41.67409"/>
 </polygon><polygon width="0.1" layer="21"><vertex x="0" y="0"/><vertex x="1" y="0"/><vertex x="1" y="0"/></polygon>
 </package></packages></library>"#,
        );
        let doc = converted(&file, DrawingKind::Library).unwrap();
        let package = doc
            .root
            .path(&["drawing", "library", "packages", "package"])
            .unwrap();
        let polys: Vec<_> = package.children_named("polygon").collect();
        // Two distinct points are no polygon.
        assert_eq!(polys.len(), 2);
        assert_eq!(
            vertices(polys[0]),
            [
                ("-1.14999375", "-0.80000625"),
                ("-0.85", "-1.1"),
                ("-0.85", "1.1"),
                ("-1.14999375", "0.80000625"),
                ("-1.35", "0.29999375"),
                ("-1.35", "-0.29999375"),
            ]
        );
        assert_eq!(
            vertices(polys[1]),
            [
                ("-2.4434", "-1.718196875"),
                ("-2.150003125", "-2.1"),
                ("-2.15", "-2.1"),
                ("-2.15", "2.1"),
                ("-2.43356875", "1.75838125"),
                ("-2.6646125", "1.379275"),
                ("-2.8382625", "0.9706875"),
                ("-2.950853125", "0.5412375"),
                ("-3.000003125", "0.099996875"),
                ("-2.960471875", "-0.3798875"),
                ("-2.85283125", "-0.84924375"),
                ("-2.679290625", "-1.29839375"),
            ]
        );
    }
    #[test]
    fn a_signal_pour_is_read_and_written_as_a_boundary_too() {
        let file = drawing(
            r#"<board><signals><signal name="S"><polygon width="0.2032" layer="16" spacing="0.6096" isolate="0.3556" rank="2">
 <vertex x="0.635" y="52.705"/><vertex x="101.6" y="52.705"/><vertex x="102.235" y="52.07"/>
 <vertex x="102.235" y="0.635"/><vertex x="1.27" y="0.635"/><vertex x="0.635" y="1.27"/>
 <vertex x="0.635" y="29.845"/><vertex x="10.795" y="29.845"/><vertex x="10.795" y="46.355"/>
 <vertex x="0.635" y="46.355"/></polygon></signal></signals></board>"#,
        );
        let doc = converted(&file, DrawingKind::Board).unwrap();
        let poly = doc
            .root
            .path(&["drawing", "board", "signals", "signal", "polygon"])
            .unwrap();
        assert_eq!(
            vertices(poly),
            [
                ("10.77953125", "29.889046875"),
                ("10.750953125", "29.86046875"),
                ("10.713609375", "29.845"),
                ("0.635", "29.845"),
                ("0.635", "1.27"),
                ("1.27", "0.635"),
                ("102.235", "0.635"),
                ("102.235", "52.07"),
                ("101.6", "52.705"),
                ("0.635", "52.705"),
                ("0.635", "46.355"),
                ("10.713609375", "46.355"),
                ("10.750953125", "46.33953125"),
                ("10.77953125", "46.310953125"),
                ("10.795", "46.273609375"),
                ("10.795", "29.926390625"),
            ]
        );
    }
    #[test]
    fn design_rules_are_written_in_the_writer_order() {
        let file = drawing(
            r#"<board><designrules name="R"><param name="layerSetup" value="(1*16)"/><param name="checkGrid" value="0"/>
 <param name="mdWireWire" value="8mil"/><description language="en">D</description><param name="maxErrors" value="50"/>
 <param name="dpGapFactor" value="2.5"/><param name="useDiameter" value="13"/></designrules></board>"#,
        );
        let doc = converted(&file, DrawingKind::Board).unwrap();
        let rules = doc.root.path(&["drawing", "board", "designrules"]).unwrap();
        let names: Vec<_> = rules
            .elements()
            .map(|e| e.attr("name").unwrap_or(e.name.as_str()))
            .collect();
        assert_eq!(
            names,
            [
                "mdWireWire",
                "dpGapFactor",
                "description",
                "layerSetup",
                "checkStop",
                "checkValues",
                "checkNames",
                "checkWireStubs",
                "checkPolygonWidth",
                "useDiameter",
                "flattenRefDes",
                "maxErrors",
            ]
        );
    }
    #[test]
    fn a_board_without_an_autorouter_setup_gets_the_default_one_after_its_rules() {
        let file = drawing(
            r#"<board><plain/><designrules name="R"><param name="maxErrors" value="50"/></designrules><elements/><signals/></board>"#,
        );
        let doc = converted(&file, DrawingKind::Board).unwrap();
        let board = doc.root.path(&["drawing", "board"]).unwrap();
        let names: Vec<_> = board.elements().map(|e| e.name.as_str()).collect();
        assert_eq!(
            names[..4],
            ["plain", "designrules", "autorouter", "elements"]
        );
        let router = board.child("autorouter").unwrap();
        let passes: Vec<_> = router
            .elements()
            .map(|p| {
                (
                    p.attr("name").unwrap(),
                    p.attr("refer").unwrap_or(""),
                    p.elements().count(),
                )
            })
            .collect();
        assert_eq!(
            passes,
            [
                ("Default", "", 57),
                ("Follow-me", "Default", 0),
                ("Busses", "Default", 4),
                ("Route", "Default", 0),
                ("Optimize1", "Default", 5),
                ("Optimize2", "Optimize1", 8),
                ("Optimize3", "Optimize2", 3),
                ("Optimize4", "Optimize3", 1),
            ]
        );
        let first = router.child("pass").unwrap();
        let value = |k: &str| {
            first
                .children_named("param")
                .find(|p| p.attr("name") == Some(k))
                .and_then(|p| p.attr("value"))
        };
        assert_eq!(value("RoutingGrid"), Some("50mil"));
        assert_eq!(value("PrefDir.1"), Some("a"));
        assert_eq!(value("PrefDir.8"), Some("0"));
        assert_eq!(value("cfBase.16"), Some("0"));
        assert_eq!(value("cfBase.2"), Some("1"));
        assert!(router.elements().nth(1).unwrap().open_close);

        // A board with its own setup keeps it.
        let file = drawing(
            r#"<board><designrules name="R"/><autorouter><pass name="Default"><param name="cfVia" value="3"/></pass></autorouter></board>"#,
        );
        let doc = converted(&file, DrawingKind::Board).unwrap();
        let router = doc.root.path(&["drawing", "board", "autorouter"]).unwrap();
        assert_eq!(router.elements().count(), 1);
    }

    #[test]
    fn settings_are_written_from_what_the_reader_kept() {
        let settings = |version: &str, settings: &str| {
            let file = EagleFile::parse(&format!(
                r#"<eagle version="{version}"><drawing>{settings}<layers><layer number="16" name="Bottom" color="1" fill="1" visible="yes" active="yes"/></layers><board/></drawing></eagle>"#
            ))
            .unwrap();
            let doc = converted(&file, DrawingKind::Board).unwrap();
            let d = doc.root.child("drawing").unwrap();
            let names: Vec<String> = d
                .child("settings")
                .unwrap()
                .elements()
                .map(|e| match e.attrs.first() {
                    Some((k, v)) if e.name == "setting" => format!("{k}={v}"),
                    _ => e.name.clone(),
                })
                .collect();
            let layers: Vec<&str> = d
                .path(&["layers"])
                .unwrap()
                .elements()
                .filter_map(|l| l.attr("number"))
                .collect();
            let pref16 = d
                .path(&["board", "autorouter", "pass"])
                .unwrap()
                .children_named("param")
                .find(|p| p.attr("name") == Some("PrefDir.16"))
                .and_then(|p| p.attr("value"))
                .map(str::to_owned);
            (names, layers.join(","), pref16.unwrap())
        };
        let plain = |keep: bool| {
            let mut s = vec!["alwaysvectorfont=no".to_string()];
            if keep {
                s.push("keepoldvectorfont=yes".into());
            }
            s.push("verticaltext=up".into());
            s.push("drillsymbolsettings".into());
            s
        };
        // the vector font and text direction are the program's; repeated, multi-valued,
        // invalid and unknown settings are not written back
        for s in [
            r#"<settings><setting alwaysvectorfont="yes"/><setting alwaysvectorfont="no"/><setting verticaltext="up"/><setting verticaltext="down"/></settings>"#,
            r#"<settings><setting alwaysvectorfont="yes" verticaltext="down"/><setting keepoldvectorfont="no"/></settings>"#,
            r#"<settings><setting alwaysvectorfont="maybe"/><setting keepoldvectorfont="maybe"/></settings>"#,
            r#"<settings><setting violationmode="no"/><setting unknownsetting="x"/></settings>"#,
            r#"<settings/>"#,
            "",
        ] {
            assert_eq!(settings("9.7.0", s).0, plain(false), "{s}");
        }
        // the last valid value counts, matched exactly
        let keep = r#"<settings><setting keepoldvectorfont="no"/><setting keepoldvectorfont="yes"/><setting keepoldvectorfont="YES"/></settings>"#;
        assert_eq!(settings("9.7.0", keep).0, plain(true));
        let dropped = r#"<settings><setting keepoldvectorfont="yes"/><setting keepoldvectorfont="no"/></settings>"#;
        assert_eq!(settings("9.7.0", dropped).0, plain(false));
        // a file before 8.3 keeps the old vector font whatever it set
        assert_eq!(settings("8.2.9", dropped).0, plain(true));
        assert_eq!(settings("8.3.0", dropped).0, plain(false));
        // extended layers: not written back, but layer 16 is no longer the bottom
        let (s, layers, pref16) = settings(
            "9.7.0",
            r#"<settings><setting extendedlayers="yes"/></settings>"#,
        );
        assert_eq!(s, plain(false));
        assert_eq!(layers, "16,255");
        assert_eq!(pref16, "0");
        let (_, layers, pref16) = settings(
            "9.7.0",
            r#"<settings><setting extendedlayers="yes"/><setting extendedlayers="Yes"/><setting extendedlayers="no"/></settings>"#,
        );
        assert_eq!((layers.as_str(), pref16.as_str()), ("16", "a"));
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

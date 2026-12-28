//! Place sheet graphics and electrical paths on their owning layer or net.
use super::*;
use cw_electronics::eagle::{
    number::{mm_text_to_units, units_to_mm_text},
    route::{Options, Via},
};
#[derive(Clone, Copy, Default, PartialEq)]
pub(super) enum Tool {
    #[default]
    Pan,
    Line,
    Rectangle,
    Circle,
    Text,
    Drill,
    Via,
    Pad,
    Pin,
    Trace,
    Net,
    Port,
}
impl Tool {
    fn label(self) -> &'static str {
        match self {
            Self::Pan => "Pan",
            Self::Line => "Line",
            Self::Rectangle => "Rectangle",
            Self::Circle => "Circle",
            Self::Text => "Text",
            Self::Drill => "Hole",
            Self::Via => "Via",
            Self::Pad => "Pad",
            Self::Pin => "Pin",
            Self::Trace => "Route",
            Self::Net => "Net",
            Self::Port => "Junction",
        }
    }
    fn pair(self) -> bool {
        matches!(
            self,
            Self::Line | Self::Rectangle | Self::Circle | Self::Trace | Self::Net
        )
    }
}
#[derive(Clone)]
pub(super) struct OptionsBar {
    tool: Tool,
    begin: Option<Point>,
    grid: f64,
    width: f64,
    hole: f64,
    layer: usize,
    pub(super) name: String,
    note: String,
    item: String,
    clearance: f64,
}
impl Default for OptionsBar {
    fn default() -> Self {
        Self::new(DrawingKind::Board)
    }
}
impl OptionsBar {
    pub fn new(kind: DrawingKind) -> Self {
        let sch = kind == DrawingKind::Schematic;
        Self {
            tool: Tool::Pan,
            begin: None,
            grid: if sch { 2.54 } else { 0.5 },
            width: if sch { 0.1524 } else { 0.25 },
            hole: 0.8,
            layer: if sch { 97 } else { 20 },
            name: String::new(),
            note: String::new(),
            item: String::new(),
            clearance: 0.2,
        }
    }
    pub fn cancel(&mut self) {
        self.begin = None;
        self.tool = Tool::Pan;
    }
    fn snapped(&self, (x, y): Point) -> Point {
        let step = self.grid.max(0.0001);
        ((x / step).round() * step, (y / step).round() * step)
    }
}
fn append(owner: &mut Element, tag: &str) -> usize {
    owner.children.push(Node::Element(Element::new(tag)));
    owner.children.len() - 1
}
pub(super) fn container<'a>(owner: &'a mut Element, tag: &str) -> AppResult<&'a mut Element> {
    if owner.child(tag).is_none() {
        append(owner, tag);
    }
    owner
        .child_mut(tag)
        .ok_or_else(|| AppError::failed("missing geometry owner"))
}
pub(super) fn group<'a>(
    owner: &'a mut Element,
    tag: &str,
    name: &str,
) -> AppResult<&'a mut Element> {
    if name.is_empty() {
        return Err(AppError::bad_call("enter a net or signal name"));
    }
    if !owner
        .children_named(tag)
        .any(|n| n.attr("name") == Some(name))
    {
        owner.children.push(Node::Element(
            Element::new(tag)
                .with_attr("name", name)
                .with_attr("class", "0"),
        ));
    }
    owner
        .elements_mut()
        .find(|n| n.name == tag && n.attr("name") == Some(name))
        .ok_or_else(|| AppError::failed("missing signal"))
}
pub(super) fn target(file: &mut EagleFile, page: usize) -> AppResult<&mut Element> {
    let wanted = file.kind();
    let root = file
        .drawing_mut()
        .ok_or_else(|| AppError::bad_call("missing electronics document"))?;
    let mut index = 0;
    for drawing in root.elements_mut() {
        match (wanted, drawing.name.as_str()) {
            (Some(DrawingKind::Board), "board") => return Ok(drawing),
            (Some(DrawingKind::Schematic), "schematic") => {
                for scope in drawing.elements_mut() {
                    match scope.name.as_str() {
                        "sheets" => {
                            for sheet in scope.elements_mut().filter(|e| e.name == "sheet") {
                                if index == page {
                                    return Ok(sheet);
                                }
                                index += 1;
                            }
                        }
                        "modules" => {
                            for module in scope.elements_mut() {
                                if let Some(sheets) = module.child_mut("sheets") {
                                    for sheet in sheets.elements_mut().filter(|e| e.name == "sheet")
                                    {
                                        if index == page {
                                            return Ok(sheet);
                                        }
                                        index += 1;
                                    }
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
            (Some(DrawingKind::Library), "library") => {
                for folder in ["packages", "symbols"] {
                    if let Some(list) = drawing.child(folder) {
                        let size = list.elements().count();
                        if index + size > page {
                            return drawing
                                .child_mut(folder)
                                .and_then(|p| p.elements_mut().nth(page - index))
                                .ok_or_else(|| AppError::bad_call("select a package or symbol"));
                        }
                        index += size;
                    }
                }
            }
            _ => {}
        }
    }
    Err(AppError::bad_call("select a sheet, package or symbol"))
}

pub(super) fn fmt(n: f64) -> AppResult<String> {
    if !n.is_finite() {
        return Err(AppError::bad_call("invalid coordinate"));
    }
    mm_text_to_units(&n.to_string())
        .map(units_to_mm_text)
        .ok_or_else(|| AppError::bad_call("coordinate is outside the editor range"))
}
pub(super) fn xy(e: Element, (x, y): Point) -> AppResult<Element> {
    Ok(e.with_attr("x", fmt(x)?).with_attr("y", fmt(y)?))
}
fn wire(a: Point, b: Point, width: f64, layer: usize) -> AppResult<Element> {
    Ok(Element::new("wire")
        .with_attr("x1", fmt(a.0)?)
        .with_attr("y1", fmt(a.1)?)
        .with_attr("x2", fmt(b.0)?)
        .with_attr("y2", fmt(b.1)?)
        .with_attr("width", fmt(width)?)
        .with_attr("layer", layer.to_string()))
}

fn place(file: &mut EagleFile, page: usize, mode: &OptionsBar, at: Point) -> AppResult<()> {
    let page = target(file, page)?;
    let tool = mode.tool;
    let start = mode.begin.unwrap_or(at);
    let name = mode.name.trim();
    let layer = mode.layer;
    let length = (start.0 - at.0).hypot(start.1 - at.1);
    if tool.pair() && length < 1e-6 {
        return Err(AppError::bad_call("pick a different end point"));
    }
    let width = mode.width;
    let add = |to: &mut Element, child: Element| to.children.push(Node::Element(child));
    if matches!(tool, Tool::Pin | Tool::Pad) {
        if name.is_empty() || page.elements().any(|p| p.attr("name") == Some(name)) {
            return Err(AppError::bad_call("enter a unique pin or pad number"));
        }
        let pin = if tool == Tool::Pad {
            Element::new("pad").with_attr("drill", fmt(mode.hole)?)
        } else {
            Element::new("pin").with_attr("length", "short")
        };
        add(page, xy(pin.with_attr("name", name), at)?);
        return Ok(());
    }
    if matches!(tool, Tool::Net | Tool::Port) {
        let net = group(container(page, "nets")?, "net", name)?;
        let node = if tool == Tool::Net {
            wire(start, at, width, 91)?
        } else {
            xy(Element::new("junction"), at)?
        };
        let coordinate = |v: Point| {
            Ok::<_, AppError>((mm_text_to_units(&fmt(v.0)?), mm_text_to_units(&fmt(v.1)?)))
        };
        let endpoints = [coordinate(start)?, coordinate(at)?];
        let at_point = |s: &Element| {
            s.elements().any(|n| {
                let same = |x: &str, y: &str| {
                    let pair = (
                        n.attr(x).and_then(mm_text_to_units),
                        n.attr(y).and_then(mm_text_to_units),
                    );
                    endpoints.contains(&pair)
                };
                n.name == "wire" && (same("x1", "y1") || same("x2", "y2"))
                    || n.name == "junction" && same("x", "y")
            })
        };
        let mut hits = net
            .children
            .iter()
            .enumerate()
            .filter_map(|(index, n)| match n {
                Node::Element(e) if e.name == "segment" && at_point(e) => Some(index),
                _ => None,
            })
            .collect::<Vec<_>>();
        if hits.is_empty() && tool == Tool::Port {
            return Err(AppError::bad_call("place the junction at a net endpoint"));
        }
        let first = hits
            .first()
            .copied()
            .unwrap_or_else(|| append(net, "segment"));
        let mut joined = Vec::new();
        while let Some(index) = hits.pop().filter(|&index| index != first) {
            if let Node::Element(s) = net.children.remove(index) {
                joined.extend(s.children);
            }
        }
        if let Node::Element(segment) = &mut net.children[first] {
            segment.children.extend(joined);
            add(segment, node);
        }
        return Ok(());
    }
    if matches!(tool, Tool::Trace | Tool::Via) {
        let signal = group(container(page, "signals")?, "signal", name)?;
        if tool == Tool::Trace {
            if !(1..=16).contains(&layer) {
                return Err(AppError::bad_call("choose a copper layer"));
            }
            add(signal, wire(start, at, width, layer)?);
        } else {
            add(
                signal,
                xy(Element::new("via"), at)?
                    .with_attr("extent", "1-16")
                    .with_attr("drill", fmt(mode.hole)?),
            );
        }
        return Ok(());
    }
    let plain = if matches!(page.name.as_str(), "board" | "sheet") {
        container(page, "plain")?
    } else {
        page
    };
    let l = layer.to_string();
    match tool {
        Tool::Line => add(plain, wire(start, at, width, layer)?),
        Tool::Circle => add(
            plain,
            xy(Element::new("circle"), start)?
                .with_attr("radius", fmt(length)?)
                .with_attr("width", fmt(width)?)
                .with_attr("layer", l),
        ),
        Tool::Rectangle => {
            let (x, y) = start;
            if (x - at.0).abs() < 1e-6 || (y - at.1).abs() < 1e-6 {
                return Err(AppError::bad_call("choose opposite corners"));
            }
            for p in [start, (at.0, y), at, (x, at.1), start].windows(2) {
                add(plain, wire(p[0], p[1], width, layer)?);
            }
        }
        Tool::Text => {
            if mode.note.trim().is_empty() {
                return Err(AppError::bad_call("enter the text first"));
            }
            add(
                plain,
                xy(Element::new("text"), at)?
                    .with_attr("size", "1.27")
                    .with_attr("layer", l)
                    .with_text(mode.note.clone()),
            );
        }
        Tool::Drill => add(
            plain,
            xy(Element::new("hole"), at)?.with_attr("drill", fmt(mode.hole)?),
        ),
        _ => return Err(AppError::bad_call("choose a drawing command")),
    }
    Ok(())
}

impl Product {
    #[cfg(test)]
    pub(super) fn put(&mut self, point: Point) -> AppResult<()> {
        let snapped = self.cursor_point(point, self.ui.params.grid * 0.45);
        self.place_at(snapped)
    }
    fn cursor_point(&mut self, point: Point, tolerance: f64) -> Point {
        let mode = &self.ui.params;
        if matches!(mode.tool, Tool::Net | Tool::Trace) {
            self.ui
                .browser
                .refresh(&self.file, self.sheet, self.revision);
            if let Some(pin) = self.ui.browser.snap_contact(point, tolerance) {
                return pin;
            }
        }
        mode.snapped(point)
    }
    fn place_at(&mut self, snapped: Point) -> AppResult<()> {
        let mode = &mut self.ui.params;
        if mode.tool.pair() && mode.begin.is_none() {
            mode.begin = Some(snapped);
            return Ok(());
        }
        let state = mode.clone();
        let sheet = self.sheet;
        let mut contacts = Vec::new();
        if matches!(state.tool, Tool::Net | Tool::Trace) {
            self.ui.browser.refresh(&self.file, sheet, self.revision);
            for point in state.begin.into_iter().chain([snapped]) {
                if let Some(contact) = self.ui.browser.endpoint(point) {
                    contacts.push(contact);
                }
            }
        }
        self.edit(state.tool.label(), |doc| {
            place(doc, sheet, &state, snapped)?;
            for contact in contacts {
                contact.attach(doc, sheet, state.name.trim(), true)?;
            }
            Ok(())
        })?;
        self.ui.params.begin = match state.tool {
            Tool::Line | Tool::Trace | Tool::Net => Some(snapped),
            _ => None,
        };
        Ok(())
    }

    fn new_page(&mut self, tag: &str, name: &str) -> AppResult<()> {
        let index = self.edit("Add page", |f| {
            let drawing = f
                .drawing_mut()
                .ok_or_else(|| AppError::bad_call("open a document"))?;
            let (root, list, groups) = match tag {
                "sheet" => (
                    "schematic",
                    "sheets",
                    vec!["plain", "instances", "busses", "nets"],
                ),
                "package" => ("library", "packages", Vec::new()),
                "symbol" => ("library", "symbols", Vec::new()),
                _ => return Err(AppError::bad_call("unknown drawing type")),
            };
            let parent = drawing
                .child_mut(root)
                .ok_or_else(|| AppError::bad_call("wrong document kind"))?;
            let prior = if tag == "symbol" {
                parent.child("packages").map_or(0, |l| l.elements().count())
            } else {
                0
            };
            let folder = container(parent, list)?;
            let mut node = Element::new(tag);
            if tag != "sheet" {
                if name.is_empty() || folder.elements().any(|e| e.attr("name") == Some(name)) {
                    return Err(AppError::bad_call("enter a unique name"));
                }
                node = node.with_attr("name", name);
            }
            for group in groups {
                node = node.with_child(Element::new(group));
            }
            let index = folder.elements().count() + prior;
            folder.children.push(Node::Element(node));
            Ok(index)
        })?;
        self.change_sheet(index);
        self.ui.params.cancel();
        self.ui.params.layer = if tag == "symbol" {
            94
        } else if tag == "sheet" {
            97
        } else {
            21
        };
        Ok(())
    }

    pub(super) fn route(&mut self) -> AppResult<usize> {
        let mode = &self.ui.params;
        let opt = Options {
            width: mode.width,
            clearance: mode.clearance,
            grid: mode.grid,
            via: Some(Via {
                drill: mode.hole,
                diameter: mode.hole + 2. * mode.width,
            }),
        };
        let signal = mode.name.trim().to_string();
        self.edit("Quick route", |file| {
            file.quick_route_signal(&signal, opt)
                .map_err(|e| AppError::bad_call(e.to_string()))
        })
    }

    pub(super) fn switch_tool(&mut self, tool: Tool) {
        self.ui.browser.cancel();
        let state = &mut self.ui.params;
        state.tool = tool;
        state.begin = None;
        if tool == Tool::Trace && !(1..=16).contains(&state.layer) {
            state.layer = 1;
        }
        if tool == Tool::Net {
            state.layer = 91;
        }
        if tool == Tool::Line && state.layer == 91 {
            state.layer = 97;
        }
    }

    fn toolbar(&mut self, ui: &mut Ui) -> AppResult<()> {
        let mut new_page = None;
        let mut route = false;
        let mut choice = None;
        let page = self
            .file
            .pages()
            .get(self.sheet)
            .map(|p| p.element.name.as_str());
        ui.horizontal_wrapped(|ui| {
            match self.kind {
                DrawingKind::Schematic => {
                    if ui.button("New sheet").clicked() {
                        new_page = Some("sheet");
                    }
                }
                DrawingKind::Library => {
                    ui.add(
                        egui::TextEdit::singleline(&mut self.ui.params.item)
                            .desired_width(92.)
                            .hint_text("Name"),
                    );
                    for command in ["package", "symbol"] {
                        if ui.button(format!("New {command}")).clicked() {
                            new_page = Some(command);
                        }
                    }
                }
                _ => {}
            }
            let mut tools = vec![
                Tool::Pan,
                Tool::Line,
                Tool::Rectangle,
                Tool::Circle,
                Tool::Text,
            ];
            match page {
                Some("board") => tools.extend([Tool::Drill, Tool::Trace, Tool::Via]),
                Some("sheet") => tools.extend([Tool::Net, Tool::Port]),
                Some("symbol") => tools.push(Tool::Pin),
                Some("package") => tools.extend([Tool::Pad, Tool::Drill]),
                _ => return,
            }
            let mode = &mut self.ui.params;
            for tool in tools {
                if ui
                    .selectable_label(mode.tool == tool, tool.label())
                    .clicked()
                {
                    choice = Some(tool);
                }
            }
        });
        if let Some(tag) = new_page {
            self.new_page(tag, self.ui.params.item.trim().to_owned().as_str())?;
        }
        if let Some(tool) = choice {
            self.switch_tool(tool);
        }
        ui.horizontal_wrapped(|ui| {
            let mode = &mut self.ui.params;
            ui.label("Grid");
            ui.add(
                egui::DragValue::new(&mut mode.grid)
                    .speed(0.01)
                    .range(0.001..=100.)
                    .suffix(" mm"),
            );
            if matches!(
                mode.tool,
                Tool::Line | Tool::Rectangle | Tool::Circle | Tool::Text | Tool::Trace
            ) {
                let current = mode.layer;
                egui::ComboBox::from_id_salt("active-layer")
                    .selected_text(format!("Layer {current}"))
                    .show_ui(ui, |ui| {
                        for entry in self.file.layers() {
                            if let Some(n) =
                                entry.attr("number").and_then(|s| s.parse::<usize>().ok())
                                && (mode.tool != Tool::Trace || (1..=16).contains(&n))
                            {
                                ui.selectable_value(
                                    &mut mode.layer,
                                    n,
                                    format!("{n} {}", entry.attr("name").unwrap_or_default()),
                                );
                            }
                        }
                    });
            }
            if matches!(
                mode.tool,
                Tool::Line | Tool::Rectangle | Tool::Circle | Tool::Trace | Tool::Net
            ) {
                ui.label("Width");
                ui.add(
                    egui::DragValue::new(&mut mode.width)
                        .speed(0.01)
                        .range(0.001..=100.)
                        .suffix(" mm"),
                );
            }
            if matches!(mode.tool, Tool::Via | Tool::Drill | Tool::Pad | Tool::Trace) {
                ui.label("Drill");
                ui.add(
                    egui::DragValue::new(&mut mode.hole)
                        .speed(0.01)
                        .range(0.01..=100.)
                        .suffix(" mm"),
                );
            }
            if matches!(
                mode.tool,
                Tool::Net | Tool::Trace | Tool::Via | Tool::Port | Tool::Pin | Tool::Pad
            ) {
                ui.label(match mode.tool {
                    Tool::Trace | Tool::Via => "Signal",
                    Tool::Net | Tool::Port => "Net",
                    _ => "Name",
                });
                ui.add(egui::TextEdit::singleline(&mut mode.name).desired_width(90.));
            }
            if mode.tool == Tool::Text {
                ui.text_edit_singleline(&mut mode.note);
            }
            if mode.tool == Tool::Trace {
                ui.label("Clearance");
                ui.add(
                    egui::DragValue::new(&mut mode.clearance)
                        .range(0.001..=20.)
                        .speed(0.01)
                        .suffix(" mm"),
                );
                route = ui.button("Quick route").clicked();
            }
        });
        if route {
            let tally = self.route()?;
            self.ui.notice = format!("{tally} route segments");
        }
        Ok(())
    }
    pub(super) fn tools(&mut self, ui: &mut Ui) -> AppResult<()> {
        self.toolbar(ui)
    }
    pub(super) fn pointer(
        &mut self,
        map: Map,
        response: &egui::Response,
        painter: &egui::Painter,
    ) -> AppResult<()> {
        if response.secondary_clicked() {
            self.ui.params.cancel();
        }
        let Some(at) = response.hover_pos() else {
            return Ok(());
        };
        let cursor = map.mm(at);
        let tolerance = f64::from(8. / map.scale).clamp(0.02, 2.);
        let q = self.cursor_point(cursor, tolerance);
        self.ui.status = format!("{:.3}, {:.3} mm", q.0, q.1);
        if response.secondary_clicked() {
            self.ui.browser.cancel();
        }
        if let Some((at, click)) = self.ui.browser.pointer(map, response, painter) {
            if click {
                self.place_component(
                    if self.ui.browser.placing() {
                        self.ui.params.snapped(at)
                    } else {
                        at
                    },
                    tolerance,
                )?;
            }
            return Ok(());
        }
        if self.ui.params.tool == Tool::Pan {
            return Ok(());
        }
        let pos = map.pos(q);
        let ink = egui::Stroke::new(1., Color32::WHITE);
        painter.line_segment([pos - egui::vec2(6., 0.), pos + egui::vec2(6., 0.)], ink);
        painter.line_segment([pos - egui::vec2(0., 6.), pos + egui::vec2(0., 6.)], ink);
        if let Some(prev) = self.ui.params.begin {
            let start = map.pos(prev);
            match self.ui.params.tool {
                Tool::Circle => {
                    painter.circle_stroke(start, start.distance(pos), ink);
                }
                Tool::Rectangle => {
                    painter.rect_stroke(
                        Rect::from_two_pos(start, pos),
                        0.,
                        ink,
                        egui::StrokeKind::Inside,
                    );
                }
                _ => {
                    painter.line_segment([start, pos], ink);
                }
            }
        }
        if response.clicked() {
            self.place_at(q)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn copper_and_outlines_have_distinct_owners_on_disk() {
        let mut doc = Product::new(DrawingKind::Board);
        doc.switch_tool(Tool::Rectangle);
        doc.put((0., 0.)).unwrap();
        doc.put((50.1, 30.2)).unwrap();
        assert_eq!(
            doc.file
                .board()
                .unwrap()
                .child("plain")
                .unwrap()
                .children_named("wire")
                .count(),
            4
        );
        doc.switch_tool(Tool::Trace);
        doc.put((1., 1.)).unwrap();
        assert!(doc.put((5., 3.)).is_err());
        assert_eq!(doc.undo.len(), 1);
        doc.ui.params.name = "VCC".into();
        doc.put((5., 3.)).unwrap();
        doc.put((15., 3.)).unwrap();
        doc.switch_tool(Tool::Via);
        doc.put((15., 3.)).unwrap();
        let back = EagleFile::parse(std::str::from_utf8(&doc.bytes()).unwrap()).unwrap();
        let signal = back.board().unwrap().path(&["signals", "signal"]).unwrap();
        assert_eq!(signal.attr("name"), Some("VCC"));
        assert_eq!(signal.children_named("wire").count(), 2);
        assert_eq!(signal.child("via").unwrap().attr("x"), Some("15"));
        assert!(doc.history(true));
        assert!(
            doc.file
                .board()
                .unwrap()
                .path(&["signals", "signal", "via"])
                .is_none()
        );
        assert!(doc.history(false));
        assert!(doc.file.pages()[0].geometry().len() >= 7);
    }
    #[test]
    fn net_segments_join_at_endpoints_across_separate_sheets() {
        let mut doc = Product::new(DrawingKind::Schematic);
        doc.ui.params.name = "OUT".into();
        doc.switch_tool(Tool::Net);
        doc.put((0., 0.)).unwrap();
        doc.put((10., 5.)).unwrap();
        doc.put((12., 12.)).unwrap();
        doc.switch_tool(Tool::Port);
        doc.put((10., 5.)).unwrap();
        doc.new_page("sheet", "").unwrap();
        assert_eq!(doc.sheet, 1);
        let pages = doc.file.pages();
        let net = pages[0].element.path(&["nets", "net"]).unwrap();
        assert_eq!(net.children_named("segment").count(), 1);
        assert!(net.path(&["segment", "junction"]).is_some());
        assert!(pages[1].geometry().is_empty());
        assert!(doc.history(true));
        assert_eq!(doc.file.pages().len(), 1);
    }
    #[test]
    fn package_and_symbol_geometry_stay_separate_after_library_round_trip() {
        let mut doc = Product::new(DrawingKind::Library);
        doc.new_page("symbol", "LED").unwrap();
        doc.switch_tool(Tool::Pin);
        doc.ui.params.name = "ANODE".into();
        doc.put((2.54, 0.)).unwrap();
        assert!(doc.put((4., 0.)).is_err());
        doc.new_page("package", "THT").unwrap();
        doc.switch_tool(Tool::Pad);
        doc.ui.params.name = "1".into();
        doc.put((0., 0.)).unwrap();
        let restored = EagleFile::parse(std::str::from_utf8(&doc.bytes()).unwrap()).unwrap();
        let pages = restored.pages();
        assert!(pages[0].element.child("pad").is_some());
        assert!(pages[1].element.child("pin").is_some());
        assert!(pages.iter().all(|p| !p.geometry().is_empty()));
    }
}

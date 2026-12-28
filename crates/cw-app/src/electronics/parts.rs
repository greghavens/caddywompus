//! Package and gate placement on local board and schematic files.
use super::*;
use cw_electronics::eagle::plot::{mirror, rot, transform, xy};
const DEVICE: &str = "deviceset";
fn named<'a>(parent: &'a Element, list: &str, key: &str) -> AppResult<&'a Element> {
    parent
        .child(list)
        .and_then(|l| l.elements().find(|v| v.attr("name") == Some(key)))
        .ok_or_else(|| AppError::bad_call(format!("{key} is missing from {list}")))
}
fn attr<'a>(element: &'a Element, name: &str) -> AppResult<&'a str> {
    element
        .attr(name)
        .filter(|s| !s.trim().is_empty())
        .ok_or_else(|| AppError::bad_call(format!("{} needs a {name}", element.name)))
}
fn append(owner: &mut Element, child: Element) {
    owner.children.push(Node::Element(child));
}

#[derive(Clone, Debug)]
pub(super) struct Part {
    library: String,
    name: String,
    device: String,
    gate: String,
    board: bool,
}

impl Part {
    fn package(library: &str, package: &str) -> Self {
        Self {
            library: library.to_owned(),
            name: package.to_owned(),
            board: true,
            device: String::new(),
            gate: String::new(),
        }
    }
    fn label(&self) -> String {
        if self.board {
            format!("{} / {}", self.library, self.name)
        } else {
            format!(
                "{} / {}{} · {}",
                self.library, self.name, self.device, self.gate
            )
        }
    }
}

#[derive(Default)]
pub(super) struct Browser {
    external: Option<(String, Element)>,
    candidates: Vec<Part>,
    revision: Option<u64>,
    current: usize,
    reference: String,
    value: String,
    angle: u16,
    mirror: bool,
    placing: bool,
    contacts: Vec<Anchor>,
    pub(super) net: String,
    joining: bool,
    open: bool,
}

#[derive(Clone)]
pub(super) struct Anchor {
    reference: String,
    terminal: String,
    gate: String,
    position: Point,
}

fn candidates(library: &Element, name: &str, board: bool, out: &mut Vec<Part>) {
    if board {
        if let Some(parts) = library.child("packages") {
            for item in parts
                .children_named("package")
                .filter_map(|x| x.attr("name"))
            {
                out.push(Part::package(name, item));
            }
        }
        return;
    }
    if let Some(sets) = library.child("devicesets") {
        for set in sets.children_named("deviceset") {
            let Some(label) = set.attr("name") else {
                continue;
            };
            let (Some(gates), Some(devices)) = (set.child("gates"), set.child("devices")) else {
                continue;
            };
            for device in devices.children_named("device") {
                for gate in gates.children_named("gate").filter_map(|g| g.attr("name")) {
                    out.push(Part {
                        library: name.to_owned(),
                        name: label.to_owned(),
                        gate: gate.to_owned(),
                        device: device.attr("name").unwrap_or_default().to_owned(),
                        board: false,
                    });
                }
            }
        }
    }
}

fn anchors(file: &EagleFile, sheet: usize) -> AppResult<Vec<Anchor>> {
    let mut out = Vec::new();
    let board = file.board().is_some();
    let root = file
        .board()
        .or_else(|| file.schematic())
        .ok_or_else(|| AppError::bad_call("select a circuit"))?;
    let sheets = file.pages();
    let sheet = sheets
        .get(sheet)
        .ok_or_else(|| AppError::bad_call("select a sheet"))?;
    let Some(items) = sheet
        .element
        .child(if board { "elements" } else { "instances" })
    else {
        return Ok(out);
    };
    for part in items.elements() {
        let board_name = if board { "name" } else { "part" };
        let Some(reference) = part.attr(board_name) else {
            continue;
        };
        let spec = if board {
            part
        } else {
            let Ok(row) = named(root, "parts", reference) else {
                continue;
            };
            row
        };
        let Some(name) = spec.attr("library") else {
            continue;
        };
        let Ok(lib) = named(root, "libraries", name) else {
            continue;
        };
        let gate = part.attr("gate").unwrap_or_default();
        let shape = if board {
            named(lib, "packages", spec.attr("package").unwrap_or_default())
        } else {
            named(lib, "devicesets", spec.attr(DEVICE).unwrap_or_default())
                .and_then(|set| named(set, "gates", gate))
                .and_then(|gate| named(lib, "symbols", attr(gate, "symbol")?))
        };
        let Ok(shape) = shape else {
            continue;
        };
        for pin in shape
            .elements()
            .filter(|p| matches!(p.name.as_str(), "pad" | "smd" | "pin"))
        {
            if let Some(key) = pin.attr("name") {
                out.push(Anchor {
                    reference: reference.to_owned(),
                    gate: gate.to_owned(),
                    terminal: key.to_owned(),
                    position: transform(xy(pin), xy(part), rot(part), mirror(part)),
                });
            }
        }
    }
    Ok(out)
}

fn install<'a>(
    dest: &'a mut Element,
    key: &str,
    source: Option<&(String, Element)>,
) -> AppResult<&'a mut Element> {
    let list = super::tools::container(dest, "libraries")?;
    if !list.elements().any(|l| l.attr("name") == Some(key)) {
        let (_, library) = source
            .filter(|(name, _)| name == key)
            .ok_or_else(|| AppError::bad_call("open this part's library"))?;
        let mut local = library.clone();
        local.set_attr("name", key);
        append(list, local);
    }
    list.elements_mut()
        .find(|l| l.attr("name") == Some(key))
        .ok_or_else(|| AppError::bad_call("missing local library"))
}
impl Browser {
    fn import(&mut self, path: &Path) -> AppResult<()> {
        let source = EagleFile::load(path).map_err(|e| AppError::failed(e.to_string()))?;
        let name = path
            .file_stem()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned();
        let library = source
            .library()
            .ok_or_else(|| AppError::bad_call("open an electronics library"))?;
        self.external = Some((name, library.clone()));
        self.current = 0;
        self.revision = None;
        Ok(())
    }
    pub(super) fn refresh(&mut self, file: &EagleFile, page: usize, revision: u64) {
        if self.revision == Some(revision) {
            return;
        }
        self.candidates.clear();
        self.contacts = anchors(file, page).unwrap_or_default();
        let board = file.board().is_some();
        if let Some(list) = file
            .board()
            .or_else(|| file.schematic())
            .and_then(|p| p.child("libraries"))
        {
            for lib in list.elements() {
                if let Some(name) = lib.attr("name") {
                    candidates(lib, name, board, &mut self.candidates);
                }
            }
        }
        if let Some((name, library)) = &self.external
            && !self.candidates.iter().any(|p| p.library == *name)
        {
            candidates(library, name, board, &mut self.candidates);
        }
        self.current = self.current.min(self.candidates.len().saturating_sub(1));
        self.revision = Some(revision);
    }
    fn place(&self, f: &mut EagleFile, index: usize, at: Point) -> AppResult<()> {
        let part = self
            .candidates
            .get(self.current)
            .ok_or_else(|| AppError::bad_call("choose a part"))?;
        let name = self.reference.trim();
        if name.is_empty() || name.chars().any(char::is_whitespace) {
            return Err(AppError::bad_call("enter a reference designator"));
        }
        let position = |e: Element| {
            super::tools::xy(
                e.with_attr(
                    "rot",
                    format!("{}R{}", if self.mirror { "M" } else { "" }, self.angle),
                ),
                at,
            )
        };
        let root = f
            .drawing_mut()
            .and_then(|d| d.child_mut(if part.board { "board" } else { "schematic" }))
            .ok_or_else(|| AppError::bad_call("choose a board or schematic"))?;
        let library = install(root, &part.library, self.external.as_ref())?;
        let def = Element::new(if part.board { "element" } else { "part" })
            .with_attr("name", name)
            .with_attr("library", &part.library)
            .with_attr("value", &self.value);
        if part.board {
            named(library, "packages", &part.name)?;
            if named(root, "elements", name).is_ok() {
                return Err(AppError::bad_call("component already exists"));
            }
            append(
                super::tools::container(root, "elements")?,
                position(def.with_attr("package", &part.name))?,
            );
        } else {
            let set = named(library, "devicesets", &part.name)?;
            named(
                library,
                "symbols",
                attr(named(set, "gates", &part.gate)?, "symbol")?,
            )?;
            if let Ok(previous) = named(root, "parts", name) {
                if previous.attr("library") != Some(&part.library)
                    || previous.attr(DEVICE) != Some(&part.name)
                    || previous.attr("device") != Some(&part.device)
                {
                    return Err(AppError::bad_call("reference belongs to another device"));
                }
            } else {
                append(
                    super::tools::container(root, "parts")?,
                    def.with_attr(DEVICE, &part.name)
                        .with_attr("device", &part.device),
                );
            }
            if f.pages().iter().any(|p| {
                p.element.child("instances").is_some_and(|els| {
                    els.children_named("instance")
                        .any(|i| i.attr("part") == Some(name) && i.attr("gate") == Some(&part.gate))
                })
            }) {
                return Err(AppError::bad_call("gate already placed"));
            }
            let target = super::tools::target(f, index)?;
            append(
                super::tools::container(target, "instances")?,
                position(
                    Element::new("instance")
                        .with_attr("part", name)
                        .with_attr("gate", &part.gate),
                )?,
            );
        }
        Ok(())
    }
    fn connect(
        &self,
        f: &mut EagleFile,
        index: usize,
        at: Point,
        tolerance: f64,
    ) -> AppResult<String> {
        let nearest = self
            .contacts
            .iter()
            .filter_map(|c| {
                let r = (c.position.0 - at.0).hypot(c.position.1 - at.1);
                (r <= tolerance).then_some((r, c))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .ok_or_else(|| AppError::bad_call("select a pad or pin"))?
            .1;
        nearest.attach(f, index, self.net.trim(), false)
    }
    pub(super) fn endpoint(&self, cursor: Point) -> Option<Anchor> {
        self.contacts.iter().find(|p| p.position == cursor).cloned()
    }
}
impl Anchor {
    pub(super) fn attach(
        &self,
        f: &mut EagleFile,
        index: usize,
        name: &str,
        drawing: bool,
    ) -> AppResult<String> {
        let board = f.board().is_some();
        let root = super::tools::target(f, index)?;
        let (folder, group, tag, key, pin) = if board {
            ("signals", "signal", "contactref", "element", "pad")
        } else {
            ("nets", "net", "pinref", "part", "pin")
        };
        let tree = super::tools::container(root, folder)?;
        let mut reference = Element::new(tag)
            .with_attr(key, &self.reference)
            .with_attr(pin, &self.terminal);
        if !board {
            reference = reference.with_attr("gate", &self.gate);
        }

        for wire in tree.children_named(group) {
            let matches = |r: &Element| {
                r.name == tag
                    && r.attr(key) == Some(&self.reference)
                    && r.attr(pin) == Some(&self.terminal)
                    && r.attr("gate") == reference.attr("gate")
            };
            let used = wire
                .elements()
                .any(|e| matches(e) || e.name == "segment" && e.elements().any(matches));
            if used && drawing && wire.attr("name") == Some(name) {
                return Ok(String::new());
            }
            if used {
                return Err(AppError::bad_call(format!(
                    "already connected to {}",
                    wire.attr("name").unwrap_or_default()
                )));
            }
        }
        let wire = super::tools::group(tree, group, name)?;
        if board {
            wire.children.insert(0, Node::Element(reference));
        } else {
            let p = self.position;
            let (x, y) = (super::tools::fmt(p.0)?, super::tools::fmt(p.1)?);
            let touches = |node: &Element| {
                node.elements().any(|w| {
                    w.name == "wire"
                        && (w.attr("x1") == Some(&x) && w.attr("y1") == Some(&y)
                            || w.attr("x2") == Some(&x) && w.attr("y2") == Some(&y))
                })
            };
            if let Some(segment) = wire
                .elements_mut()
                .find(|e| e.name == "segment" && touches(e))
            {
                segment.children.insert(0, Node::Element(reference));
            } else {
                append(wire, Element::new("segment").with_child(reference));
            }
        }
        Ok(format!("{}.{} · {name}", self.reference, self.terminal))
    }
}

impl Product {
    pub(super) fn place_component(&mut self, at: Point, tolerance: f64) -> AppResult<()> {
        let sheet = self.sheet;
        let browser = std::mem::take(&mut self.ui.browser);
        let result = if browser.placing {
            self.edit("Add part", |f| browser.place(f, sheet, at))
                .map(|()| String::new())
        } else {
            self.edit("Connect pin", |f| browser.connect(f, sheet, at, tolerance))
        };
        self.ui.browser = browser;
        self.ui.browser.reset();
        result.map(|message| self.ui.notice = message)
    }
    pub(super) fn parts(&mut self, ui: &mut Ui) -> AppResult<()> {
        if self.kind == DrawingKind::Library {
            return Ok(());
        }
        self.ui
            .browser
            .refresh(&self.file, self.sheet, self.revision);
        let mut switch = false;
        let mut import = false;
        let state = &mut self.ui.browser;
        ui.horizontal_wrapped(|ui| {
            ui.toggle_value(&mut state.open, "Components");
            if state.open {
                import = ui.button("Library…").clicked();
                egui::ComboBox::from_id_salt("ecad-device")
                    .selected_text(
                        state
                            .candidates
                            .get(state.current)
                            .map_or_else(|| "Part".into(), Part::label),
                    )
                    .show_ui(ui, |ui| {
                        for (index, part) in state.candidates.iter().enumerate() {
                            ui.selectable_value(&mut state.current, index, part.label());
                        }
                    });
                for (label, value) in [
                    ("Reference", &mut state.reference),
                    ("Value", &mut state.value),
                ] {
                    ui.label(label);
                    ui.add(egui::TextEdit::singleline(value).desired_width(62.));
                }
                ui.add(
                    egui::DragValue::new(&mut state.angle)
                        .range(0..=359)
                        .suffix("°"),
                );
                ui.checkbox(&mut state.mirror, "Mirror");
                if ui.selectable_label(state.placing, "Place").clicked() {
                    state.placing = true;
                    state.joining = false;
                    switch = true;
                }
                ui.label(if self.kind == DrawingKind::Board {
                    "Signal"
                } else {
                    "Net"
                });
                ui.add(egui::TextEdit::singleline(&mut state.net).desired_width(74.));
                if ui.selectable_label(state.joining, "Connect").clicked() {
                    state.joining = true;
                    state.placing = false;
                    switch = true;
                }
            } else {
                state.cancel();
            }
        });
        if switch {
            self.ui.params.cancel();
        }
        if switch && state.joining && !state.net.trim().is_empty() {
            state.net.trim().clone_into(&mut self.ui.params.name);
        }
        if import
            && let Some(path) = rfd::FileDialog::new()
                .add_filter("Library", &["lbr"])
                .pick_file()
        {
            state.import(&path)?;
            state.refresh(&self.file, self.sheet, self.revision);
        }
        Ok(())
    }
}
impl Browser {
    pub(super) fn pointer(
        &self,
        map: Map,
        response: &egui::Response,
        p: &egui::Painter,
    ) -> Option<(Point, bool)> {
        if !(self.placing || self.joining) {
            return None;
        }
        let cursor = response.hover_pos()?;
        let at = map.mm(cursor);

        if self.joining {
            for mark in &self.contacts {
                let pt = map.pos(mark.position);
                if p.clip_rect().contains(pt) {
                    let close = pt.distance(cursor) < 8.;
                    p.circle_stroke(
                        pt,
                        if close { 6. } else { 3. },
                        egui::Stroke::new(1., Color32::YELLOW),
                    );
                    if close {
                        p.text(
                            cursor + egui::vec2(11., 7.),
                            egui::Align2::LEFT_TOP,
                            format!("{}.{}", mark.reference, mark.terminal),
                            egui::FontId::proportional(13.),
                            Color32::WHITE,
                        );
                    }
                }
            }
        }
        Some((at, response.clicked()))
    }
    pub(super) fn snap_contact(&self, cursor: Point, tolerance: f64) -> Option<Point> {
        self.contacts
            .iter()
            .filter_map(|mark| {
                let v = mark.position;
                let gap = (v.0 - cursor.0).hypot(v.1 - cursor.1);
                (gap <= tolerance).then_some((gap, v))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, point)| point)
    }
    pub(super) fn placing(&self) -> bool {
        self.placing
    }
    pub(super) fn cancel(&mut self) {
        self.placing = false;
        self.joining = false;
    }
    pub(super) fn reset(&mut self) {
        self.revision = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> (String, Element) {
        let mut f = EagleFile::blank(DrawingKind::Library);
        let lib = f.drawing_mut().unwrap().child_mut("library").unwrap();
        append(
            lib.child_mut("packages").unwrap(),
            Element::new("package").with_attr("name", "PAD").with_child(
                Element::new("pad")
                    .with_attr("name", "1")
                    .with_attr("x", "0")
                    .with_attr("y", "0")
                    .with_attr("drill", "0.6"),
            ),
        );
        append(
            lib.child_mut("symbols").unwrap(),
            Element::new("symbol").with_attr("name", "TEST").with_child(
                Element::new("pin")
                    .with_attr("name", "P")
                    .with_attr("x", "0")
                    .with_attr("y", "0"),
            ),
        );
        let gate = Element::new("gate")
            .with_attr("name", "G$1")
            .with_attr("symbol", "TEST")
            .with_attr("x", "0")
            .with_attr("y", "0");
        let link = Element::new("connect")
            .with_attr("gate", "G$1")
            .with_attr("pin", "P")
            .with_attr("pad", "1");
        let device = Element::new("device")
            .with_attr("name", "")
            .with_attr("package", "PAD")
            .with_child(Element::new("connects").with_child(link));
        append(
            lib.child_mut("devicesets").unwrap(),
            Element::new(DEVICE)
                .with_attr("name", "PROBE")
                .with_child(Element::new("gates").with_child(gate))
                .with_child(Element::new("devices").with_child(device)),
        );
        ("pads".into(), lib.clone())
    }
    #[test]
    fn placed_gate_connections_become_board_contacts_and_duplicate_pins_are_refused() {
        let mut doc = Product::new(DrawingKind::Schematic);
        let mut bar = Browser {
            external: Some(sample()),
            net: "OUT".into(),
            ..Default::default()
        };
        for (part, at) in [("P1", (5.08, 10.16)), ("P2", (25.4, 10.16))] {
            bar.refresh(&doc.file, 0, doc.revision);
            part.clone_into(&mut bar.reference);
            doc.edit("Place", |f| bar.place(f, 0, at)).unwrap();
            bar.refresh(&doc.file, 0, doc.revision);
        }
        doc.ui.params.name = "OUT".into();
        doc.switch_tool(super::super::tools::Tool::Net);
        doc.put((5.08, 10.16)).unwrap();
        doc.put((25.4, 10.16)).unwrap();
        assert!(doc.history(true));
        assert!(
            doc.file
                .new_board_from_schematic()
                .unwrap()
                .board()
                .unwrap()
                .path(&["signals", "signal"])
                .is_none()
        );
        assert!(doc.history(false));
        let sheet = doc.file.pages()[0].element;
        let net = sheet.path(&["nets", "net"]).unwrap();
        assert_eq!(net.children_named("segment").count(), 1);
        assert_eq!(
            net.child("segment")
                .unwrap()
                .children_named("pinref")
                .count(),
            2
        );
        doc.ui.params.name = "BAD".into();
        assert!(doc.put((30.48, 10.16)).is_err());
        assert_eq!(
            doc.file.pages()[0]
                .element
                .child("nets")
                .unwrap()
                .children_named("net")
                .count(),
            1
        );
        let projected = doc.file.new_board_from_schematic().unwrap();
        let pads = anchors(&projected, 0).unwrap();
        assert_eq!(pads.len(), 2);
        assert_ne!(pads[0].position, pads[1].position);
        let wire = projected
            .board()
            .unwrap()
            .path(&["signals", "signal"])
            .unwrap();
        assert_eq!(wire.attr("name"), Some("OUT"));
        assert_eq!(wire.children_named("contactref").count(), 2);
        assert!(
            wire.children_named("contactref")
                .all(|pin| pin.attr("pad") == Some("1"))
        );
        let root = doc
            .file
            .drawing_mut()
            .unwrap()
            .path_mut(&["schematic", "sheets", "sheet", "nets"])
            .unwrap();
        let mut copy = root.child("net").unwrap().clone();
        copy.set_attr("name", "GND");
        append(root, copy);
        assert!(doc.file.new_board_from_schematic().is_err());
    }

    #[test]
    fn update_from_the_paired_unsaved_schematic_is_one_board_edit() {
        let mut shell = Shell::new(crate::app::Application::start(None));
        let mut prompt = crate::shell::DesktopPrompter;
        shell.run_command(NEW, "", &mut prompt);
        let source = shell.app.documents.active_id().unwrap();
        shell.run_command(PCB, "", &mut prompt);
        let board = shell.app.documents.active_id().unwrap();
        let circuit = shell
            .app
            .documents
            .get_mut(source)
            .unwrap()
            .electronics
            .as_mut()
            .unwrap();
        let mut parts = Browser {
            external: Some(sample()),
            reference: "TP1".into(),
            ..Default::default()
        };
        parts.refresh(&circuit.file, 0, circuit.revision);
        circuit
            .edit("Place", |f| parts.place(f, 0, (5., 5.)))
            .unwrap();
        assert_eq!(shell.counterpart(DrawingKind::Schematic), Some(source));
        shell.annotate_layout(source).unwrap();
        let count = |shell: &Shell| {
            anchors(
                shell.app.documents.active().unwrap().electronics().unwrap(),
                0,
            )
            .unwrap()
            .len()
        };
        assert_eq!(count(&shell), 1);
        shell.annotate_layout(source).unwrap();
        assert!(shell.app.undo().unwrap());
        assert_eq!(count(&shell), 0);
        assert_eq!(shell.app.documents.active_id(), Some(board));
        assert!(shell.app.redo().unwrap());
        assert_eq!(count(&shell), 1);
    }
    #[test]
    fn placed_contacts_drive_real_routing_and_undo() {
        let mut product = Product::new(DrawingKind::Board);
        let mut bar = Browser {
            external: Some(sample()),
            net: "N".into(),
            ..Default::default()
        };
        product.switch_tool(super::super::tools::Tool::Rectangle);
        product.put((0., 0.)).unwrap();
        product.put((40., 30.)).unwrap();
        for (id, loc) in [("A", (5.13, 10.)), ("B", (25., 10.))] {
            bar.refresh(&product.file, 0, product.revision);
            id.clone_into(&mut bar.reference);
            product.edit("Place", |f| bar.place(f, 0, loc)).unwrap();
            bar.refresh(&product.file, 0, product.revision);
            product
                .edit("Connect", |f| bar.connect(f, 0, loc, 0.1))
                .unwrap();
            assert!(bar.connect(&mut product.file, 0, loc, 0.1).is_err());
        }
        product.ui.params.name = "N".into();
        product.switch_tool(super::super::tools::Tool::Trace);
        product.put((5.14, 10.01)).unwrap();
        product.put((25., 10.)).unwrap();
        let wire = product
            .file
            .board()
            .unwrap()
            .path(&["signals", "signal", "wire"])
            .unwrap();
        assert_eq!(wire.attr("x1"), Some("5.13"));
        assert!(product.history(true));
        assert!(product.route().unwrap() > 0);
        let wires = |doc: &Product| {
            doc.file
                .board()
                .unwrap()
                .path(&["signals", "signal"])
                .unwrap()
                .children_named("wire")
                .count()
        };
        assert!(wires(&product) > 0);
        product.history(true);
        assert_eq!(wires(&product), 0);
        product.history(false);
        assert!(wires(&product) > 0);
        let saved = EagleFile::parse(&product.file.to_text("\n")).unwrap();
        assert_eq!(anchors(&saved, 0).unwrap().len(), 2);
    }
}

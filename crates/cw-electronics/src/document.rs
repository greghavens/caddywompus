//! Documents and the linked electronics design (§5).
//!
//! [`EcadDrawing`] is what boards and schematics share: the file name and the command
//! input factory. An [`EcadDesign`] is an electronics design whose schematic and board
//! are linked: every change is made through the design, which then brings the board
//! in line with the schematic —
//!
//! - every part with a package has one element, named after the part (a part inside
//!   a placed module gets one element per placement, named by the module rules of
//!   [`Schematic::board_parts`]), carrying the part's value; new elements appear at a
//!   free spot left of the board outline, unrotated on the top side;
//! - an element whose part is gone is removed;
//! - an element is populated as the active assembly variant says;
//! - the board's variant definitions are read-only copies of the schematic's;
//! - both documents carry the same net classes.
//!
//! Renaming, revaluing or deleting an element of a linked board acts on its part. A
//! design change that the board cannot follow is refused and changes nothing.

use crate::board::Board;
use crate::board::BoardVariantDef;
use crate::command::EcadCommandInput;
use crate::error::EcadError;
use crate::ids::ElementId;
use crate::schematic::Schematic;
use crate::units::{EcadPoint2D, INCH_01_U};

/// The document types of the electronics workspace (§5).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DocumentType {
    /// Electronics design (schematic + board).
    ElectronDesign,
    /// Integrated electronics design.
    IntegratedElectronDesign,
    /// Library.
    Library,
    /// Board.
    Pcb,
    /// Schematic.
    Sch,
}

/// What boards and schematics share (§6).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EcadDrawing {
    name: String,
    document_type: DocumentType,
}

impl EcadDrawing {
    /// A drawing with a file name and type.
    #[must_use]
    pub fn new(name: impl Into<String>, document_type: DocumentType) -> Self {
        Self {
            name: name.into(),
            document_type,
        }
    }

    /// The file name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The document type.
    #[must_use]
    pub fn document_type(&self) -> DocumentType {
        self.document_type
    }

    /// `createCommandInput()`: empty, both flags on.
    #[must_use]
    pub fn create_command_input(&self) -> EcadCommandInput {
        EcadCommandInput::new()
    }
}

/// The spacing of new elements placed by the design.
const PLACEMENT_STEP: i32 = INCH_01_U;

/// An electronics design with a linked schematic and board (§5).
#[derive(Clone, Debug, PartialEq)]
pub struct EcadDesign {
    name: String,
    schematic: Schematic,
    board: Board,
}

impl EcadDesign {
    /// A new design: an empty schematic and board, linked.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        let name = name.into();
        let mut schematic = Schematic::new(format!("{name}.sch"));
        let mut board = Board::new(format!("{name}.brd"));
        schematic.linked = true;
        board.linked = true;
        Self {
            name,
            schematic,
            board,
        }
    }

    /// The design's name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `EcadDesign.schematic`.
    #[must_use]
    pub fn schematic(&self) -> &Schematic {
        &self.schematic
    }

    /// `EcadDesign.board`.
    #[must_use]
    pub fn board(&self) -> &Board {
        &self.board
    }

    /// Runs a schematic change and brings the board in line. When the change fails,
    /// or the board cannot follow it, nothing changes.
    pub fn edit_schematic<R>(
        &mut self,
        change: impl FnOnce(&mut Schematic) -> Result<R, EcadError>,
    ) -> Result<R, EcadError> {
        let before = self.clone();
        let out = change(&mut self.schematic).and_then(|r| self.sync_board().map(|()| r));
        if out.is_err() {
            *self = before;
        }
        out
    }

    /// `Signal.name` on the linked board: renames the signal and the schematic net
    /// of the same name together; renames never merge. Either refusal changes
    /// nothing.
    pub fn set_signal_name(
        &mut self,
        s: crate::ids::SignalId,
        name: &str,
    ) -> Result<(), EcadError> {
        let before = self.clone();
        let out = (|| {
            let old = self
                .board
                .copper()
                .signal(s)
                .ok_or_else(|| EcadError::caller("the signal does not exist on this board"))?
                .name()
                .to_owned();
            self.board.set_signal_name(s, name)?;
            if let Some(net) = self.schematic.net_by_name(&old).map(crate::net::Net::id) {
                self.schematic.set_net_name(net, name)?;
            }
            self.sync_board()
        })();
        if out.is_err() {
            *self = before;
        }
        out
    }

    /// `Signal.netClass` on the linked board: changes the signal and the schematic
    /// net of the same name together.
    pub fn set_signal_class(
        &mut self,
        s: crate::ids::SignalId,
        class: usize,
    ) -> Result<(), EcadError> {
        let before = self.clone();
        let out = (|| {
            self.board.set_signal_class(s, class)?;
            let name = self.board.copper().signal(s).map(|x| x.name().to_owned());
            if let Some(net) =
                name.and_then(|n| self.schematic.net_by_name(&n).map(crate::net::Net::id))
            {
                self.schematic.set_net_class(net, class)?;
            }
            self.sync_board()
        })();
        if out.is_err() {
            *self = before;
        }
        out
    }

    /// Runs a board change (placement, angle, mirror, locks, layers, wires, rules,
    /// classes); element creation, renaming and deletion are refused on a linked board
    /// and go through the design. Class changes reach the schematic too.
    pub fn edit_board<R>(
        &mut self,
        change: impl FnOnce(&mut Board) -> Result<R, EcadError>,
    ) -> Result<R, EcadError> {
        let before = self.clone();
        let out = change(&mut self.board);
        match out {
            Ok(r) => {
                self.schematic.classes = self.board.classes.clone();
                Ok(r)
            }
            Err(e) => {
                *self = before;
                Err(e)
            }
        }
    }

    fn element_part(&self, id: ElementId) -> Result<crate::ids::PartId, EcadError> {
        let e = self
            .board
            .element(id)
            .ok_or_else(|| EcadError::caller("the element does not exist on this board"))?;
        if !e.module_path.is_empty() {
            return Err(EcadError::caller(format!(
                "element {} belongs to a part inside a module",
                e.name
            )));
        }
        e.part
            .ok_or_else(|| EcadError::caller(format!("element {} has no part", e.name)))
    }

    /// `Element.name` on the linked board: renames the part.
    pub fn set_element_name(&mut self, id: ElementId, name: &str) -> Result<(), EcadError> {
        let part = self.element_part(id)?;
        self.edit_schematic(|s| s.set_part_name(part, name))
    }

    /// `Element.value` on the linked board: sets the part's value.
    pub fn set_element_value(&mut self, id: ElementId, value: &str) -> Result<(), EcadError> {
        let part = self.element_part(id)?;
        self.edit_schematic(|s| s.set_part_value(part, value))
    }

    /// `Element.deleteMe` on the linked board: deletes the part with all its
    /// instances. Refused when the element or its side's copper layer is locked, or
    /// its part lives in a module.
    pub fn delete_element(&mut self, id: ElementId) -> Result<(), EcadError> {
        self.board.check_element_deletable(id)?;
        let part = self.element_part(id)?;
        self.edit_schematic(|s| s.delete_part(part))
    }

    /// `Class.deleteMe` in a linked design: deletes it from both documents.
    pub fn delete_class(&mut self, number: usize) -> Result<(), EcadError> {
        self.edit_schematic(|s| s.delete_class(number))
    }

    /// A free spot for a new element: left of the board outline (or of the origin),
    /// stepping up until no element sits there.
    fn free_spot(&self) -> EcadPoint2D {
        let (x, y) = self
            .board
            .outline_bounds()
            .map_or((-PLACEMENT_STEP, 0), |(x1, y1, _, _)| {
                (x1 - PLACEMENT_STEP, y1)
            });
        let mut y = y;
        while self.board.elements.iter().any(|e| e.x == x && e.y == y) {
            y += PLACEMENT_STEP;
        }
        EcadPoint2D::create(x, y)
    }

    /// Brings the board in line with the schematic (see the module documentation).
    fn sync_board(&mut self) -> Result<(), EcadError> {
        self.board.linked_always_vector_font = self.schematic.always_vector_font() != 0;
        let wanted = self.schematic.board_parts();
        // Elements whose part (placement) is gone.
        self.board.elements.retain(|e| {
            e.part.is_none_or(|p| {
                wanted
                    .iter()
                    .any(|w| w.part == p && w.module_path == e.module_path)
            })
        });
        // Free every name that is about to move, then apply names and values.
        for w in &wanted {
            if let Some(e) = self
                .board
                .elements
                .iter_mut()
                .find(|e| e.part == Some(w.part) && e.module_path == w.module_path)
            {
                e.name.clear();
            }
        }
        for w in &wanted {
            if self
                .board
                .elements
                .iter()
                .any(|e| !e.name.is_empty() && e.name.eq_ignore_ascii_case(&w.name))
            {
                return Err(EcadError::caller(format!(
                    "the board already has an element named {}",
                    w.name
                )));
            }
            let at = self.free_spot();
            match self
                .board
                .elements
                .iter_mut()
                .find(|e| e.part == Some(w.part) && e.module_path == w.module_path)
            {
                Some(e) => {
                    e.name.clone_from(&w.name);
                    e.value.clone_from(&w.value);
                    e.populate = w.populate;
                }
                None => {
                    let id = self.board.place_linked_element(w, at)?;
                    if let Some(e) = self.board.elements.iter_mut().find(|e| e.id == id) {
                        e.populate = w.populate;
                    }
                }
            }
        }
        self.board.variant_defs = self
            .schematic
            .variant_defs(None)
            .iter()
            .map(|d| BoardVariantDef {
                id: d.id(),
                name: d.name().to_owned(),
                active: self.schematic.variant_def_active(d.id()),
            })
            .collect();
        self.board.classes = self.schematic.classes.clone();
        self.sync_signals();
        Ok(())
    }

    /// Makes the board's signals follow the schematic nets: one signal per net that
    /// connects pins of placed parts, named and classed like the net, holding the
    /// pads each pin connects to in its device. Copper of signals whose net is gone
    /// stays with no contacts; contacts follow the nets.
    fn sync_signals(&mut self) {
        let mut bound: Vec<crate::copper::ContactRef> = Vec::new();
        for sig in self.schematic.board_signals() {
            let mut refs = Vec::new();
            for (pin, path) in &sig.pins {
                let Some(ip) = self.schematic.pin(*pin) else {
                    continue;
                };
                let Some(inst) = self.schematic.instance(ip.instance()) else {
                    continue;
                };
                let Some(el) = self
                    .board
                    .elements
                    .iter()
                    .find(|e| e.part == Some(inst.part()) && e.module_path == *path)
                else {
                    continue;
                };
                for pad in ip.pad_numbers() {
                    refs.push((el.id, pad.clone()));
                }
            }
            if refs.is_empty() {
                continue;
            }
            let s = self.board.add_linked_signal(&sig.name, sig.class);
            if let Some(x) = self.board.copper.signals.iter_mut().find(|x| x.id == s) {
                x.class = sig.class;
            }
            for (element, contact) in refs {
                bound.push(crate::copper::ContactRef {
                    signal: s,
                    element,
                    contact,
                    route: crate::enums::RouteConnect::AllRouteConnect,
                    routetag: String::new(),
                });
            }
        }
        let live: Vec<crate::ids::ElementId> = self.board.elements.iter().map(|e| e.id).collect();
        bound.retain(|c| live.contains(&c.element));
        self.board.copper.contacts = bound;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schematic::fixtures::Lib;

    fn p(x: i32, y: i32) -> EcadPoint2D {
        EcadPoint2D::create(x, y)
    }

    fn add(d: &mut EcadDesign, reference: &str) -> crate::ids::PartId {
        d.edit_schematic(|s| {
            let sheet = s.sheets()[0].id();
            let i = s.add_instance_by_ref(sheet, reference, p(0, 0), &Lib)?;
            Ok(s.instance(i).map(|x| x.part()))
        })
        .unwrap()
        .unwrap()
    }

    #[test]
    fn drawing_basics() {
        let d = EcadDrawing::new("x.sch", DocumentType::Sch);
        assert_eq!(d.name(), "x.sch");
        assert_eq!(d.document_type(), DocumentType::Sch);
        assert!(d.create_command_input().stop_on_error());
    }

    #[test]
    fn the_board_follows_the_schematics_vector_font_setting() {
        let mut d = EcadDesign::new("amp");
        assert_eq!(d.board().drc_text_mode(), 0);
        d.edit_schematic(|s| {
            s.set_always_vector_font(1);
            Ok(())
        })
        .unwrap();
        assert!(d.board().linked_always_vector_font());
        assert_eq!(d.board().drc_text_mode(), 1);
        d.edit_schematic(|s| {
            s.set_always_vector_font(0);
            Ok(())
        })
        .unwrap();
        assert_eq!(d.board().drc_text_mode(), 0);
    }

    #[test]
    fn parts_with_packages_get_elements() {
        let mut d = EcadDesign::new("amp");
        assert!(d.schematic().linked() && d.board().linked());
        let r = add(&mut d, "R");
        add(&mut d, "GND");
        assert_eq!(
            d.board().elements().len(),
            1,
            "supply parts have no package"
        );
        let e = d.board().element_of_part(r).unwrap().clone();
        assert_eq!((e.name(), e.value(), e.package()), ("R1", "10k", "0805"));
        assert_eq!((e.angle(), e.mirror()), (0.0, false));
        let r2 = add(&mut d, "R");
        let e2 = d.board().element_of_part(r2).unwrap();
        assert_ne!((e.x(), e.y()), (e2.x(), e2.y()), "a free spot each");
    }

    #[test]
    fn nets_become_signals_with_the_pads_of_their_pins() {
        let mut d = EcadDesign::new("amp");
        let r1 = add(&mut d, "R");
        let r2 = d
            .edit_schematic(|s| {
                let sheet = s.sheets()[0].id();
                let i = s.add_instance_by_ref(sheet, "R", p(0, 2_032_000), &Lib)?;
                Ok(s.instance(i).map(|x| x.part()))
            })
            .unwrap()
            .unwrap();
        let pin_at = |d: &EcadDesign, part| {
            let s = d.schematic();
            let i = s
                .instances()
                .iter()
                .find(|i| i.part() == part)
                .unwrap()
                .id();
            let pin = s.instance_pins(i)[0];
            (
                s.pin_position(pin.id()).unwrap(),
                pin.pad_numbers()[0].clone(),
            )
        };
        let (a, pad_a) = pin_at(&d, r1);
        let (b, pad_b) = pin_at(&d, r2);
        d.edit_schematic(|s| {
            let sheet = s.sheets()[0].id();
            s.add_by_path(
                sheet,
                &[a, b],
                "SIG",
                None,
                crate::enums::NetMergePolicies::FailOnConflictNetMergePolicy,
                crate::enums::BendStyles::HorizontalThenVerticalBendStyle,
            )
            .map(|_| ())
        })
        .unwrap();
        let board = d.board();
        let sig = board
            .copper()
            .signal_by_name("SIG")
            .expect("the net's signal")
            .id();
        let names: Vec<String> = board
            .copper()
            .contact_refs(sig)
            .iter()
            .map(|c| {
                let e = board.element(c.element()).unwrap();
                format!("{}.{}", e.name(), c.contact())
            })
            .collect();
        assert_eq!(names, [format!("R1.{pad_a}"), format!("R2.{pad_b}")]);
        // Linked boards take no signals of their own.
        assert!(d.edit_board(|b| b.add_signal("X", None)).is_err());
        // Renaming the signal renames the net; the signal keeps its id and contacts.
        let id = sig;
        d.set_signal_name(id, "OUT").unwrap();
        assert!(d.schematic().net_by_name("OUT").is_some());
        assert!(d.schematic().net_by_name("SIG").is_none());
        assert_eq!(
            d.board().copper().signal_by_name("OUT").map(|x| x.id()),
            Some(id)
        );
        assert_eq!(d.board().copper().contact_refs(id).len(), 2);
        assert!(
            d.set_signal_name(id, "A:B").is_err(),
            "':' on a linked board"
        );
        assert!(d.board().copper().signal_by_name("OUT").is_some());
        let class = d
            .edit_board(|b| b.classes_mut().add("power", 0, 0, 0))
            .unwrap();
        d.set_signal_class(id, class).unwrap();
        assert_eq!(d.schematic().net_by_name("OUT").unwrap().net_class(), class);
        assert_eq!(d.board().copper().signal(id).unwrap().net_class(), class);
    }

    #[test]
    fn new_elements_land_left_of_the_outline() {
        let mut d = EcadDesign::new("amp");
        let mm = 320_000;
        d.edit_board(|b| {
            for (a, c) in [
                ((0, 0), (50, 0)),
                ((50, 0), (50, 30)),
                ((50, 30), (0, 30)),
                ((0, 30), (0, 0)),
            ] {
                b.add_wire(20, p(a.0 * mm, a.1 * mm), p(c.0 * mm, c.1 * mm), 0, 0.0)?;
            }
            Ok(())
        })
        .unwrap();
        let r = add(&mut d, "R");
        let e = d.board().element_of_part(r).unwrap();
        assert!(e.x() < 0);
    }

    #[test]
    fn renames_and_values_flow_both_ways() {
        let mut d = EcadDesign::new("amp");
        let r = add(&mut d, "R");
        d.edit_schematic(|s| s.set_part_name(r, "load")).unwrap();
        let id = d.board().element_by_name("LOAD").unwrap().id();
        d.set_element_name(id, "rx").unwrap();
        assert_eq!(d.schematic().part(r).unwrap().name(), "RX");
        assert_eq!(d.board().element(id).unwrap().name(), "RX");
        d.set_element_value(id, "4k7").unwrap();
        assert_eq!(d.schematic().part(r).unwrap().value(), "4k7");
        assert!(d.edit_board(|b| b.set_element_name(id, "Q")).is_err());
        assert!(d.edit_board(|b| b.set_element_populate(id, false)).is_err());
        d.edit_board(|b| b.set_element_angle(id, 90.0)).unwrap();
        assert_eq!(d.board().element(id).unwrap().angle(), 90.0);
    }

    #[test]
    fn deleting_an_element_deletes_the_part() {
        let mut d = EcadDesign::new("amp");
        let r = add(&mut d, "R");
        let id = d.board().element_of_part(r).unwrap().id();
        d.edit_board(|b| b.set_element_locked(id, true)).unwrap();
        assert!(d.delete_element(id).is_err());
        d.edit_board(|b| b.set_element_locked(id, false)).unwrap();
        d.delete_element(id).unwrap();
        assert!(d.schematic().part(r).is_none());
        assert!(d.board().elements().is_empty());
        // And the other way round.
        let r = add(&mut d, "R");
        d.edit_schematic(|s| s.delete_part(r)).unwrap();
        assert!(d.board().elements().is_empty());
    }

    #[test]
    fn variants_populate_and_copy() {
        let mut d = EcadDesign::new("amp");
        let r = add(&mut d, "R");
        let v = d
            .edit_schematic(|s| {
                let v = s.add_variant_def(None, "Lite")?;
                s.add_part_variant(r, v, false, "", "")?;
                s.select_variant(Some(v))?;
                Ok(v)
            })
            .unwrap();
        assert_eq!(d.board().variant_defs().len(), 1);
        assert!(d.board().variant_defs()[0].active);
        assert!(!d.board().element_of_part(r).unwrap().populate());
        d.edit_schematic(|s| s.rename_variant_def(v, "Small"))
            .unwrap();
        assert_eq!(d.board().variant_defs()[0].name, "Small");
        d.edit_schematic(|s| s.delete_variant_def(v)).unwrap();
        assert!(d.board().variant_defs().is_empty());
        assert!(d.board().element_of_part(r).unwrap().populate());
    }

    #[test]
    fn classes_are_shared() {
        let mut d = EcadDesign::new("amp");
        let c = d
            .edit_board(|b| b.classes_mut().add("power", 0, 0, 0))
            .unwrap();
        assert!(d.schematic().classes().item_by_number(c).is_some());
        d.delete_class(c).unwrap();
        assert!(d.board().classes().item_by_number(c).is_none());
    }

    #[test]
    fn failed_changes_change_nothing() {
        let mut d = EcadDesign::new("amp");
        add(&mut d, "R");
        let before = d.clone();
        assert!(
            d.edit_schematic(|s| {
                let sheet = s.sheets()[0].id();
                s.add_instance_by_ref(sheet, "R", p(0, 0), &Lib)?;
                Err::<(), _>(EcadError::caller("abort"))
            })
            .is_err()
        );
        assert_eq!(d, before);
    }
}

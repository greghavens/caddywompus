//! The board document (§7): elements, layers, grid, net classes, DRC findings, the
//! board's own wires with the outline they form, design rules and the layer stack.
//!
//! Elements are placed components. On a board without a schematic they are created
//! by the `ADD` command ([`Board::insert_element`] is its entry point); on a board
//! linked to a schematic they follow the schematic's parts, and every change that
//! touches the part goes through [`EcadDesign`](crate::document::EcadDesign), which
//! keeps both documents in step. The board copies of the schematic's assembly-variant
//! definitions are read-only.

use crate::command::{CommandInterpreter, EcadCommandBatchResult, EcadCommandInput, execute_batch};
use crate::document::{DocumentType, EcadDrawing};
use crate::error::EcadError;
use crate::ids::{ElementId, ModuleInstanceId, PartId, VariantDefId, WireId};
use crate::layers::{Classes, DocumentKind, Error, Grid, Layers};
use crate::stackup::{DIMENSION_LAYER, DesignRules, LayerStackup, OutlineSegment, chain_outline};
use crate::units::{EcadPoint2D, coord_ok, is_free_angle, read_back_angle_01, size_ok};

/// Angle storage steps per full turn.
const ANGLE_STEPS: i32 = 4096;

/// A placed component (§7.1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Element {
    pub(crate) id: ElementId,
    pub(crate) name: String,
    pub(crate) value: String,
    pub(crate) package: String,
    pub(crate) user_value: bool,
    pub(crate) x: i32,
    pub(crate) y: i32,
    pub(crate) angle_steps: i32,
    pub(crate) mirror: bool,
    pub(crate) populate: bool,
    pub(crate) locked: bool,
    pub(crate) part: Option<PartId>,
    pub(crate) module_path: Vec<ModuleInstanceId>,
}

impl Element {
    /// The element's id.
    #[must_use]
    pub fn id(&self) -> ElementId {
        self.id
    }

    /// The name (upper case).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The value.
    #[must_use]
    pub fn value(&self) -> &str {
        &self.value
    }

    /// The package name.
    #[must_use]
    pub fn package(&self) -> &str {
        &self.package
    }

    /// Origin X.
    #[must_use]
    pub fn x(&self) -> i32 {
        self.x
    }

    /// Origin Y.
    #[must_use]
    pub fn y(&self) -> i32 {
        self.y
    }

    /// The angle, read back to 0.1°.
    #[must_use]
    pub fn angle(&self) -> f64 {
        read_back_angle_01(f64::from(self.angle_steps) * 360.0 / f64::from(ANGLE_STEPS))
    }

    /// Mirrored (on the bottom side).
    #[must_use]
    pub fn mirror(&self) -> bool {
        self.mirror
    }

    /// The spin flag; spinning is not modelled, so never set.
    #[must_use]
    pub fn spin(&self) -> bool {
        false
    }

    /// Populated in the active assembly variant.
    #[must_use]
    pub fn populate(&self) -> bool {
        self.populate
    }

    /// Locked.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }

    /// Attribute texts detached; attribute texts are not modelled, so never.
    #[must_use]
    pub fn smashed(&self) -> bool {
        false
    }

    /// The schematic part the element belongs to on a linked board.
    #[must_use]
    pub fn part(&self) -> Option<PartId> {
        self.part
    }

    /// The copper layer of the element's side: 1, or 16 when mirrored.
    #[must_use]
    pub fn copper_layer(&self) -> usize {
        if self.mirror { 16 } else { 1 }
    }
}

/// A wire drawn directly on the board (not part of a signal).
#[derive(Clone, Debug, PartialEq)]
pub struct BoardWire {
    pub(crate) id: WireId,
    pub(crate) layer: usize,
    pub(crate) start: EcadPoint2D,
    pub(crate) end: EcadPoint2D,
    pub(crate) width: i32,
    pub(crate) curve: f64,
    pub(crate) cap_styles: crate::outline::CapStyles,
}

impl BoardWire {
    /// End styles (round end and join, automatic caps for a new wire).
    #[must_use]
    pub fn cap_styles(&self) -> crate::outline::CapStyles {
        self.cap_styles
    }
    /// Sets the end styles.
    pub fn set_cap_styles(&mut self, styles: crate::outline::CapStyles) {
        self.cap_styles = styles;
    }
    /// The wire as its outline needs it (its curve in millionths of a degree).
    #[must_use]
    pub fn shape(&self) -> crate::outline::WireShape {
        crate::outline::WireShape {
            start: (self.start.x(), self.start.y()),
            end: (self.end.x(), self.end.y()),
            width: self.width,
            curve: crate::outline::round(self.curve * 1_000_000.0),
            styles: self.cap_styles,
        }
    }
    /// The wire's id.
    #[must_use]
    pub fn id(&self) -> WireId {
        self.id
    }

    /// Layer.
    #[must_use]
    pub fn layer(&self) -> usize {
        self.layer
    }

    /// Start.
    #[must_use]
    pub fn start(&self) -> EcadPoint2D {
        self.start
    }

    /// End.
    #[must_use]
    pub fn end(&self) -> EcadPoint2D {
        self.end
    }

    /// Width.
    #[must_use]
    pub fn width(&self) -> i32 {
        self.width
    }

    /// Arc angle in degrees (0 = straight).
    #[must_use]
    pub fn curve(&self) -> f64 {
        self.curve
    }
}

/// The board's copy of a schematic assembly-variant definition.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BoardVariantDef {
    /// The schematic definition it copies.
    pub id: VariantDefId,
    /// Its name.
    pub name: String,
    /// Whether it is the active variant.
    pub active: bool,
}

/// The board document (§7).
#[derive(Clone, Debug, PartialEq)]
pub struct Board {
    pub(crate) drawing: EcadDrawing,
    pub(crate) elements: Vec<Element>,
    pub(crate) wires: Vec<BoardWire>,
    pub(crate) layers: Layers,
    pub(crate) grid: Grid,
    pub(crate) classes: Classes,
    pub(crate) errors: Vec<Error>,
    pub(crate) frames: Vec<crate::frame::Frame>,
    pub(crate) description: String,
    pub(crate) checked: bool,
    pub(crate) linked: bool,
    pub(crate) variant_defs: Vec<BoardVariantDef>,
    pub(crate) design_rules: DesignRules,
    pub(crate) stackup: LayerStackup,
    pub(crate) copper: crate::copper::Copper,
    pub(crate) rules: crate::rule::RuleSet,
    pub(crate) class_width_rules: std::collections::BTreeMap<usize, i32>,
    pub(crate) objects: crate::primitives::Drawing,
    pub(crate) always_vector_font: bool,
    pub(crate) linked_always_vector_font: bool,
}

/// Validates and stores an element name: upper case; not empty, no whitespace, `;`
/// or `:`.
pub(crate) fn element_name(name: &str) -> Result<String, EcadError> {
    if name.is_empty() {
        return Err(EcadError::caller("the element name must not be empty"));
    }
    if name
        .chars()
        .any(|c| c.is_whitespace() || c == ';' || c == ':')
    {
        return Err(EcadError::caller(format!(
            "the element name {name:?} must not contain whitespace, ';' or ':'"
        )));
    }
    Ok(crate::names::store_upper(name))
}

impl Board {
    /// A new board: the predefined layers, the board grid, class 0, no elements.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            drawing: EcadDrawing::new(name, DocumentType::Pcb),
            elements: Vec::new(),
            wires: Vec::new(),
            layers: Layers::new(DocumentKind::Board),
            grid: Grid::new(DocumentKind::Board),
            classes: Classes::new(),
            errors: Vec::new(),
            frames: Vec::new(),
            description: String::new(),
            checked: false,
            linked: false,
            variant_defs: Vec::new(),
            design_rules: DesignRules::new(),
            stackup: LayerStackup::default(),
            copper: crate::copper::Copper::default(),
            rules: crate::builtin::builtin_rule_set(),
            class_width_rules: std::collections::BTreeMap::new(),
            objects: crate::primitives::Drawing::new(crate::frame::FrameContainer::Board),
            always_vector_font: false,
            linked_always_vector_font: false,
        }
    }

    /// The file name.
    #[must_use]
    pub fn name(&self) -> &str {
        self.drawing.name()
    }

    /// `createCommandInput()`.
    #[must_use]
    pub fn create_command_input(&self) -> EcadCommandInput {
        self.drawing.create_command_input()
    }

    /// `executeCommands(input)` (§6) through a command interpreter.
    pub fn execute_commands(
        &mut self,
        input: &EcadCommandInput,
        interpreter: &mut impl CommandInterpreter<Board>,
    ) -> EcadCommandBatchResult {
        execute_batch(self, interpreter, input)
    }

    /// Whether the board is linked to a schematic.
    #[must_use]
    pub fn linked(&self) -> bool {
        self.linked
    }

    /// The description.
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }

    /// Sets the description.
    pub fn set_description(&mut self, text: impl Into<String>) {
        self.description = text.into();
    }

    /// The first line of the description.
    #[must_use]
    pub fn headline(&self) -> &str {
        self.description.lines().next().unwrap_or("")
    }

    /// Whether DRC ran since the last change.
    #[must_use]
    pub fn checked(&self) -> bool {
        self.checked
    }

    /// Replaces the DRC findings with a checker's output and marks the board checked.
    pub fn set_drc_results(&mut self, errors: Vec<Error>) {
        self.errors = errors;
        self.checked = true;
    }

    /// The DRC findings.
    #[must_use]
    pub fn errors(&self) -> &[Error] {
        &self.errors
    }

    /// The layer table.
    #[must_use]
    pub fn layers(&self) -> &Layers {
        &self.layers
    }

    /// The layer table, mutably.
    pub fn layers_mut(&mut self) -> &mut Layers {
        &mut self.layers
    }

    /// `Layer.deleteMe` on this board: only an unlocked user layer no wire uses.
    pub fn delete_layer(&mut self, number: usize) -> Result<(), EcadError> {
        let used = self.wires.iter().any(|w| w.layer == number);
        self.layers.delete(number, used)
    }

    /// The grid.
    #[must_use]
    pub fn grid(&self) -> &Grid {
        &self.grid
    }

    /// The grid, mutably.
    pub fn grid_mut(&mut self) -> &mut Grid {
        &mut self.grid
    }

    /// The net classes.
    #[must_use]
    pub fn classes(&self) -> &Classes {
        &self.classes
    }

    /// The net classes, mutably.
    pub fn classes_mut(&mut self) -> &mut Classes {
        &mut self.classes
    }

    /// The design-rule parameters.
    #[must_use]
    pub fn design_rules(&self) -> &DesignRules {
        &self.design_rules
    }

    /// The design-rule parameters, mutably.
    pub fn design_rules_mut(&mut self) -> &mut DesignRules {
        &mut self.design_rules
    }

    /// The board's rules: the built-in rules a new board starts with, plus any
    /// user rules.
    #[must_use]
    pub fn rules(&self) -> &crate::rule::RuleSet {
        &self.rules
    }

    /// The board's rules, mutably.
    pub fn rules_mut(&mut self) -> &mut crate::rule::RuleSet {
        &mut self.rules
    }

    /// The board's own drawing objects (texts, rectangles, circles and the rest).
    #[must_use]
    pub fn objects(&self) -> &crate::primitives::Drawing {
        &self.objects
    }

    /// Edits the board's own drawing objects against its layers.
    pub fn edit_objects<R>(
        &mut self,
        f: impl FnOnce(&mut crate::primitives::Drawing, &Layers) -> R,
    ) -> R {
        f(&mut self.objects, &self.layers)
    }

    /// Whether the design always draws texts in the vector font (the drawing's
    /// `alwaysvectorfont` setting).
    #[must_use]
    pub fn always_vector_font(&self) -> bool {
        self.always_vector_font
    }

    /// Sets the drawing's `alwaysvectorfont` setting.
    pub fn set_always_vector_font(&mut self, on: bool) {
        self.always_vector_font = on;
    }

    /// Whether the linked schematic always draws texts in the vector font; a
    /// linked design keeps it in step with the schematic.
    #[must_use]
    pub fn linked_always_vector_font(&self) -> bool {
        self.linked_always_vector_font
    }

    /// The text mode the DRC reads at its start: 2 when the board itself always
    /// uses the vector font, otherwise 1 when its linked schematic does, otherwise
    /// 0. Any mode but 0 measures every text by its vector-font stroke.
    #[must_use]
    pub fn drc_text_mode(&self) -> u8 {
        if self.always_vector_font {
            2
        } else {
            u8::from(self.linked_always_vector_font)
        }
    }

    /// A net class's minimum width as the original reads it: the main value of the
    /// class's own Copper Width rule, 0 when it has none.
    #[must_use]
    pub fn class_width(&self, class: usize) -> i32 {
        self.class_width_rules
            .get(&class)
            .and_then(|id| self.rules.by_id(*id))
            .and_then(|r| r.value)
            .unwrap_or(0)
    }

    /// Sets a net class's minimum width (`Class.width`), as the original keeps it:
    /// as a user Copper Width rule scoped to the class.
    ///
    /// - A class with its rule: a width above 0 that differs becomes the rule's
    ///   value (its priority cleared, the kind re-sorted); a width of 0 or less
    ///   removes the rule.
    /// - A class without one: a width above 0 makes a new unnamed rule scoped
    ///   `class=N` with that value and no priority, appended to the kind and the
    ///   kind re-sorted.
    ///
    /// Returns whether anything changed. The class's own width field follows.
    pub fn set_class_width(&mut self, class: usize, width: i32) -> Result<bool, EcadError> {
        self.classes.set_width(class, width.max(0))?;
        let kind = crate::rule::RuleKind(7);
        if let Some(&id) = self.class_width_rules.get(&class)
            && self.rules.by_id(id).is_some()
        {
            if width > 0 {
                let r = self.rules.by_id_mut(id).expect("present");
                if r.value == Some(width) {
                    return Ok(false);
                }
                r.value = Some(width);
                r.priority = -1;
                self.rules.resort(kind);
                return Ok(true);
            }
            if self.rules.by_id(id).is_some_and(|r| r.builtin.is_none()) {
                self.rules.remove_id(id);
            }
            self.class_width_rules.remove(&class);
            return Ok(true);
        }
        if width < 1 {
            return Ok(false);
        }
        let mut r = crate::rule::Rule::new(kind, kind.is_unary());
        r.value = Some(width);
        let mut term = crate::scope::Term::new(crate::scope::Predicate::CLASS, false);
        term.value = crate::scope::ScopeValue::Int(i32::try_from(class).unwrap_or(i32::MAX));
        r.scope1 = Some(vec![term]);
        r.derive_class_options();
        let id = r.id;
        self.rules.push(r);
        self.class_width_rules.insert(class, id);
        self.rules.resort(kind);
        Ok(true)
    }

    /// Sets a legacy design-rule parameter the way a rule file line does: the
    /// parameter is kept, and the built-in rules holding it take its value
    /// (`None` when no built-in rule holds it, otherwise whether every one did).
    pub fn set_design_rule(&mut self, name: &str, value: &str) -> Option<bool> {
        self.design_rules.set(name, value);
        crate::legacy::set_rule_value_by_name(
            &mut self.rules,
            &mut self.design_rules,
            name,
            value,
            0,
        )
    }

    /// The detailed layer stack-up (empty when the rules give none).
    #[must_use]
    pub fn stackup(&self) -> &LayerStackup {
        &self.stackup
    }

    /// Replaces the detailed layer stack-up.
    pub fn set_stackup(&mut self, stackup: LayerStackup) {
        self.stackup = stackup;
    }

    /// `Board.variantDefs`: the read-only copies of the schematic's definitions.
    #[must_use]
    pub fn variant_defs(&self) -> &[BoardVariantDef] {
        &self.variant_defs
    }

    /// `VariantDefs.add` on a board: always refused; variants are created in the
    /// schematic.
    pub fn add_variant_def(&mut self, _name: &str) -> Result<(), EcadError> {
        Err(EcadError::caller(
            "assembly variants are created through the schematic",
        ))
    }

    // ------------------------------------------------------------- elements --

    /// The elements.
    #[must_use]
    pub fn elements(&self) -> &[Element] {
        &self.elements
    }

    /// The element with id `id`.
    #[must_use]
    pub fn element(&self, id: ElementId) -> Option<&Element> {
        self.elements.iter().find(|e| e.id == id)
    }

    /// `Elements.itemByName` (case-insensitive).
    #[must_use]
    pub fn element_by_name(&self, name: &str) -> Option<&Element> {
        self.elements
            .iter()
            .find(|e| e.name.eq_ignore_ascii_case(name))
    }

    /// The element of a schematic part.
    #[must_use]
    pub fn element_of_part(&self, part: PartId) -> Option<&Element> {
        self.elements.iter().find(|e| e.part == Some(part))
    }

    fn element_mut(&mut self, id: ElementId) -> Result<&mut Element, EcadError> {
        self.elements
            .iter_mut()
            .find(|e| e.id == id)
            .ok_or_else(|| EcadError::caller("the element does not exist on this board"))
    }

    fn refuse_if_linked(&self, what: &str) -> Result<(), EcadError> {
        if self.linked {
            return Err(EcadError::caller(format!(
                "{what} of a board linked to a schematic goes through the design"
            )));
        }
        Ok(())
    }

    /// Places an element (the `ADD` command on a board without a schematic): angle
    /// 0, top side, populated, unlocked.
    pub fn insert_element(
        &mut self,
        name: &str,
        value: &str,
        package: &str,
        user_value: bool,
        position: EcadPoint2D,
    ) -> Result<ElementId, EcadError> {
        self.refuse_if_linked("adding an element")?;
        let name = element_name(name)?;
        self.push_element(Element {
            id: ElementId::fresh(),
            name,
            value: value.to_owned(),
            package: package.to_owned(),
            user_value,
            x: position.x(),
            y: position.y(),
            angle_steps: 0,
            mirror: false,
            populate: true,
            locked: false,
            part: None,
            module_path: Vec::new(),
        })
    }

    /// Places the element of a schematic part (the design's forward annotation; the
    /// name comes from the schematic and may be hierarchical, `AMP1:R1`).
    pub(crate) fn place_linked_element(
        &mut self,
        part: &crate::module::BoardPart,
        position: EcadPoint2D,
    ) -> Result<ElementId, EcadError> {
        self.push_element(Element {
            id: ElementId::fresh(),
            name: part.name.clone(),
            value: part.value.clone(),
            package: part.package.clone(),
            user_value: part.user_value,
            x: position.x(),
            y: position.y(),
            angle_steps: 0,
            mirror: false,
            populate: part.populate,
            locked: false,
            part: Some(part.part),
            module_path: part.module_path.clone(),
        })
    }

    fn push_element(&mut self, e: Element) -> Result<ElementId, EcadError> {
        if self.element_by_name(&e.name).is_some() {
            return Err(EcadError::caller(format!(
                "the element name {} is already in use",
                e.name
            )));
        }
        if !coord_ok(e.x) || !coord_ok(e.y) {
            return Err(EcadError::caller(
                "the position is outside the ±640000000 range",
            ));
        }
        let id = e.id;
        self.elements.push(e);
        Ok(id)
    }

    /// The element of one placement of a module part (`path` = the module instances
    /// from the schematic down).
    #[must_use]
    pub fn element_of_placement(
        &self,
        part: PartId,
        path: &[ModuleInstanceId],
    ) -> Option<&Element> {
        self.elements
            .iter()
            .find(|e| e.part == Some(part) && e.module_path == path)
    }

    /// `Element.editable`: false when the element or the copper layer of its side is
    /// locked.
    #[must_use]
    pub fn element_editable(&self, id: ElementId) -> bool {
        self.element(id)
            .is_some_and(|e| !e.locked && !self.layers.is_locked(e.copper_layer()))
    }

    /// `Element.name` (rw) on an unlinked board: upper-cased; no whitespace, `;` or
    /// `:`; not another element's name.
    pub fn set_element_name(&mut self, id: ElementId, name: &str) -> Result<(), EcadError> {
        self.refuse_if_linked("renaming an element")?;
        self.rename_element(id, name)
    }

    pub(crate) fn rename_element(&mut self, id: ElementId, name: &str) -> Result<(), EcadError> {
        let name = element_name(name)?;
        if self
            .elements
            .iter()
            .any(|e| e.id != id && e.name.eq_ignore_ascii_case(&name))
        {
            return Err(EcadError::caller(format!(
                "the element name {name} is already in use"
            )));
        }
        self.element_mut(id)?.name = name;
        Ok(())
    }

    /// `Element.value` (rw) on an unlinked board: refused when the element has no
    /// user-definable value. Allowed while locked.
    pub fn set_element_value(&mut self, id: ElementId, value: &str) -> Result<(), EcadError> {
        self.refuse_if_linked("changing an element's value")?;
        let e = self.element_mut(id)?;
        if !e.user_value && e.value != value {
            return Err(EcadError::caller(format!(
                "element {} has no user-definable value",
                e.name
            )));
        }
        e.value = value.to_owned();
        Ok(())
    }

    fn unlocked_mut(&mut self, id: ElementId) -> Result<&mut Element, EcadError> {
        let e = self.element_mut(id)?;
        if e.locked {
            return Err(EcadError::caller(format!("element {} is locked", e.name)));
        }
        Ok(e)
    }

    /// `Element.x`/`y` (rw): refused while locked or out of range.
    pub fn set_element_position(&mut self, id: ElementId, p: EcadPoint2D) -> Result<(), EcadError> {
        if !coord_ok(p.x()) || !coord_ok(p.y()) {
            return Err(EcadError::caller(
                "the position is outside the ±640000000 range",
            ));
        }
        let e = self.unlocked_mut(id)?;
        e.x = p.x();
        e.y = p.y();
        Ok(())
    }

    /// `Element.angle` (rw): 0 ≤ angle < 360, stored in 4096 steps per turn (a value
    /// that rounds to a full turn is 0); refused while locked.
    pub fn set_element_angle(&mut self, id: ElementId, angle: f64) -> Result<(), EcadError> {
        if !is_free_angle(angle) {
            return Err(EcadError::caller(format!(
                "the angle {angle} is outside [0, 360)"
            )));
        }
        let steps = (angle * f64::from(ANGLE_STEPS) / 360.0).round() as i32;
        self.unlocked_mut(id)?.angle_steps = steps.rem_euclid(ANGLE_STEPS);
        Ok(())
    }

    /// `Element.mirror` (rw): a change adds half a turn to the angle; refused while
    /// locked.
    pub fn set_element_mirror(&mut self, id: ElementId, mirror: bool) -> Result<(), EcadError> {
        let e = self.unlocked_mut(id)?;
        if e.mirror != mirror {
            e.mirror = mirror;
            e.angle_steps = (e.angle_steps + ANGLE_STEPS / 2).rem_euclid(ANGLE_STEPS);
        }
        Ok(())
    }

    /// `Element.populate` (rw): only on an unlinked board (a linked board follows the
    /// schematic's variants); allowed while locked.
    pub fn set_element_populate(&mut self, id: ElementId, populate: bool) -> Result<(), EcadError> {
        if self.linked {
            return Err(EcadError::caller(
                "on a linked board population is set through the schematic's variants",
            ));
        }
        self.element_mut(id)?.populate = populate;
        Ok(())
    }

    /// `Element.locked` (rw).
    pub fn set_element_locked(&mut self, id: ElementId, locked: bool) -> Result<(), EcadError> {
        self.element_mut(id)?.locked = locked;
        Ok(())
    }

    /// The element checks shared by both delete paths: not locked, copper layer of
    /// its side not locked.
    pub(crate) fn check_element_deletable(&self, id: ElementId) -> Result<(), EcadError> {
        let e = self
            .element(id)
            .ok_or_else(|| EcadError::caller("the element does not exist on this board"))?;
        if e.locked {
            return Err(EcadError::caller(format!("element {} is locked", e.name)));
        }
        if self.layers.is_locked(e.copper_layer()) {
            return Err(EcadError::caller(format!(
                "the copper layer {} of the element's side is locked",
                e.copper_layer()
            )));
        }
        Ok(())
    }

    /// `Element.deleteMe` on an unlinked board.
    pub fn delete_element(&mut self, id: ElementId) -> Result<(), EcadError> {
        self.refuse_if_linked("deleting an element")?;
        self.check_element_deletable(id)?;
        self.elements.retain(|e| e.id != id);
        Ok(())
    }

    // ---------------------------------------------------------------- wires --

    /// The board's own wires.
    #[must_use]
    pub fn wires(&self) -> &[BoardWire] {
        &self.wires
    }

    /// Draws a wire on the board: the layer must exist and be unlocked, the ends in
    /// range, the width within 0..64 000 000.
    pub fn add_wire(
        &mut self,
        layer: usize,
        start: EcadPoint2D,
        end: EcadPoint2D,
        width: i32,
        curve: f64,
    ) -> Result<WireId, EcadError> {
        let l = self
            .layers
            .item_by_number(layer)
            .ok_or_else(|| EcadError::caller(format!("there is no layer {layer}")))?;
        if l.locked() {
            return Err(EcadError::caller(format!("layer {layer} is locked")));
        }
        for p in [start, end] {
            if !coord_ok(p.x()) || !coord_ok(p.y()) {
                return Err(EcadError::caller(
                    "a wire end is outside the ±640000000 range",
                ));
            }
        }
        if !size_ok(width) {
            return Err(EcadError::caller(format!(
                "the width {width} is outside 0..64000000"
            )));
        }
        if !(-360.0..=360.0).contains(&curve) {
            return Err(EcadError::caller(format!(
                "the curve {curve} is outside -360..360"
            )));
        }
        let w = BoardWire {
            id: WireId::fresh(),
            layer,
            start,
            end,
            width,
            curve,
            cap_styles: crate::outline::CapStyles::default(),
        };
        let id = w.id;
        self.wires.push(w);
        Ok(id)
    }

    /// Deletes a board wire; refused while its layer is locked.
    pub fn delete_wire(&mut self, id: WireId) -> Result<(), EcadError> {
        let w = self
            .wires
            .iter()
            .find(|w| w.id == id)
            .ok_or_else(|| EcadError::caller("the wire does not exist on this board"))?;
        if self.layers.is_locked(w.layer) {
            return Err(EcadError::caller(format!("layer {} is locked", w.layer)));
        }
        self.wires.retain(|w| w.id != id);
        Ok(())
    }

    /// The board outline: the board's Dimension-layer wires chained end to end
    /// ([`chain_outline`]).
    #[must_use]
    pub fn outline(&self) -> Vec<OutlineSegment> {
        let segs: Vec<OutlineSegment> = self
            .wires
            .iter()
            .filter(|w| w.layer == DIMENSION_LAYER)
            .map(|w| OutlineSegment {
                x1: w.start.x(),
                y1: w.start.y(),
                x2: w.end.x(),
                y2: w.end.y(),
                curve: w.curve,
            })
            .collect();
        chain_outline(&segs)
    }

    /// The bounding box `(x1, y1, x2, y2)` of the outline's end points.
    #[must_use]
    pub fn outline_bounds(&self) -> Option<(i32, i32, i32, i32)> {
        let o = self.outline();
        let xs = o.iter().flat_map(|s| [s.x1, s.x2]);
        let ys = o.iter().flat_map(|s| [s.y1, s.y2]);
        Some((xs.clone().min()?, ys.clone().min()?, xs.max()?, ys.max()?))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: i32, y: i32) -> EcadPoint2D {
        EcadPoint2D::create(x, y)
    }

    fn board_with(names: &[&str]) -> (Board, Vec<ElementId>) {
        let mut b = Board::new("b.brd");
        let ids = names
            .iter()
            .map(|n| b.insert_element(n, "10k", "0805", true, p(0, 0)).unwrap())
            .collect();
        (b, ids)
    }

    #[test]
    fn new_board_defaults() {
        let b = Board::new("b.brd");
        assert_eq!(b.name(), "b.brd");
        assert_eq!(b.classes().item_by_number(0).unwrap().name(), "default");
        assert_eq!(b.layers().item_by_number(16).unwrap().code(), "cb");
        assert!(b.elements().is_empty() && !b.linked() && !b.checked());
    }

    #[test]
    fn element_names() {
        let (mut b, ids) = board_with(&["r1", "R2"]);
        assert_eq!(b.element(ids[0]).unwrap().name(), "R1");
        assert!(b.element_by_name("r2").is_some());
        assert!(b.set_element_name(ids[0], "r2").is_err(), "taken");
        assert!(b.set_element_name(ids[0], "A B").is_err());
        assert!(b.set_element_name(ids[0], "A:B").is_err());
        assert!(b.set_element_name(ids[0], "A;B").is_err());
        assert!(b.set_element_name(ids[0], "").is_err());
        b.set_element_name(ids[0], "load").unwrap();
        assert_eq!(b.element(ids[0]).unwrap().name(), "LOAD");
        assert!(b.insert_element("LOAD", "", "", true, p(0, 0)).is_err());
        // Only a-z are upper-cased, as for schematic part names.
        b.set_element_name(ids[0], "rä").unwrap();
        assert_eq!(b.element(ids[0]).unwrap().name(), "Rä");
    }

    #[test]
    fn element_angle_and_mirror() {
        let (mut b, ids) = board_with(&["R1"]);
        let e = ids[0];
        assert!(b.set_element_angle(e, 360.0).is_err());
        assert!(b.set_element_angle(e, -1.0).is_err());
        b.set_element_angle(e, 359.99).unwrap();
        assert_eq!(b.element(e).unwrap().angle(), 0.0);
        b.set_element_angle(e, 45.04).unwrap();
        assert_eq!(b.element(e).unwrap().angle(), 45.0);
        b.set_element_angle(e, 270.0).unwrap();
        b.set_element_mirror(e, true).unwrap();
        assert_eq!(b.element(e).unwrap().angle(), 90.0);
        assert_eq!(b.element(e).unwrap().copper_layer(), 16);
        b.set_element_mirror(e, true).unwrap();
        assert_eq!(b.element(e).unwrap().angle(), 90.0, "no change, no turn");
        b.set_element_mirror(e, false).unwrap();
        assert_eq!(b.element(e).unwrap().angle(), 270.0);
    }

    #[test]
    fn locked_elements() {
        let (mut b, ids) = board_with(&["R1"]);
        let e = ids[0];
        b.set_element_locked(e, true).unwrap();
        assert!(b.set_element_position(e, p(1, 1)).is_err());
        assert!(b.set_element_angle(e, 90.0).is_err());
        assert!(b.set_element_mirror(e, true).is_err());
        b.set_element_value(e, "1k").unwrap();
        b.set_element_populate(e, false).unwrap();
        assert!(!b.element_editable(e));
        assert!(b.delete_element(e).is_err());
        let el = b.element(e).unwrap();
        assert_eq!(
            (el.x(), el.angle(), el.mirror(), el.value(), el.populate()),
            (0, 0.0, false, "1k", false)
        );
    }

    #[test]
    fn element_ranges_and_values() {
        let (mut b, ids) = board_with(&["R1"]);
        let e = ids[0];
        assert!(b.set_element_position(e, p(640_000_001, 0)).is_err());
        b.set_element_position(e, p(-640_000_000, 5)).unwrap();
        let fixed = b
            .insert_element("IC1", "7400", "DIL14", false, p(0, 0))
            .unwrap();
        assert!(b.set_element_value(fixed, "74HC00").is_err());
        b.set_element_value(fixed, "7400").unwrap();
    }

    #[test]
    fn deleting_respects_the_copper_layer_lock() {
        let (mut b, ids) = board_with(&["R1", "R2"]);
        b.set_element_mirror(ids[1], true).unwrap();
        b.layers_mut()
            .item_by_number_mut(1)
            .unwrap()
            .set_locked(true);
        assert!(b.delete_element(ids[0]).is_err());
        assert!(!b.element_editable(ids[0]));
        b.delete_element(ids[1]).unwrap();
        assert_eq!(b.elements().len(), 1);
    }

    #[test]
    fn linked_boards_refuse_direct_edits() {
        let (mut b, ids) = board_with(&["R1"]);
        b.linked = true;
        assert!(b.set_element_populate(ids[0], false).is_err());
        assert!(b.set_element_name(ids[0], "X").is_err());
        assert!(b.delete_element(ids[0]).is_err());
        assert!(b.insert_element("R9", "", "", true, p(0, 0)).is_err());
        assert!(b.add_variant_def("Lite").is_err());
    }

    #[test]
    fn board_wires_carry_end_styles_into_their_outline_shape() {
        let mut b = Board::new("b.brd");
        b.add_wire(21, p(0, 0), p(1000, 0), 40_000, 30.0).unwrap();
        let w = &b.wires()[0];
        assert_eq!(w.cap_styles(), crate::outline::CapStyles::default());
        let s = w.shape();
        assert_eq!(
            (s.start, s.end, s.width, s.curve),
            ((0, 0), (1000, 0), 40_000, 30_000_000)
        );
    }

    #[test]
    fn wires_outline_and_layer_use() {
        let mut b = Board::new("b.brd");
        let mm = 320_000;
        for (a, c) in [
            ((0, 0), (50, 0)),
            ((50, 0), (50, 30)),
            ((0, 30), (50, 30)),
            ((0, 30), (0, 0)),
        ] {
            b.add_wire(20, p(a.0 * mm, a.1 * mm), p(c.0 * mm, c.1 * mm), 0, 0.0)
                .unwrap();
        }
        b.add_wire(21, p(0, 0), p(mm, mm), 40_000, 0.0).unwrap();
        let o = b.outline();
        assert_eq!(o.len(), 4);
        assert_eq!((o[2].x1, o[2].x2), (50 * mm, 0));
        assert_eq!(b.outline_bounds(), Some((0, 0, 50 * mm, 30 * mm)));
        assert!(b.add_wire(300, p(0, 0), p(1, 1), 0, 0.0).is_err());
        assert!(b.add_wire(21, p(0, 0), p(1, 1), 64_000_001, 0.0).is_err());
        let user = b.layers_mut().add("Fab", 0).unwrap();
        let w = b.add_wire(user, p(0, 0), p(1, 1), 0, 0.0).unwrap();
        assert!(b.delete_layer(user).is_err(), "in use");
        b.layers_mut()
            .item_by_number_mut(user)
            .unwrap()
            .set_locked(true);
        assert!(b.delete_wire(w).is_err());
        assert!(b.add_wire(user, p(0, 0), p(1, 1), 0, 0.0).is_err());
        b.layers_mut()
            .item_by_number_mut(user)
            .unwrap()
            .set_locked(false);
        b.delete_wire(w).unwrap();
        b.delete_layer(user).unwrap();
    }

    #[test]
    fn drc_results() {
        let mut b = Board::new("b.brd");
        b.set_drc_results(vec![Error {
            code: 5,
            ..Error::default()
        }]);
        assert!(b.checked());
        assert_eq!(b.errors()[0].code, 5);
        assert_eq!(
            b.errors()[0].state,
            crate::enums::ErrorStates::ActiveErrorState
        );
        assert_eq!(b.errors()[0].error_type.value(), 0);
    }
}

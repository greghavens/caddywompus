//! Command inputs (core-app-ui.md §6.5–§6.7, §6.11).
//!
//! A command's inputs form one list in creation order. The root [`CommandInputs`] view
//! enumerates every input of the command, nested ones included (a group with one child gives
//! a root count of 2), and a group's or tab's view enumerates its direct children. Ids follow
//! the shared id rule and need not be unique: `item_by_id` returns the first input with the
//! id in creation order; an empty id is refused with code 3 and an unknown id gives `None`.
//!
//! Values are in internal units (cm, radians, unitless). Value expressions are evaluated
//! with the unit context the inputs were created for (the active design's units); they do
//! not see design parameters.

use cw_units::{DisplaySettings, FormatOptions, UnitContext, format_value};

use crate::error::{AppError, AppResult, api};
use crate::ids::is_valid_id;
use crate::selection::{Selection, is_selection_filter};

/// Handle of one input inside its command.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct InputId(usize);

/// The drop-down styles (`DropDownStyles`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DropDownStyle {
    /// `LabeledIconDropDownStyle` (0).
    LabeledIcon = 0,
    /// `TextListDropDownStyle` (1).
    TextList = 1,
    /// `CheckBoxDropDownStyle` (2).
    CheckBox = 2,
}

/// The kind of a value input, which decides its limit rules.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ValueKind {
    /// `ValueCommandInput`: setting a limit turns it on; the value setter does not check.
    Plain,
    /// `DistanceValueCommandInput`: the value setter refuses values outside the limits.
    Distance,
    /// `AngleValueCommandInput`: the value setter refuses values outside the limits and the
    /// limits must stay ordered.
    Angle,
}

/// One limit of a value input.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limit {
    /// Whether the limit applies.
    pub on: bool,
    /// The limit value (internal units).
    pub value: f64,
    /// Whether the limit value itself is allowed.
    pub inclusive: bool,
}

impl Default for Limit {
    fn default() -> Self {
        Self {
            on: false,
            value: 0.0,
            inclusive: true,
        }
    }
}

/// One list item of a drop-down, button row or radio group (§6.6).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ListItem {
    /// The text ("" for separators and button-row items).
    pub name: String,
    /// The icon folder.
    pub icon: String,
    /// Whether it is selected (always false for separators).
    pub is_selected: bool,
    /// Whether it is a separator.
    pub is_separator: bool,
}

/// What kind of list owns the items, which decides the selection rules.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ListKind {
    /// A drop-down with this style.
    DropDown(DropDownStyle),
    /// A button row; `true` when several buttons may be pressed.
    ButtonRow(bool),
    /// A radio-button group.
    RadioGroup,
}

impl ListKind {
    const fn single_select(self) -> bool {
        match self {
            Self::DropDown(style) => !matches!(style, DropDownStyle::CheckBox),
            Self::ButtonRow(multi) => !multi,
            Self::RadioGroup => true,
        }
    }
}

/// The items of a list input.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ListItems {
    kind: ListKind,
    items: Vec<ListItem>,
}

impl ListItems {
    /// An empty list of this kind.
    #[must_use]
    pub const fn of_kind(kind: ListKind) -> Self {
        Self {
            kind,
            items: Vec::new(),
        }
    }

    fn insert_at(&self, before_index: i32) -> AppResult<usize> {
        if before_index == -1 {
            return Ok(self.items.len());
        }
        usize::try_from(before_index)
            .ok()
            .filter(|i| *i < self.items.len())
            .ok_or_else(|| AppError::bad_call("the position is out of range"))
    }

    /// Adds an item before `before_index` (−1 appends). In a single-selection list a new
    /// selected item unselects the previous one.
    ///
    /// # Errors
    /// Code 3 for a position other than −1 that is negative or at or beyond the count, and
    /// for an icon on a radio-group item.
    pub fn add(
        &mut self,
        name: &str,
        is_selected: bool,
        icon: &str,
        before_index: i32,
    ) -> AppResult<usize> {
        api(|| {
            let at = self.insert_at(before_index)?;
            if matches!(self.kind, ListKind::RadioGroup) && !icon.is_empty() {
                return Err(AppError::bad_call("radio-group items have no icon"));
            }
            if is_selected && self.kind.single_select() {
                for i in &mut self.items {
                    i.is_selected = false;
                }
            }
            let name = if matches!(self.kind, ListKind::ButtonRow(_)) {
                String::new()
            } else {
                name.to_owned()
            };
            self.items.insert(
                at,
                ListItem {
                    name,
                    icon: icon.to_owned(),
                    is_selected,
                    is_separator: false,
                },
            );
            Ok(at)
        })
    }

    /// Adds a separator before `before_index` (−1 appends).
    ///
    /// # Errors
    /// Code 3 in a button row and for a bad position.
    pub fn add_separator(&mut self, before_index: i32) -> AppResult<usize> {
        api(|| {
            if matches!(self.kind, ListKind::ButtonRow(_)) {
                return Err(AppError::bad_call("button rows have no separators"));
            }
            let at = self.insert_at(before_index)?;
            self.items.insert(
                at,
                ListItem {
                    name: String::new(),
                    icon: String::new(),
                    is_selected: false,
                    is_separator: true,
                },
            );
            Ok(at)
        })
    }

    /// The number of items.
    #[must_use]
    pub fn count(&self) -> usize {
        self.items.len()
    }

    /// The item at `index`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&ListItem> {
        self.items.get(index)
    }

    /// Removes every item.
    pub fn clear(&mut self) {
        self.items.clear();
    }

    /// Selects or unselects an item; in a single-selection list selecting one unselects
    /// the others. Separators stay unselected.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn set_selected(&mut self, index: usize, selected: bool) -> AppResult<bool> {
        api(|| {
            let single = self.kind.single_select();
            let item = self
                .items
                .get(index)
                .ok_or_else(|| AppError::bad_call("the index is out of range"))?;
            if item.is_separator {
                return Ok(true);
            }
            if selected && single {
                for i in &mut self.items {
                    i.is_selected = false;
                }
            }
            self.items[index].is_selected = selected;
            Ok(true)
        })
    }

    /// The first selected item's index.
    #[must_use]
    pub fn selected(&self) -> Option<usize> {
        self.items.iter().position(|i| i.is_selected)
    }

    /// Deletes an item.
    ///
    /// # Errors
    /// Code 3 for an index out of range and for the selected item of a drop-down.
    pub fn delete(&mut self, index: usize) -> AppResult<bool> {
        api(|| {
            let item = self
                .items
                .get(index)
                .ok_or_else(|| AppError::bad_call("the index is out of range"))?;
            if matches!(self.kind, ListKind::DropDown(s) if !matches!(s, DropDownStyle::CheckBox))
                && item.is_selected
            {
                return Err(AppError::bad_call("the active item cannot be deleted"));
            }
            self.items.remove(index);
            Ok(true)
        })
    }
}

/// A slider's numbers (float sliders keep single precision for the validity check).
#[derive(Clone, Debug, PartialEq)]
pub struct SliderData {
    /// Whether the values are integers.
    pub integer: bool,
    /// The unit of a float slider ("" for none).
    pub unit_type: String,
    /// The lower end.
    pub minimum: f64,
    /// The upper end.
    pub maximum: f64,
    /// The allowed values, sorted ascending (empty for range sliders).
    pub value_list: Vec<f64>,
    /// The handle values (one or two).
    pub values: Vec<f64>,
    /// The spin step (> 0).
    pub spin_step: f64,
    /// The texts at the two ends.
    pub text: (String, String),
}

impl SliderData {
    /// Whether `v` may be written to handle `handle` (the range input's validity check).
    #[must_use]
    pub fn is_value_valid(&self, handle: usize, v: f64) -> bool {
        const TOL: f64 = 1e-6;
        let narrow = |x: f64| -> f64 { if self.integer { x } else { f64::from(x as f32) } };
        let v = narrow(v);
        let (lo, hi) = (narrow(self.minimum), narrow(self.maximum));
        match handle.checked_sub(1).and_then(|p| self.values.get(p)) {
            Some(prev) => {
                if v.partial_cmp(&narrow(*prev)) != Some(std::cmp::Ordering::Greater) && !v.is_nan()
                {
                    return false;
                }
            }
            None => {
                if v <= lo && (v - lo).abs() > TOL {
                    return false;
                }
            }
        }
        match self.values.get(handle + 1) {
            Some(next) => {
                if v.partial_cmp(&narrow(*next)) != Some(std::cmp::Ordering::Less) && !v.is_nan() {
                    return false;
                }
            }
            None => {
                if v >= hi && (v - hi).abs() > TOL {
                    return false;
                }
            }
        }
        if self.value_list.is_empty() {
            return true;
        }
        self.value_list
            .iter()
            .any(|e| (narrow(*e) - v).abs() <= TOL)
    }
}

/// The data of one input kind.
#[derive(Clone, Debug, PartialEq)]
pub enum InputKind {
    /// A value, distance or angle input.
    Value {
        /// Which value input.
        kind: ValueKind,
        /// The unit of the expression.
        unit_type: String,
        /// The expression text.
        expression: String,
        /// The last valid value (internal units).
        value: f64,
        /// Whether the expression evaluates.
        valid: bool,
        /// The lower limit.
        minimum: Limit,
        /// The upper limit.
        maximum: Limit,
    },
    /// A check box or button.
    Bool {
        /// Checked or pressed.
        value: bool,
        /// A check box (else a button).
        is_check_box: bool,
        /// The icon folder.
        resource_folder: String,
        /// The button text.
        text: String,
    },
    /// A text field.
    String {
        /// The text.
        value: String,
        /// Shown as dots.
        is_password: bool,
        /// Not editable.
        is_read_only: bool,
        /// Shown in the error colour.
        is_value_error: bool,
    },
    /// An entity picker.
    Selection {
        /// The prompt.
        prompt: String,
        /// The filter names (empty: any entity).
        filters: Vec<String>,
        /// The picked entities in pick order.
        selections: Vec<Selection>,
        /// The minimum count (0: none).
        minimum: usize,
        /// The maximum count (0: none).
        maximum: usize,
        /// Whether it has focus.
        has_focus: bool,
    },
    /// A drop-down, button row or radio group.
    List {
        /// The items.
        items: ListItems,
        /// The visible rows of a drop-down.
        max_visible_items: i32,
    },
    /// A float or integer slider.
    Slider(SliderData),
    /// A float or integer spinner.
    Spinner {
        /// Whether the value is an integer.
        integer: bool,
        /// The unit of a float spinner.
        unit_type: String,
        /// The lower end.
        minimum: f64,
        /// The upper end.
        maximum: f64,
        /// The step.
        spin_step: f64,
        /// The value.
        value: f64,
        /// The expression of a float spinner.
        expression: String,
        /// Whether the expression evaluates.
        valid: bool,
    },
    /// A multi-line text box.
    TextBox {
        /// The formatted text ("" after a plain-text write).
        formatted: String,
        /// The plain text.
        text: String,
        /// The number of rows (≥ 1).
        num_rows: i32,
        /// Not editable.
        is_read_only: bool,
    },
    /// A collapsible group.
    Group {
        /// Expanded.
        is_expanded: bool,
        /// Whether the enable check box is shown.
        check_box_displayed: bool,
        /// The enable check box state.
        check_box_checked: bool,
    },
    /// A tab page.
    Tab {
        /// The icon folder.
        resource_folder: String,
        /// The active tab.
        is_active: bool,
    },
    /// An image.
    Image {
        /// The PNG file.
        image_file: String,
        /// The scale factor.
        scale_factor: f64,
    },
    /// A direction toggle.
    Direction {
        /// Flipped.
        is_flipped: bool,
        /// The icon folder ("" shows a check box).
        resource_folder: String,
    },
    /// A visual line.
    Separator,
}

/// One input.
#[derive(Clone, Debug, PartialEq)]
pub struct CommandInput {
    /// The id.
    pub id: String,
    /// The label.
    pub name: String,
    /// The group or tab holding it.
    pub parent: Option<InputId>,
    /// Enabled.
    pub is_enabled: bool,
    /// Visible.
    pub is_visible: bool,
    /// Spans the full width (name hidden).
    pub is_full_width: bool,
    /// The tooltip.
    pub tooltip: String,
    /// The extended tooltip.
    pub tooltip_description: String,
    /// The kind data.
    pub kind: InputKind,
    deleted: bool,
}

/// The inputs of one command.
#[derive(Clone, Debug, Default)]
pub struct CommandInputs {
    inputs: Vec<CommandInput>,
    context: UnitContext,
    display: DisplaySettings,
}

fn evaluate(expression: &str, unit: &str, ctx: &UnitContext) -> Option<f64> {
    cw_expr::evaluate_expression(expression, unit, ctx, &cw_expr::NoVariables)
        .ok()
        .filter(|v| v.is_finite())
}

fn unit_ok(unit: &str, ctx: &UnitContext) -> bool {
    cw_expr::expected_from_units(unit, ctx).is_ok()
}

fn check_id(id: &str) -> AppResult<()> {
    if is_valid_id(id) {
        Ok(())
    } else {
        Err(AppError::bad_call(
            "the id has characters that are not allowed",
        ))
    }
}

fn limit_ok(v: f64, min: Limit, max: Limit) -> bool {
    let low = !min.on
        || if min.inclusive {
            v >= min.value
        } else {
            v > min.value
        };
    let high = !max.on
        || if max.inclusive {
            v <= max.value
        } else {
            v < max.value
        };
    low && high
}

impl CommandInputs {
    /// Inputs that evaluate expressions in `context` and format values with `display`.
    #[must_use]
    pub fn new(context: UnitContext, display: DisplaySettings) -> Self {
        Self {
            inputs: Vec::new(),
            context,
            display,
        }
    }

    /// The live inputs in creation order (the root view).
    pub fn iter(&self) -> impl Iterator<Item = (InputId, &CommandInput)> {
        self.inputs
            .iter()
            .enumerate()
            .filter(|(_, i)| !i.deleted)
            .map(|(k, i)| (InputId(k), i))
    }

    /// The direct children of a group or tab, in creation order.
    #[must_use]
    pub fn children(&self, parent: InputId) -> Vec<InputId> {
        self.iter()
            .filter(|(_, i)| i.parent == Some(parent))
            .map(|(k, _)| k)
            .collect()
    }

    /// The number of inputs (root view).
    #[must_use]
    pub fn count(&self) -> usize {
        self.iter().count()
    }

    /// The input at `index` of the root view.
    ///
    /// # Errors
    /// Code 3 for an index at or beyond the count.
    pub fn item(&self, index: usize) -> AppResult<InputId> {
        api(|| {
            self.iter()
                .nth(index)
                .map(|(k, _)| k)
                .ok_or_else(|| AppError::bad_call("the index is out of range"))
        })
    }

    /// The first input with `id` in creation order.
    ///
    /// # Errors
    /// Code 3 for an empty id.
    pub fn item_by_id(&self, id: &str) -> AppResult<Option<InputId>> {
        api(|| {
            if id.is_empty() {
                return Err(AppError::bad_call("the id is empty"));
            }
            Ok(self.iter().find(|(_, i)| i.id == id).map(|(k, _)| k))
        })
    }

    /// The input.
    #[must_use]
    pub fn get(&self, id: InputId) -> Option<&CommandInput> {
        self.inputs.get(id.0).filter(|i| !i.deleted)
    }

    fn get_mut(&mut self, id: InputId) -> AppResult<&mut CommandInput> {
        self.inputs
            .get_mut(id.0)
            .filter(|i| !i.deleted)
            .ok_or_else(|| AppError::deleted("the input was deleted"))
    }

    fn push(&mut self, parent: Option<InputId>, id: &str, name: &str, kind: InputKind) -> InputId {
        self.inputs.push(CommandInput {
            id: id.to_owned(),
            name: name.to_owned(),
            parent,
            is_enabled: true,
            is_visible: true,
            is_full_width: false,
            tooltip: String::new(),
            tooltip_description: String::new(),
            kind,
            deleted: false,
        });
        InputId(self.inputs.len() - 1)
    }

    fn parent_check(&self, parent: Option<InputId>) -> AppResult<()> {
        if let Some(p) = parent {
            let input = self
                .get(p)
                .ok_or_else(|| AppError::deleted("the parent input was deleted"))?;
            if !matches!(input.kind, InputKind::Group { .. } | InputKind::Tab { .. }) {
                return Err(AppError::bad_call("inputs nest only in groups and tabs"));
            }
        }
        Ok(())
    }

    fn format(&self, value: f64, unit: &str) -> String {
        let mut out = String::new();
        if format_value(
            value,
            unit,
            &FormatOptions::default(),
            &self.display,
            &self.context,
            &mut out,
        )
        .is_err()
        {
            out = value.to_string();
        }
        out
    }

    /// `addValueInput`: a value whose real initial value is in internal units of
    /// `unit_type` and whose string initial value must evaluate in it.
    ///
    /// # Errors
    /// Code 3 for a bad id or unit; code 3 for an initial expression that does not
    /// evaluate.
    pub fn add_value_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        unit_type: &str,
        initial: &crate::values::ValueInput,
    ) -> AppResult<InputId> {
        api(|| self.add_value(parent, id, name, ValueKind::Plain, unit_type, initial))
    }

    /// `addDistanceValueCommandInput`: a number is in cm, a string in its own units or the
    /// design's default length unit.
    ///
    /// # Errors
    /// As [`CommandInputs::add_value_input`].
    pub fn add_distance_value_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        initial: &crate::values::ValueInput,
    ) -> AppResult<InputId> {
        api(|| {
            self.add_value(
                parent,
                id,
                name,
                ValueKind::Distance,
                "DefaultDistance",
                initial,
            )
        })
    }

    /// `addAngleValueCommandInput`: a number is in radians, a string in its own units or
    /// degrees.
    ///
    /// # Errors
    /// As [`CommandInputs::add_value_input`].
    pub fn add_angle_value_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        initial: &crate::values::ValueInput,
    ) -> AppResult<InputId> {
        api(|| self.add_value(parent, id, name, ValueKind::Angle, "deg", initial))
    }

    fn add_value(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        kind: ValueKind,
        unit_type: &str,
        initial: &crate::values::ValueInput,
    ) -> AppResult<InputId> {
        check_id(id)?;
        self.parent_check(parent)?;
        if !unit_ok(unit_type, &self.context) {
            return Err(AppError::bad_call("the unit type is not a unit"));
        }
        let (expression, value) = match initial {
            crate::values::ValueInput::Real(v) => (self.format(*v, unit_type), *v),
            crate::values::ValueInput::String(s) => {
                let v = evaluate(s, unit_type, &self.context)
                    .ok_or_else(|| AppError::bad_call("the initial value does not evaluate"))?;
                (s.clone(), v)
            }
            _ => return Err(AppError::bad_call("the initial value is not a number")),
        };
        Ok(self.push(
            parent,
            id,
            name,
            InputKind::Value {
                kind,
                unit_type: unit_type.to_owned(),
                expression,
                value,
                valid: true,
                minimum: Limit::default(),
                maximum: Limit::default(),
            },
        ))
    }

    /// `addBoolValueInput`: a check box, or a button when `is_check_box` is false.
    ///
    /// # Errors
    /// Code 3 for a bad id.
    pub fn add_bool_value_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        is_check_box: bool,
        resource_folder: &str,
        initial: bool,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            Ok(self.push(
                parent,
                id,
                name,
                InputKind::Bool {
                    value: initial,
                    is_check_box,
                    resource_folder: resource_folder.to_owned(),
                    text: String::new(),
                },
            ))
        })
    }

    /// `addStringValueInput`.
    ///
    /// # Errors
    /// Code 3 for a bad id.
    pub fn add_string_value_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        initial: &str,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            Ok(self.push(
                parent,
                id,
                name,
                InputKind::String {
                    value: initial.to_owned(),
                    is_password: false,
                    is_read_only: false,
                    is_value_error: false,
                },
            ))
        })
    }

    /// `addSelectionInput`: exactly one entity of any type by default.
    ///
    /// # Errors
    /// Code 3 for a bad id.
    pub fn add_selection_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        prompt: &str,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            let has_focus = !self
                .iter()
                .any(|(_, i)| matches!(i.kind, InputKind::Selection { .. }));
            Ok(self.push(
                parent,
                id,
                name,
                InputKind::Selection {
                    prompt: prompt.to_owned(),
                    filters: Vec::new(),
                    selections: Vec::new(),
                    minimum: 1,
                    maximum: 1,
                    has_focus,
                },
            ))
        })
    }

    /// `addDropDownCommandInput`, `addButtonRowCommandInput`,
    /// `addRadioButtonGroupCommandInput`: an empty list.
    ///
    /// # Errors
    /// Code 3 for a bad id.
    pub fn add_list_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        kind: ListKind,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            Ok(self.push(
                parent,
                id,
                name,
                InputKind::List {
                    items: ListItems::of_kind(kind),
                    max_visible_items: 20,
                },
            ))
        })
    }

    /// `addFloatSliderCommandInput` / `addIntegerSliderCommandInput`: handles start at the
    /// ends (one handle at the minimum).
    ///
    /// # Errors
    /// Code 3 for a bad id, `maximum <= minimum` or a bad unit.
    #[allow(clippy::too_many_arguments)]
    pub fn add_slider_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        integer: bool,
        unit_type: &str,
        minimum: f64,
        maximum: f64,
        has_two_sliders: bool,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            if maximum.partial_cmp(&minimum) != Some(std::cmp::Ordering::Greater) {
                return Err(AppError::bad_call("the maximum must be above the minimum"));
            }
            if !integer && !unit_ok(unit_type, &self.context) {
                return Err(AppError::bad_call("the unit type is not a unit"));
            }
            let values = if has_two_sliders {
                vec![minimum, maximum]
            } else {
                vec![minimum]
            };
            Ok(self.push(
                parent,
                id,
                name,
                InputKind::Slider(SliderData {
                    integer,
                    unit_type: if integer {
                        String::new()
                    } else {
                        unit_type.to_owned()
                    },
                    minimum,
                    maximum,
                    value_list: Vec::new(),
                    values,
                    spin_step: 1.0,
                    text: (String::new(), String::new()),
                }),
            ))
        })
    }

    /// `addFloatSliderListCommandInput` / `addIntegerSliderListCommandInput`: duplicates
    /// are dropped keeping the first, at least three distinct values are needed, and the
    /// list is kept sorted; handles start at the extremes.
    ///
    /// # Errors
    /// Code 3 for a bad id; for an integer list, an empty list (one handle) or fewer than
    /// two entries (two handles); fewer than three distinct values; a bad unit.
    #[allow(clippy::too_many_arguments)]
    pub fn add_slider_list_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        integer: bool,
        unit_type: &str,
        list: &[f64],
        has_two_sliders: bool,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            if integer && (list.is_empty() || (has_two_sliders && list.len() < 2)) {
                return Err(AppError::bad_call("the value list is too short"));
            }
            let mut distinct: Vec<f64> = Vec::new();
            for v in list {
                if !distinct.contains(v) {
                    distinct.push(*v);
                }
            }
            if distinct.len() < 3 {
                return Err(AppError::bad_call(
                    "the value list needs three distinct values",
                ));
            }
            if !integer && !unit_ok(unit_type, &self.context) {
                return Err(AppError::bad_call("the unit type is not a unit"));
            }
            distinct.sort_by(f64::total_cmp);
            let (lo, hi) = (distinct[0], distinct[distinct.len() - 1]);
            Ok(self.push(
                parent,
                id,
                name,
                InputKind::Slider(SliderData {
                    integer,
                    unit_type: if integer {
                        String::new()
                    } else {
                        unit_type.to_owned()
                    },
                    minimum: lo,
                    maximum: hi,
                    values: if has_two_sliders {
                        vec![lo, hi]
                    } else {
                        vec![lo]
                    },
                    value_list: distinct,
                    spin_step: 1.0,
                    text: (String::new(), String::new()),
                }),
            ))
        })
    }

    /// `addFloatSpinnerCommandInput` / `addIntegerSpinnerCommandInput`.
    ///
    /// # Errors
    /// Code 3 for a bad id, `maximum <= minimum`, a step that is not positive, an initial
    /// value outside `[minimum, maximum]`, or a bad unit.
    #[allow(clippy::too_many_arguments)]
    pub fn add_spinner_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        integer: bool,
        unit_type: &str,
        minimum: f64,
        maximum: f64,
        spin_step: f64,
        initial: f64,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            if maximum.partial_cmp(&minimum) != Some(std::cmp::Ordering::Greater) {
                return Err(AppError::bad_call("the maximum must be above the minimum"));
            }
            if spin_step.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
                return Err(AppError::bad_call("the step must be positive"));
            }
            if !(minimum..=maximum).contains(&initial) {
                return Err(AppError::bad_call("the initial value is out of range"));
            }
            if !integer && !unit_ok(unit_type, &self.context) {
                return Err(AppError::bad_call("the unit type is not a unit"));
            }
            let expression = if integer {
                String::new()
            } else {
                self.format(initial, unit_type)
            };
            Ok(self.push(
                parent,
                id,
                name,
                InputKind::Spinner {
                    integer,
                    unit_type: if integer {
                        String::new()
                    } else {
                        unit_type.to_owned()
                    },
                    minimum,
                    maximum,
                    spin_step,
                    value: initial,
                    expression,
                    valid: true,
                },
            ))
        })
    }

    /// `addTextBoxCommandInput`: basic HTML (b, i, br, a href).
    ///
    /// # Errors
    /// Code 3 for a bad id or `num_rows < 1`.
    pub fn add_text_box_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        formatted_text: &str,
        num_rows: i32,
        is_read_only: bool,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            if num_rows < 1 {
                return Err(AppError::bad_call("a text box needs at least one row"));
            }
            Ok(self.push(
                parent,
                id,
                name,
                InputKind::TextBox {
                    formatted: formatted_text.to_owned(),
                    text: strip_markup(formatted_text),
                    num_rows,
                    is_read_only,
                },
            ))
        })
    }

    /// `addGroupCommandInput`: an expanded group without the enable check box.
    ///
    /// # Errors
    /// Code 3 for a bad id.
    pub fn add_group_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            Ok(self.push(
                parent,
                id,
                name,
                InputKind::Group {
                    is_expanded: true,
                    check_box_displayed: false,
                    check_box_checked: false,
                },
            ))
        })
    }

    /// `addTabCommandInput`: tabs exist only at the top level and need a name or an icon.
    /// The first tab is active.
    ///
    /// # Errors
    /// Code 3 for a bad id, a parent (tabs cannot nest in groups or tabs), or no name and
    /// no icon.
    pub fn add_tab_input(
        &mut self,
        id: &str,
        name: &str,
        resource_folder: &str,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            if name.is_empty() && resource_folder.is_empty() {
                return Err(AppError::bad_call("a tab needs a name or an icon"));
            }
            let first = !self
                .iter()
                .any(|(_, i)| matches!(i.kind, InputKind::Tab { .. }));
            Ok(self.push(
                None,
                id,
                name,
                InputKind::Tab {
                    resource_folder: resource_folder.to_owned(),
                    is_active: first,
                },
            ))
        })
    }

    /// `addTabCommandInput` under a group or tab: always refused.
    ///
    /// # Errors
    /// Code 3.
    pub fn add_nested_tab_input(&mut self, parent: InputId, id: &str) -> AppResult<InputId> {
        api(|| {
            let _ = (parent, id);
            Err(AppError::bad_call(
                "a tab cannot be added under a group or tab",
            ))
        })
    }

    /// `addImageCommandInput`: a PNG file.
    ///
    /// # Errors
    /// Code 3 for a bad id or a file that is not an existing `.png`.
    pub fn add_image_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        image_file: &str,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            check_png(image_file)?;
            Ok(self.push(
                parent,
                id,
                name,
                InputKind::Image {
                    image_file: image_file.to_owned(),
                    scale_factor: 1.0,
                },
            ))
        })
    }

    /// `addDirectionCommandInput`.
    ///
    /// # Errors
    /// Code 3 for a bad id.
    pub fn add_direction_input(
        &mut self,
        parent: Option<InputId>,
        id: &str,
        name: &str,
        resource_folder: &str,
    ) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            Ok(self.push(
                parent,
                id,
                name,
                InputKind::Direction {
                    is_flipped: false,
                    resource_folder: resource_folder.to_owned(),
                },
            ))
        })
    }

    /// `addSeparatorCommandInput`.
    ///
    /// # Errors
    /// Code 3 for a bad id.
    pub fn add_separator_input(&mut self, parent: Option<InputId>, id: &str) -> AppResult<InputId> {
        api(|| {
            check_id(id)?;
            self.parent_check(parent)?;
            Ok(self.push(parent, id, "", InputKind::Separator))
        })
    }

    /// Deletes an input and the inputs nested in it.
    ///
    /// # Errors
    /// Code 4 for an input already deleted.
    pub fn delete(&mut self, id: InputId) -> AppResult<bool> {
        api(|| {
            self.get_mut(id)?.deleted = true;
            let mut stack = vec![id];
            while let Some(p) = stack.pop() {
                for c in self.children(p) {
                    self.inputs[c.0].deleted = true;
                    stack.push(c);
                }
            }
            Ok(true)
        })
    }

    // ----------------------------------------------------------------- value inputs

    /// Sets a value input's value (internal units); the expression becomes the value
    /// formatted in the input's unit.
    ///
    /// # Errors
    /// Code 3 for a distance or angle value outside its limits; code 3 for an input that is
    /// not a value input.
    pub fn set_value(&mut self, id: InputId, v: f64) -> AppResult<bool> {
        api(|| {
            let (unit, kind, min, max) = match &self.get_mut(id)?.kind {
                InputKind::Value {
                    unit_type,
                    kind,
                    minimum,
                    maximum,
                    ..
                } => (unit_type.clone(), *kind, *minimum, *maximum),
                _ => return Err(AppError::bad_call("not a value input")),
            };
            if kind != ValueKind::Plain && !limit_ok(v, min, max) {
                return Err(AppError::bad_call("the value is outside the limits"));
            }
            let text = self.format(v, &unit);
            if let InputKind::Value {
                expression,
                value,
                valid,
                ..
            } = &mut self.get_mut(id)?.kind
            {
                *expression = text;
                *value = v;
                *valid = true;
            }
            Ok(true)
        })
    }

    /// Sets a value or float-spinner input's expression; an expression that does not
    /// evaluate is stored and makes the input invalid (its value keeps the last valid
    /// value).
    ///
    /// # Errors
    /// Code 3 for an input without an expression.
    pub fn set_expression(&mut self, id: InputId, text: &str) -> AppResult<bool> {
        api(|| {
            let ctx = self.context.clone();
            match &mut self.get_mut(id)?.kind {
                InputKind::Value {
                    unit_type,
                    expression,
                    value,
                    valid,
                    ..
                } => {
                    *expression = text.to_owned();
                    match evaluate(text, unit_type, &ctx) {
                        Some(v) => {
                            *value = v;
                            *valid = true;
                        }
                        None => *valid = false,
                    }
                    Ok(true)
                }
                InputKind::Spinner {
                    integer: false,
                    unit_type,
                    expression,
                    value,
                    valid,
                    minimum,
                    maximum,
                    ..
                } => {
                    *expression = text.to_owned();
                    match evaluate(text, unit_type, &ctx)
                        .filter(|v| (*minimum..=*maximum).contains(v))
                    {
                        Some(v) => {
                            *value = v;
                            *valid = true;
                        }
                        None => *valid = false,
                    }
                    Ok(true)
                }
                _ => Err(AppError::bad_call("the input has no expression")),
            }
        })
    }

    /// Sets the lower limit of a value input.
    ///
    /// # Errors
    /// Code 3 for an angle minimum above the maximum or an input that is not a value input.
    pub fn set_minimum_value(&mut self, id: InputId, v: f64) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Value {
                kind,
                minimum,
                maximum,
                ..
            } => {
                if *kind == ValueKind::Angle && maximum.on && v > maximum.value {
                    return Err(AppError::bad_call("the minimum is above the maximum"));
                }
                if *kind == ValueKind::Distance && !minimum.on {
                    minimum.inclusive = true;
                }
                minimum.on = true;
                minimum.value = v;
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a value input")),
        })
    }

    /// Sets the upper limit of a value input.
    ///
    /// # Errors
    /// Code 3 for an angle maximum below the minimum or an input that is not a value input.
    pub fn set_maximum_value(&mut self, id: InputId, v: f64) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Value {
                kind,
                minimum,
                maximum,
                ..
            } => {
                if *kind == ValueKind::Angle && minimum.on && v < minimum.value {
                    return Err(AppError::bad_call("the maximum is below the minimum"));
                }
                if *kind == ValueKind::Distance && !maximum.on {
                    maximum.inclusive = true;
                }
                maximum.on = true;
                maximum.value = v;
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a value input")),
        })
    }

    /// Turns a limit of a value input on or off (`isMinimumLimited`/`hasMinimumValue` and
    /// the maximum pair). Distance and angle inputs only accept `false` (removing the
    /// limit).
    ///
    /// # Errors
    /// Code 3 for `true` on a distance or angle input.
    pub fn set_limited(&mut self, id: InputId, maximum_side: bool, on: bool) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Value {
                kind,
                minimum,
                maximum,
                ..
            } => {
                if on && *kind != ValueKind::Plain {
                    return Err(AppError::bad_call("set a limit value to turn the limit on"));
                }
                if maximum_side {
                    maximum.on = on;
                } else {
                    minimum.on = on;
                }
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a value input")),
        })
    }

    /// Sets whether a limit value itself is allowed.
    ///
    /// # Errors
    /// Code 3 for an input that is not a value input.
    pub fn set_limit_inclusive(
        &mut self,
        id: InputId,
        maximum_side: bool,
        inclusive: bool,
    ) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Value {
                minimum, maximum, ..
            } => {
                if maximum_side {
                    maximum.inclusive = inclusive;
                } else {
                    minimum.inclusive = inclusive;
                }
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a value input")),
        })
    }

    // ------------------------------------------------------------- selection inputs

    /// Adds a filter by name.
    ///
    /// # Errors
    /// Code 3 for a name that is not a selection filter (the list is unchanged) or an input
    /// that is not a selection input.
    pub fn add_selection_filter(&mut self, id: InputId, filter: &str) -> AppResult<bool> {
        api(|| {
            if !is_selection_filter(filter) {
                return Err(AppError::bad_call("unknown selection filter"));
            }
            match &mut self.get_mut(id)?.kind {
                InputKind::Selection { filters, .. } => {
                    filters.push(filter.to_owned());
                    Ok(true)
                }
                _ => Err(AppError::bad_call("not a selection input")),
            }
        })
    }

    /// Removes every filter (any entity is accepted again).
    ///
    /// # Errors
    /// Code 3 for an input that is not a selection input.
    pub fn clear_selection_filter(&mut self, id: InputId) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Selection { filters, .. } => {
                filters.clear();
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a selection input")),
        })
    }

    /// Sets the selection count limits (0: no limit). The values are stored as given, an
    /// inverted pair included.
    ///
    /// # Errors
    /// Code 3 for an input that is not a selection input.
    pub fn set_selection_limits(&mut self, id: InputId, min: usize, max: usize) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Selection {
                minimum, maximum, ..
            } => {
                // The stored limits are 32-bit.
                *minimum = min & 0xffff_ffff;
                *maximum = max & 0xffff_ffff;
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a selection input")),
        })
    }

    /// Adds an entity to a selection input.
    ///
    /// # Errors
    /// Code 3 when the entity fails the filters, the maximum would be exceeded, or the input
    /// is not a selection input.
    pub fn add_selection(&mut self, id: InputId, selection: Selection) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Selection {
                filters,
                selections,
                maximum,
                ..
            } => {
                if !filters.is_empty()
                    && !filters.iter().any(|f| selection.entity.matches_filter(f))
                {
                    return Err(AppError::bad_call("the entity does not pass the filter"));
                }
                if *maximum != 0 && selections.len() >= *maximum {
                    return Err(AppError::bad_call("the selection is full"));
                }
                selections.push(selection);
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a selection input")),
        })
    }

    /// Removes every picked entity.
    ///
    /// # Errors
    /// Code 3 for an input that is not a selection input.
    pub fn clear_selection(&mut self, id: InputId) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Selection { selections, .. } => {
                selections.clear();
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a selection input")),
        })
    }

    /// Gives a selection input the focus (only one input has it).
    ///
    /// # Errors
    /// Code 3 for an invisible input or an input that is not a selection input.
    pub fn set_has_focus(&mut self, id: InputId, focus: bool) -> AppResult<bool> {
        api(|| {
            let input = self.get_mut(id)?;
            if !input.is_visible {
                return Err(AppError::bad_call("the input is not visible"));
            }
            if !matches!(input.kind, InputKind::Selection { .. }) {
                return Err(AppError::bad_call("not a selection input"));
            }
            if focus {
                for i in &mut self.inputs {
                    if let InputKind::Selection { has_focus, .. } = &mut i.kind {
                        *has_focus = false;
                    }
                }
            }
            if let InputKind::Selection { has_focus, .. } = &mut self.inputs[id.0].kind {
                *has_focus = focus;
            }
            Ok(true)
        })
    }

    // ------------------------------------------------------------- generic switches

    /// Shows or hides an input; hiding a selection input clears its selections.
    ///
    /// # Errors
    /// Code 4 for a deleted input.
    pub fn set_visible(&mut self, id: InputId, visible: bool) -> AppResult<bool> {
        api(|| {
            let input = self.get_mut(id)?;
            input.is_visible = visible;
            if !visible && let InputKind::Selection { selections, .. } = &mut input.kind {
                selections.clear();
            }
            Ok(true)
        })
    }

    /// Enables or disables an input; on a selection input this acts as the focus and is
    /// refused while it is invisible.
    ///
    /// # Errors
    /// Code 3 for an invisible selection input.
    pub fn set_enabled(&mut self, id: InputId, enabled: bool) -> AppResult<bool> {
        api(|| {
            let input = self.get_mut(id)?;
            if matches!(input.kind, InputKind::Selection { .. }) {
                if !input.is_visible {
                    return Err(AppError::bad_call("the input is not visible"));
                }
                input.is_enabled = enabled;
                return self.set_has_focus(id, enabled);
            }
            input.is_enabled = enabled;
            Ok(true)
        })
    }

    /// Writes a handle of a slider.
    ///
    /// # Errors
    /// Code 3 for the second handle of a one-handle slider or a value the slider refuses.
    pub fn set_slider_value(&mut self, id: InputId, handle: usize, v: f64) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Slider(s) => {
                if handle >= s.values.len() {
                    return Err(AppError::bad_call("the slider has one handle"));
                }
                if !s.is_value_valid(handle, v) {
                    return Err(AppError::bad_call("the slider refuses the value"));
                }
                s.values[handle] = if s.integer { v } else { f64::from(v as f32) };
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a slider")),
        })
    }

    /// Sets a slider's spin step.
    ///
    /// # Errors
    /// Code 3 for a step that is not positive.
    pub fn set_slider_spin_step(&mut self, id: InputId, step: f64) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Slider(s) => {
                if step.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater) {
                    return Err(AppError::bad_call("the step must be positive"));
                }
                s.spin_step = step;
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a slider")),
        })
    }

    /// Writes the value of a spinner, which must stay within its range.
    ///
    /// # Errors
    /// Code 3 for a value outside the range.
    pub fn set_spinner_value(&mut self, id: InputId, v: f64) -> AppResult<bool> {
        api(|| {
            let (integer, unit, lo, hi) = match &self.get_mut(id)?.kind {
                InputKind::Spinner {
                    integer,
                    unit_type,
                    minimum,
                    maximum,
                    ..
                } => (*integer, unit_type.clone(), *minimum, *maximum),
                _ => return Err(AppError::bad_call("not a spinner")),
            };
            if !(lo..=hi).contains(&v) {
                return Err(AppError::bad_call("the value is outside the range"));
            }
            let text = if integer {
                String::new()
            } else {
                self.format(v, &unit)
            };
            if let InputKind::Spinner {
                value,
                expression,
                valid,
                ..
            } = &mut self.get_mut(id)?.kind
            {
                *value = v;
                *expression = text;
                *valid = true;
            }
            Ok(true)
        })
    }

    /// Writes the formatted text of a text box (the plain text follows with the markup
    /// removed).
    ///
    /// # Errors
    /// Code 3 for an input that is not a text box.
    pub fn set_formatted_text(&mut self, id: InputId, value: &str) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::TextBox {
                formatted, text, ..
            } => {
                *formatted = value.to_owned();
                *text = strip_markup(value);
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a text box")),
        })
    }

    /// Writes the plain text of a text box literally; the formatted text is cleared.
    ///
    /// # Errors
    /// Code 3 for an input that is not a text box.
    pub fn set_plain_text(&mut self, id: InputId, value: &str) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::TextBox {
                formatted, text, ..
            } => {
                formatted.clear();
                value.clone_into(text);
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a text box")),
        })
    }

    /// Sets the number of rows of a text box.
    ///
    /// # Errors
    /// Code 3 for fewer than one row.
    pub fn set_num_rows(&mut self, id: InputId, rows: i32) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::TextBox { num_rows, .. } => {
                if rows < 1 {
                    return Err(AppError::bad_call("a text box needs at least one row"));
                }
                *num_rows = rows;
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a text box")),
        })
    }

    /// Expands or collapses a group; a group nested in another group may only collapse while
    /// its enable check box is shown.
    ///
    /// # Errors
    /// Code 3 when the group may not collapse.
    pub fn set_expanded(&mut self, id: InputId, expanded: bool) -> AppResult<bool> {
        api(|| {
            let nested = self
                .get_mut(id)?
                .parent
                .is_some_and(|p| matches!(self.inputs[p.0].kind, InputKind::Group { .. }));
            match &mut self.get_mut(id)?.kind {
                InputKind::Group {
                    is_expanded,
                    check_box_displayed,
                    ..
                } => {
                    if !expanded && nested && !*check_box_displayed {
                        return Err(AppError::bad_call(
                            "a nested group without its check box stays expanded",
                        ));
                    }
                    *is_expanded = expanded;
                    Ok(true)
                }
                _ => Err(AppError::bad_call("not a group")),
            }
        })
    }

    /// Shows or hides a group's enable check box.
    ///
    /// # Errors
    /// Code 3 for an input that is not a group.
    pub fn set_check_box_displayed(&mut self, id: InputId, shown: bool) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Group {
                check_box_displayed,
                ..
            } => {
                *check_box_displayed = shown;
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a group")),
        })
    }

    /// Reads a group's enable check box.
    ///
    /// # Errors
    /// Code 3 when the check box is not shown.
    pub fn check_box_checked(&self, id: InputId) -> AppResult<bool> {
        api(|| match self.get(id).map(|i| &i.kind) {
            Some(InputKind::Group {
                check_box_displayed: true,
                check_box_checked,
                ..
            }) => Ok(*check_box_checked),
            Some(InputKind::Group { .. }) => {
                Err(AppError::bad_call("the group shows no check box"))
            }
            _ => Err(AppError::bad_call("not a group")),
        })
    }

    /// Writes a group's enable check box.
    ///
    /// # Errors
    /// Code 3 when the check box is not shown.
    pub fn set_check_box_checked(&mut self, id: InputId, checked: bool) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::Group {
                check_box_displayed: true,
                check_box_checked,
                ..
            } => {
                *check_box_checked = checked;
                Ok(true)
            }
            InputKind::Group { .. } => Err(AppError::bad_call("the group shows no check box")),
            _ => Err(AppError::bad_call("not a group")),
        })
    }

    /// Activates a tab (the others become inactive).
    ///
    /// # Errors
    /// Code 3 for an input that is not a tab.
    pub fn activate_tab(&mut self, id: InputId) -> AppResult<bool> {
        api(|| {
            if !matches!(self.get_mut(id)?.kind, InputKind::Tab { .. }) {
                return Err(AppError::bad_call("not a tab"));
            }
            for (k, i) in self.inputs.iter_mut().enumerate() {
                if let InputKind::Tab { is_active, .. } = &mut i.kind {
                    *is_active = k == id.0;
                }
            }
            Ok(true)
        })
    }

    /// Sets the visible rows of a drop-down.
    ///
    /// # Errors
    /// Code 3 for fewer than one row.
    pub fn set_max_visible_items(&mut self, id: InputId, rows: i32) -> AppResult<bool> {
        api(|| match &mut self.get_mut(id)?.kind {
            InputKind::List {
                max_visible_items, ..
            } => {
                if rows < 1 {
                    return Err(AppError::bad_call("at least one row"));
                }
                *max_visible_items = rows;
                Ok(true)
            }
            _ => Err(AppError::bad_call("not a list")),
        })
    }

    /// The items of a list input, for editing.
    ///
    /// # Errors
    /// Code 3 for an input that is not a list input.
    pub fn list_items_mut(&mut self, id: InputId) -> AppResult<&mut ListItems> {
        match &mut self.get_mut(id)?.kind {
            InputKind::List { items, .. } => Ok(items),
            _ => Err(AppError::bad_call("not a list")),
        }
    }

    /// Sets an image input's file.
    ///
    /// # Errors
    /// Code 3 for a file that is not an existing `.png`.
    pub fn set_image_file(&mut self, id: InputId, file: &str) -> AppResult<bool> {
        api(|| {
            check_png(file)?;
            match &mut self.get_mut(id)?.kind {
                InputKind::Image { image_file, .. } => {
                    file.clone_into(image_file);
                    Ok(true)
                }
                _ => Err(AppError::bad_call("not an image")),
            }
        })
    }

    /// Whether every visible value input evaluates and every visible selection input holds
    /// at least its minimum count (what enables the confirm button).
    #[must_use]
    pub fn are_valid(&self) -> bool {
        self.iter().all(|(_, i)| {
            if !i.is_visible {
                return true;
            }
            match &i.kind {
                InputKind::Value {
                    valid,
                    value,
                    minimum,
                    maximum,
                    ..
                } => *valid && limit_ok(*value, *minimum, *maximum),
                InputKind::Spinner { valid, .. } => *valid,
                InputKind::Selection {
                    selections,
                    minimum,
                    ..
                } => selections.len() >= *minimum,
                _ => true,
            }
        })
    }

    /// The value of a value input (internal units); `None` for another kind.
    #[must_use]
    pub fn value(&self, id: InputId) -> Option<f64> {
        match self.get(id).map(|i| &i.kind) {
            Some(InputKind::Value { value, .. } | InputKind::Spinner { value, .. }) => Some(*value),
            _ => None,
        }
    }
}

fn check_png(file: &str) -> AppResult<()> {
    let path = std::path::Path::new(file);
    let png = path
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("png"));
    if !png || !path.is_file() {
        return Err(AppError::bad_call("the image must be an existing PNG file"));
    }
    Ok(())
}

/// The plain text of basic HTML: tags are dropped (a line break tag adds nothing) and the
/// five character entities are decoded.
#[must_use]
pub fn strip_markup(html: &str) -> String {
    let mut out = String::with_capacity(html.len());
    let mut in_tag = false;
    for c in html.chars() {
        match c {
            '<' => in_tag = true,
            '>' if in_tag => in_tag = false,
            _ if !in_tag => out.push(c),
            _ => {}
        }
    }
    out.replace("&lt;", "<")
        .replace("&gt;", ">")
        .replace("&quot;", "\"")
        .replace("&#39;", "'")
        .replace("&amp;", "&")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::last_error;
    use crate::selection::{EntityRef, Selection};
    use crate::values::ValueInput;

    fn inputs() -> CommandInputs {
        CommandInputs::new(UnitContext::default(), DisplaySettings::default())
    }

    #[test]
    fn root_view_flattens_and_ids_repeat() {
        let mut c = inputs();
        let g = c.add_group_input(None, "group", "Group").unwrap();
        let child = c
            .add_string_value_input(Some(g), "same", "Child", "")
            .unwrap();
        assert_eq!(c.count(), 2);
        assert_eq!(c.item_by_id("same").unwrap(), Some(child));
        c.add_string_value_input(None, "same", "A", "").unwrap();
        c.add_string_value_input(None, "same", "B", "").unwrap();
        assert_eq!(c.count(), 4);
        let ids: Vec<&str> = c.iter().map(|(_, i)| i.id.as_str()).collect();
        assert_eq!(ids, ["group", "same", "same", "same"]);
        assert_eq!(c.item_by_id("same").unwrap(), Some(child));
        assert_eq!(c.children(g), [child]);
        assert!(c.item_by_id("").is_err());
        assert_eq!(last_error().0, 3);
        assert_eq!(c.item_by_id("missing").unwrap(), None);
        assert!(c.item(4).is_err());
        assert!(
            c.add_bool_value_input(None, "a.b", "x", true, "", false)
                .is_err()
        );
        // Deleting the group deletes its child.
        c.delete(g).unwrap();
        assert_eq!(c.count(), 2);
    }

    #[test]
    fn value_limits_per_kind() {
        let mut c = inputs();
        let d = c
            .add_distance_value_input(None, "d", "D", &ValueInput::by_real(1.0))
            .unwrap();
        c.set_minimum_value(d, 0.5).unwrap();
        c.set_maximum_value(d, 2.0).unwrap();
        assert!(c.set_value(d, 3.0).is_err());
        assert!(c.set_value(d, 1.5).unwrap());
        assert_eq!(c.value(d), Some(1.5));
        assert!(c.set_limited(d, false, true).is_err());
        assert!(c.set_limited(d, false, false).unwrap());
        let a = c
            .add_angle_value_input(None, "a", "A", &ValueInput::by_string("30 deg"))
            .unwrap();
        assert!((c.value(a).unwrap() - std::f64::consts::FRAC_PI_6).abs() < 1e-12);
        c.set_maximum_value(a, 1.0).unwrap();
        assert!(c.set_minimum_value(a, 2.0).is_err());
        let p = c
            .add_value_input(None, "p", "P", "mm", &ValueInput::by_string("12"))
            .unwrap();
        assert!((c.value(p).unwrap() - 1.2).abs() < 1e-12);
        // The plain value setter does not check limits.
        c.set_maximum_value(p, 1.0).unwrap();
        assert!(c.set_value(p, 5.0).unwrap());
        assert!(!c.are_valid());
        // A bad expression is stored, the value keeps the last valid one.
        c.set_value(p, 0.5).unwrap();
        c.set_expression(p, "1+").unwrap();
        assert_eq!(c.value(p), Some(0.5));
        assert!(!c.are_valid());
        assert!(
            c.add_value_input(None, "u", "U", "badxx", &ValueInput::by_real(1.0))
                .is_err()
        );
    }

    #[test]
    fn slider_list_and_validity() {
        let mut c = inputs();
        let s = c
            .add_slider_list_input(None, "s", "S", false, "cm", &[5.0, 3.0, 3.0, 7.0], true)
            .unwrap();
        match &c.get(s).unwrap().kind {
            InputKind::Slider(d) => {
                assert_eq!(d.value_list, [3.0, 5.0, 7.0]);
                assert_eq!(d.values, [3.0, 7.0]);
            }
            _ => panic!(),
        }
        assert!(
            c.add_slider_list_input(None, "t", "T", false, "cm", &[1.0, 2.0, 2.0], false)
                .is_err()
        );
        assert!(
            c.add_slider_list_input(None, "t", "T", true, "", &[], false)
                .is_err()
        );
        assert!(
            c.add_slider_list_input(None, "t", "T", true, "", &[1.0], true)
                .is_err()
        );
        // Handle 0 must stay below handle 1 and on the list.
        assert!(c.set_slider_value(s, 0, 5.0).unwrap());
        assert!(c.set_slider_value(s, 0, 7.0).is_err());
        assert!(c.set_slider_value(s, 0, 4.0).is_err());
        let r = c
            .add_slider_input(None, "r", "R", true, "", 2.0, 8.0, true)
            .unwrap();
        match &c.get(r).unwrap().kind {
            InputKind::Slider(d) => assert_eq!(d.values, [2.0, 8.0]),
            _ => panic!(),
        }
        assert!(
            c.add_slider_input(None, "q", "Q", true, "", 2.0, 2.0, false)
                .is_err()
        );
        assert!(c.set_slider_spin_step(r, 0.0).is_err());
        let one = c
            .add_slider_input(None, "o", "O", false, "cm", 0.0, 1.0, false)
            .unwrap();
        assert!(c.set_slider_value(one, 1, 0.5).is_err());
        // Down to min − 1e-6 passes, further below fails.
        assert!(c.set_slider_value(one, 0, -0.000_000_5).unwrap());
        assert!(c.set_slider_value(one, 0, -0.01).is_err());
        assert!(c.set_slider_value(one, 0, f64::NAN).unwrap());
    }

    #[test]
    fn spinner_rules() {
        let mut c = inputs();
        assert!(
            c.add_spinner_input(None, "i", "I", true, "", 1.0, 5.0, 0.0, 2.0)
                .is_err()
        );
        assert!(
            c.add_spinner_input(None, "i", "I", true, "", 1.0, 5.0, 1.0, 10.0)
                .is_err()
        );
        assert!(
            c.add_spinner_input(None, "i", "I", true, "", 5.0, 5.0, 1.0, 5.0)
                .is_err()
        );
        let i = c
            .add_spinner_input(None, "i", "I", true, "", 1.0, 5.0, 1.0, 2.0)
            .unwrap();
        assert!(c.set_spinner_value(i, 6.0).is_err());
        assert!(c.set_spinner_value(i, 5.0).unwrap());
        let f = c
            .add_spinner_input(None, "f", "F", false, "mm", 0.0, 10.0, 0.1, 1.0)
            .unwrap();
        c.set_expression(f, "20 mm").unwrap();
        assert_eq!(c.value(f), Some(2.0));
        c.set_expression(f, "200 mm").unwrap();
        assert!(!c.are_valid());
    }

    #[test]
    fn list_items_rules() {
        let mut c = inputs();
        let d = c
            .add_list_input(None, "d", "D", ListKind::DropDown(DropDownStyle::TextList))
            .unwrap();
        let items = c.list_items_mut(d).unwrap();
        items.add("a", true, "", -1).unwrap();
        items.add("b", true, "", -1).unwrap();
        assert_eq!(items.selected(), Some(1));
        assert!(items.add("c", false, "", -2).is_err());
        assert!(items.add("c", false, "", 2).is_err());
        items.add("first", false, "", 0).unwrap();
        assert_eq!(items.item(0).unwrap().name, "first");
        assert!(items.delete(2).is_err());
        items.add_separator(-1).unwrap();
        assert!(!items.item(3).unwrap().is_selected);
        let r = c
            .add_list_input(None, "r", "R", ListKind::RadioGroup)
            .unwrap();
        assert!(
            c.list_items_mut(r)
                .unwrap()
                .add("x", false, "icon", -1)
                .is_err()
        );
        let b = c
            .add_list_input(None, "b", "B", ListKind::ButtonRow(true))
            .unwrap();
        let row = c.list_items_mut(b).unwrap();
        row.add("ignored", true, "i", -1).unwrap();
        row.add("ignored", true, "i", -1).unwrap();
        assert_eq!(row.item(0).unwrap().name, "");
        assert!(row.item(0).unwrap().is_selected && row.item(1).unwrap().is_selected);
        assert!(row.add_separator(-1).is_err());
        assert!(c.set_max_visible_items(d, 0).is_err());
    }

    #[test]
    fn selection_input_rules() {
        let mut c = inputs();
        let s = c.add_selection_input(None, "s", "S", "Pick").unwrap();
        assert!(c.add_selection_filter(s, "InvalidFilter").is_err());
        c.add_selection_filter(s, "SolidBodies").unwrap();
        let body = Selection::new(EntityRef::new("SolidBodies", "b1"), None);
        let face = Selection::new(EntityRef::new("PlanarFaces", "f1"), None);
        assert!(c.add_selection(s, face).is_err());
        c.add_selection(s, body.clone()).unwrap();
        // The default limits are exactly one.
        assert!(c.add_selection(s, body.clone()).is_err());
        c.set_selection_limits(s, 4, 2).unwrap();
        match &c.get(s).unwrap().kind {
            InputKind::Selection {
                minimum, maximum, ..
            } => assert_eq!((*minimum, *maximum), (4, 2)),
            _ => panic!(),
        }
        c.set_selection_limits(s, 0, 0).unwrap();
        c.add_selection(s, body.clone()).unwrap();
        c.add_selection(s, body).unwrap();
        c.set_visible(s, false).unwrap();
        match &c.get(s).unwrap().kind {
            InputKind::Selection { selections, .. } => assert!(selections.is_empty()),
            _ => panic!(),
        }
        assert!(c.set_has_focus(s, true).is_err());
        assert!(c.set_enabled(s, true).is_err());
    }

    #[test]
    fn text_group_tab_rules() {
        let mut c = inputs();
        let t = c
            .add_text_box_input(None, "t", "T", "<b>A</b><br/>B", 2, false)
            .unwrap();
        match &c.get(t).unwrap().kind {
            InputKind::TextBox {
                formatted, text, ..
            } => {
                assert_eq!(formatted, "<b>A</b><br/>B");
                assert_eq!(text, "AB");
            }
            _ => panic!(),
        }
        c.set_plain_text(t, "<b>x</b>").unwrap();
        match &c.get(t).unwrap().kind {
            InputKind::TextBox {
                formatted, text, ..
            } => {
                assert_eq!(formatted, "");
                assert_eq!(text, "<b>x</b>");
            }
            _ => panic!(),
        }
        assert!(c.set_num_rows(t, 0).is_err());
        assert!(c.add_text_box_input(None, "u", "U", "", 0, false).is_err());
        let outer = c.add_group_input(None, "outer", "Outer").unwrap();
        let inner = c.add_group_input(Some(outer), "inner", "Inner").unwrap();
        assert!(c.set_expanded(inner, false).is_err());
        c.set_check_box_displayed(inner, true).unwrap();
        assert!(c.set_expanded(inner, false).unwrap());
        assert!(c.set_expanded(outer, false).unwrap());
        assert!(c.check_box_checked(outer).is_err());
        assert!(c.set_check_box_checked(inner, true).unwrap());
        assert!(c.check_box_checked(inner).unwrap());
        assert!(c.add_tab_input("tab", "", "").is_err());
        let t1 = c.add_tab_input("t1", "One", "").unwrap();
        let t2 = c.add_tab_input("t2", "Two", "").unwrap();
        assert!(c.add_nested_tab_input(outer, "t3").is_err());
        c.activate_tab(t2).unwrap();
        assert!(matches!(
            c.get(t1).unwrap().kind,
            InputKind::Tab {
                is_active: false,
                ..
            }
        ));
        assert!(matches!(
            c.get(t2).unwrap().kind,
            InputKind::Tab {
                is_active: true,
                ..
            }
        ));
        assert!(c.add_image_input(None, "img", "I", "missing.png").is_err());
        let sep = c.add_separator_input(Some(outer), "sep").unwrap();
        assert_eq!(c.get(sep).unwrap().parent, Some(outer));
        let leaf = c.add_string_value_input(None, "leaf", "L", "").unwrap();
        assert!(c.add_string_value_input(Some(leaf), "x", "X", "").is_err());
    }

    #[test]
    fn markup_stripping() {
        assert_eq!(strip_markup("a &amp; <i>b</i> &lt;c&gt;"), "a & b <c>");
        assert_eq!(strip_markup("<a href=\"x\">link</a>"), "link");
    }
}

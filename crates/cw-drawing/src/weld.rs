//! Weld symbol content (drawing spec §18.8): the two sides, the tail, the per-type option
//! objects and the rules that tie them to the drawing standard.
//!
//! ISO weld types are the values below 30 (and anything above 49); ASME types are 30..=49.
//! A weld input remembers the standard of the drawing it was created for, and every side and
//! option object checks its values against that standard as they are set.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicU64, Ordering};

use serde::{Deserialize, Serialize};

use crate::enums::{
    MethodTypes, WeldContourTypes, WeldDistanceTypes, WeldIdentificationLineTypes,
    WeldProcessTypes, WeldStaggerTypes, WeldSymbolTypes,
};
use crate::error::{DrawingError, DrawingResult};

static NEXT_OWNER: AtomicU64 = AtomicU64::new(1);

/// True for the ASME weld types (30..=49).
#[must_use]
pub fn is_asme_type(t: WeldSymbolTypes) -> bool {
    (30..=49).contains(&t.to_raw())
}

/// Types for which a stagger is kept (both sides must carry the same one).
pub const STAGGER_TYPES: &[WeldSymbolTypes] = &[
    WeldSymbolTypes::Fillet,
    WeldSymbolTypes::SquareButt,
    WeldSymbolTypes::VButt,
    WeldSymbolTypes::VButtBroadRootFace,
    WeldSymbolTypes::BevelButt,
    WeldSymbolTypes::BevelButtBroadRootFace,
    WeldSymbolTypes::UButt,
    WeldSymbolTypes::JButt,
    WeldSymbolTypes::FlareV,
    WeldSymbolTypes::FlareBevel,
    WeldSymbolTypes::SteepFlankedVButt,
    WeldSymbolTypes::SteepFlankedBevelButt,
    WeldSymbolTypes::FlangedButt,
    WeldSymbolTypes::FilletAsme,
    WeldSymbolTypes::SquareGroove,
];

/// Types for which a spacer is kept (both sides must carry the same one).
pub const SPACER_TYPES: &[WeldSymbolTypes] = &[
    WeldSymbolTypes::VButt,
    WeldSymbolTypes::VButtBroadRootFace,
    WeldSymbolTypes::BevelButt,
    WeldSymbolTypes::BevelButtBroadRootFace,
    WeldSymbolTypes::UButt,
    WeldSymbolTypes::JButt,
    WeldSymbolTypes::SteepFlankedVButt,
    WeldSymbolTypes::SteepFlankedBevelButt,
];

/// Types that accept a second process on ASME drawings.
pub const ASME_SECOND_PROCESS_TYPES: &[WeldSymbolTypes] = &[
    WeldSymbolTypes::SquareGroove,
    WeldSymbolTypes::BevelGroove,
    WeldSymbolTypes::JGroove,
    WeldSymbolTypes::FlareBevelGroove,
];

/// Types that accept a second process on ISO drawings.
pub const ISO_SECOND_PROCESS_TYPES: &[WeldSymbolTypes] = &[
    WeldSymbolTypes::SquareButt,
    WeldSymbolTypes::BevelButt,
    WeldSymbolTypes::BevelButtBroadRootFace,
    WeldSymbolTypes::JButt,
    WeldSymbolTypes::FlareBevel,
    WeldSymbolTypes::SteepFlankedVButt,
    WeldSymbolTypes::SteepFlankedBevelButt,
];

fn second_process_eligible(asme: bool, t: WeldSymbolTypes) -> bool {
    if asme {
        ASME_SECOND_PROCESS_TYPES.contains(&t)
    } else {
        ISO_SECOND_PROCESS_TYPES.contains(&t)
    }
}

/// The option classes of weld types; each lists the text fields it carries.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[allow(missing_docs)]
pub enum WeldOptionClass {
    Fillet,
    SquareButt,
    VButt,
    PlugCircularHoles,
    PlugSlots,
    Spot,
    Seam,
    Edge,
    Sized,
    Overlay,
    Stake,
    BackRunOrBacking,
    FilletAsme,
    SquareGroove,
    ScarfGroove,
    VGroove,
    PlugAsme,
    SlotAsme,
    StudAsme,
    SpotAsme,
    SeamAsme,
    Surfacing,
    NondestructiveExamination,
}

const ISO_LAYOUT: &[&str] = &[
    "startPoint",
    "endPoint",
    "fromValue",
    "toValue",
    "number",
    "length",
    "spacing",
];
const ASME_LAYOUT: &[&str] = &["length", "pitch"];

/// Distance layout family of an option class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Layout {
    None,
    Iso,
    Asme,
}

impl WeldOptionClass {
    fn layout(self) -> Layout {
        use WeldOptionClass as C;
        match self {
            C::Fillet
            | C::SquareButt
            | C::VButt
            | C::PlugSlots
            | C::Seam
            | C::Edge
            | C::Sized
            | C::Stake
            | C::BackRunOrBacking => Layout::Iso,
            C::FilletAsme
            | C::SquareGroove
            | C::ScarfGroove
            | C::VGroove
            | C::SlotAsme
            | C::SeamAsme => Layout::Asme,
            _ => Layout::None,
        }
    }

    fn own_fields(self) -> &'static [&'static str] {
        use WeldOptionClass as C;
        match self {
            C::Fillet => &["size", "penetrationDepth"],
            C::SquareButt => &["rootGap", "penetrationDepth"],
            C::VButt => &["rootGap", "penetrationDepth", "includedAngle"],
            C::PlugCircularHoles => &[
                "number",
                "length",
                "spacing",
                "fillingDepth",
                "countersinkAngle",
                "diameter",
            ],
            C::PlugSlots => &["fillingDepth", "width", "countersinkAngle"],
            C::Spot => &["diameter", "number", "spacing"],
            C::Seam => &["width"],
            C::Edge | C::BackRunOrBacking | C::FilletAsme | C::Surfacing => &["size"],
            C::Sized => &["rootGap", "includedAngle", "size"],
            C::Overlay => &["thickness"],
            C::Stake => &["penetrationDepth"],
            C::SquareGroove => &["gap", "size"],
            C::ScarfGroove => &["gap", "size", "angle"],
            C::VGroove => &["gap", "size", "angle", "grooveDepth"],
            C::PlugAsme => &["fillingDepth", "countersink", "diameter", "number", "pitch"],
            C::SlotAsme => &["fillingDepth", "countersink", "width", "number"],
            C::StudAsme => &["diameter", "number", "pitch"],
            C::SpotAsme => &["size", "number", "pitch"],
            C::SeamAsme => &["size", "number"],
            C::NondestructiveExamination => &["test", "eitherSide", "number"],
        }
    }

    /// Every text field of the class, inherited layout fields first.
    #[must_use]
    pub fn fields(self) -> Vec<&'static str> {
        let mut out: Vec<&'static str> = match self.layout() {
            Layout::Iso => ISO_LAYOUT.to_vec(),
            Layout::Asme => ASME_LAYOUT.to_vec(),
            Layout::None => Vec::new(),
        };
        for f in self.own_fields() {
            if !out.contains(f) {
                out.push(f);
            }
        }
        out
    }

    /// Whether the class has a distance type.
    #[must_use]
    pub fn has_distance_type(self) -> bool {
        self.layout() != Layout::None
    }

    /// Whether the class has the brazing flag (the groove classes).
    #[must_use]
    pub fn has_brazing(self) -> bool {
        matches!(
            self,
            WeldOptionClass::SquareGroove | WeldOptionClass::ScarfGroove | WeldOptionClass::VGroove
        )
    }

    /// The option class a weld type reads; `None` for the types without options.
    #[must_use]
    pub fn for_type(t: WeldSymbolTypes) -> Option<WeldOptionClass> {
        use WeldOptionClass as C;
        use WeldSymbolTypes as T;
        Some(match t {
            T::Fillet => C::Fillet,
            T::SquareButt | T::VButt | T::VButtBroadRootFace => C::SquareButt,
            T::BevelButt
            | T::BevelButtBroadRootFace
            | T::UButt
            | T::JButt
            | T::FlareV
            | T::FlareBevel
            | T::SteepFlankedVButt
            | T::SteepFlankedBevelButt => C::VButt,
            T::PlugCircularHoles => C::PlugCircularHoles,
            T::PlugSlots => C::PlugSlots,
            T::ResistanceSpot | T::FusionSpot | T::Stud => C::Spot,
            T::ResistanceSeam | T::FusionSeam => C::Seam,
            T::Edge => C::Edge,
            T::FlangedButt => C::Sized,
            T::Overlay => C::Overlay,
            T::Stake => C::Stake,
            T::BackRunOrBacking | T::RootReinforcement => C::BackRunOrBacking,
            T::FilletAsme | T::BackOrBacking | T::EdgeAsme => C::FilletAsme,
            T::SquareGroove => C::SquareGroove,
            T::ScarfGroove => C::ScarfGroove,
            T::VGroove
            | T::BevelGroove
            | T::UGroove
            | T::JGroove
            | T::FlareVGroove
            | T::FlareBevelGroove => C::VGroove,
            T::PlugAsme => C::PlugAsme,
            T::SlotAsme => C::SlotAsme,
            T::StudAsme => C::StudAsme,
            T::SpotOrProjection | T::SpotOnReferenceLine => C::SpotAsme,
            T::Seam | T::SeamOnReferenceLine => C::SeamAsme,
            T::Surfacing => C::Surfacing,
            T::NondestructiveExamination => C::NondestructiveExamination,
            T::None
            | T::UnspecifiedBacking
            | T::PermanentBacking
            | T::RemovableTemporaryBacking
            | T::ConsumableInsert => return None,
        })
    }
}

/// One option object: free text fields, the distance type and the brazing flag.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct WeldOptions {
    class: WeldOptionClass,
    asme: bool,
    distance_type: WeldDistanceTypes,
    fields: BTreeMap<String, String>,
    brazing: bool,
}

impl WeldOptions {
    fn new(class: WeldOptionClass, asme: bool) -> Self {
        Self {
            class,
            asme,
            distance_type: WeldDistanceTypes::Continuous,
            fields: BTreeMap::new(),
            brazing: false,
        }
    }

    /// The class.
    #[must_use]
    pub fn class(&self) -> WeldOptionClass {
        self.class
    }

    /// A text field (empty when unset).
    pub fn field(&self, name: &str) -> DrawingResult<String> {
        self.check_field(name)?;
        Ok(self.fields.get(name).cloned().unwrap_or_default())
    }

    /// Sets a text field; the text is stored as given.
    pub fn set_field(&mut self, name: &str, value: &str) -> DrawingResult<()> {
        self.check_field(name)?;
        self.fields.insert(name.to_string(), value.to_string());
        Ok(())
    }

    fn check_field(&self, name: &str) -> DrawingResult<()> {
        if self.class.fields().contains(&name) {
            Ok(())
        } else {
            Err(DrawingError::bad_call(format!(
                "this weld option object has no {name} field"
            )))
        }
    }

    /// The set fields with their texts, in name order.
    #[must_use]
    pub fn set_fields(&self) -> Vec<(&str, &str)> {
        self.fields
            .iter()
            .filter(|(_, v)| !v.is_empty())
            .map(|(k, v)| (k.as_str(), v.as_str()))
            .collect()
    }

    /// The distance type.
    #[must_use]
    pub fn distance_type(&self) -> WeldDistanceTypes {
        self.distance_type
    }

    /// Sets the distance type. ASME layouts know only continuous and intermittent welds.
    pub fn set_distance_type(&mut self, value: WeldDistanceTypes) -> DrawingResult<()> {
        if !self.class.has_distance_type() {
            return Err(DrawingError::bad_call(
                "this weld option object has no distance type",
            ));
        }
        let asme_ok = matches!(
            value,
            WeldDistanceTypes::Continuous | WeldDistanceTypes::Intermittent
        );
        if self.asme && !asme_ok {
            return Err(DrawingError::bad_call(
                "this weld distance type is not available on ASME drawings",
            ));
        }
        self.distance_type = value;
        Ok(())
    }

    /// The brazing flag of the groove classes.
    #[must_use]
    pub fn brazing(&self) -> bool {
        self.brazing
    }

    /// Sets the brazing flag.
    pub fn set_brazing(&mut self, value: bool) -> DrawingResult<()> {
        if !self.class.has_brazing() {
            return Err(DrawingError::bad_call(
                "this weld option object has no brazing flag",
            ));
        }
        self.brazing = value;
        Ok(())
    }
}

/// The option objects of one side, one per class.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct WeldTypeOptions {
    asme: bool,
    objects: BTreeMap<WeldOptionClass, WeldOptions>,
}

impl WeldTypeOptions {
    fn new(asme: bool) -> Self {
        Self {
            asme,
            objects: BTreeMap::new(),
        }
    }

    /// The option object of a class.
    pub fn options(&mut self, class: WeldOptionClass) -> &mut WeldOptions {
        let asme = self.asme;
        self.objects
            .entry(class)
            .or_insert_with(|| WeldOptions::new(class, asme))
    }

    /// The option object of a class, if it was ever touched.
    #[must_use]
    pub fn get(&self, class: WeldOptionClass) -> Option<&WeldOptions> {
        self.objects.get(&class)
    }
}

/// Which side a parameter object belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
enum SideTag {
    Arrow,
    Other,
}

/// The second process of one side.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct SecondProcessWeldParameters {
    owner: (u64, SideTag),
    asme: bool,
    weld_type: WeldSymbolTypes,
    contour: WeldContourTypes,
    method: MethodTypes,
    options: WeldTypeOptions,
}

impl SecondProcessWeldParameters {
    fn new(owner: (u64, SideTag), asme: bool) -> Self {
        Self {
            owner,
            asme,
            weld_type: WeldSymbolTypes::None,
            contour: WeldContourTypes::None,
            method: MethodTypes::None,
            options: WeldTypeOptions::new(asme),
        }
    }

    /// The second-process type.
    #[must_use]
    pub fn weld_second_process_symbol_type(&self) -> WeldSymbolTypes {
        self.weld_type
    }

    /// Sets the second-process type: none or the fillet of the drawing's family.
    pub fn set_weld_second_process_symbol_type(
        &mut self,
        value: WeldSymbolTypes,
    ) -> DrawingResult<()> {
        let ok = match value {
            WeldSymbolTypes::None => true,
            WeldSymbolTypes::FilletAsme if !self.asme => {
                return Err(DrawingError::bad_call(
                    "an ASME fillet cannot be a second process on an ISO drawing",
                ));
            }
            WeldSymbolTypes::Fillet if self.asme => {
                return Err(DrawingError::bad_call(
                    "an ISO fillet cannot be a second process on an ASME drawing",
                ));
            }
            WeldSymbolTypes::FilletAsme | WeldSymbolTypes::Fillet => true,
            _ => false,
        };
        if !ok {
            return Err(DrawingError::bad_call(
                "the second process type does not suit the drawing standard",
            ));
        }
        self.weld_type = value;
        Ok(())
    }

    /// The contour.
    #[must_use]
    pub fn second_process_contour(&self) -> WeldContourTypes {
        self.contour
    }

    /// Sets the contour.
    pub fn set_second_process_contour(&mut self, value: WeldContourTypes) -> DrawingResult<()> {
        check_contour(self.asme, value)?;
        self.contour = value;
        Ok(())
    }

    /// The method letter.
    #[must_use]
    pub fn second_process_method(&self) -> MethodTypes {
        self.method
    }

    /// Sets the method letter (ASME only).
    pub fn set_second_process_method(&mut self, value: MethodTypes) -> DrawingResult<()> {
        if !self.asme {
            return Err(DrawingError::bad_call(
                "a second process method needs an ASME drawing",
            ));
        }
        self.method = value;
        Ok(())
    }

    /// The fillet options of the drawing's family.
    pub fn second_process_type_options(&mut self) -> &mut WeldOptions {
        let class = if self.asme {
            WeldOptionClass::FilletAsme
        } else {
            WeldOptionClass::Fillet
        };
        self.options.options(class)
    }
}

fn check_contour(asme: bool, value: WeldContourTypes) -> DrawingResult<()> {
    if asme && value == WeldContourTypes::ToesBlendedSmoothly {
        return Err(DrawingError::bad_call(
            "this weld contour is not available on ASME drawings",
        ));
    }
    Ok(())
}

/// One side of a weld symbol.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct WeldParameters {
    owner: (u64, SideTag),
    asme: bool,
    weld_type: WeldSymbolTypes,
    contour: WeldContourTypes,
    method: MethodTypes,
    options: WeldTypeOptions,
    second_applicable: bool,
    second: SecondProcessWeldParameters,
}

impl WeldParameters {
    fn new(owner: (u64, SideTag), asme: bool) -> Self {
        Self {
            owner,
            asme,
            weld_type: WeldSymbolTypes::None,
            contour: WeldContourTypes::None,
            method: MethodTypes::None,
            options: WeldTypeOptions::new(asme),
            second_applicable: false,
            second: SecondProcessWeldParameters::new(owner, asme),
        }
    }

    fn reset(&mut self) {
        *self = WeldParameters::new(self.owner, self.asme);
    }

    /// The weld type.
    #[must_use]
    pub fn weld_symbol_type(&self) -> WeldSymbolTypes {
        self.weld_type
    }

    /// Sets the weld type: none or an ASME type (30..=49) on ASME drawings, any other value
    /// on ISO drawings. A type without a second process turns the second process off.
    pub fn set_weld_symbol_type(&mut self, value: WeldSymbolTypes) -> DrawingResult<()> {
        check_family(self.asme, value)?;
        self.weld_type = value;
        if !second_process_eligible(self.asme, value) {
            self.second_applicable = false;
        }
        Ok(())
    }

    /// The contour.
    #[must_use]
    pub fn contour(&self) -> WeldContourTypes {
        self.contour
    }

    /// Sets the contour.
    pub fn set_contour(&mut self, value: WeldContourTypes) -> DrawingResult<()> {
        check_contour(self.asme, value)?;
        self.contour = value;
        Ok(())
    }

    /// The method letter.
    #[must_use]
    pub fn method(&self) -> MethodTypes {
        self.method
    }

    /// Sets the method letter (ASME only).
    pub fn set_method(&mut self, value: MethodTypes) -> DrawingResult<()> {
        if !self.asme {
            return Err(DrawingError::bad_call(
                "a weld method needs an ASME drawing",
            ));
        }
        self.method = value;
        Ok(())
    }

    /// The option objects; fill the one matching the weld type.
    pub fn type_options(&mut self) -> &mut WeldTypeOptions {
        &mut self.options
    }

    /// The options sent for the current type.
    #[must_use]
    pub fn active_options(&self) -> Option<&WeldOptions> {
        WeldOptionClass::for_type(self.weld_type).and_then(|c| self.options.get(c))
    }

    /// Whether a second process applies.
    #[must_use]
    pub fn is_second_process_applicable(&self) -> bool {
        self.second_applicable
    }

    /// Turns the second process on (only for eligible types) or off.
    pub fn set_is_second_process_applicable(&mut self, value: bool) -> DrawingResult<()> {
        if value && !second_process_eligible(self.asme, self.weld_type) {
            return Err(DrawingError::bad_call(
                "this weld type does not take a second process",
            ));
        }
        self.second_applicable = value;
        Ok(())
    }

    /// The second process.
    pub fn second_process(&mut self) -> &mut SecondProcessWeldParameters {
        &mut self.second
    }

    /// Replaces the second process with an object taken from this side.
    pub fn set_second_process(
        &mut self,
        value: Option<SecondProcessWeldParameters>,
    ) -> DrawingResult<()> {
        let v = value.ok_or_else(|| DrawingError::bad_call("the second process is missing"))?;
        if v.owner != self.owner {
            return Err(DrawingError::bad_call(
                "the second process belongs to another weld side",
            ));
        }
        self.second = v;
        Ok(())
    }
}

fn check_family(asme: bool, value: WeldSymbolTypes) -> DrawingResult<()> {
    if value == WeldSymbolTypes::None {
        return Ok(());
    }
    if asme && !is_asme_type(value) {
        return Err(DrawingError::bad_call(
            "this weld type is not available on ASME drawings",
        ));
    }
    if !asme && is_asme_type(value) {
        return Err(DrawingError::bad_call(
            "this weld type is not available on ISO drawings",
        ));
    }
    Ok(())
}

/// The tail of a weld symbol.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct WeldTailSideParameters {
    /// Process notes, as given.
    pub process_notes: String,
    closed: bool,
}

impl WeldTailSideParameters {
    /// Whether the tail note is boxed.
    #[must_use]
    pub fn is_closed_tail_note(&self) -> bool {
        self.closed
    }

    /// Boxes the tail note; a boxed note needs process notes.
    pub fn set_is_closed_tail_note(&mut self, value: bool) -> DrawingResult<()> {
        if value && self.process_notes.is_empty() {
            return Err(DrawingError::bad_call("a closed tail needs process notes"));
        }
        self.closed = value;
        Ok(())
    }
}

/// The weld content of a weld symbol input (the common leader and placement data live in
/// the symbol input).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct WeldContent {
    id: u64,
    asme: bool,
    /// Process (stored as given).
    pub process: WeldProcessTypes,
    /// Stagger; cleared on add unless both sides allow it.
    pub stagger: WeldStaggerTypes,
    /// Identification line.
    pub identification_line: WeldIdentificationLineTypes,
    /// Field weld flag.
    pub is_field_weld: bool,
    /// Spacer flag; cleared on add unless both sides allow it.
    pub is_spacer: bool,
    /// All-around flag.
    pub is_all_around: bool,
    arrow: WeldParameters,
    other: WeldParameters,
    /// The tail.
    pub tail_side: WeldTailSideParameters,
}

impl WeldContent {
    pub(crate) fn new(asme: bool) -> Self {
        let id = NEXT_OWNER.fetch_add(1, Ordering::Relaxed);
        Self {
            id,
            asme,
            process: WeldProcessTypes::First,
            stagger: WeldStaggerTypes::None,
            identification_line: WeldIdentificationLineTypes::default(),
            is_field_weld: false,
            is_spacer: false,
            is_all_around: false,
            arrow: WeldParameters::new((id, SideTag::Arrow), asme),
            other: WeldParameters::new((id, SideTag::Other), asme),
            tail_side: WeldTailSideParameters::default(),
        }
    }

    /// Whether the input was made for an ASME drawing.
    #[must_use]
    pub fn is_asme(&self) -> bool {
        self.asme
    }

    /// The arrow side.
    pub fn arrow_side(&mut self) -> &mut WeldParameters {
        &mut self.arrow
    }

    /// The other side.
    pub fn other_side(&mut self) -> &mut WeldParameters {
        &mut self.other
    }

    /// Read access to both sides.
    #[must_use]
    pub fn sides(&self) -> (&WeldParameters, &WeldParameters) {
        (&self.arrow, &self.other)
    }

    /// Replaces the arrow side with an object taken from this input's arrow side.
    pub fn set_arrow_side(&mut self, value: Option<WeldParameters>) -> DrawingResult<()> {
        let v = value.ok_or_else(|| DrawingError::bad_call("the arrow side is missing"))?;
        if v.owner != (self.id, SideTag::Arrow) {
            return Err(DrawingError::bad_call(
                "the arrow side belongs to another weld input",
            ));
        }
        self.arrow = v;
        Ok(())
    }

    /// Replaces the other side with an object taken from this input's other side.
    pub fn set_other_side(&mut self, value: Option<WeldParameters>) -> DrawingResult<()> {
        let v = value.ok_or_else(|| DrawingError::bad_call("the other side is missing"))?;
        if v.owner != (self.id, SideTag::Other) {
            return Err(DrawingError::bad_call(
                "the other side belongs to another weld input",
            ));
        }
        self.other = v;
        Ok(())
    }

    /// Normalises and checks the content for adding to a drawing of the given family.
    pub(crate) fn normalised(&self, asme_drawing: bool) -> DrawingResult<WeldContent> {
        let mut w = self.clone();
        if w.other.weld_type == WeldSymbolTypes::ResistanceSeam {
            return Err(DrawingError::bad_call(
                "a resistance seam weld can only be on the arrow side",
            ));
        }
        if w.arrow.weld_type == WeldSymbolTypes::ResistanceSeam {
            w.other.reset();
        }
        let same =
            w.arrow.weld_type == w.other.weld_type && w.arrow.weld_type != WeldSymbolTypes::None;
        if !(same && STAGGER_TYPES.contains(&w.arrow.weld_type)) {
            w.stagger = WeldStaggerTypes::None;
        }
        if !(same && SPACER_TYPES.contains(&w.arrow.weld_type)) {
            w.is_spacer = false;
        }
        if !asme_drawing
            && w.stagger != WeldStaggerTypes::None
            && (w.arrow.second.weld_type != WeldSymbolTypes::None
                || w.other.second.weld_type != WeldSymbolTypes::None)
        {
            return Err(DrawingError::bad_call(
                "a staggered ISO weld cannot have second processes",
            ));
        }
        for t in [w.arrow.weld_type, w.other.weld_type] {
            check_family(asme_drawing, t)?;
        }
        if w.arrow.weld_type == WeldSymbolTypes::None && w.other.weld_type == WeldSymbolTypes::None
        {
            return Err(DrawingError::bad_call(
                "the weld has no weld on either side",
            ));
        }
        Ok(w)
    }
}

/// A short text naming a weld type, for drawing it on the reference line.
#[must_use]
pub fn weld_type_glyph(t: WeldSymbolTypes) -> &'static str {
    use WeldSymbolTypes as T;
    match t {
        T::None => "",
        T::Fillet | T::FilletAsme => "\u{25FA}",
        T::SquareButt | T::SquareGroove => "||",
        T::VButt | T::VGroove | T::VButtBroadRootFace => "V",
        T::BevelButt | T::BevelButtBroadRootFace | T::BevelGroove => "/",
        T::UButt | T::UGroove => "U",
        T::JButt | T::JGroove => "J",
        T::FlareV | T::FlareVGroove => ")(",
        T::FlareBevel | T::FlareBevelGroove => "|(",
        T::PlugCircularHoles | T::PlugSlots | T::PlugAsme | T::SlotAsme => "\u{25AD}",
        T::ResistanceSpot | T::FusionSpot | T::SpotOrProjection | T::SpotOnReferenceLine => {
            "\u{25CB}"
        }
        T::ResistanceSeam | T::FusionSeam | T::Seam | T::SeamOnReferenceLine => "\u{29B6}",
        T::Stud | T::StudAsme => "\u{2297}",
        T::SteepFlankedVButt => "\u{2228}",
        T::SteepFlankedBevelButt => "\\",
        T::Edge | T::EdgeAsme => "||\u{2032}",
        T::FlangedButt => "\u{2294}",
        T::Overlay | T::Surfacing => "\u{2322}",
        T::Stake => "\u{2193}",
        T::BackRunOrBacking | T::BackOrBacking => "\u{25E1}",
        T::RootReinforcement => "\u{25E0}",
        T::UnspecifiedBacking | T::PermanentBacking | T::RemovableTemporaryBacking => "\u{25AD}",
        T::ConsumableInsert => "\u{25A1}",
        T::ScarfGroove => "//",
        T::NondestructiveExamination => "NDE",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sides_follow_the_family() {
        let mut iso = WeldContent::new(false);
        assert!(
            iso.arrow_side()
                .set_weld_symbol_type(WeldSymbolTypes::FilletAsme)
                .is_err()
        );
        iso.arrow_side()
            .set_weld_symbol_type(WeldSymbolTypes::Fillet)
            .unwrap();
        assert!(iso.arrow_side().set_method(MethodTypes::G).is_err());
        iso.arrow_side()
            .set_contour(WeldContourTypes::ToesBlendedSmoothly)
            .unwrap();
        let mut asme = WeldContent::new(true);
        assert!(
            asme.arrow_side()
                .set_weld_symbol_type(WeldSymbolTypes::Fillet)
                .is_err()
        );
        assert!(
            asme.arrow_side()
                .set_contour(WeldContourTypes::ToesBlendedSmoothly)
                .is_err()
        );
        asme.arrow_side().set_method(MethodTypes::G).unwrap();
    }

    #[test]
    fn second_process_rules() {
        let mut w = WeldContent::new(false);
        let side = w.arrow_side();
        assert!(side.set_is_second_process_applicable(true).is_err());
        side.set_weld_symbol_type(WeldSymbolTypes::BevelButt)
            .unwrap();
        side.set_is_second_process_applicable(true).unwrap();
        assert!(
            side.second_process()
                .set_weld_second_process_symbol_type(WeldSymbolTypes::FilletAsme)
                .is_err()
        );
        assert!(
            side.second_process()
                .set_weld_second_process_symbol_type(WeldSymbolTypes::VButt)
                .is_err()
        );
        side.second_process()
            .set_weld_second_process_symbol_type(WeldSymbolTypes::Fillet)
            .unwrap();
        // A type without a second process switches it off.
        side.set_weld_symbol_type(WeldSymbolTypes::UButt).unwrap();
        assert!(!side.is_second_process_applicable());
        // Objects of another input or side are refused.
        let other = WeldContent::new(false);
        assert!(w.set_arrow_side(Some(other.arrow.clone())).is_err());
        let own = w.arrow.clone();
        w.set_arrow_side(Some(own)).unwrap();
        assert!(w.set_other_side(Some(w.arrow.clone())).is_err());
        assert!(w.set_arrow_side(None).is_err());
    }

    #[test]
    fn normalisation_clears_stagger_and_spacer() {
        let mut w = WeldContent::new(false);
        w.stagger = WeldStaggerTypes::ArrowSide;
        w.is_spacer = true;
        w.arrow_side()
            .set_weld_symbol_type(WeldSymbolTypes::Fillet)
            .unwrap();
        let n = w.normalised(false).unwrap();
        assert_eq!(n.stagger, WeldStaggerTypes::None);
        assert!(!n.is_spacer);
        w.other_side()
            .set_weld_symbol_type(WeldSymbolTypes::Fillet)
            .unwrap();
        let n = w.normalised(false).unwrap();
        assert_eq!(n.stagger, WeldStaggerTypes::ArrowSide);
        assert!(!n.is_spacer, "fillet is not a spacer type");
        // A staggered ISO weld refuses second processes.
        w.arrow_side()
            .set_weld_symbol_type(WeldSymbolTypes::BevelButt)
            .unwrap();
        w.other_side()
            .set_weld_symbol_type(WeldSymbolTypes::BevelButt)
            .unwrap();
        w.arrow_side()
            .set_is_second_process_applicable(true)
            .unwrap();
        w.arrow_side()
            .second_process()
            .set_weld_second_process_symbol_type(WeldSymbolTypes::Fillet)
            .unwrap();
        assert!(w.normalised(false).is_err());
        // Resistance seams.
        let mut r = WeldContent::new(false);
        r.other_side()
            .set_weld_symbol_type(WeldSymbolTypes::ResistanceSeam)
            .unwrap();
        assert!(r.normalised(false).is_err());
        let mut r = WeldContent::new(false);
        r.arrow_side()
            .set_weld_symbol_type(WeldSymbolTypes::ResistanceSeam)
            .unwrap();
        r.other_side()
            .set_weld_symbol_type(WeldSymbolTypes::Fillet)
            .unwrap();
        let n = r.normalised(false).unwrap();
        assert_eq!(n.sides().1.weld_symbol_type(), WeldSymbolTypes::None);
        assert!(WeldContent::new(true).normalised(true).is_err());
    }

    #[test]
    fn option_objects() {
        assert_eq!(
            WeldOptionClass::for_type(WeldSymbolTypes::VButt),
            Some(WeldOptionClass::SquareButt)
        );
        assert_eq!(
            WeldOptionClass::for_type(WeldSymbolTypes::BevelButt),
            Some(WeldOptionClass::VButt)
        );
        assert_eq!(
            WeldOptionClass::for_type(WeldSymbolTypes::ConsumableInsert),
            None
        );
        let mut w = WeldContent::new(true);
        let o = w
            .arrow_side()
            .type_options()
            .options(WeldOptionClass::VGroove);
        o.set_field("grooveDepth", "3").unwrap();
        o.set_field("pitch", "abc").unwrap();
        assert!(o.set_field("rootGap", "1").is_err());
        o.set_brazing(true).unwrap();
        assert!(o.set_distance_type(WeldDistanceTypes::FromTo).is_err());
        o.set_distance_type(WeldDistanceTypes::Intermittent)
            .unwrap();
        let mut t = WeldTailSideParameters::default();
        assert!(t.set_is_closed_tail_note(true).is_err());
        t.process_notes = "GTAW".into();
        t.set_is_closed_tail_note(true).unwrap();
    }

    #[test]
    fn content_survives_the_file_format() {
        let mut w = WeldContent::new(false);
        w.arrow_side()
            .set_weld_symbol_type(WeldSymbolTypes::Fillet)
            .unwrap();
        w.arrow_side()
            .type_options()
            .options(WeldOptionClass::Fillet)
            .set_field("size", "5")
            .unwrap();
        let text = serde_json::to_string(&w).unwrap();
        let back: WeldContent = serde_json::from_str(&text).unwrap();
        assert_eq!(back, w);
    }
}

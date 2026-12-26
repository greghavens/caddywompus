//! Additive FEA decks: the deck builder (`AdditiveFEADeckBuilder`), its cards
//! (`AdditiveFEADeckBuilderCard`), STL maps (`AdditiveFEASTLMap`) and convection tables
//! (`AdditiveFEAConvection`).
//!
//! A deck is an ordered list of solver input cards. Each card is a keyword (`*` plus four
//! letters, except `*END` and `*DDM!`) and a value text. Card factories build a card without
//! appending it; [`DeckBuilder::append`] stores a copy, so later edits to the object that was
//! passed in do not reach the deck, while the cards returned by [`DeckBuilder::cards`] are the
//! stored ones (editing them edits the deck).
//!
//! Number formatting follows the solver deck conventions: doubles as fixed notation with six
//! decimals (the C `%f` form: `2.5e-05` is `0.000025`, the sign of a negative value that
//! rounds to zero is kept, NaN and infinity in the C runtime spelling), integers as plain
//! decimals, fields joined with `", "`, table rows joined with one LF and no trailing LF.
//! Values are written as given: no range checks and no unit conversion (solver units are
//! millimetres, seconds, watts and degrees Celsius).

use std::cell::RefCell;
use std::rc::Rc;

use crate::error::{CamError, CamResult};
use crate::extended_enums::{AdditiveFEAAnalysisType, AdditiveFEACard, AdditiveFEAMaterial};

/// Keyword of each card type, indexed by the enum value. The warp-input card has no entry:
/// only [`DeckBuilder::create_warp_input_card`] makes it.
const KEYWORDS: [Option<&str>; 45] = [
    Some("*TITL"),
    Some("*STOL"),
    Some("*PBPA"),
    Some("*AMBI"),
    Some("*FINT"),
    Some("*DDM!"),
    Some("*STLM"),
    Some("*CONV"),
    Some("*PBPF"),
    Some("*STLF"),
    Some("*SBXY"),
    Some("*ADAP"),
    Some("*ANTP"),
    Some("*BINA"),
    Some("*ENSI"),
    Some("*NOFC"),
    Some("*OFC1"),
    Some("*PBLR"),
    Some("*END"),
    Some("*MATE"),
    Some("*LSRP"),
    Some("*TRAN"),
    Some("*DDM1"),
    Some("*PTYP"),
    Some("*ADP1"),
    Some("*TAUT"),
    Some("*IOBN"),
    Some("*GOLD"),
    Some("*DDMP"),
    Some("*AUTM"),
    Some("*PBSY"),
    Some("*NAPL"),
    Some("*INIT"),
    Some("*EVAP"),
    Some("*RELA"),
    Some("*OWFC"),
    Some("*SOLU"),
    Some("*RELM"),
    Some("*WARP"),
    Some("*MAXR"),
    Some("*ISTL"),
    Some("*IOFF"),
    None,
    Some("*PZPD"),
    Some("*INCL"),
];

/// Keyword of the warp-input card.
pub const WARP_INPUT_KEYWORD: &str = "*INPU";

/// Cards [`DeckBuilder::create_void_card`] accepts.
pub const VOID_CARDS: [AdditiveFEACard; 10] = [
    AdditiveFEACard::BinaryOutputCard,
    AdditiveFEACard::EnsightOutputCard,
    AdditiveFEACard::OnCore1Card,
    AdditiveFEACard::NoOffCoreCard,
    AdditiveFEACard::PowderCard,
    AdditiveFEACard::AutomaticMeshingCard,
    AdditiveFEACard::PowderBedYSymmetryCard,
    AdditiveFEACard::NewPRMGenerationMethodCard,
    AdditiveFEACard::PanzipCard,
    AdditiveFEACard::EndCard,
];

/// Cards [`DeckBuilder::create_int_card`] accepts.
pub const INT_CARDS: [AdditiveFEACard; 10] = [
    AdditiveFEACard::AnalysisTypeCard,
    AdditiveFEACard::LayersPerElementCard,
    AdditiveFEACard::CoarseningGenerationsCard,
    AdditiveFEACard::AdaptivityCard,
    AdditiveFEACard::PowderTypeCard,
    AdditiveFEACard::FineLayerCountCard,
    AdditiveFEACard::OutputFileFrequencyCard,
    AdditiveFEACard::MaxRefinementLevelCard,
    AdditiveFEACard::STLIndexCard,
    AdditiveFEACard::IncrementOffsetCard,
];

/// Cards [`DeckBuilder::create_double_card`] accepts.
pub const DOUBLE_CARDS: [AdditiveFEACard; 7] = [
    AdditiveFEACard::STLToleranceCard,
    AdditiveFEACard::AmbientTemperatureCard,
    AdditiveFEACard::InitialTemperatureCard,
    AdditiveFEACard::EvaporationTemperatureCard,
    AdditiveFEACard::FinalTemperatureCard,
    AdditiveFEACard::AutomaticTimingCard,
    AdditiveFEACard::WarpCard,
];

/// Cards [`DeckBuilder::create_string_card`] accepts.
pub const STRING_CARDS: [AdditiveFEACard; 2] =
    [AdditiveFEACard::TitleCard, AdditiveFEACard::IncludeCard];

/// Cards [`DeckBuilder::create_string_array_card`] accepts.
pub const STRING_ARRAY_CARDS: [AdditiveFEACard; 2] =
    [AdditiveFEACard::PRMsCard, AdditiveFEACard::STLsCard];

/// Keyword of a card type given as a raw integer.
///
/// # Errors
/// Code 1 for the warp-input card and any integer outside the enum (the keyword table has no
/// entry for them).
pub fn keyword(card: i32) -> CamResult<&'static str> {
    usize::try_from(card)
        .ok()
        .and_then(|i| KEYWORDS.get(i).copied().flatten())
        .ok_or_else(|| CamError::unexpected(format!("card type {card} has no deck keyword")))
}

/// Formats a double as C `%f` does: fixed notation with six decimals, the sign kept for a
/// negative value that rounds to zero, `inf`/`-inf` for infinities, `nan` for a NaN with
/// the sign bit clear and `-nan(ind)` for one with it set.
#[must_use]
pub fn format_f(value: f64) -> String {
    if value.is_nan() {
        return if value.is_sign_negative() {
            "-nan(ind)".to_string()
        } else {
            "nan".to_string()
        };
    }
    if value.is_infinite() {
        return if value < 0.0 { "-inf" } else { "inf" }.to_string();
    }
    format!("{value:.6}")
}

fn join(fields: &[String]) -> String {
    fields.join(", ")
}

#[derive(Debug)]
struct CardData {
    name: String,
    value: String,
}

/// A deck card (`AdditiveFEADeckBuilderCard`). Clones name the same card.
#[derive(Clone, Debug)]
pub struct DeckCard {
    data: Rc<RefCell<CardData>>,
}

impl DeckCard {
    fn new(name: impl Into<String>, value: impl Into<String>) -> Self {
        DeckCard {
            data: Rc::new(RefCell::new(CardData {
                name: name.into(),
                value: value.into(),
            })),
        }
    }

    /// The keyword.
    #[must_use]
    pub fn name(&self) -> String {
        self.data.borrow().name.clone()
    }

    /// The value text following the keyword.
    #[must_use]
    pub fn string_value(&self) -> String {
        self.data.borrow().value.clone()
    }

    /// Replaces the value text verbatim; always true.
    pub fn set_string_value(&self, value: &str) -> bool {
        self.data.borrow_mut().value = value.to_string();
        true
    }

    /// True when both handles name the same card.
    #[must_use]
    pub fn ptr_eq(&self, other: &DeckCard) -> bool {
        Rc::ptr_eq(&self.data, &other.data)
    }
}

/// One `*STLM` row: configuration, PRM id, material id, volume fraction.
pub type StlMapRow = (i32, i32, i32, f64);

/// Rows of an `*STLM` card (`AdditiveFEASTLMap`): configuration, PRM id, material id, volume
/// fraction, stored as given (no checks). Clones name the same map.
#[derive(Clone, Debug, Default)]
pub struct StlMap {
    rows: Rc<RefCell<Vec<StlMapRow>>>,
}

impl StlMap {
    /// Appends one row.
    pub fn append(&self, configuration: i32, prm_id: i32, material_id: i32, volume_fraction: f64) {
        self.rows
            .borrow_mut()
            .push((configuration, prm_id, material_id, volume_fraction));
    }

    /// The rows in append order.
    #[must_use]
    pub fn rows(&self) -> Vec<StlMapRow> {
        self.rows.borrow().clone()
    }
}

/// Rows of a `*CONV` card (`AdditiveFEAConvection`): convection coefficient (W/mm²·K) and
/// temperature (°C). Clones name the same table.
#[derive(Clone, Debug, Default)]
pub struct Convection {
    rows: Rc<RefCell<Vec<(f64, f64)>>>,
}

impl Convection {
    /// Appends one row.
    pub fn append(&self, convection_coefficient: f64, temperature: f64) {
        self.rows
            .borrow_mut()
            .push((convection_coefficient, temperature));
    }

    /// The rows in append order.
    #[must_use]
    pub fn rows(&self) -> Vec<(f64, f64)> {
        self.rows.borrow().clone()
    }
}

struct BuilderData {
    cards: Vec<DeckCard>,
    analysis_type: i32,
    mechanical_relaxation: Option<(i32, f64)>,
    materials: Option<Rc<dyn MaterialData>>,
}

/// An Additive FEA deck builder (`AdditiveFEADeckBuilder`). A plain in-memory object; clones
/// name the same builder.
#[derive(Clone)]
pub struct DeckBuilder {
    data: Rc<RefCell<BuilderData>>,
}

/// The lower-case file identifier of each material preset, in enum order.
const MATERIAL_IDS: [&str; 10] = [
    "alloysteel4340",
    "alsi10mg",
    "cocr",
    "inc625",
    "inc718",
    "inc718plus",
    "sae304",
    "stainlesssteel174ph",
    "steel316",
    "ti64",
];

/// The file identifier of a material preset (`alsi10mg`, `steel316`, ...).
#[must_use]
pub fn material_file_id(material: AdditiveFEAMaterial) -> &'static str {
    MATERIAL_IDS[usize::try_from(material.value()).unwrap_or(0)]
}

/// Source of the solver property text of each material preset: the thermal and mechanical
/// property tables (conductivity, density, specific heat, elasticity, expansion, plasticity
/// and so on) in solver keyword form. A text starts with a `#` comment line and ends with a
/// final `#` line that has no trailing LF. The data is supplied locally; the crate ships none.
pub trait MaterialData {
    /// The property text of a preset, `None` when this source has none for it.
    fn property_text(&self, material: AdditiveFEAMaterial) -> Option<String>;
}

/// Material data read from a directory holding one `<file id>.txt` per preset.
#[derive(Clone, Debug)]
pub struct MaterialDirectory(pub std::path::PathBuf);

impl MaterialData for MaterialDirectory {
    fn property_text(&self, material: AdditiveFEAMaterial) -> Option<String> {
        std::fs::read_to_string(self.0.join(format!("{}.txt", material_file_id(material)))).ok()
    }
}

impl std::fmt::Debug for DeckBuilder {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let d = self.data.borrow();
        f.debug_struct("DeckBuilder")
            .field("cards", &d.cards)
            .field("analysis_type", &d.analysis_type)
            .field("mechanical_relaxation", &d.mechanical_relaxation)
            .field("materials", &d.materials.is_some())
            .finish()
    }
}

impl Default for DeckBuilder {
    fn default() -> Self {
        DeckBuilder::create()
    }
}

impl DeckBuilder {
    /// A new, empty builder (`create`). Its analysis type is thermal until an `*ANTP` card is
    /// appended.
    #[must_use]
    pub fn create() -> Self {
        DeckBuilder {
            data: Rc::new(RefCell::new(BuilderData {
                cards: Vec::new(),
                analysis_type: AdditiveFEAAnalysisType::Thermal.value(),
                mechanical_relaxation: None,
                materials: None,
            })),
        }
    }

    /// The stored cards in append order (the stored objects: editing one edits the deck).
    #[must_use]
    pub fn cards(&self) -> Vec<DeckCard> {
        self.data.borrow().cards.clone()
    }

    /// The analysis type the appended `*ANTP` cards set: exactly `2` is thermal, exactly `4`
    /// mechanical, exactly `24` thermo-mechanical; any other text leaves it unchanged.
    #[must_use]
    pub fn analysis_type(&self) -> i32 {
        self.data.borrow().analysis_type
    }

    /// Iterations and scaling of a mechanical relaxation card created with `isUsed == 1`.
    #[must_use]
    pub fn mechanical_relaxation(&self) -> Option<(i32, f64)> {
        self.data.borrow().mechanical_relaxation
    }

    /// Appends a copy of the card at the end.
    ///
    /// # Errors
    /// Code 3 for a missing card.
    pub fn append(&self, card: Option<&DeckCard>) -> CamResult<()> {
        let card = card.ok_or_else(|| CamError::bad_call("no card to append"))?;
        let copy = DeckCard::new(card.name(), card.string_value());
        let mut d = self.data.borrow_mut();
        if copy.name() == "*ANTP" {
            match copy.string_value().as_str() {
                "2" => d.analysis_type = AdditiveFEAAnalysisType::Thermal.value(),
                "4" => d.analysis_type = AdditiveFEAAnalysisType::Mechanical.value(),
                "24" => d.analysis_type = AdditiveFEAAnalysisType::ThermoMechanical.value(),
                _ => {}
            }
        }
        d.cards.push(copy);
        Ok(())
    }

    /// A new empty STL map.
    #[must_use]
    pub fn create_stl_map(&self) -> StlMap {
        StlMap::default()
    }

    /// A new empty convection table.
    #[must_use]
    pub fn create_convection(&self) -> Convection {
        Convection::default()
    }

    /// A card with a free keyword and raw value text, stored verbatim.
    #[must_use]
    pub fn create_generic_card(&self, name: &str, value: &str) -> DeckCard {
        DeckCard::new(name, value)
    }

    fn typed(card: i32, set: &[AdditiveFEACard], kind: &str) -> CamResult<&'static str> {
        let kw = keyword(card)?;
        if set.iter().any(|c| c.value() == card) {
            Ok(kw)
        } else {
            Err(CamError::bad_call(format!(
                "'{kw}' cannot be created as a {kind} card"
            )))
        }
    }

    /// A card without a value.
    ///
    /// # Errors
    /// Code 1 when the type has no keyword, code 3 when it is not in [`VOID_CARDS`].
    pub fn create_void_card(&self, card: i32) -> CamResult<DeckCard> {
        Ok(DeckCard::new(Self::typed(card, &VOID_CARDS, "void")?, ""))
    }

    /// A card with one integer, written in plain decimal.
    ///
    /// # Errors
    /// Code 1 when the type has no keyword, code 3 when it is not in [`INT_CARDS`].
    pub fn create_int_card(&self, card: i32, value: i32) -> CamResult<DeckCard> {
        Ok(DeckCard::new(
            Self::typed(card, &INT_CARDS, "integer")?,
            value.to_string(),
        ))
    }

    /// A card with one double, written as `%f`.
    ///
    /// # Errors
    /// Code 1 when the type has no keyword, code 3 when it is not in [`DOUBLE_CARDS`].
    pub fn create_double_card(&self, card: i32, value: f64) -> CamResult<DeckCard> {
        Ok(DeckCard::new(
            Self::typed(card, &DOUBLE_CARDS, "double")?,
            format_f(value),
        ))
    }

    /// A card with one string: the title as given, an include file name in double quotes.
    ///
    /// # Errors
    /// Code 1 when the type has no keyword, code 3 when it is not in [`STRING_CARDS`].
    pub fn create_string_card(&self, card: i32, value: &str) -> CamResult<DeckCard> {
        let kw = Self::typed(card, &STRING_CARDS, "string")?;
        let text = if card == AdditiveFEACard::IncludeCard.value() {
            format!("\"{value}\"")
        } else {
            value.to_string()
        };
        Ok(DeckCard::new(kw, text))
    }

    /// A card with a list of strings: each quoted, joined by one LF, no trailing LF (`""` for
    /// an empty list).
    ///
    /// # Errors
    /// Code 1 when the type has no keyword, code 3 when it is not in [`STRING_ARRAY_CARDS`].
    pub fn create_string_array_card(&self, card: i32, value: &[String]) -> CamResult<DeckCard> {
        let kw = Self::typed(card, &STRING_ARRAY_CARDS, "string array")?;
        let text = value
            .iter()
            .map(|s| format!("\"{s}\""))
            .collect::<Vec<_>>()
            .join("\n");
        Ok(DeckCard::new(kw, text))
    }

    /// `*DDM!`: plate top and bottom z (mm).
    #[must_use]
    pub fn create_build_plate_z_bounds_card(&self, z_top: f64, z_bottom: f64) -> DeckCard {
        DeckCard::new("*DDM!", join(&[format_f(z_top), format_f(z_bottom)]))
    }

    /// `*IOBN`: disk check switch and the (written) dummy value.
    #[must_use]
    pub fn create_disk_check_card(&self, i1: i32, r1: f64) -> DeckCard {
        DeckCard::new("*IOBN", join(&[i1.to_string(), format_f(r1)]))
    }

    /// `*STLM`: one row per map entry (`configuration, prmId, materialId, volumeFraction`).
    #[must_use]
    pub fn create_stl_map_card(&self, map: &StlMap) -> DeckCard {
        let text = map
            .rows()
            .iter()
            .map(|(c, p, m, f)| join(&[c.to_string(), p.to_string(), m.to_string(), format_f(*f)]))
            .collect::<Vec<_>>()
            .join("\n");
        DeckCard::new("*STLM", text)
    }

    /// `*CONV`: one row per entry (`coefficient, temperature`).
    #[must_use]
    pub fn create_convection_card(&self, convection: &Convection) -> DeckCard {
        let text = convection
            .rows()
            .iter()
            .map(|(h, t)| join(&[format_f(*h), format_f(*t)]))
            .collect::<Vec<_>>()
            .join("\n");
        DeckCard::new("*CONV", text)
    }

    /// `*SBXY`: plate extension around the part bounding box (mm).
    #[must_use]
    pub fn create_build_plate_xy_extension_card(
        &self,
        left: f64,
        right: f64,
        front: f64,
        back: f64,
    ) -> DeckCard {
        DeckCard::new(
            "*SBXY",
            join(&[
                format_f(left),
                format_f(right),
                format_f(front),
                format_f(back),
            ]),
        )
    }

    /// `*LSRP`: rectangular-patch laser path for PRM generation.
    #[allow(clippy::too_many_arguments)]
    #[must_use]
    pub fn create_laser_path_generation_card(
        &self,
        power: f64,
        radius: f64,
        speed: f64,
        thickness: f64,
        hatch: f64,
        recoater_time: f64,
        layer_count: i32,
        initial_angle: f64,
        angle_change: f64,
        x_size: f64,
        y_size: f64,
    ) -> DeckCard {
        DeckCard::new(
            "*LSRP",
            join(&[
                format_f(power),
                format_f(radius),
                format_f(speed),
                format_f(thickness),
                format_f(hatch),
                format_f(recoater_time),
                layer_count.to_string(),
                format_f(initial_angle),
                format_f(angle_change),
                format_f(x_size),
                format_f(y_size),
            ]),
        )
    }

    /// `*TRAN`: transient time-step control.
    #[allow(clippy::too_many_arguments)]
    #[must_use]
    pub fn create_transient_card(
        &self,
        start_time: f64,
        end_time: f64,
        initial_time_increment: f64,
        max_time_increment: f64,
        min_time_increment: f64,
        increment_tol: f64,
        max_cutbacks: i32,
        max_increments: i32,
    ) -> DeckCard {
        DeckCard::new(
            "*TRAN",
            join(&[
                format_f(start_time),
                format_f(end_time),
                format_f(initial_time_increment),
                format_f(max_time_increment),
                format_f(min_time_increment),
                format_f(increment_tol),
                max_cutbacks.to_string(),
                max_increments.to_string(),
            ]),
        )
    }

    /// `*DDM1`: property scaling of quiet and powder elements.
    #[must_use]
    pub fn create_property_scaling_card(
        &self,
        conductivity_scaling: f64,
        specific_heat_scaling: f64,
        elastic_modulus_scaling: f64,
        emissivity_scaling: f64,
    ) -> DeckCard {
        DeckCard::new(
            "*DDM1",
            join(&[
                format_f(conductivity_scaling),
                format_f(specific_heat_scaling),
                format_f(elastic_modulus_scaling),
                format_f(emissivity_scaling),
            ]),
        )
    }

    /// `*GOLD`: Goldak double-ellipsoid heat source.
    #[must_use]
    pub fn create_goldak_card(
        &self,
        efficiency: f64,
        b_axis_multiplier: f64,
        c1_axis_multiplier: f64,
        c2_axis_multiplier: f64,
        f1_factor: f64,
        f2_factor: f64,
    ) -> DeckCard {
        DeckCard::new(
            "*GOLD",
            join(&[
                format_f(efficiency),
                format_f(b_axis_multiplier),
                format_f(c1_axis_multiplier),
                format_f(c2_axis_multiplier),
                format_f(f1_factor),
                format_f(f2_factor),
            ]),
        )
    }

    /// `*RELA`: Newton-Raphson relaxation.
    #[must_use]
    pub fn create_relaxation_card(&self, iterations: i32, scaling_factor: f64) -> DeckCard {
        DeckCard::new(
            "*RELA",
            join(&[iterations.to_string(), format_f(scaling_factor)]),
        )
    }

    /// `*SOLU`: Newton-Raphson convergence criteria.
    #[must_use]
    pub fn create_solution_parameters_card(
        &self,
        max_iterations: i32,
        tolerance: f64,
        max_residual: f64,
    ) -> DeckCard {
        DeckCard::new(
            "*SOLU",
            join(&[
                max_iterations.to_string(),
                format_f(tolerance),
                format_f(max_residual),
            ]),
        )
    }

    /// `*RELM`: mechanical relaxation. With `is_used == 1` the builder also remembers the
    /// iterations and scaling, which replace the `*RELA` value in the mechanical deck.
    #[must_use]
    pub fn create_mechanical_relaxation_card(
        &self,
        is_used: i32,
        max_iterations: i32,
        scaling_factor: f64,
    ) -> DeckCard {
        if is_used == 1 {
            self.data.borrow_mut().mechanical_relaxation = Some((max_iterations, scaling_factor));
        }
        DeckCard::new(
            "*RELM",
            join(&[
                is_used.to_string(),
                max_iterations.to_string(),
                format_f(scaling_factor),
            ]),
        )
    }

    /// Sets the source of the material property texts used by
    /// [`DeckBuilder::create_material_card`].
    pub fn set_material_data(&self, data: Rc<dyn MaterialData>) {
        self.data.borrow_mut().materials = Some(data);
    }

    /// `*MATE`: a material preset. The value is `*MATI`, LF, the material id, LF, the preset's
    /// property text; for material id 1 it continues with LF, `*MNAM`, LF, `0`, LF and the
    /// quoted file identifier of the preset (no LF after the closing quote).
    ///
    /// # Errors
    /// Code 1 for a material value outside the presets or a preset the material data source
    /// does not provide.
    pub fn create_material_card(&self, material: i32, material_id: i32) -> CamResult<DeckCard> {
        let preset = AdditiveFEAMaterial::from_value(material)
            .ok_or_else(|| CamError::unexpected(format!("material {material} is not a preset")))?;
        let text = self
            .data
            .borrow()
            .materials
            .as_ref()
            .and_then(|m| m.property_text(preset))
            .ok_or_else(|| {
                CamError::unexpected(format!(
                    "no property data for material '{}'",
                    material_file_id(preset)
                ))
            })?;
        let mut value = format!("*MATI\n{material_id}\n{text}");
        if material_id == 1 {
            value.push_str(&format!("\n*MNAM\n0\n\"{}\"", material_file_id(preset)));
        }
        Ok(DeckCard::new("*MATE", value))
    }

    /// `*INPU` for a warp run: the study file stem of a thermal (`pan_thermal`) or mechanical
    /// (`pan_mechanical`) analysis.
    ///
    /// # Errors
    /// Code 3 for any other analysis type.
    pub fn create_warp_input_card(&self, analysis_type: i32) -> CamResult<DeckCard> {
        let stem = match AdditiveFEAAnalysisType::from_value(analysis_type) {
            Some(AdditiveFEAAnalysisType::Thermal) => "pan_thermal",
            Some(AdditiveFEAAnalysisType::Mechanical) => "pan_mechanical",
            _ => {
                return Err(CamError::bad_call(format!(
                    "a warp input needs a thermal or mechanical analysis, not {analysis_type}"
                )));
            }
        };
        Ok(DeckCard::new(WARP_INPUT_KEYWORD, stem))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorCode;
    use crate::extended_enums::AdditiveFEACard as C;

    #[test]
    fn keywords_cover_every_card_but_warp_input() {
        assert_eq!(keyword(C::TitleCard.value()).unwrap(), "*TITL");
        assert_eq!(keyword(C::EndCard.value()).unwrap(), "*END");
        assert_eq!(keyword(C::BuildPlateZBoundsCard.value()).unwrap(), "*DDM!");
        assert_eq!(keyword(C::PanzipCard.value()).unwrap(), "*PZPD");
        assert_eq!(keyword(C::IncludeCard.value()).unwrap(), "*INCL");
        for bad in [42, 45, -1, i32::MAX] {
            assert_eq!(keyword(bad).unwrap_err().code, ErrorCode::Unexpected);
        }
        let named = (0..45).filter(|c| keyword(*c).is_ok()).count();
        assert_eq!(named, 44);
    }

    #[test]
    fn format_f_matches_the_c_runtime() {
        assert_eq!(format_f(2.5e-5), "0.000025");
        assert_eq!(format_f(4.9e-7), "0.000000");
        assert_eq!(format_f(5.1e-7), "0.000001");
        assert_eq!(format_f(-1e-9), "-0.000000");
        assert_eq!(format_f(-0.0), "-0.000000");
        assert_eq!(format_f(200.0), "200.000000");
        assert_eq!(format_f(1e300).len(), 301 + 7);
        assert_eq!(format_f(f64::INFINITY), "inf");
        assert_eq!(format_f(f64::NEG_INFINITY), "-inf");
        assert_eq!(format_f(f64::NAN.copysign(1.0)), "nan");
        assert_eq!(format_f(f64::NAN.copysign(-1.0)), "-nan(ind)");
        // The nearest double to 0.1234565 lies just below the tie, so it rounds down.
        assert_eq!(format_f(0.1234565), "0.123456");
        // The nearest double to 0.1234575 lies just below the tie too.
        assert_eq!(format_f(0.1234575), "0.123457");
        assert_eq!(format_f(0.12345651), "0.123457");
    }

    #[test]
    fn typed_factories_check_their_sets() {
        let b = DeckBuilder::create();
        assert_eq!(
            b.create_void_card(C::EndCard.value()).unwrap().name(),
            "*END"
        );
        assert_eq!(
            b.create_void_card(C::PanzipCard.value())
                .unwrap()
                .string_value(),
            ""
        );
        let e = b.create_void_card(C::TitleCard.value()).unwrap_err();
        assert_eq!(e.code, ErrorCode::BadApiCall);
        assert!(e.message.contains("*TITL"));
        assert_eq!(
            b.create_void_card(C::WarpInputCard.value())
                .unwrap_err()
                .code,
            ErrorCode::Unexpected
        );
        let c = b
            .create_int_card(C::IncrementOffsetCard.value(), -12)
            .unwrap();
        assert_eq!((c.name(), c.string_value()), ("*IOFF".into(), "-12".into()));
        assert_eq!(
            b.create_int_card(C::STLToleranceCard.value(), 1)
                .unwrap_err()
                .code,
            ErrorCode::BadApiCall
        );
        let c = b.create_double_card(C::WarpCard.value(), -1.0).unwrap();
        assert_eq!(c.string_value(), "-1.000000");
        assert_eq!(
            b.create_double_card(C::AdaptivityCard.value(), 1.0)
                .unwrap_err()
                .code,
            ErrorCode::BadApiCall
        );
        assert_eq!(
            b.create_double_card(99, 1.0).unwrap_err().code,
            ErrorCode::Unexpected
        );
        let t = b.create_string_card(C::TitleCard.value(), "Run 1").unwrap();
        assert_eq!(t.string_value(), "Run 1");
        let i = b
            .create_string_card(C::IncludeCard.value(), "supports.stl")
            .unwrap();
        assert_eq!(i.string_value(), "\"supports.stl\"");
        let a = b
            .create_string_array_card(C::STLsCard.value(), &["a.stl".into(), "b.stl".into()])
            .unwrap();
        assert_eq!(a.string_value(), "\"a.stl\"\n\"b.stl\"");
        assert_eq!(
            b.create_string_array_card(C::PRMsCard.value(), &[])
                .unwrap()
                .string_value(),
            ""
        );
        assert_eq!(
            b.create_string_array_card(C::TitleCard.value(), &[])
                .unwrap_err()
                .code,
            ErrorCode::BadApiCall
        );
    }

    #[test]
    fn fixed_layout_factories_join_fields() {
        let b = DeckBuilder::create();
        assert_eq!(
            b.create_build_plate_z_bounds_card(0.0, -10.5)
                .string_value(),
            "0.000000, -10.500000"
        );
        assert_eq!(
            b.create_disk_check_card(-1, 0.0).string_value(),
            "-1, 0.000000"
        );
        assert_eq!(
            b.create_build_plate_xy_extension_card(5.0, 5.0, 5.0, 5.0)
                .string_value(),
            "5.000000, 5.000000, 5.000000, 5.000000"
        );
        assert_eq!(
            b.create_transient_card(0.0, 1e300, 0.1, 5e4, 0.01, 2.5e4, 10, 99999)
                .string_value()
                .split(", ")
                .count(),
            8
        );
        assert_eq!(
            b.create_relaxation_card(3, 0.5).string_value(),
            "3, 0.500000"
        );
        assert_eq!(
            b.create_solution_parameters_card(20, 1e-4, 2.0)
                .string_value(),
            "20, 0.000100, 2.000000"
        );
        let l = b.create_laser_path_generation_card(
            200.0, 0.05, 1000.0, 0.03, 0.1, 10.0, 5, 67.0, 67.0, 10.0, 10.0,
        );
        assert_eq!(l.name(), "*LSRP");
        assert_eq!(l.string_value().split(", ").nth(6), Some("5"));
        assert_eq!(
            b.create_goldak_card(0.4, 1.0, 1.0, 2.0, 0.6, 1.4).name(),
            "*GOLD"
        );
        assert_eq!(
            b.create_property_scaling_card(0.01, 0.6, 0.001, 1.0)
                .string_value(),
            "0.010000, 0.600000, 0.001000, 1.000000"
        );
    }

    #[test]
    fn tables_write_one_row_per_entry() {
        let b = DeckBuilder::create();
        let m = b.create_stl_map();
        assert_eq!(b.create_stl_map_card(&m).string_value(), "");
        m.append(1, 1, 1, 1.0);
        m.append(3, 1, 1, 0.5);
        m.append(7, -2, 0, -1.0);
        assert_eq!(
            b.create_stl_map_card(&m).string_value(),
            "1, 1, 1, 1.000000\n3, 1, 1, 0.500000\n7, -2, 0, -1.000000"
        );
        let c = b.create_convection();
        assert_eq!(b.create_convection_card(&c).string_value(), "");
        c.append(2.5e-5, 200.0);
        assert_eq!(
            b.create_convection_card(&c).string_value(),
            "0.000025, 200.000000"
        );
    }

    #[test]
    fn mechanical_relaxation_is_remembered_only_when_used() {
        let b = DeckBuilder::create();
        let c = b.create_mechanical_relaxation_card(0, 5, 0.5);
        assert_eq!(c.string_value(), "0, 5, 0.500000");
        assert_eq!(b.mechanical_relaxation(), None);
        let _ = b.create_mechanical_relaxation_card(1, 7, 0.25);
        assert_eq!(b.mechanical_relaxation(), Some((7, 0.25)));
    }

    #[test]
    fn warp_input_accepts_thermal_and_mechanical_only() {
        let b = DeckBuilder::create();
        let t = b.create_warp_input_card(2).unwrap();
        assert_eq!(
            (t.name(), t.string_value()),
            ("*INPU".into(), "pan_thermal".into())
        );
        assert_eq!(
            b.create_warp_input_card(4).unwrap().string_value(),
            "pan_mechanical"
        );
        assert_eq!(
            b.create_warp_input_card(24).unwrap_err().code,
            ErrorCode::BadApiCall
        );
    }

    struct Fixed;
    impl MaterialData for Fixed {
        fn property_text(&self, material: AdditiveFEAMaterial) -> Option<String> {
            (material != AdditiveFEAMaterial::Ti6Al4V).then(|| "# props\n*DENSITY\n1.0\n#".into())
        }
    }

    #[test]
    fn material_cards_name_the_preset_for_material_one() {
        let b = DeckBuilder::create();
        let none = b.create_material_card(1, 1).unwrap_err();
        assert_eq!(none.code, ErrorCode::Unexpected);
        b.set_material_data(Rc::new(Fixed));
        let c = b.create_material_card(1, 1).unwrap();
        assert_eq!(c.name(), "*MATE");
        assert_eq!(
            c.string_value(),
            "*MATI\n1\n# props\n*DENSITY\n1.0\n#\n*MNAM\n0\n\"alsi10mg\""
        );
        let c = b.create_material_card(8, 2).unwrap();
        assert_eq!(c.string_value(), "*MATI\n2\n# props\n*DENSITY\n1.0\n#");
        assert_eq!(
            b.create_material_card(10, 1).unwrap_err().code,
            ErrorCode::Unexpected
        );
        assert_eq!(
            b.create_material_card(-1, 1).unwrap_err().code,
            ErrorCode::Unexpected
        );
        assert_eq!(
            b.create_material_card(9, 1).unwrap_err().code,
            ErrorCode::Unexpected
        );
        assert_eq!(
            material_file_id(AdditiveFEAMaterial::StainlessSteel174PH),
            "stainlesssteel174ph"
        );
        assert_eq!(
            material_file_id(AdditiveFEAMaterial::AISI4340AlloySteel),
            "alloysteel4340"
        );
    }

    #[test]
    fn material_directory_reads_one_file_per_preset() {
        let dir = std::env::temp_dir().join(format!("cw-cam-mat-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("cocr.txt"), "# cocr\n#").unwrap();
        let m = MaterialDirectory(dir.clone());
        assert_eq!(
            m.property_text(AdditiveFEAMaterial::CobaltChrome)
                .as_deref(),
            Some("# cocr\n#")
        );
        assert_eq!(m.property_text(AdditiveFEAMaterial::Inconel625), None);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn append_stores_copies_and_reads_the_analysis_type() {
        let b = DeckBuilder::create();
        assert_eq!(b.append(None).unwrap_err().code, ErrorCode::BadApiCall);
        assert_eq!(b.analysis_type(), 2);
        let card = b.create_generic_card("*TITLE", "x");
        b.append(Some(&card)).unwrap();
        b.append(Some(&card)).unwrap();
        card.set_string_value("changed");
        let stored = b.cards();
        assert_eq!(stored.len(), 2);
        assert_eq!(stored[0].string_value(), "x");
        assert!(!stored[0].ptr_eq(&stored[1]));
        assert!(stored[0].set_string_value("edited"));
        assert_eq!(b.cards()[0].string_value(), "edited");
        assert_eq!(b.cards()[1].string_value(), "x");
        for (text, want) in [
            ("4", 4),
            ("2", 2),
            ("24", 24),
            ("02", 24),
            ("", 24),
            ("4", 4),
            ("x", 4),
        ] {
            b.append(Some(&b.create_generic_card("*ANTP", text)))
                .unwrap();
            assert_eq!(b.analysis_type(), want, "{text:?}");
        }
        b.append(Some(
            &b.create_int_card(C::AnalysisTypeCard.value(), 4).unwrap(),
        ))
        .unwrap();
        assert_eq!(b.analysis_type(), 4);
    }
}

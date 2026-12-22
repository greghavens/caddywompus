//! Document settings (drawing spec §8) and the document-wide sheet border style (§9.6).
//!
//! The tree mirrors the document settings dialog. Every write applies immediately to the whole
//! document. Members without an API-side check are plain public fields; members with checks
//! have setters that return the error of the spec (code 3) or, where the spec says the write
//! is refused without error text, `Ok(false)`.

use crate::enums::{
    ArrowheadTypes, CropViewOutlineTypes, CustomLineWidthMillimeterTypes, DelimiterTypes,
    DrawingStandardTypes, DrawingUnitTypes, DrawingViewStyleTypes, LineTypes, LineWidthGroupTypes,
    LineWidthTypes, LinearUnitFormatTypes, MajorityListTypes, PartsListStructureTypes,
    ProjectionAngleTypes, SHEET_BORDER_WIDTHS_MM, TableDirectionTypes, TangentEdgeDisplayTypes,
    TextHeightGroupTypes, TextHeightTypes,
};
use crate::error::{DrawingError, DrawingResult, rejected_value};
use crate::units::{DIMENSION_UNIT_TOKENS, UnitContext, unit_token};

/// An RGBA colour, 0-255 per channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub struct Color {
    /// Red.
    pub r: u8,
    /// Green.
    pub g: u8,
    /// Blue.
    pub b: u8,
    /// Opacity (255 opaque).
    pub a: u8,
}

impl Color {
    /// An opaque colour.
    #[must_use]
    pub const fn rgb(r: u8, g: u8, b: u8) -> Self {
        Self { r, g, b, a: 255 }
    }

    /// Opaque black, the default of every colour setting.
    pub const BLACK: Color = Color::rgb(0, 0, 0);
}

impl Default for Color {
    fn default() -> Self {
        Color::BLACK
    }
}

/// Width, colour and line type of one kind of line.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct LineAppearance {
    /// Line-weight category.
    pub width: LineWidthTypes,
    /// Colour.
    pub color: Color,
    /// Line type.
    pub line_type: LineTypes,
}

impl LineAppearance {
    fn with_type(line_type: LineTypes) -> Self {
        Self {
            line_type,
            ..Self::default()
        }
    }
}

// ---------------------------------------------------------------------------------------
// Line widths
// ---------------------------------------------------------------------------------------

/// The thin/medium/thick widths (mm) of the predefined line-width groups.
#[must_use]
pub fn line_width_group_mm(group: LineWidthGroupTypes) -> Option<[f64; 3]> {
    match group {
        LineWidthGroupTypes::VeryThin => Some([0.09, 0.13, 0.18]),
        LineWidthGroupTypes::Thin => Some([0.13, 0.18, 0.25]),
        LineWidthGroupTypes::Medium => Some([0.18, 0.25, 0.35]),
        LineWidthGroupTypes::Thick => Some([0.25, 0.35, 0.5]),
        LineWidthGroupTypes::VeryThick => Some([0.35, 0.5, 0.7]),
        LineWidthGroupTypes::Custom => None,
    }
}

/// Line-width settings (§8.4).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LineWidthSettings {
    pub(crate) group: LineWidthGroupTypes,
    pub(crate) custom: [CustomLineWidthMillimeterTypes; 3],
    /// Whether line weights are shown.
    pub is_line_width_displayed: bool,
    pub(crate) line_type_scale: f64,
}

impl Default for LineWidthSettings {
    fn default() -> Self {
        Self {
            group: LineWidthGroupTypes::Medium,
            custom: [
                CustomLineWidthMillimeterTypes::W0_18,
                CustomLineWidthMillimeterTypes::W0_25,
                CustomLineWidthMillimeterTypes::W0_35,
            ],
            is_line_width_displayed: true,
            line_type_scale: 1.0,
        }
    }
}

impl LineWidthSettings {
    /// The active group.
    #[must_use]
    pub fn line_width_group(&self) -> LineWidthGroupTypes {
        self.group
    }

    /// Selects a predefined group; the custom group is reached only through
    /// [`set_custom_line_width_group`](Self::set_custom_line_width_group).
    pub fn set_line_width_group(&mut self, group: LineWidthGroupTypes) -> DrawingResult<()> {
        if group == LineWidthGroupTypes::Custom {
            return Err(DrawingError::bad_call(
                "the custom line width group is selected by setting its three widths",
            ));
        }
        self.group = group;
        Ok(())
    }

    /// The width (mm) of a category in the active group.
    #[must_use]
    pub fn line_width(&self, kind: LineWidthTypes) -> f64 {
        let index = kind.to_raw() as usize;
        match line_width_group_mm(self.group) {
            Some(w) => w[index],
            None => self.custom[index].millimeters(),
        }
    }

    /// Switches to the custom group with the given widths. The three widths are not compared
    /// with each other (an inverted triple is kept).
    pub fn set_custom_line_width_group(
        &mut self,
        thin: CustomLineWidthMillimeterTypes,
        medium: CustomLineWidthMillimeterTypes,
        thick: CustomLineWidthMillimeterTypes,
    ) -> bool {
        self.custom = [thin, medium, thick];
        self.group = LineWidthGroupTypes::Custom;
        true
    }

    /// The custom widths.
    #[must_use]
    pub fn custom_widths(&self) -> [CustomLineWidthMillimeterTypes; 3] {
        self.custom
    }

    /// The line-type scale factor.
    #[must_use]
    pub fn line_type_scale(&self) -> f64 {
        self.line_type_scale
    }

    /// Sets the line-type scale factor. A value <= 0 is an error; a non-finite value is
    /// refused without error (`Ok(false)`).
    pub fn set_line_type_scale(&mut self, value: f64) -> DrawingResult<bool> {
        if value.is_nan() || value <= 0.0 {
            return Err(DrawingError::bad_call(
                "the line type scale must be greater than zero",
            ));
        }
        if !value.is_finite() {
            return Ok(false);
        }
        self.line_type_scale = value;
        Ok(true)
    }
}

// ---------------------------------------------------------------------------------------
// Text
// ---------------------------------------------------------------------------------------

/// The small/medium/large heights of the predefined text-height groups, in the drawing
/// length unit of the standard (mm for ISO, inch for ASME).
#[must_use]
pub fn text_height_group(
    group: TextHeightGroupTypes,
    standard: DrawingStandardTypes,
) -> Option<[f64; 3]> {
    let iso = standard == DrawingStandardTypes::Iso;
    match group {
        TextHeightGroupTypes::Small => Some(if iso {
            [2.5, 3.5, 5.0]
        } else {
            [0.1, 0.12, 0.18]
        }),
        TextHeightGroupTypes::Medium => Some(if iso {
            [3.5, 5.0, 7.0]
        } else {
            [0.12, 0.18, 0.24]
        }),
        TextHeightGroupTypes::Large => Some(if iso {
            [5.0, 7.0, 10.0]
        } else {
            [0.18, 0.24, 0.35]
        }),
        TextHeightGroupTypes::Custom => None,
    }
}

/// Text settings (§8.5).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TextSettings {
    /// Document font name (not validated).
    pub font: String,
    pub(crate) group: TextHeightGroupTypes,
    pub(crate) custom: [f64; 3],
    pub(crate) standard: DrawingStandardTypes,
}

impl TextSettings {
    fn new(standard: DrawingStandardTypes) -> Self {
        let medium = text_height_group(TextHeightGroupTypes::Medium, standard).unwrap_or_default();
        Self {
            font: "Arial".to_string(),
            group: TextHeightGroupTypes::Medium,
            custom: medium,
            standard,
        }
    }

    /// The active text-height group.
    #[must_use]
    pub fn text_height_group(&self) -> TextHeightGroupTypes {
        self.group
    }

    /// Selects the text-height group (the custom group included).
    pub fn set_text_height_group(&mut self, group: TextHeightGroupTypes) -> DrawingResult<()> {
        self.group = group;
        Ok(())
    }

    /// The height of a category in the active group, in the drawing length unit.
    #[must_use]
    pub fn text_height(&self, kind: TextHeightTypes) -> f64 {
        let index = kind.to_raw() as usize;
        match text_height_group(self.group, self.standard) {
            Some(h) => h[index],
            None => self.custom[index],
        }
    }

    /// Sets a custom height. A value <= 0 is an error; outside the custom group the write is
    /// refused without error (`Ok(false)`).
    pub fn set_text_height(&mut self, kind: TextHeightTypes, value: f64) -> DrawingResult<bool> {
        if value.is_nan() || value <= 0.0 {
            return Err(DrawingError::bad_call(
                "the text height must be greater than zero",
            ));
        }
        if !value.is_finite() || self.group != TextHeightGroupTypes::Custom {
            return Ok(false);
        }
        self.custom[kind.to_raw() as usize] = value;
        Ok(true)
    }
}

// ---------------------------------------------------------------------------------------
// Units
// ---------------------------------------------------------------------------------------

/// The precision tokens accepted for decimal display: `0`, `0.0` .. `0.00000000`.
#[must_use]
pub fn is_decimal_precision(token: &str) -> bool {
    match token.strip_prefix('0') {
        Some("") => true,
        Some(rest) => rest
            .strip_prefix('.')
            .is_some_and(|z| (1..=8).contains(&z.len()) && z.bytes().all(|b| b == b'0')),
        None => false,
    }
}

/// The precision tokens accepted for fractional display: `1/2` .. `1/256`.
#[must_use]
pub fn is_fraction_precision(token: &str) -> bool {
    [
        "1/2", "1/4", "1/8", "1/16", "1/32", "1/64", "1/128", "1/256",
    ]
    .contains(&token)
}

/// The decimal places of a precision token (fraction tokens count as their denominator's
/// binary places).
#[must_use]
pub fn precision_places(token: &str) -> usize {
    if let Some(d) = token.strip_prefix("1/") {
        return d.parse::<u32>().map_or(2, |d| d.trailing_zeros() as usize);
    }
    token.split_once('.').map_or(0, |(_, z)| z.len())
}

/// Mass unit tokens.
pub const MASS_TOKENS: [&str; 5] = ["UseModelSetting", "kg", "g", "lbmass", "ouncemass"];

fn required(value: &str, member: &str) -> DrawingResult<()> {
    if value.is_empty() {
        return Err(DrawingError::bad_call(format!(
            "a value for {member} is required"
        )));
    }
    Ok(())
}

fn refused(member: &str) -> DrawingError {
    DrawingError::bad_call(format!("the value for {member} is not accepted"))
}

/// Primary or alternate linear unit display (§8.3).
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct UnitSettingParameters {
    pub(crate) units: String,
    pub(crate) format: LinearUnitFormatTypes,
    pub(crate) linear_precision: String,
    pub(crate) linear_tolerance_precision: String,
    pub(crate) display_leading_zeros: bool,
    pub(crate) display_trailing_zeros: bool,
    pub(crate) display_unit_abbreviation: bool,
}

impl UnitSettingParameters {
    fn new(units: &str) -> Self {
        let inch = matches!(units, "in" | "ft");
        Self {
            units: units.to_string(),
            format: LinearUnitFormatTypes::Decimal,
            linear_precision: if inch { "0.000" } else { "0.00" }.to_string(),
            linear_tolerance_precision: if inch { "0.000" } else { "0.00" }.to_string(),
            display_leading_zeros: !inch,
            display_trailing_zeros: false,
            display_unit_abbreviation: false,
        }
    }

    fn imperial(&self) -> bool {
        matches!(self.units.as_str(), "in" | "ft")
    }

    /// The dimension unit token.
    #[must_use]
    pub fn units(&self) -> &str {
        &self.units
    }

    /// Sets the unit token (`mm`, `cm`, `m`, `in`, `ft`). A metric unit turns a non-decimal
    /// format back to decimal.
    pub fn set_units(&mut self, token: &str) -> DrawingResult<()> {
        required(token, "units")?;
        if !DIMENSION_UNIT_TOKENS.contains(&token) {
            return Err(refused("units"));
        }
        self.units = token.to_string();
        if !self.imperial() {
            self.format = LinearUnitFormatTypes::Decimal;
            if !is_decimal_precision(&self.linear_precision) {
                self.linear_precision = "0.00".to_string();
            }
            if !is_decimal_precision(&self.linear_tolerance_precision) {
                self.linear_tolerance_precision = "0.00".to_string();
            }
        }
        Ok(())
    }

    /// The display format.
    #[must_use]
    pub fn format(&self) -> LinearUnitFormatTypes {
        self.format
    }

    /// Sets the display format; only decimal is accepted for metric units.
    pub fn set_format(&mut self, format: LinearUnitFormatTypes) -> DrawingResult<()> {
        if format != LinearUnitFormatTypes::Decimal && !self.imperial() {
            return Err(DrawingError::bad_call(
                "this format is not available for the current units",
            ));
        }
        self.format = format;
        let fractional = matches!(
            format,
            LinearUnitFormatTypes::Fractional | LinearUnitFormatTypes::Architectural
        );
        for p in [
            &mut self.linear_precision,
            &mut self.linear_tolerance_precision,
        ] {
            if fractional && !is_fraction_precision(p) {
                *p = "1/16".to_string();
            } else if !fractional && !is_decimal_precision(p) {
                *p = "0.000".to_string();
            }
        }
        Ok(())
    }

    fn precision_ok(&self, token: &str) -> bool {
        match self.format {
            LinearUnitFormatTypes::Fractional | LinearUnitFormatTypes::Architectural => {
                is_fraction_precision(token)
            }
            _ => is_decimal_precision(token),
        }
    }

    /// The linear display precision token.
    #[must_use]
    pub fn linear_precision(&self) -> &str {
        &self.linear_precision
    }

    /// Sets the linear display precision token.
    pub fn set_linear_precision(&mut self, token: &str) -> DrawingResult<()> {
        required(token, "linearPrecision")?;
        if !self.precision_ok(token) {
            return Err(refused("linearPrecision"));
        }
        self.linear_precision = token.to_string();
        Ok(())
    }

    /// The tolerance display precision token.
    #[must_use]
    pub fn linear_tolerance_precision(&self) -> &str {
        &self.linear_tolerance_precision
    }

    /// Sets the tolerance display precision token.
    pub fn set_linear_tolerance_precision(&mut self, token: &str) -> DrawingResult<()> {
        required(token, "linearTolerancePrecision")?;
        if !self.precision_ok(token) {
            return Err(refused("linearTolerancePrecision"));
        }
        self.linear_tolerance_precision = token.to_string();
        Ok(())
    }

    /// Whether leading zeros are shown.
    #[must_use]
    pub fn display_leading_zeros(&self) -> bool {
        self.display_leading_zeros
    }

    /// Zero display applies to decimal formats only.
    pub fn set_display_leading_zeros(&mut self, value: bool) -> DrawingResult<()> {
        if !matches!(
            self.format,
            LinearUnitFormatTypes::Decimal | LinearUnitFormatTypes::Engineering
        ) {
            return Err(DrawingError::bad_call(
                "leading zero display is not available for the current format",
            ));
        }
        self.display_leading_zeros = value;
        Ok(())
    }

    /// Whether trailing zeros are shown.
    #[must_use]
    pub fn display_trailing_zeros(&self) -> bool {
        self.display_trailing_zeros
    }

    /// Zero display applies to decimal formats only.
    pub fn set_display_trailing_zeros(&mut self, value: bool) -> DrawingResult<()> {
        if !matches!(
            self.format,
            LinearUnitFormatTypes::Decimal | LinearUnitFormatTypes::Engineering
        ) {
            return Err(DrawingError::bad_call(
                "trailing zero display is not available for the current format",
            ));
        }
        self.display_trailing_zeros = value;
        Ok(())
    }

    /// Whether the unit abbreviation is shown.
    #[must_use]
    pub fn display_unit_abbreviation(&self) -> bool {
        self.display_unit_abbreviation
    }

    /// Feet-and-inch formats always mark their units, so the switch is refused for them.
    pub fn set_display_unit_abbreviation(&mut self, value: bool) -> DrawingResult<()> {
        if matches!(
            self.format,
            LinearUnitFormatTypes::Engineering | LinearUnitFormatTypes::Architectural
        ) {
            return Err(DrawingError::bad_call(
                "unit abbreviation display is not available for the current format",
            ));
        }
        self.display_unit_abbreviation = value;
        Ok(())
    }

    /// Formats a length given in this unit for display.
    #[must_use]
    pub fn format_length(&self, value: f64, delimiter: DelimiterTypes) -> String {
        let places = precision_places(&self.linear_precision);
        let mut text = match self.format {
            LinearUnitFormatTypes::Fractional => format_fraction(value, places),
            LinearUnitFormatTypes::Architectural | LinearUnitFormatTypes::Engineering => {
                let inches = if self.units == "ft" {
                    value * 12.0
                } else {
                    value
                };
                let feet = (inches.abs() / 12.0).floor();
                let rest = inches.abs() - feet * 12.0;
                let sign = if inches < 0.0 { "-" } else { "" };
                let rest_text = if self.format == LinearUnitFormatTypes::Architectural {
                    format_fraction(rest, places)
                } else {
                    format!("{rest:.places$}")
                };
                format!("{sign}{feet}'-{rest_text}\"")
            }
            LinearUnitFormatTypes::Decimal => {
                let mut t = format!("{value:.places$}");
                if !self.display_trailing_zeros && t.contains('.') {
                    while t.ends_with('0') {
                        t.pop();
                    }
                    if t.ends_with('.') {
                        t.pop();
                    }
                }
                if !self.display_leading_zeros {
                    if let Some(r) = t.strip_prefix("0.") {
                        t = format!(".{r}");
                    } else if let Some(r) = t.strip_prefix("-0.") {
                        t = format!("-.{r}");
                    }
                }
                if t == "-0" {
                    t = "0".to_string();
                }
                t
            }
        };
        if delimiter == DelimiterTypes::Comma {
            text = text.replace('.', ",");
        }
        if self.display_unit_abbreviation
            && matches!(
                self.format,
                LinearUnitFormatTypes::Decimal | LinearUnitFormatTypes::Fractional
            )
        {
            text.push_str(match self.units.as_str() {
                "in" => "\"",
                "ft" => "'",
                u => u,
            });
        }
        text
    }
}

fn format_fraction(value: f64, binary_places: usize) -> String {
    let denominator = 1u64 << binary_places.min(8);
    let sign = if value < 0.0 { "-" } else { "" };
    let total = (value.abs() * denominator as f64).round() as u64;
    let whole = total / denominator;
    let mut num = total % denominator;
    let mut den = denominator;
    while num > 0 && num.is_multiple_of(2) {
        num /= 2;
        den /= 2;
    }
    match (whole, num) {
        (w, 0) => format!("{sign}{w}"),
        (0, n) => format!("{sign}{n}/{den}"),
        (w, n) => format!("{sign}{w} {n}/{den}"),
    }
}

/// Unit settings (§8.3).
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct UnitSettings {
    /// Primary linear units: the document dimension unit.
    pub unit_setting: UnitSettingParameters,
    /// Alternate linear units.
    pub alternate_unit_setting: UnitSettingParameters,
    /// Whether alternate units are shown on dimensions.
    pub is_alternate_units_displayed: bool,
    pub(crate) angular_precision: String,
    pub(crate) mass: String,
    pub(crate) mass_precision: String,
}

impl UnitSettings {
    fn new(units: DrawingUnitTypes) -> Self {
        let primary = unit_token(units);
        let alternate = if primary == "mm" { "in" } else { "mm" };
        Self {
            unit_setting: UnitSettingParameters::new(primary),
            alternate_unit_setting: UnitSettingParameters::new(alternate),
            is_alternate_units_displayed: false,
            angular_precision: "0".to_string(),
            mass: "UseModelSetting".to_string(),
            mass_precision: "0.000".to_string(),
        }
    }

    /// Conversion between paper millimetres and the document dimension unit.
    #[must_use]
    pub fn context(&self) -> UnitContext {
        UnitContext::for_token(self.unit_setting.units())
    }

    /// Angular display precision token.
    #[must_use]
    pub fn angular_precision(&self) -> &str {
        &self.angular_precision
    }

    /// Sets the angular display precision token.
    pub fn set_angular_precision(&mut self, token: &str) -> DrawingResult<()> {
        required(token, "angularPrecision")?;
        if !is_decimal_precision(token) {
            return Err(refused("angularPrecision"));
        }
        self.angular_precision = token.to_string();
        Ok(())
    }

    /// Mass unit token.
    #[must_use]
    pub fn mass(&self) -> &str {
        &self.mass
    }

    /// Sets the mass unit token.
    pub fn set_mass(&mut self, token: &str) -> DrawingResult<()> {
        required(token, "mass")?;
        if !MASS_TOKENS.contains(&token) {
            return Err(refused("mass"));
        }
        self.mass = token.to_string();
        Ok(())
    }

    /// Mass display precision token.
    #[must_use]
    pub fn mass_precision(&self) -> &str {
        &self.mass_precision
    }

    /// Sets the mass display precision token.
    pub fn set_mass_precision(&mut self, token: &str) -> DrawingResult<()> {
        required(token, "massPrecision")?;
        if !is_decimal_precision(token) {
            return Err(refused("massPrecision"));
        }
        self.mass_precision = token.to_string();
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------
// Standards
// ---------------------------------------------------------------------------------------

/// Names of the annotation standards in use (§8.2).
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct DrawingStandardsSettings {
    pub(crate) standard: DrawingStandardTypes,
    pub(crate) welding: String,
}

impl DrawingStandardsSettings {
    fn new(standard: DrawingStandardTypes) -> Self {
        let welding = Self::options_for(standard)[0].to_string();
        Self { standard, welding }
    }

    fn options_for(standard: DrawingStandardTypes) -> &'static [&'static str] {
        match standard {
            DrawingStandardTypes::Iso => &["ISO 2553"],
            DrawingStandardTypes::Asme => &["AWS A2.4", "ISO 2553"],
        }
    }

    fn iso(&self) -> bool {
        self.standard == DrawingStandardTypes::Iso
    }

    /// Surface-texture standard name.
    #[must_use]
    pub fn surface_texture(&self) -> &'static str {
        if self.iso() {
            "ISO 21920"
        } else {
            "ASME Y14.36"
        }
    }

    /// Feature-control-frame standard name.
    #[must_use]
    pub fn feature_control_frame(&self) -> &'static str {
        if self.iso() { "ISO 1101" } else { "ASME Y14.5" }
    }

    /// Datum-identifier standard name.
    #[must_use]
    pub fn datum_identifier(&self) -> &'static str {
        if self.iso() { "ISO 5459" } else { "ASME Y14.5" }
    }

    /// Taper and slope standard name.
    #[must_use]
    pub fn taper_and_slope(&self) -> &'static str {
        if self.iso() { "ISO 3040" } else { "ASME Y14.5" }
    }

    /// Edge standard name (empty on ASME drawings).
    #[must_use]
    pub fn edge(&self) -> &'static str {
        if self.iso() { "ISO 13715" } else { "" }
    }

    /// The welding standard in use.
    #[must_use]
    pub fn welding(&self) -> &str {
        &self.welding
    }

    /// All welding standards available on this drawing.
    #[must_use]
    pub fn welding_options(&self) -> Vec<String> {
        Self::options_for(self.standard)
            .iter()
            .map(|s| (*s).to_string())
            .collect()
    }

    /// Selects the welding standard: only where more than one is offered, and only for an
    /// exact option name. Refusals return false.
    pub fn set_welding(&mut self, name: &str) -> bool {
        let options = Self::options_for(self.standard);
        if options.len() < 2 || !options.contains(&name) {
            return false;
        }
        self.welding = name.to_string();
        true
    }
}

// ---------------------------------------------------------------------------------------
// Annotation, view and table appearance
// ---------------------------------------------------------------------------------------

/// Dimension appearance (§8.6).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DimensionSettings {
    /// Dimension lines.
    pub all_dimension: LineAppearance,
    /// Extension lines from edges.
    pub edge_extension: LineAppearance,
    /// Dimension terminators.
    pub all_dimension_arrowhead: ArrowheadTypes,
    pub(crate) gap_distance: f64,
}

impl DimensionSettings {
    /// Gap between geometry and extension line (stored as a plain number).
    #[must_use]
    pub fn gap_distance(&self) -> f64 {
        self.gap_distance
    }

    /// Sets the gap; a negative or non-finite value is refused (`false`).
    pub fn set_gap_distance(&mut self, value: f64) -> bool {
        if !value.is_finite() || value < 0.0 {
            return false;
        }
        self.gap_distance = value;
        true
    }
}

/// Label appearance (§8.6).
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct LabelSettings {
    pub bend_id_color: Color,
    pub bend_id_arrowhead: ArrowheadTypes,
    pub hole_id_color: Color,
    pub hole_id_arrowhead: ArrowheadTypes,
    pub view_label_color: Color,
}

/// Note appearance (§8.6).
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct NoteSettings {
    pub bend_note: LineAppearance,
    pub bend_note_arrowhead: ArrowheadTypes,
    pub hole_and_thread_note: LineAppearance,
    pub hole_and_thread_note_arrowhead: ArrowheadTypes,
    pub leader_note: LineAppearance,
    pub leader_note_arrowhead: ArrowheadTypes,
}

/// Sketch appearance (§8.6).
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct SketchSettings {
    pub drawing_sketch: LineAppearance,
    pub model_sketch: LineAppearance,
}

/// Annotation settings (§8.6).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct AnnotationSettings {
    pub dimension_settings: DimensionSettings,
    pub label_settings: LabelSettings,
    pub note_settings: NoteSettings,
    pub sketch_settings: SketchSettings,
}

/// Line appearance of view geometry (§8.7).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct ViewSettings {
    pub visible_outer_line: LineAppearance,
    pub tangent_edge: LineAppearance,
    pub hidden_line: LineAppearance,
    pub hidden_line_narrow: LineAppearance,
    pub center_line_and_mark: LineAppearance,
    pub bend_center: LineAppearance,
    pub detail_boundary: LineAppearance,
    pub tweak_trail: LineAppearance,
    /// Line type unused.
    pub broken_view_break: LineAppearance,
    /// Line type unused.
    pub crop_view_outline: LineAppearance,
    pub crop_view_outline_type: CropViewOutlineTypes,
    /// Width unused.
    pub section_line: LineAppearance,
    pub(crate) display_section_line: bool,
    pub(crate) standard: DrawingStandardTypes,
}

impl ViewSettings {
    fn new(standard: DrawingStandardTypes) -> Self {
        let mut hidden = LineAppearance::with_type(LineTypes::Hidden2);
        hidden.width = LineWidthTypes::Thin;
        Self {
            visible_outer_line: LineAppearance {
                width: LineWidthTypes::Thick,
                ..LineAppearance::default()
            },
            tangent_edge: LineAppearance::default(),
            hidden_line: hidden,
            hidden_line_narrow: LineAppearance::with_type(LineTypes::Hidden2),
            center_line_and_mark: LineAppearance::with_type(LineTypes::Center2),
            bend_center: LineAppearance::with_type(LineTypes::Center2),
            detail_boundary: LineAppearance::default(),
            tweak_trail: LineAppearance::default(),
            broken_view_break: LineAppearance::default(),
            crop_view_outline: LineAppearance::default(),
            crop_view_outline_type: CropViewOutlineTypes::Jagged,
            section_line: LineAppearance::with_type(LineTypes::Phantom2),
            display_section_line: true,
            standard,
        }
    }

    /// Whether section lines are drawn.
    #[must_use]
    pub fn display_section_line(&self) -> bool {
        self.display_section_line
    }

    /// Section-line visibility is an ISO-only setting.
    pub fn set_display_section_line(&mut self, value: bool) -> DrawingResult<()> {
        if self.standard != DrawingStandardTypes::Iso {
            return Err(DrawingError::bad_call(
                "section line visibility can only be changed on ISO drawings",
            ));
        }
        self.display_section_line = value;
        Ok(())
    }
}

/// Automatic center-mark options (document defaults, §8.8; also the per-view and preference
/// shape of §6.8 and §11).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct CenterMarkOptions {
    pub is_applied_to_holes: bool,
    pub is_applied_to_round_extrudes: bool,
    pub is_applied_to_round_cuts: bool,
    pub is_applied_to_patterns: bool,
    pub is_applied_to_fillets: bool,
    pub fillet_minimum_radius: f64,
    pub fillet_maximum_radius: f64,
}

impl CenterMarkOptions {
    /// Options with the holes/extrudes/cuts/patterns flags set to `on` (fillets off).
    #[must_use]
    pub fn with_flag(on: bool) -> Self {
        Self {
            is_applied_to_holes: on,
            is_applied_to_round_extrudes: on,
            is_applied_to_round_cuts: on,
            is_applied_to_patterns: on,
            ..Self::default()
        }
    }

    /// Whether any automatic center mark is requested.
    #[must_use]
    pub fn any(&self) -> bool {
        self.is_applied_to_holes
            || self.is_applied_to_round_extrudes
            || self.is_applied_to_round_cuts
            || self.is_applied_to_patterns
            || self.is_applied_to_fillets
    }

    /// Whether a circular feature of `radius` qualifies as a fillet mark.
    #[must_use]
    pub fn fillet_in_range(&self, radius: f64) -> bool {
        self.is_applied_to_fillets
            && radius >= self.fillet_minimum_radius
            && (self.fillet_maximum_radius <= 0.0 || radius <= self.fillet_maximum_radius)
    }
}

/// Automatic center-line options.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct CenterLineOptions {
    pub is_applied_to_holes: bool,
    pub is_applied_to_round_extrudes: bool,
    pub is_applied_to_round_cuts: bool,
}

impl CenterLineOptions {
    /// Options with every flag set to `on`.
    #[must_use]
    pub fn with_flag(on: bool) -> Self {
        Self {
            is_applied_to_holes: on,
            is_applied_to_round_extrudes: on,
            is_applied_to_round_cuts: on,
        }
    }

    /// Whether any automatic center line is requested.
    #[must_use]
    pub fn any(&self) -> bool {
        self.is_applied_to_holes
            || self.is_applied_to_round_extrudes
            || self.is_applied_to_round_cuts
    }
}

/// Defaults for new views of one model kind (§8.8).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DrawingViewOptions {
    /// Display style.
    pub style: DrawingViewStyleTypes,
    /// Tangent-edge display.
    pub tangent_edges_type: TangentEdgeDisplayTypes,
    /// Interference edges.
    pub is_show_interference_edges: bool,
    /// Thread edges.
    pub is_show_thread_edges: bool,
    pub(crate) auto_center_mark: CenterMarkOptions,
    /// Automatic center lines.
    pub auto_center_line_options: CenterLineOptions,
    /// Bend extents (flat-pattern settings only).
    pub is_show_bend_extents: bool,
}

impl DrawingViewOptions {
    fn new(marks: bool, flat: bool) -> Self {
        Self {
            style: if flat {
                DrawingViewStyleTypes::VisibleAndHiddenEdges
            } else {
                DrawingViewStyleTypes::VisibleEdges
            },
            tangent_edges_type: if flat {
                TangentEdgeDisplayTypes::Shortened
            } else {
                TangentEdgeDisplayTypes::Off
            },
            is_show_interference_edges: !flat,
            is_show_thread_edges: !flat,
            auto_center_mark: CenterMarkOptions::with_flag(marks),
            auto_center_line_options: CenterLineOptions::with_flag(marks),
            is_show_bend_extents: flat,
        }
    }

    /// Automatic center marks.
    #[must_use]
    pub fn auto_center_mark_options(&self) -> &CenterMarkOptions {
        &self.auto_center_mark
    }

    /// Switches of the automatic center marks (radii through their own setters).
    pub fn auto_center_mark_flags(&mut self) -> &mut CenterMarkOptions {
        &mut self.auto_center_mark
    }

    /// Sets the minimum fillet radius; negative or non-finite values are refused (`false`).
    pub fn set_fillet_minimum_radius(&mut self, value: f64) -> bool {
        if !value.is_finite() || value < 0.0 {
            return false;
        }
        self.auto_center_mark.fillet_minimum_radius = value;
        true
    }

    /// Sets the maximum fillet radius; negative or non-finite values are refused (`false`).
    pub fn set_fillet_maximum_radius(&mut self, value: f64) -> bool {
        if !value.is_finite() || value < 0.0 {
            return false;
        }
        self.auto_center_mark.fillet_maximum_radius = value;
        true
    }
}

/// Defaults for new views per model kind (§8.8).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct DrawingViewSettings {
    pub assembly_drawing_view_settings: DrawingViewOptions,
    pub sub_assembly_drawing_view_settings: DrawingViewOptions,
    pub animation_drawing_view_settings: DrawingViewOptions,
    pub component_drawing_view_settings: DrawingViewOptions,
    pub folded_component_drawing_view_settings: DrawingViewOptions,
    pub flat_pattern_drawing_view_settings: DrawingViewOptions,
}

impl Default for DrawingViewSettings {
    fn default() -> Self {
        Self {
            assembly_drawing_view_settings: DrawingViewOptions::new(false, false),
            sub_assembly_drawing_view_settings: DrawingViewOptions::new(false, false),
            animation_drawing_view_settings: DrawingViewOptions::new(false, false),
            component_drawing_view_settings: DrawingViewOptions::new(true, false),
            folded_component_drawing_view_settings: DrawingViewOptions::new(true, false),
            flat_pattern_drawing_view_settings: DrawingViewOptions::new(true, true),
        }
    }
}

/// Hatch appearance (§8.9).
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct HatchSettings {
    pub line_width: LineWidthTypes,
    pub color: Color,
}

/// Symbol appearance (§8.9).
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct SymbolSettings {
    /// Line weight.
    pub line_width: LineWidthTypes,
    /// Colour.
    pub color: Color,
    pub(crate) edge_majority: MajorityListTypes,
    pub(crate) surface_majority: MajorityListTypes,
    pub(crate) standard: DrawingStandardTypes,
}

impl SymbolSettings {
    fn iso_only(&self, member: &str) -> DrawingResult<()> {
        if self.standard != DrawingStandardTypes::Iso {
            return Err(DrawingError::bad_call(format!(
                "{member} can only be changed on ISO drawings"
            )));
        }
        Ok(())
    }

    /// ISO edge-symbol majority representation.
    #[must_use]
    pub fn edge_sym_std_majority_type(&self) -> MajorityListTypes {
        self.edge_majority
    }

    /// Sets the edge-symbol majority representation (ISO only).
    pub fn set_edge_sym_std_majority_type(
        &mut self,
        value: MajorityListTypes,
    ) -> DrawingResult<()> {
        self.iso_only("edgeSymStdMajorityType")?;
        self.edge_majority = value;
        Ok(())
    }

    /// ISO surface-texture majority representation.
    #[must_use]
    pub fn surf_text_sym_std_majority_type(&self) -> MajorityListTypes {
        self.surface_majority
    }

    /// Sets the surface-texture majority representation (ISO only).
    pub fn set_surf_text_sym_std_majority_type(
        &mut self,
        value: MajorityListTypes,
    ) -> DrawingResult<()> {
        self.iso_only("surfTextSymStdMajorityType")?;
        self.surface_majority = value;
        Ok(())
    }
}

/// General table appearance (§8.9).
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct GeneralTableSettings {
    pub custom_table: LineAppearance,
    pub balloon: LineAppearance,
    pub balloon_arrowhead: ArrowheadTypes,
    pub hole_table: LineAppearance,
    pub hole_table_origin: LineAppearance,
    pub revision_history_table: LineAppearance,
    pub revision_marker: LineAppearance,
    pub revision_marker_arrowhead: ArrowheadTypes,
    pub revision_cloud: LineAppearance,
    pub bend_table: LineAppearance,
    pub configuration_table: LineAppearance,
}

/// Parts-list appearance (§8.9).
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct PartsListSettings {
    pub line_width: LineWidthTypes,
    pub color: Color,
    pub structure: PartsListStructureTypes,
    pub table_direction: TableDirectionTypes,
}

/// Table settings (§8.9).
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct TableSettings {
    pub general_table_settings: GeneralTableSettings,
    pub parts_list_settings: PartsListSettings,
}

/// Revision-history settings (§8.9).
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct RevisionHistorySettings {
    pub(crate) revision_scope: String,
    pub(crate) numbering: String,
}

impl Default for RevisionHistorySettings {
    fn default() -> Self {
        Self {
            revision_scope: "Drawing".to_string(),
            numbering: "A, B, C".to_string(),
        }
    }
}

impl RevisionHistorySettings {
    /// `Drawing` or `Sheet`.
    #[must_use]
    pub fn revision_scope(&self) -> &str {
        &self.revision_scope
    }

    /// Sets the revision scope.
    pub fn set_revision_scope(&mut self, value: &str) -> DrawingResult<()> {
        required(value, "revisionScope")?;
        if !["Drawing", "Sheet"].contains(&value) {
            return Err(refused("revisionScope"));
        }
        self.revision_scope = value.to_string();
        Ok(())
    }

    /// `Custom`, `A, B, C` or `1, 2, 3`.
    #[must_use]
    pub fn numbering(&self) -> &str {
        &self.numbering
    }

    /// Sets the numbering scheme.
    pub fn set_numbering(&mut self, value: &str) -> DrawingResult<()> {
        required(value, "numbering")?;
        if !["Custom", "A, B, C", "1, 2, 3"].contains(&value) {
            return Err(refused("numbering"));
        }
        self.numbering = value.to_string();
        Ok(())
    }

    /// The label of the revision at a zero-based position under the current numbering
    /// (custom numbering gives no automatic label).
    #[must_use]
    pub fn label(&self, index: usize) -> String {
        match self.numbering.as_str() {
            "1, 2, 3" => (index + 1).to_string(),
            "A, B, C" => alpha_label(index),
            _ => String::new(),
        }
    }
}

/// Spreadsheet-style letters for a zero-based index: A..Z, AA, AB, ...
#[must_use]
pub fn alpha_label(index: usize) -> String {
    let mut n = index;
    let mut s = Vec::new();
    loop {
        s.push(b'A' + (n % 26) as u8);
        if n < 26 {
            break;
        }
        n = n / 26 - 1;
    }
    s.reverse();
    String::from_utf8(s).unwrap_or_default()
}

/// The document-wide sheet-border style (§9.6).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SheetBorder {
    /// Border line type.
    pub line_type: LineTypes,
    pub(crate) line_width: f64,
    /// Border colour.
    pub color: Color,
}

impl Default for SheetBorder {
    fn default() -> Self {
        Self {
            line_type: LineTypes::Continuous,
            line_width: 0.13,
            color: Color::BLACK,
        }
    }
}

impl SheetBorder {
    /// Border line width (mm).
    #[must_use]
    pub fn line_width(&self) -> f64 {
        self.line_width
    }

    /// Sets the border width; it must lie within 0.0001 mm of a listed width (the given
    /// value is stored).
    pub fn set_line_width(&mut self, mm: f64) -> DrawingResult<()> {
        let ok = mm.is_finite()
            && mm > 0.0
            && SHEET_BORDER_WIDTHS_MM
                .iter()
                .any(|w| (w - mm).abs() <= 1e-4);
        if !ok {
            return Err(DrawingError::bad_call(
                "the border line width is not one of the supported widths",
            ));
        }
        self.line_width = mm;
        Ok(())
    }
}

/// The root of the settings tree (§8.1).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[allow(missing_docs)]
pub struct DocumentSettings {
    pub(crate) standard: DrawingStandardTypes,
    pub(crate) units: DrawingUnitTypes,
    pub(crate) projection_direction: String,
    pub delimiter: DelimiterTypes,
    pub line_width_settings: LineWidthSettings,
    pub view_settings: ViewSettings,
    pub drawing_view_settings: DrawingViewSettings,
    pub annotation_settings: AnnotationSettings,
    pub hatch_settings: HatchSettings,
    pub table_settings: TableSettings,
    pub symbol_settings: SymbolSettings,
    pub text_settings: TextSettings,
    pub unit_settings: UnitSettings,
    pub drawing_standards_settings: DrawingStandardsSettings,
    pub revision_history_settings: RevisionHistorySettings,
    pub border: SheetBorder,
}

impl DocumentSettings {
    /// Settings of a new drawing of the given standard and units.
    #[must_use]
    pub fn new(standard: DrawingStandardTypes, units: DrawingUnitTypes) -> Self {
        let projection = match standard {
            DrawingStandardTypes::Iso => "1st Angle",
            DrawingStandardTypes::Asme => "3rd Angle",
        };
        Self {
            standard,
            units,
            projection_direction: projection.to_string(),
            delimiter: DelimiterTypes::Decimal,
            line_width_settings: LineWidthSettings::default(),
            view_settings: ViewSettings::new(standard),
            drawing_view_settings: DrawingViewSettings::default(),
            annotation_settings: AnnotationSettings {
                dimension_settings: DimensionSettings {
                    all_dimension: LineAppearance::default(),
                    edge_extension: LineAppearance::default(),
                    all_dimension_arrowhead: ArrowheadTypes::ClosedFilled,
                    gap_distance: match standard {
                        DrawingStandardTypes::Iso => 1.0,
                        DrawingStandardTypes::Asme => 0.06,
                    },
                },
                label_settings: LabelSettings::default(),
                note_settings: NoteSettings::default(),
                sketch_settings: SketchSettings::default(),
            },
            hatch_settings: HatchSettings::default(),
            table_settings: TableSettings::default(),
            symbol_settings: SymbolSettings {
                line_width: LineWidthTypes::Thin,
                color: Color::BLACK,
                edge_majority: MajorityListTypes::Full,
                surface_majority: MajorityListTypes::Full,
                standard,
            },
            text_settings: TextSettings::new(standard),
            unit_settings: UnitSettings::new(units),
            drawing_standards_settings: DrawingStandardsSettings::new(standard),
            revision_history_settings: RevisionHistorySettings::default(),
            border: SheetBorder::default(),
        }
    }

    /// The drawing standard (fixed at creation).
    #[must_use]
    pub fn standard(&self) -> DrawingStandardTypes {
        self.standard
    }

    /// The drawing units chosen at creation.
    #[must_use]
    pub fn units(&self) -> DrawingUnitTypes {
        self.units
    }

    /// First angle when the projection option reads `1st Angle`, otherwise third angle.
    #[must_use]
    pub fn projection_angle(&self) -> ProjectionAngleTypes {
        if self.projection_direction == "1st Angle" {
            ProjectionAngleTypes::FirstAngle
        } else {
            ProjectionAngleTypes::ThirdAngle
        }
    }

    /// The stored projection option text.
    #[must_use]
    pub fn projection_direction(&self) -> &str {
        &self.projection_direction
    }

    /// Replaces the projection option (template or preference seeding).
    pub fn set_projection_direction(&mut self, text: impl Into<String>) {
        self.projection_direction = text.into();
    }

    /// Conversion between paper millimetres and the document dimension unit.
    #[must_use]
    pub fn unit_context(&self) -> UnitContext {
        self.unit_settings.context()
    }

    /// Millimetres per drawing length unit (ISO mm, ASME inch).
    #[must_use]
    pub fn drawing_length_unit_mm(&self) -> f64 {
        crate::units::drawing_length_unit_mm(self.standard)
    }

    /// Formats a length given in paper millimetres with the primary unit settings.
    #[must_use]
    pub fn format_paper_length(&self, mm: f64) -> String {
        let value = self.unit_context().paper_to_document(mm);
        self.unit_settings
            .unit_setting
            .format_length(value, self.delimiter)
    }

    /// Formats an angle (radians) in degrees with the angular precision.
    #[must_use]
    pub fn format_angle(&self, radians: f64) -> String {
        let places = precision_places(self.unit_settings.angular_precision());
        let mut t = format!("{:.places$}", radians.to_degrees());
        if self.delimiter == DelimiterTypes::Comma {
            t = t.replace('.', ",");
        }
        format!("{t}\u{b0}")
    }
}

/// Converts a raw enum value from a binding into its typed value or the rejected-value error.
pub fn typed<T>(raw: i32, from: fn(i32) -> Option<T>) -> DrawingResult<T> {
    from(raw).ok_or_else(rejected_value)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_width_group_rules() {
        let mut s = LineWidthSettings::default();
        assert!(s.set_line_width_group(LineWidthGroupTypes::Custom).is_err());
        s.set_line_width_group(LineWidthGroupTypes::Thick).unwrap();
        assert_eq!(s.line_width(LineWidthTypes::Thick), 0.5);
        assert!(s.set_custom_line_width_group(
            CustomLineWidthMillimeterTypes::W0_70,
            CustomLineWidthMillimeterTypes::W0_35,
            CustomLineWidthMillimeterTypes::W0_13,
        ));
        assert_eq!(s.line_width_group(), LineWidthGroupTypes::Custom);
        // Inverted triples are kept.
        assert_eq!(s.line_width(LineWidthTypes::Thin), 0.7);
        assert!(s.set_line_type_scale(0.0).is_err());
        assert!(s.set_line_type_scale(-1.0).is_err());
        assert!(!s.set_line_type_scale(f64::INFINITY).unwrap());
        assert!(s.set_line_type_scale(2.5).unwrap());
        assert_eq!(s.line_type_scale(), 2.5);
    }

    #[test]
    fn text_height_writes_only_in_the_custom_group() {
        let mut t = TextSettings::new(DrawingStandardTypes::Iso);
        assert_eq!(t.text_height(TextHeightTypes::Small), 3.5);
        assert!(t.set_text_height(TextHeightTypes::Small, 0.0).is_err());
        assert!(!t.set_text_height(TextHeightTypes::Small, 4.0).unwrap());
        t.set_text_height_group(TextHeightGroupTypes::Custom)
            .unwrap();
        assert!(t.set_text_height(TextHeightTypes::Small, 4.0).unwrap());
        assert_eq!(t.text_height(TextHeightTypes::Small), 4.0);
        let a = TextSettings::new(DrawingStandardTypes::Asme);
        assert_eq!(a.text_height(TextHeightTypes::Small), 0.12);
    }

    #[test]
    fn unit_tokens_and_formats() {
        let mut u = UnitSettings::new(DrawingUnitTypes::Millimeter);
        assert_eq!(u.unit_setting.units(), "mm");
        assert_eq!(u.alternate_unit_setting.units(), "in");
        assert!(u.unit_setting.set_units("").is_err());
        assert!(u.unit_setting.set_units("yd").is_err());
        assert!(
            u.unit_setting
                .set_format(LinearUnitFormatTypes::Fractional)
                .is_err()
        );
        u.unit_setting.set_units("in").unwrap();
        u.unit_setting
            .set_format(LinearUnitFormatTypes::Fractional)
            .unwrap();
        assert_eq!(u.unit_setting.linear_precision(), "1/16");
        assert!(u.unit_setting.set_linear_precision("0.00").is_err());
        assert!(u.unit_setting.set_display_leading_zeros(true).is_err());
        u.unit_setting.set_units("cm").unwrap();
        assert_eq!(u.unit_setting.format(), LinearUnitFormatTypes::Decimal);
        assert!(u.set_angular_precision("0.0").is_ok());
        assert!(u.set_angular_precision("1/2").is_err());
        assert!(u.set_mass("kg").is_ok());
        assert!(u.set_mass("ton").is_err());
        assert!(u.set_mass("").is_err());
        assert_eq!(u.context().mm_per_unit(), 10.0);
    }

    #[test]
    fn length_formatting() {
        let mut p = UnitSettingParameters::new("mm");
        assert_eq!(p.format_length(12.5, DelimiterTypes::Decimal), "12.5");
        assert_eq!(p.format_length(12.5, DelimiterTypes::Comma), "12,5");
        p.set_display_trailing_zeros(true).unwrap();
        assert_eq!(p.format_length(12.5, DelimiterTypes::Decimal), "12.50");
        let mut i = UnitSettingParameters::new("in");
        assert_eq!(i.format_length(0.5, DelimiterTypes::Decimal), ".5");
        i.set_format(LinearUnitFormatTypes::Fractional).unwrap();
        assert_eq!(i.format_length(1.5, DelimiterTypes::Decimal), "1 1/2");
        i.set_format(LinearUnitFormatTypes::Architectural).unwrap();
        assert_eq!(
            i.format_length(25.25, DelimiterTypes::Decimal),
            "2'-1 1/4\""
        );
    }

    #[test]
    fn iso_only_settings_raise_on_asme() {
        let mut iso =
            DocumentSettings::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let mut asme = DocumentSettings::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        assert!(iso.view_settings.set_display_section_line(false).is_ok());
        assert!(asme.view_settings.set_display_section_line(false).is_err());
        assert!(
            iso.symbol_settings
                .set_edge_sym_std_majority_type(MajorityListTypes::Simplified)
                .is_ok()
        );
        assert!(
            asme.symbol_settings
                .set_surf_text_sym_std_majority_type(MajorityListTypes::Simplified)
                .is_err()
        );
        assert_eq!(iso.projection_angle(), ProjectionAngleTypes::FirstAngle);
        assert_eq!(asme.projection_angle(), ProjectionAngleTypes::ThirdAngle);
        assert_eq!(asme.drawing_standards_settings.edge(), "");
        assert!(!iso.drawing_standards_settings.set_welding("ISO 2553"));
        assert!(asme.drawing_standards_settings.set_welding("ISO 2553"));
        assert!(!asme.drawing_standards_settings.set_welding("iso 2553"));
        assert_eq!(asme.unit_context().mm_per_unit(), 25.4);
    }

    #[test]
    fn border_and_revision_rules() {
        let mut b = SheetBorder::default();
        assert!(b.set_line_width(0.35005).is_ok());
        assert_eq!(b.line_width(), 0.35005);
        assert!(b.set_line_width(0.3).is_err());
        let mut r = RevisionHistorySettings::default();
        assert!(r.set_numbering("").is_err());
        assert!(r.set_numbering("I, II").is_err());
        assert_eq!(r.label(0), "A");
        assert_eq!(r.label(27), "AB");
        r.set_numbering("1, 2, 3").unwrap();
        assert_eq!(r.label(2), "3");
        let mut d = DimensionSettings {
            all_dimension: LineAppearance::default(),
            edge_extension: LineAppearance::default(),
            all_dimension_arrowhead: ArrowheadTypes::ClosedFilled,
            gap_distance: 1.0,
        };
        assert!(d.set_gap_distance(0.0));
        assert!(!d.set_gap_distance(-1.0));
    }

    #[test]
    fn precision_tokens() {
        assert!(is_decimal_precision("0"));
        assert!(is_decimal_precision("0.000"));
        assert!(!is_decimal_precision("0.000000000"));
        assert!(!is_decimal_precision("00"));
        assert_eq!(precision_places("0.000"), 3);
        assert_eq!(precision_places("1/16"), 4);
    }
}

//! Rich content builders for symbols and text blocks (spec §18.2 and §16.5).
//!
//! Content is a plain string in MText notation: control codes (`%%c` diameter, `%%p`
//! plus/minus, `%%d` degree), Unicode escapes (`\U+XXXX`), groups in the GD&T font
//! (`{\FAMGDT;x}`) and property markers (the property name between the control characters
//! `0x1E` and `0x1F`). [`display_text`] turns content into the characters that are drawn.

use serde::{Deserialize, Serialize};

use crate::drawing::Drawing;
use crate::enums::{DrawingStandardTypes, SymbolPaletteTypes};
use crate::error::{DrawingError, DrawingResult};

/// Start of a property marker.
pub const PROPERTY_START: char = '\u{1E}';
/// End of a property marker.
pub const PROPERTY_END: char = '\u{1F}';

/// The content token of a palette value; empty for `None`.
#[must_use]
pub fn palette_token(symbol: SymbolPaletteTypes) -> &'static str {
    use SymbolPaletteTypes as S;
    match symbol {
        S::None => "",
        S::Diameter => "%%c",
        S::PlusMinus => "%%p",
        S::Degree => "%%d",
        S::Square => "{\\FAMGDT;o}",
        S::Centerline => "{\\FAMGDT;q}",
        S::Position => "{\\FAMGDT;j}",
        S::Counterbore => "{\\FAMGDT;v}",
        S::Countersink => "{\\FAMGDT;w}",
        S::Depth => "{\\FAMGDT;x}",
        S::CircularSection => "{\\FAMGDT;<}",
        S::CircularProjection => "{\\FAMGDT;>}",
        S::NotEqual => "\\U+2260",
        S::LowerDelta => "\\U+03B4",
        S::Section => "\\U+00A7",
        S::UpperLambda => "\\U+039B",
        S::LowerLambda => "\\U+03BB",
        S::Delta => "\\U+0394",
        S::Omega => "\\U+03A9",
        S::Number => "\\U+2116",
        S::Squared => "\\U+00B2",
        S::Cubed => "\\U+00B3",
        S::OneQuarterFraction => "\\U+00BC",
        S::OneHalfFraction => "\\U+00BD",
        S::ThreeQuartersFraction => "\\U+00BE",
        S::EnvelopeRequirement => "\\U+24BA",
        S::FreeStateCondition => "\\U+24BB",
        S::LeastMaterialRequirement => "\\U+24C1",
        S::MaximumMaterialRequirement => "\\U+24C2",
        S::ProjectedToleranceZone => "\\U+24C5",
        S::TangentPlane => "\\U+24B2",
        S::RegardlessOfFeatureSize => "\\U+24C8",
        S::StatisticalTolerance => "\\U+24BD",
        S::Between => "{\\FAMGDT;#}",
        S::CommonZone => "{\\FAMGDT;C}{\\FAMGDT;Z}",
        S::MinorDiameter => "{\\FAMGDT;L}{\\FAMGDT;D}",
        S::MajorDiameter => "{\\FAMGDT;M}{\\FAMGDT;D}",
        S::PitchDiameter => "{\\FAMGDT;P}{\\FAMGDT;D}",
        S::LineElement => "{\\FAMGDT;L}{\\FAMGDT;E}",
        S::NotConvex => "{\\FAMGDT;N}{\\FAMGDT;C}",
        S::AnyCrossSection => "{\\FAMGDT;A}{\\FAMGDT;C}{\\FAMGDT;S}",
        S::MedianFeature => "\\U+24B6",
        S::FromTo => "{\\FAMGDT;%}",
        S::UnequallyDisposedToleranceZone => "{\\FAMGDT;U}{\\FAMGDT;Z}",
        S::AnyLongitudinalSection => "{\\FAMGDT;A}{\\FAMGDT;L}{\\FAMGDT;S}",
        S::ContactingFeature => "{\\FAMGDT;C}{\\FAMGDT;F}",
        S::VariableDistance => "{\\FAMGDT;D}{\\FAMGDT;V}",
        S::Point => "{\\FAMGDT;P}{\\FAMGDT;T}",
        S::StraightLine => "{\\FAMGDT;S}{\\FAMGDT;T}",
        S::Plane => "{\\FAMGDT;P}{\\FAMGDT;L}",
        S::ForOrientationConstraintOnly => "{\\FAMGDT;&}",
        S::UnequallyDisposedProfile => "\\U+24CA",
        S::SeparateZone => "{\\FAMGDT;S}{\\FAMGDT;Z}",
        S::OrientationZone => "{\\FAMGDT;O}{\\FAMGDT;Z}",
        S::NumberOfRow => "{\\FAMGDT;V}{\\FAMGDT;A}",
        S::NoModifier => "\\U+24B8",
        S::AllArounds | S::AllAround => "\\U+24BC",
        S::AllOver => "\\U+24C3",
        S::TransmissionBand => "\\U+24C9",
        S::SpecifyShortLongValue => "\\U+24CD",
        S::CalculationType => "{\\FAMGDT;C}",
        S::SpecifyCalculationType => "{\\FAMGDT;C}{\\FAMGDT;E}",
        S::EvaluationLength => "{\\FAMGDT;C}{\\FAMGDT;I}",
        S::SpecifyEvaluationLength => "{\\FAMGDT;G}",
        S::RoughnessParameter => "{\\FAMGDT;G}{\\FAMGDT;E}",
        S::SpecifySTDesignation => "{\\FAMGDT;G}{\\FAMGDT;I}",
        S::ProcessingNotes => "{\\FAMGDT;N}",
        S::SpecifyRequirement => "{\\FAMGDT;X}",
        S::SpecifyApplicationModifier => "{\\FAMGDT;T}",
        S::SubSymbolType => "{\\FAMGDT;P}",
        S::SpecifySubSymbolType => "{\\FAMGDT;V}",
        S::AllAroundQ => "{\\FAMGDT;Q}",
        S::SpecifyAllAroundType => "{\\FAMGDT;U}{\\FAMGDT;F}",
        S::SymbolSupportsMultiOperationDescription => "\\U+24B9",
        S::ValidInToleranceIndicator => "\\U+25B7",
        S::AddToleranceRow => "\\U+24BE",
        S::InsertNewRowToleranceIndicator => "\\U+24C7",
        S::RemoveRowForPosition => "{\\FAMGDT;S}{\\FAMGDT;n}",
        S::RemoveAllRow => "{\\FAMGDT;R}",
        S::ReturnNumberOfToleranceRows => "{\\FAMGDT;C}{\\FAMGDT;R}",
        S::DefineIndex => "\\U+0394",
        S::NumberOfToleranceRow => "{\\FAMGDT;S}{\\FAMGDT;R}",
    }
}

/// Checks a palette value against the active drawing's standard: ISO-only tokens need an
/// ISO drawing, ASME-only tokens an ASME drawing. The check needs an active drawing.
fn check_symbol_standard(
    symbol: SymbolPaletteTypes,
    active: Option<&Drawing>,
) -> DrawingResult<()> {
    let Some(d) = active else {
        return Err(DrawingError::bad_call(
            "palette symbols need an active drawing to check the drafting standard",
        ));
    };
    match d.standard() {
        DrawingStandardTypes::Asme if symbol.is_iso_only() => Err(DrawingError::bad_call(
            "this palette symbol is only available on ISO drawings",
        )),
        DrawingStandardTypes::Iso if symbol.is_asme_only() => Err(DrawingError::bad_call(
            "this palette symbol is only available on ASME drawings",
        )),
        _ => Ok(()),
    }
}

/// Content builder for symbol notes, tolerances and datums.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct SymbolPaletteList {
    content: String,
}

impl SymbolPaletteList {
    /// An empty list.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// A list holding existing content.
    #[must_use]
    pub fn from_content(content: impl Into<String>) -> Self {
        Self {
            content: content.into(),
        }
    }

    /// Appends a palette symbol. `None` appends nothing; other values are checked against the
    /// standard of the active drawing (`active`).
    pub fn append_symbol(
        &mut self,
        symbol: SymbolPaletteTypes,
        active: Option<&Drawing>,
    ) -> DrawingResult<()> {
        if symbol == SymbolPaletteTypes::None {
            return Ok(());
        }
        check_symbol_standard(symbol, active)?;
        self.content.push_str(palette_token(symbol));
        Ok(())
    }

    /// Appends text unchanged.
    pub fn append_text(&mut self, text: &str) {
        self.content.push_str(text);
    }

    /// Empties the content.
    pub fn clear(&mut self) {
        self.content.clear();
    }

    /// The content string.
    #[must_use]
    pub fn content(&self) -> &str {
        &self.content
    }

    /// True when empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.content.is_empty()
    }
}

/// Content builder for text blocks: a palette list that can also hold property fields.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct TextDataValue {
    list: SymbolPaletteList,
}

impl TextDataValue {
    /// Empty content.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Content from a string.
    #[must_use]
    pub fn from_content(content: impl Into<String>) -> Self {
        Self {
            list: SymbolPaletteList::from_content(content),
        }
    }

    /// Appends a palette symbol (see [`SymbolPaletteList::append_symbol`]).
    pub fn append_symbol(
        &mut self,
        symbol: SymbolPaletteTypes,
        active: Option<&Drawing>,
    ) -> DrawingResult<()> {
        self.list.append_symbol(symbol, active)
    }

    /// Appends text unchanged.
    pub fn append_text(&mut self, text: &str) {
        self.list.append_text(text);
    }

    /// Appends a property field. An empty name appends nothing; names are not validated.
    pub fn append_property(&mut self, name: &str) {
        if name.is_empty() {
            return;
        }
        self.list.content.push(PROPERTY_START);
        self.list.content.push_str(name);
        self.list.content.push(PROPERTY_END);
    }

    /// Empties the content.
    pub fn clear(&mut self) {
        self.list.clear();
    }

    /// The content string.
    #[must_use]
    pub fn content(&self) -> &str {
        self.list.content()
    }

    /// True when empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.list.is_empty()
    }

    /// True when the content holds a property field.
    #[must_use]
    pub fn has_properties(&self) -> bool {
        self.list.content.contains(PROPERTY_START)
    }

    /// The property names referenced, in order.
    #[must_use]
    pub fn property_names(&self) -> Vec<String> {
        let mut out = Vec::new();
        let mut rest = self.list.content.as_str();
        while let Some(s) = rest.find(PROPERTY_START) {
            let after = &rest[s + PROPERTY_START.len_utf8()..];
            match after.find(PROPERTY_END) {
                Some(e) => {
                    out.push(after[..e].to_string());
                    rest = &after[e + PROPERTY_END.len_utf8()..];
                }
                None => break,
            }
        }
        out
    }
}

/// The character drawn for a letter of the GD&T font.
fn gdt_glyph(c: char) -> char {
    match c {
        'o' => '\u{25A1}', // square
        'q' => '\u{2104}', // centre line
        'j' => '\u{2316}', // position
        'v' => '\u{2334}', // counterbore
        'w' => '\u{2335}', // countersink
        'x' => '\u{21A7}', // depth
        '#' => '\u{2194}', // between
        '%' => '\u{2192}', // from-to
        '<' => '\u{25CB}', // circular section
        '>' => '\u{25CE}', // circular projection
        '&' => '\u{2225}', // orientation only
        other => other,
    }
}

/// What a property field shows when the design has no property of that name.
pub const FIELD_ERROR_TEXT: &str = "####";

/// The drawn characters of content: control codes and escapes become their characters,
/// GD&T groups their glyphs, property markers the value `property` gives. A property the
/// design does not publish shows [`FIELD_ERROR_TEXT`]; a published property without a value
/// shows nothing.
#[must_use]
pub fn display_text(content: &str, property: &dyn Fn(&str) -> Option<String>) -> String {
    let chars: Vec<char> = content.chars().collect();
    let mut out = String::new();
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        if c == '%' && chars.get(i + 1) == Some(&'%') {
            if let Some(code) = chars.get(i + 2) {
                let mapped = match code.to_ascii_lowercase() {
                    'c' => Some('\u{2300}'),
                    'p' => Some('\u{00B1}'),
                    'd' => Some('\u{00B0}'),
                    '%' => Some('%'),
                    _ => None,
                };
                if let Some(m) = mapped {
                    out.push(m);
                    i += 3;
                    continue;
                }
            }
        }
        if c == '\\' && chars.get(i + 1) == Some(&'U') && chars.get(i + 2) == Some(&'+') {
            let hex: String = chars.iter().skip(i + 3).take(4).collect();
            if hex.len() == 4
                && let Some(ch) = u32::from_str_radix(&hex, 16).ok().and_then(char::from_u32)
            {
                out.push(ch);
                i += 7;
                continue;
            }
        }
        if c == '{' && chars.get(i + 1) == Some(&'\\') && chars.get(i + 2) == Some(&'F') {
            // {\Ffont;text}
            if let Some(semi) = chars[i..].iter().position(|x| *x == ';')
                && let Some(close) = chars[i..].iter().position(|x| *x == '}')
                && semi < close
            {
                let font: String = chars[i + 3..i + semi].iter().collect();
                let inner = &chars[i + semi + 1..i + close];
                for ch in inner {
                    out.push(if font.eq_ignore_ascii_case("AMGDT") {
                        gdt_glyph(*ch)
                    } else {
                        *ch
                    });
                }
                i += close + 1;
                continue;
            }
        }
        if c == PROPERTY_START
            && let Some(end) = chars[i..].iter().position(|x| *x == PROPERTY_END)
        {
            let name: String = chars[i + 1..i + end].iter().collect();
            out.push_str(&property(&name).unwrap_or_else(|| FIELD_ERROR_TEXT.to_string()));
            i += end + 1;
            continue;
        }
        if c == '\\' && chars.get(i + 1) == Some(&'P') {
            out.push('\n');
            i += 2;
            continue;
        }
        out.push(c);
        i += 1;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::DrawingUnitTypes;

    #[test]
    fn tokens_cover_every_value_and_check_the_standard() {
        for s in SymbolPaletteTypes::ALL {
            assert_eq!(palette_token(*s).is_empty(), *s == SymbolPaletteTypes::None);
        }
        assert_eq!(
            palette_token(SymbolPaletteTypes::AllAround),
            palette_token(SymbolPaletteTypes::AllArounds)
        );
        let iso = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let asme = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let mut l = SymbolPaletteList::new();
        l.append_symbol(SymbolPaletteTypes::None, None).unwrap();
        assert!(l.append_symbol(SymbolPaletteTypes::Diameter, None).is_err());
        l.append_symbol(SymbolPaletteTypes::Diameter, Some(&iso))
            .unwrap();
        l.append_text("10 ");
        assert!(
            l.append_symbol(SymbolPaletteTypes::TangentPlane, Some(&iso))
                .is_err()
        );
        assert!(
            l.append_symbol(SymbolPaletteTypes::CommonZone, Some(&asme))
                .is_err()
        );
        assert!(
            l.append_symbol(SymbolPaletteTypes::EnvelopeRequirement, Some(&asme))
                .is_err()
        );
        l.append_symbol(SymbolPaletteTypes::TangentPlane, Some(&asme))
            .unwrap();
        l.append_symbol(SymbolPaletteTypes::CommonZone, Some(&iso))
            .unwrap();
        assert_eq!(l.content(), "%%c10 \\U+24B2{\\FAMGDT;C}{\\FAMGDT;Z}");
        l.clear();
        assert!(l.is_empty());
    }

    #[test]
    fn properties_and_display() {
        let mut t = TextDataValue::new();
        t.append_text("PART ");
        t.append_property("");
        t.append_property("Part Number");
        t.append_text(" %%c5%%p0.1 ");
        t.append_property("Nope");
        assert_eq!(
            t.content(),
            "PART \u{1E}Part Number\u{1F} %%c5%%p0.1 \u{1E}Nope\u{1F}"
        );
        assert!(t.has_properties());
        assert_eq!(t.property_names(), vec!["Part Number", "Nope"]);
        let shown = display_text(t.content(), &|n| {
            (n == "Part Number").then(|| "P-100".into())
        });
        assert_eq!(shown, "PART P-100 \u{2300}5\u{00B1}0.1 ####");
        assert_eq!(
            display_text("\u{1E}Mass\u{1F}", &|_| Some(String::new())),
            ""
        );
        assert_eq!(
            display_text("{\\FAMGDT;j}\\U+24C2 45%%d", &|_| None),
            "\u{2316}\u{24C2} 45\u{00B0}"
        );
    }
}

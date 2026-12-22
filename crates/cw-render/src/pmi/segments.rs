//! PMI text segments and the plain text they make.

use crate::enums::{PmiSegmentType, PmiSymbolType};
use crate::error::{ApiError, ApiResult};

/// `PMISegment` and its subclasses.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PmiSegment {
    /// `PMITextSegment`.
    Text(String),
    /// `PMISymbolSegment`.
    Symbol(PmiSymbolType),
    /// `PMILineBreakSegment`.
    LineBreak,
}

/// The line separator `plainText` uses.
pub const PLAIN_TEXT_NEWLINE: &str = "\n";

impl PmiSegment {
    /// `PMITextSegment.create(text)`.
    ///
    /// # Errors
    /// Code 3 for a missing text.
    pub fn text(text: Option<&str>) -> ApiResult<Self> {
        Ok(Self::Text(
            text.ok_or_else(|| ApiError::bad_call("the text is missing"))?
                .to_owned(),
        ))
    }

    /// `PMISymbolSegment.create(pmiSymbolType)` with a raw integer.
    ///
    /// # Errors
    /// Code 3 for a value outside the symbol types.
    pub fn symbol(kind: i32) -> ApiResult<Self> {
        PmiSymbolType::from_value(kind)
            .map(Self::Symbol)
            .ok_or_else(|| ApiError::bad_call("invalid symbol type"))
    }

    /// `PMILineBreakSegment.create()`.
    #[must_use]
    pub const fn line_break() -> Self {
        Self::LineBreak
    }

    /// `type`.
    #[must_use]
    pub const fn segment_type(&self) -> PmiSegmentType {
        match self {
            Self::Text(_) => PmiSegmentType::Text,
            Self::Symbol(_) => PmiSegmentType::Symbol,
            Self::LineBreak => PmiSegmentType::LineBreak,
        }
    }

    /// `PMITextSegment.text` (set).
    ///
    /// # Errors
    /// Code 3 for a missing text or a segment that is not text.
    pub fn set_text(&mut self, text: Option<&str>) -> ApiResult<bool> {
        let t = text.ok_or_else(|| ApiError::bad_call("the text is missing"))?;
        match self {
            Self::Text(s) => {
                t.clone_into(s);
                Ok(true)
            }
            _ => Err(ApiError::bad_call("not a text segment")),
        }
    }

    /// The text this segment contributes to `plainText`.
    #[must_use]
    pub fn plain(&self) -> String {
        match self {
            Self::Text(s) => s.clone(),
            Self::Symbol(k) => symbol_glyph(*k).to_owned(),
            Self::LineBreak => PLAIN_TEXT_NEWLINE.to_owned(),
        }
    }
}

/// The Unicode character of a drafting symbol.
#[must_use]
pub const fn symbol_glyph(kind: PmiSymbolType) -> &'static str {
    use PmiSymbolType as S;
    match kind {
        S::Diameter => "\u{2300}",
        S::Tolerance => "\u{00B1}",
        S::Degrees => "\u{00B0}",
        S::Squareness => "\u{25A1}",
        S::CenterLine => "\u{2104}",
        S::Position => "\u{2316}",
        S::Counterbore => "\u{2334}",
        S::Countersink => "\u{2335}",
        S::Depth => "\u{21A7}",
        S::ConicalTaper => "\u{2332}",
        S::Slope => "\u{2333}",
        S::NotEqual => "\u{2260}",
        S::Envelope => "\u{24BA}",
        S::FreeState => "\u{24BB}",
        S::LeastMaterialCondition => "\u{24C1}",
        S::MaximumMaterialCondition => "\u{24C2}",
        S::ProjectedTolerance => "\u{24C5}",
        S::Straightness => "\u{23E4}",
        S::Cylindricity => "\u{232D}",
        S::Angularity => "\u{2220}",
        S::Symmetry => "\u{232F}",
        S::Flatness => "\u{23E5}",
        S::LineProfile => "\u{2312}",
        S::Perpendicularity => "\u{27C2}",
        S::Concentricity => "\u{25CE}",
        S::TotalRunout => "\u{2330}",
        S::Circularity => "\u{25CB}",
        S::SurfaceProfile => "\u{2313}",
        S::Parallelism => "\u{2225}",
        S::CircularRunout => "\u{2197}",
    }
}

/// `plainText`: every segment's text concatenated.
#[must_use]
pub fn plain_text(segments: &[PmiSegment]) -> String {
    segments.iter().map(PmiSegment::plain).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn segments_and_plain_text() {
        assert!(PmiSegment::text(None).is_err());
        assert!(PmiSegment::symbol(30).is_err());
        let mut t = PmiSegment::text(Some("4X ")).unwrap();
        let segs = vec![
            t.clone(),
            PmiSegment::symbol(0).unwrap(),
            PmiSegment::text(Some("6")).unwrap(),
            PmiSegment::line_break(),
            PmiSegment::symbol(8).unwrap(),
        ];
        assert_eq!(plain_text(&segs), "4X \u{2300}6\n\u{21A7}");
        assert_eq!(segs[3].segment_type(), PmiSegmentType::LineBreak);
        t.set_text(Some("x")).unwrap();
        assert!(PmiSegment::LineBreak.set_text(Some("x")).is_err());
        assert_eq!(
            PmiSymbolType::ALL
                .iter()
                .filter(|k| !symbol_glyph(**k).is_empty())
                .count(),
            30
        );
    }
}

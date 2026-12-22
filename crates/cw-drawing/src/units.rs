//! Unit conventions of the drawing area (drawing spec §2.3).
//!
//! - **Paper space** (internal): millimetres on the sheet, origin at the bottom-left corner of
//!   the printable area, +X right, +Y up.
//! - **Document dimension unit**: the primary linear unit of the Units settings. Every
//!   sheet-space point, sheet width/height and view-curve coordinate crosses the API in it.
//! - **Drawing length unit**: millimetres on ISO drawings and inches on ASME drawings, for
//!   drawing-sketch and sketch-symbol geometry and text heights; the Units setting does not
//!   change it.
//! - **Model space**: centimetres (the kernel's internal length unit) and radians.

use crate::enums::{DrawingStandardTypes, DrawingUnitTypes};

/// Millimetres per centimetre (model space to paper space at scale 1).
pub const MM_PER_CM: f64 = 10.0;

/// Millimetres per inch.
pub const MM_PER_INCH: f64 = 25.4;

/// The linear unit tokens the Units settings accept for dimensions.
pub const DIMENSION_UNIT_TOKENS: [&str; 5] = ["mm", "cm", "m", "in", "ft"];

/// Millimetres per one unit of a dimension unit token; `None` for a token outside
/// [`DIMENSION_UNIT_TOKENS`].
#[must_use]
pub fn mm_per_unit(token: &str) -> Option<f64> {
    if !DIMENSION_UNIT_TOKENS.contains(&token) {
        return None;
    }
    cw_units::convert(1.0, token, "mm", None).ok()
}

/// The token of a creation unit.
#[must_use]
pub fn unit_token(units: DrawingUnitTypes) -> &'static str {
    match units {
        DrawingUnitTypes::Inch => "in",
        DrawingUnitTypes::Millimeter => "mm",
    }
}

/// Millimetres per drawing length unit of a standard (ISO mm, ASME inch).
#[must_use]
pub fn drawing_length_unit_mm(standard: DrawingStandardTypes) -> f64 {
    match standard {
        DrawingStandardTypes::Iso => 1.0,
        DrawingStandardTypes::Asme => MM_PER_INCH,
    }
}

/// The converter between paper space and the document dimension unit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UnitContext {
    mm_per_unit: f64,
}

impl UnitContext {
    /// A converter for a document unit of `mm_per_unit` millimetres.
    #[must_use]
    pub fn new(mm_per_unit: f64) -> Self {
        Self { mm_per_unit }
    }

    /// A converter for a dimension unit token (millimetres when the token is unknown).
    #[must_use]
    pub fn for_token(token: &str) -> Self {
        Self::new(mm_per_unit(token).unwrap_or(1.0))
    }

    /// Paper-space millimetres to the document unit.
    #[must_use]
    pub fn paper_to_document(&self, mm: f64) -> f64 {
        mm / self.mm_per_unit
    }

    /// The document unit to paper-space millimetres.
    #[must_use]
    pub fn document_to_paper(&self, value: f64) -> f64 {
        value * self.mm_per_unit
    }

    /// Millimetres per document unit.
    #[must_use]
    pub fn mm_per_unit(&self) -> f64 {
        self.mm_per_unit
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tokens_convert() {
        assert_eq!(mm_per_unit("mm"), Some(1.0));
        assert!((mm_per_unit("cm").unwrap() - 10.0).abs() < 1e-12);
        assert!((mm_per_unit("m").unwrap() - 1000.0).abs() < 1e-9);
        assert!((mm_per_unit("in").unwrap() - 25.4).abs() < 1e-12);
        assert!((mm_per_unit("ft").unwrap() - 304.8).abs() < 1e-9);
        assert_eq!(mm_per_unit("MM"), None);
        assert_eq!(mm_per_unit("km"), None);
        assert_eq!(mm_per_unit(""), None);
    }

    #[test]
    fn context_round_trip() {
        let c = UnitContext::for_token("in");
        assert!((c.paper_to_document(25.4) - 1.0).abs() < 1e-12);
        assert!((c.document_to_paper(2.0) - 50.8).abs() < 1e-12);
        assert_eq!(drawing_length_unit_mm(DrawingStandardTypes::Asme), 25.4);
        assert_eq!(unit_token(DrawingUnitTypes::Inch), "in");
    }
}

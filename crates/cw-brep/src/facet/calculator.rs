//! The triangle mesh calculator's settings and the faceter settings they become.
//!
//! Every setting starts at 0. A quality sets the surface tolerance to the length of the
//! body box's diagonal over 2 raised to the quality. The maximum side length and the
//! maximum aspect ratio are one stored value: setting either sets both. Faceting hands
//! the surface tolerance, the normal deviation and that shared value (as both the
//! aspect ratio and the side length) to the faceter, which faces every face of the body
//! in one run under a single refinement.

use crate::body::BRepBody;
use crate::error::BRepError;
use crate::facet::refinement::Refinement;

/// The lowest triangle mesh quality (`LowQualityTriangleMesh`).
pub const LOWEST_QUALITY: i32 = 8;

/// The highest triangle mesh quality (`VeryHighQualityTriangleMesh`).
pub const HIGHEST_QUALITY: i32 = 15;

/// A triangle mesh calculator's settings.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TriangleMeshCalculator {
    surface_tolerance: f64,
    side_or_aspect: f64,
    normal_deviation: f64,
}

fn invalid_tolerance() -> BRepError {
    BRepError::validation_message("Invalid tolerance value")
}

impl TriangleMeshCalculator {
    /// A calculator with every setting at 0.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Sets the surface tolerance from a quality between 8 and 15: the body box's
    /// diagonal over 2^quality.
    ///
    /// # Errors
    /// A quality outside 8–15 (code 3, "Invalid quality value.").
    pub fn set_quality(&mut self, body: &BRepBody, quality: i32) -> Result<(), BRepError> {
        if !(LOWEST_QUALITY..=HIGHEST_QUALITY).contains(&quality) {
            return Err(BRepError::validation_message("Invalid quality value."));
        }
        let b = body.bounding_box();
        let diagonal = (b.max - b.min).length();
        self.surface_tolerance = (1.0 / 2f64.powi(quality)) * diagonal;
        Ok(())
    }

    /// The surface tolerance (cm).
    #[must_use]
    pub fn surface_tolerance(&self) -> f64 {
        self.surface_tolerance
    }

    /// Sets the surface tolerance.
    ///
    /// # Errors
    /// A negative value (code 3, "Invalid tolerance value").
    pub fn set_surface_tolerance(&mut self, value: f64) -> Result<(), BRepError> {
        if value < 0.0 || value.is_nan() {
            return Err(invalid_tolerance());
        }
        self.surface_tolerance = value;
        Ok(())
    }

    /// The maximum normal deviation (radians).
    #[must_use]
    pub fn max_normal_deviation(&self) -> f64 {
        self.normal_deviation
    }

    /// Sets the maximum normal deviation.
    ///
    /// # Errors
    /// A negative value (code 3, "Invalid tolerance value").
    pub fn set_max_normal_deviation(&mut self, value: f64) -> Result<(), BRepError> {
        if value < 0.0 || value.is_nan() {
            return Err(invalid_tolerance());
        }
        self.normal_deviation = value;
        Ok(())
    }

    /// The maximum side length (cm): the value shared with the maximum aspect ratio.
    #[must_use]
    pub fn max_side_length(&self) -> f64 {
        self.side_or_aspect
    }

    /// Sets the maximum side length, and with it the maximum aspect ratio.
    ///
    /// # Errors
    /// A value within 1e-6 of 0 (code 3, "Invalid tolerance value").
    pub fn set_max_side_length(&mut self, value: f64) -> Result<(), BRepError> {
        self.set_shared(value)
    }

    /// The maximum aspect ratio: the value shared with the maximum side length.
    #[must_use]
    pub fn max_aspect_ratio(&self) -> f64 {
        self.side_or_aspect
    }

    /// Sets the maximum aspect ratio, and with it the maximum side length.
    ///
    /// # Errors
    /// A value within 1e-6 of 0 (code 3, "Invalid tolerance value").
    pub fn set_max_aspect_ratio(&mut self, value: f64) -> Result<(), BRepError> {
        self.set_shared(value)
    }

    fn set_shared(&mut self, value: f64) -> Result<(), BRepError> {
        if value.abs() <= 1e-6 || value.is_nan() {
            return Err(invalid_tolerance());
        }
        self.side_or_aspect = value;
        Ok(())
    }

    /// The faceter settings a calculation uses.
    ///
    /// # Errors
    /// Internal failure (code 2) when the faceter refuses a negative setting.
    pub fn faceter_settings(&self) -> Result<FaceterSettings, BRepError> {
        let status = || BRepError::internal("InternalValidationError : status");
        let mut s = FaceterSettings::default();
        s.set_surface_tolerance(self.surface_tolerance)
            .ok_or_else(status)?;
        s.set_max_aspect_ratio(self.side_or_aspect)
            .ok_or_else(status)?;
        s.set_max_normal_deviation(self.normal_deviation)
            .ok_or_else(status)?;
        s.set_max_side_length(self.side_or_aspect)
            .ok_or_else(status)?;
        Ok(s)
    }
}

/// The settings of one faceting run over a set of faces.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FaceterSettings {
    surface_tolerance: f64,
    max_side_length: f64,
    max_aspect_ratio: f64,
    max_normal_deviation: f64,
}

impl FaceterSettings {
    /// Sets the surface tolerance; `None` (refused) when negative.
    pub fn set_surface_tolerance(&mut self, value: f64) -> Option<()> {
        (value >= 0.0).then(|| self.surface_tolerance = value)
    }

    /// Sets the maximum aspect ratio; `None` (refused) when negative.
    pub fn set_max_aspect_ratio(&mut self, value: f64) -> Option<()> {
        (value >= 0.0).then(|| self.max_aspect_ratio = value)
    }

    /// Sets the maximum normal deviation; `None` (refused) when negative.
    pub fn set_max_normal_deviation(&mut self, value: f64) -> Option<()> {
        (value >= 0.0).then(|| self.max_normal_deviation = value)
    }

    /// Sets the maximum side length; `None` (refused) when negative.
    pub fn set_max_side_length(&mut self, value: f64) -> Option<()> {
        (value >= 0.0).then(|| self.max_side_length = value)
    }

    /// The surface tolerance.
    #[must_use]
    pub fn surface_tolerance(&self) -> f64 {
        self.surface_tolerance
    }

    /// The maximum normal deviation.
    #[must_use]
    pub fn max_normal_deviation(&self) -> f64 {
        self.max_normal_deviation
    }

    /// The maximum aspect ratio.
    #[must_use]
    pub fn max_aspect_ratio(&self) -> f64 {
        self.max_aspect_ratio
    }

    /// The maximum side length.
    #[must_use]
    pub fn max_side_length(&self) -> f64 {
        self.max_side_length
    }

    /// The refinement the run applies to all its faces together: the kernel defaults
    /// with the surface tolerance and the normal tolerance set, and the maximum edge
    /// length when the side length is not 0. The aspect ratio reaches the faces only
    /// after the mesh is computed, so it shapes nothing.
    #[must_use]
    pub fn refinement(&self) -> Refinement {
        let mut r = Refinement::default();
        r.set_surface_tol(self.surface_tolerance);
        r.set_normal_tol(self.max_normal_deviation);
        if self.max_side_length != 0.0 {
            r.set_max_edge_length(self.max_side_length);
        }
        r
    }
}

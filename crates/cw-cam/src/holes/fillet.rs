//! The fillet values of a segment (`FilletSegmentSignature`): a quarter-round torus that
//! rounds off the top or bottom edge of a neighbouring step.
//!
//! A fillet keeps its own top and bottom radii; they differ by the fillet radius, and the
//! torus angles and major radius follow from them, from the side the fillet sits on and from
//! whether the hole widens across it. The fillet radius is the torus minor radius, or the PMI
//! fillet radius when the template matches by PMI.

use std::f64::consts::{FRAC_PI_2, PI};

use super::dimension::DimensionConstraint as Dc;
use super::pmi::{BadOptionalAccess, PmiDimension};
use super::segment::{DimensionMatchingType, FilletType, RadialChange, TemplateError};
use super::torus::TorusData;
use crate::xml::Element;

const EPS: f64 = 1e-5;

/// The fillet part of a segment.
#[derive(Debug, Clone, PartialEq)]
pub struct FilletData {
    pub torus: TorusData,
    /// Whether the fillet rounds the top edge (else the bottom one).
    pub upper: bool,
    pub top: Dc,
    pub bottom: Dc,
    pub matching: DimensionMatchingType,
    pub pmi_radius: PmiDimension,
}

impl FilletData {
    /// A new fillet (`FilletSegmentSignature(id, upper)`): a default torus turned to the
    /// fillet's side, radii Undefined.
    #[must_use]
    pub fn new(upper: bool) -> Self {
        let mut f = Self {
            torus: TorusData::new(),
            upper,
            top: Dc::undefined(),
            bottom: Dc::undefined(),
            matching: DimensionMatchingType::Geometry,
            pmi_radius: PmiDimension::default(),
        };
        f.update_angles();
        f
    }

    /// A fillet read from a template element: the torus as read, no angles applied.
    fn unread(torus: TorusData) -> Self {
        Self {
            torus,
            upper: false,
            top: Dc::undefined(),
            bottom: Dc::undefined(),
            matching: DimensionMatchingType::Geometry,
            pmi_radius: PmiDimension::default(),
        }
    }

    /// `getFilletType`.
    #[must_use]
    pub fn fillet_type(&self) -> FilletType {
        if self.upper {
            FilletType::Upper
        } else {
            FilletType::Lower
        }
    }

    /// `getFilletRadius` (the minor radius the torus calculations use): the PMI fillet radius
    /// when matching by PMI, else the torus minor radius.
    #[must_use]
    pub fn fillet_radius(&self) -> Dc {
        if self.matching == DimensionMatchingType::Pmi {
            self.pmi_radius.dimension
        } else {
            self.torus.minor
        }
    }

    fn is_expanding(&self) -> bool {
        self.torus.radial_change == RadialChange::Increasing
    }

    fn is_contracting(&self) -> bool {
        self.torus.radial_change == RadialChange::Decreasing
    }

    /// `updateAngles`: a quarter turn on the fillet's side, in the direction the hole runs.
    pub fn update_angles(&mut self) {
        let e = self.is_expanding();
        let (top, sweep) = match (self.upper, e) {
            (true, true) => (FRAC_PI_2, FRAC_PI_2),
            (true, false) => (FRAC_PI_2, -FRAC_PI_2),
            (false, true) => (0.0, -FRAC_PI_2),
            (false, false) => (PI, FRAC_PI_2),
        };
        self.torus.set_top_angle(&Dc::exact(top));
        self.torus.set_sweep_angle(&Dc::exact(sweep));
    }

    /// `updateMajorRadius`: the radius of the far edge, one fillet radius in from it.
    pub fn update_major_radius(&mut self) {
        let r = self.fillet_radius();
        let e = self.is_expanding();
        let major = if self.upper {
            if e {
                self.bottom.subtract(&r)
            } else {
                self.bottom.add(&r)
            }
        } else if e {
            self.top.add(&r)
        } else {
            self.top.subtract(&r)
        };
        self.torus.set_major_radius(&major);
    }

    /// `ChangingRadiusSegmentSignature::inferRadialChange` on the fillet radii.
    fn infer_radial_change_base(&mut self) {
        let (t, b) = (self.top, self.bottom);
        if t.less_than(&b) {
            self.torus.radial_change = RadialChange::Increasing;
        } else if t.greater_than(&b) {
            self.torus.radial_change = RadialChange::Decreasing;
        } else if t.has_nominal_value() && b.has_nominal_value() {
            let d = t.exact_or_nominal_value() - b.exact_or_nominal_value();
            if -EPS < d && d < EPS {
                self.torus.radial_change = RadialChange::Constant;
            }
        }
    }

    /// `inferRadialChange`: a fillet is never Constant, so that result keeps the old change;
    /// a new change re-derives the major radius and the angles.
    pub fn infer_radial_change(&mut self) {
        let old = self.torus.radial_change;
        self.infer_radial_change_base();
        let new = self.torus.radial_change;
        if new == RadialChange::Constant {
            self.torus.radial_change = old;
        } else if new != old {
            self.update_major_radius();
            self.update_angles();
        }
    }

    /// `setTopRadius`: the bottom radius follows one fillet radius away.
    pub fn set_top_radius(&mut self, p: &Dc) {
        let e = self.is_expanding();
        self.top = *p;
        let r = self.fillet_radius();
        self.bottom = if e { p.add(&r) } else { p.subtract(&r) };
        self.infer_radial_change();
        self.update_major_radius();
    }

    /// `setBottomRadius`: the top radius follows one fillet radius away.
    pub fn set_bottom_radius(&mut self, p: &Dc) {
        let c = self.is_contracting();
        self.bottom = *p;
        let r = self.fillet_radius();
        self.top = if c { p.add(&r) } else { p.subtract(&r) };
        self.infer_radial_change();
        self.update_major_radius();
    }

    /// `setFilletRadius`: the torus minor radius; the radius on the fillet's side moves.
    pub fn set_fillet_radius(&mut self, p: &Dc) {
        self.torus.set_minor_radius(p);
        let e = self.is_expanding();
        if self.upper {
            self.top = if e {
                self.bottom.subtract(p)
            } else {
                self.bottom.add(p)
            };
        } else {
            self.bottom = if e {
                self.top.add(p)
            } else {
                self.top.subtract(p)
            };
        }
        self.update_major_radius();
    }

    /// `setIsExpanding`: a changed direction moves the radius on the fillet's side and turns
    /// the angles.
    pub fn set_is_expanding(&mut self, expanding: bool) {
        let old = self.torus.radial_change;
        let new = if expanding {
            RadialChange::Increasing
        } else {
            RadialChange::Decreasing
        };
        let r = self.fillet_radius();
        self.torus.radial_change = new;
        if old == new {
            return;
        }
        if self.upper {
            self.top = if expanding {
                self.bottom.subtract(&r)
            } else {
                self.bottom.add(&r)
            };
        } else {
            self.bottom = if expanding {
                self.top.add(&r)
            } else {
                self.top.subtract(&r)
            };
        }
        self.update_major_radius();
        self.update_angles();
    }

    /// `setFilletRadiusMatchingType`.
    pub fn set_fillet_radius_matching_type(&mut self, m: DimensionMatchingType) {
        self.matching = m;
    }

    /// `reverseSegment`: the torus turns round, the fillet changes side and the radii swap.
    pub fn reverse(&mut self) {
        self.torus.reverse();
        self.upper = !self.upper;
        std::mem::swap(&mut self.top, &mut self.bottom);
    }

    /// `getFullyBoundedTopRadius`.
    #[must_use]
    pub fn fully_bounded_top_radius(&self) -> Dc {
        self.top.intersect(&Dc::minimum(2e-5), EPS)
    }

    /// `getFullyBoundedBottomRadius`.
    #[must_use]
    pub fn fully_bounded_bottom_radius(&self) -> Dc {
        self.bottom.intersect(&Dc::minimum(2e-5), EPS)
    }

    /// `propertiesUsingRanges`: only the fillet radius counts.
    #[must_use]
    pub fn properties_using_ranges(&self) -> u64 {
        u64::from(self.fillet_radius().is_range_like())
    }

    /// The fillet part of `isEqual`.
    pub fn is_equal(&self, o: &Self) -> Result<bool, BadOptionalAccess> {
        if self.upper != o.upper
            || self.matching != o.matching
            || !self.top.is_equal(&o.top, EPS)
            || !self.bottom.is_equal(&o.bottom, EPS)
        {
            return Ok(false);
        }
        if self.matching == DimensionMatchingType::Pmi {
            return self.pmi_radius.is_equal(&o.pmi_radius, EPS);
        }
        Ok(true)
    }

    /// `isFilletConstructionValid`: one side, a height of one fillet radius, two different
    /// radii, and the far radius, major radius and angles as the fillet's side and direction
    /// give them.
    #[must_use]
    pub fn is_construction_valid(&self) -> bool {
        let r = self.fillet_radius();
        if !self.torus.height(&r).is_equal(&r, EPS) {
            return false;
        }
        let (t, b) = (self.top, self.bottom);
        if b.has_nominal_value() && t.has_nominal_value() {
            let d = t.exact_or_nominal_value() - b.exact_or_nominal_value();
            if -EPS < d && d < EPS {
                return false;
            }
        }
        let (side_ok, major, top_angle, sweep) = if self.is_expanding() {
            if self.upper {
                let m = b.subtract(&r);
                (t.is_equal(&m, EPS), m, FRAC_PI_2, FRAC_PI_2)
            } else {
                let m = t.add(&r);
                (b.is_equal(&m, EPS), m, 0.0, -FRAC_PI_2)
            }
        } else if self.is_contracting() {
            if self.upper {
                let m = b.add(&r);
                (t.is_equal(&m, EPS), m, FRAC_PI_2, -FRAC_PI_2)
            } else {
                let m = t.subtract(&r);
                (b.is_equal(&m, EPS), m, PI, FRAC_PI_2)
            }
        } else {
            return false;
        };
        side_ok
            && self.torus.major.is_equal(&major, EPS)
            && self.torus.top_angle.is_equal(&Dc::exact(top_angle), EPS)
            && self.torus.sweep.is_equal(&Dc::exact(sweep), EPS)
    }

    /// Reads a fillet element of template `version`: the torus values, then the fillet ones.
    pub fn from_xml(e: &Element, version: i32) -> Result<Self, TemplateError> {
        let mut torus = TorusData::default();
        torus.read_xml(e, version)?;
        let mut f = Self::unread(torus);
        f.upper = FilletType::from_name(e.get("filletType").unwrap_or(""))? == FilletType::Upper;
        if version > 17
            && let Some(v) = e.get("filletRadiusMatchingType")
        {
            f.matching = DimensionMatchingType::from_name(v, "filletRadiusMatchingType")?;
        }
        for c in &e.children {
            match c.name.as_str() {
                "topRadius" => f.top = Dc::from_xml(c, "")?,
                "bottomRadius" => f.bottom = Dc::from_xml(c, "")?,
                "pmiFilletRadius" => f.pmi_radius = PmiDimension::from_xml(c, version, "")?,
                _ => {}
            }
        }
        Ok(f)
    }

    /// Writes the torus and fillet parts of the segment element for template `version`.
    pub fn write_xml(&self, e: Element, version: i32) -> Result<Element, BadOptionalAccess> {
        let mut e = self.torus.write_xml(e, version);
        if version > 11 {
            e = e
                .child(self.top.to_xml("topRadius", ""))
                .child(self.bottom.to_xml("bottomRadius", ""));
        }
        if version > 17 {
            e.set_attr("filletRadiusMatchingType", self.matching.as_str());
        }
        if self.matching == DimensionMatchingType::Pmi {
            e = e.child(self.pmi_radius.to_xml("pmiFilletRadius", "")?);
        }
        Ok(e)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn upper_fillet_on_a_narrowing_hole_is_a_valid_quarter_round() {
        let mut f = FilletData::new(true);
        f.set_fillet_radius(&Dc::exact(1.0));
        f.set_bottom_radius(&Dc::exact(5.0));
        assert_eq!(f.torus.radial_change, RadialChange::Decreasing);
        assert!(f.top.is_exact() && (f.top.nominal - 6.0).abs() < 1e-12);
        assert!(f.torus.major.is_exact() && (f.torus.major.nominal - 6.0).abs() < 1e-12);
        assert!(f.torus.top_angle.is_equal(&Dc::exact(FRAC_PI_2), EPS));
        assert!(f.torus.sweep.is_equal(&Dc::exact(-FRAC_PI_2), EPS));
        assert!(f.is_construction_valid());
    }

    #[test]
    fn widening_the_hole_moves_the_top_radius_and_turns_the_angles() {
        let mut f = FilletData::new(true);
        f.set_fillet_radius(&Dc::exact(1.0));
        f.set_bottom_radius(&Dc::exact(5.0));
        f.set_is_expanding(true);
        assert!((f.top.nominal - 4.0).abs() < 1e-12);
        assert!((f.torus.major.nominal - 4.0).abs() < 1e-12);
        assert!(f.torus.sweep.is_equal(&Dc::exact(FRAC_PI_2), EPS));
        assert!(f.is_construction_valid());
    }

    #[test]
    fn reversing_swaps_side_and_radii() {
        let mut f = FilletData::new(true);
        f.set_fillet_radius(&Dc::exact(1.0));
        f.set_bottom_radius(&Dc::exact(5.0));
        f.reverse();
        assert!(!f.upper);
        assert!((f.bottom.nominal - 6.0).abs() < 1e-12);
        assert_eq!(f.torus.radial_change, RadialChange::Increasing);
    }

    #[test]
    fn xml_round_trip_keeps_side_radii_and_matching() {
        let mut f = FilletData::new(false);
        f.set_fillet_radius(&Dc::exact(0.5));
        f.set_top_radius(&Dc::exact(3.0));
        let e = f
            .write_xml(Element::new("segment").attr("filletType", "Lower"), 18)
            .unwrap();
        let g = FilletData::from_xml(&e, 18).unwrap();
        assert!(!g.upper);
        assert!(g.top.is_equal(&f.top, EPS) && g.bottom.is_equal(&f.bottom, EPS));
        assert_eq!(g.matching, DimensionMatchingType::Geometry);
        assert!(g.torus.minor.is_equal(&f.torus.minor, EPS));
    }
}

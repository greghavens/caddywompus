//! The features a recognition finder reports (§11.3): each finder adds what it finds
//! to one list, and a finder may report a feature of another kind in place of its
//! own, as the extrude and hole finders do with a revolve.

use std::cmp::Ordering;

use crate::feature_chamfer::FeatureChamfer;
use crate::feature_extrude::FeatureExtrude;
use crate::feature_fillet::FeatureFillet;
use crate::feature_hole::FeatureHole;
use crate::feature_pattern::{
    FeatureCircularPattern, FeatureMirrorPattern, FeatureRectangularPattern,
};
use crate::feature_revolve::FeatureRevolve;
use crate::fr_feature::FrFeature;

/// A recognised feature of any kind.
#[derive(Clone, Debug, PartialEq)]
pub enum FoundFeature {
    /// An extrude.
    Extrude(FeatureExtrude),
    /// A revolve.
    Revolve(FeatureRevolve),
    /// A hole.
    Hole(FeatureHole),
    /// A chamfer.
    Chamfer(FeatureChamfer),
    /// A fillet.
    Fillet(FeatureFillet),
    /// A rectangular pattern.
    RectangularPattern(Box<FeatureRectangularPattern>),
    /// A circular pattern.
    CircularPattern(Box<FeatureCircularPattern>),
    /// A mirror pattern.
    MirrorPattern(Box<FeatureMirrorPattern>),
}

impl FoundFeature {
    /// The feature base.
    #[must_use]
    pub fn base(&self) -> &FrFeature {
        match self {
            Self::Extrude(f) => &f.base,
            Self::Revolve(f) => &f.base,
            Self::Hole(f) => &f.base,
            Self::Chamfer(f) => &f.base,
            Self::Fillet(f) => &f.base,
            Self::RectangularPattern(f) => &f.pattern.base,
            Self::CircularPattern(f) => &f.pattern.base,
            Self::MirrorPattern(f) => &f.pattern.base,
        }
    }

    /// The feature base, to change.
    pub fn base_mut(&mut self) -> &mut FrFeature {
        match self {
            Self::Extrude(f) => &mut f.base,
            Self::Revolve(f) => &mut f.base,
            Self::Hole(f) => &mut f.base,
            Self::Chamfer(f) => &mut f.base,
            Self::Fillet(f) => &mut f.base,
            Self::RectangularPattern(f) => &mut f.pattern.base,
            Self::CircularPattern(f) => &mut f.pattern.base,
            Self::MirrorPattern(f) => &mut f.pattern.base,
        }
    }

    /// `compare`, by the feature's own rule: holes, extrudes and circular patterns
    /// compare their parameters, every other feature its type code and id.
    #[must_use]
    pub fn compare(&self, other: &Self) -> Ordering {
        match (self, other) {
            (Self::Hole(a), Self::Hole(b)) => a.compare(b),
            (Self::Extrude(a), Self::Extrude(b)) => a.compare(b),
            (Self::CircularPattern(a), b) => {
                let pattern = match b {
                    Self::CircularPattern(p) => Some(p.as_ref()),
                    _ => None,
                };
                a.compare(b.base(), pattern).cmp(&0)
            }
            _ => self.base().compare(other.base()),
        }
    }
}

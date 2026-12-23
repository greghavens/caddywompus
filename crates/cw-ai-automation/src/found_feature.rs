//! The features a recognition finder reports (§11.3): each finder adds what it finds
//! to one list, and a finder may report a feature of another kind in place of its
//! own, as the extrude and hole finders do with a revolve.

use crate::feature_chamfer::FeatureChamfer;
use crate::feature_extrude::FeatureExtrude;
use crate::feature_fillet::FeatureFillet;
use crate::feature_hole::FeatureHole;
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
        }
    }
}

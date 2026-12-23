//! The feature manager of the recogniser (§11.2, §11.3): what a recognition run
//! targets and which faces it must leave alone. Faces are identified by their
//! persistent tag; here a face's index is its tag.

use std::collections::BTreeSet;

use crate::found_feature::FoundFeature;
use std::sync::atomic::{AtomicBool, Ordering};

/// Whether recognition runs on selected faces only.
static SELECTIVE: AtomicBool = AtomicBool::new(false);

/// `isSelectiveFR`.
#[must_use]
pub fn is_selective_fr() -> bool {
    SELECTIVE.load(Ordering::Relaxed)
}

/// Sets whether recognition runs on selected faces only.
pub fn set_selective_fr(on: bool) {
    SELECTIVE.store(on, Ordering::Relaxed);
}

/// The feature manager's run state.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FrFeatureManager {
    /// Faces recognition must not remove, in the order first added.
    pub non_removed_faces: Vec<usize>,
    /// The feature types the run targets.
    pub target_feature_types: BTreeSet<i32>,
    /// The faces the run targets, in the order added.
    pub target_faces: Vec<usize>,
    /// Feature types to filter, in the order added.
    pub filter_features: Vec<i32>,
    /// The faces of the source body, keyed by tag; a working-copy face shares its
    /// source face's tag.
    pub source_faces: BTreeSet<usize>,
    /// The features found, in the order found, on the source body's faces.
    pub features: Vec<FoundFeature>,
    /// The shells of the working copy when the run began.
    pub shells: Vec<usize>,
    /// The tags of found features' faces the working copy would not give up.
    pub undeleted_face_tags: Vec<usize>,
}

impl FrFeatureManager {
    /// `addFilterFeature`.
    pub fn add_filter_feature(&mut self, feature_type: i32) {
        self.filter_features.push(feature_type);
    }

    /// `findSourceFace`: the source-body face with the tag of working-copy `face`.
    #[must_use]
    pub fn find_source_face(&self, face: usize) -> Option<usize> {
        self.source_faces.contains(&face).then_some(face)
    }

    /// `addNonRemovedFace`: adds `face` unless it is already listed.
    pub fn add_non_removed_face(&mut self, face: usize) {
        if !self.non_removed_faces.contains(&face) {
            self.non_removed_faces.push(face);
        }
    }

    /// `isInNonRemovedFaces`.
    #[must_use]
    pub fn is_in_non_removed_faces(&self, face: usize) -> bool {
        self.non_removed_faces.contains(&face)
    }

    /// `removeNonRemovedFaces`: appends to `out` the faces of `faces` that may be
    /// removed, in order.
    pub fn remove_non_removed_faces(&self, faces: &[usize], out: &mut Vec<usize>) {
        out.extend(faces.iter().filter(|f| !self.is_in_non_removed_faces(**f)));
    }

    /// `addTargetFace`.
    pub fn add_target_face(&mut self, face: usize) {
        self.target_faces.push(face);
    }

    /// `resetTargetFaces`.
    pub fn reset_target_faces(&mut self) {
        self.target_faces.clear();
    }

    /// `addTargetFeatureType`.
    pub fn add_target_feature_type(&mut self, feature_type: i32) {
        self.target_feature_types.insert(feature_type);
    }

    /// `isInTargetFeaturesMap`.
    #[must_use]
    pub fn is_in_target_features_map(&self, feature_type: i32) -> bool {
        self.target_feature_types.contains(&feature_type)
    }

    /// `resetTargetFeatureMap`.
    pub fn reset_target_feature_map(&mut self) {
        self.target_feature_types.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn non_removed_faces_are_kept_out_of_a_face_list() {
        let mut m = FrFeatureManager::default();
        m.add_non_removed_face(2);
        m.add_non_removed_face(2);
        assert_eq!(m.non_removed_faces, vec![2]);
        let mut out = vec![9];
        m.remove_non_removed_faces(&[1, 2, 3], &mut out);
        assert_eq!(out, vec![9, 1, 3]);
        m.add_target_feature_type(4);
        assert!(m.is_in_target_features_map(4));
        m.reset_target_feature_map();
        assert!(!m.is_in_target_features_map(4));
    }
}

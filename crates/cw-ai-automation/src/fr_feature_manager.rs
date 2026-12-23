//! The feature manager of the recogniser (§11.2, §11.3): what a recognition run
//! targets and which faces it must leave alone. Faces are identified by their
//! persistent tag; here a face's index is its tag.

use std::collections::BTreeSet;

use crate::feature_tags::FeatureTags;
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
    /// Ids of recorded features the run leaves out, in the order added.
    pub filter_features: Vec<i32>,
    /// Ids of recorded features whose faces are only taken off, in the order added.
    pub weak_feature_ids: Vec<i32>,
    /// Ids of recorded features found again with other faces, in the order found.
    pub modified_features: Vec<i32>,
    /// The tags of the source body's faces, which the run writes.
    pub tags: FeatureTags,
    /// The tags of the working copy's faces as copied when the run began.
    pub copy_tags: FeatureTags,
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

    /// `addWeakFeatureId`.
    pub fn add_weak_feature_id(&mut self, id: i32) {
        self.weak_feature_ids.push(id);
    }

    /// `getModifiedFeatures`.
    #[must_use]
    pub fn get_modified_features(&self) -> Vec<i32> {
        self.modified_features.clone()
    }

    /// `initialize`: starts a run on a body whose faces are `source_faces` and whose
    /// tags are `tags`; the working copy carries the same tags. Feature ids start
    /// again, refused faces are forgotten, and fillets, holes, extrudes, revolves,
    /// chamfers and the three patterns are targeted besides any type already added.
    pub fn initialize(&mut self, source_faces: &[usize], tags: FeatureTags) {
        crate::fr_feature::reset_feature_id();
        self.non_removed_faces.clear();
        self.source_faces = source_faces.iter().copied().collect();
        self.copy_tags = tags.clone();
        self.tags = tags;
        for t in [8, 4, 1, 2, 0x20, 0x400, 0x800, 0x1000] {
            self.target_feature_types.insert(t);
        }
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

/// The feature types a tag records; any other records type 0.
const TAGGED_FEATURE_TYPES: [i32; 21] = [
    0, 1, 2, 4, 8, 0x10, 0x20, 0x40, 0x80, 0x100, 0x200, 0x40_0000, 0x400, 0x800, 0x1000, 0x2000,
    0x4000, 0x8000, 0x1_0000, 0x2_0000, 0x4_0000,
];

/// The face roles a tag records; any other records role 0.
const TAGGED_FACE_ROLES: [i32; 36] = [
    0, 1, 2, 3, 4, 5, 6, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6a, 0xc9, 0xca, 0xcb, 0xcc, 0x12d, 0x12e,
    0x191, 0x192, 0x259, 0x25a, 0x2bd, 0x2ee, 0x2ef, 0x321, 0x70b, 0x70c, 0x70d, 0x70e, 0x70f,
    0x710, 0x711, 0x76d, 0x76e,
];

/// `getFeatureType`: the type a tag records for recognised type `t`.
#[must_use]
pub fn get_feature_type(t: i32) -> i32 {
    if TAGGED_FEATURE_TYPES.contains(&t) {
        t
    } else {
        0
    }
}

/// `getFeatureFaceTagType`: the role a tag records for face role `role`.
#[must_use]
pub fn get_feature_face_tag_type(role: i32) -> i32 {
    if TAGGED_FACE_ROLES.contains(&role) {
        role
    } else {
        0
    }
}

/// The operation every recognised feature's tags record.
const TAGGED_OPERATION: i32 = 6;

/// `putFeatureAttributes`: tags the faces of `feature` in `tags`. A pattern tags
/// each face of each occurrence with the occurrence's index and the index of the
/// first face association holding it; any other tagged kind gives each face a
/// feature tag with its role.
pub fn put_feature_attributes(tags: &mut FeatureTags, feature: &FoundFeature) {
    let base = feature.base();
    let t = base.feature_type;
    let pattern = match feature {
        FoundFeature::RectangularPattern(p) => Some(&p.pattern),
        FoundFeature::CircularPattern(p) => Some(&p.pattern),
        FoundFeature::MirrorPattern(p) => Some(&p.pattern),
        _ => None,
    };
    let general = matches!(t, 0x200 | 1 | 2 | 4 | 8 | 0x20 | 0x2000 | 0x40_0000);
    if matches!(t, 0x400 | 0x800 | 0x1000) {
        let Some(p) = pattern else { return };
        let id = base.id;
        for (i, occ) in p.occurrences.iter().enumerate() {
            for face in occ.get_faces() {
                if let Some(j) = p.face_association.iter().position(|a| a.contains(&face)) {
                    tags.create_pattern_attrib(
                        face,
                        id,
                        get_feature_type(t),
                        i32::try_from(i).unwrap_or(i32::MAX),
                        i32::try_from(j).unwrap_or(i32::MAX),
                    );
                }
            }
        }
    } else if general {
        for (&face, &role) in &base.face_roles {
            tags.create_general_feature_attrib(
                face,
                base.id,
                get_feature_type(t),
                get_feature_face_tag_type(role),
                TAGGED_OPERATION,
            );
        }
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

    #[test]
    fn a_feature_tags_its_faces_with_their_roles_and_a_pattern_its_occurrences() {
        let mut tags = FeatureTags::default();
        let mut h = crate::feature_hole::FeatureHole::new();
        h.base.add_face(3, 101);
        h.base.add_face(4, 999);
        h.base.set_feature_id(12);
        put_feature_attributes(&mut tags, &FoundFeature::Hole(h.clone()));
        let d = tags.find_feature_attrib_def(3, 12).expect("tag");
        assert_eq!((d.feature_type, d.tag_type, d.operation), (4, 0x65, 6));
        assert_eq!(
            tags.find_feature_attrib_def(4, 12).map(|d| d.tag_type),
            Some(0)
        );

        let mut p = crate::feature_pattern::FeatureRectangularPattern::new();
        p.pattern.base.set_feature_id(20);
        for (id, face) in [(0, 3), (1, 7)] {
            let mut occ = crate::feature_pattern::PatternOccurrence::new(id);
            let mut f = h.clone();
            f.base = crate::fr_feature::FrFeature::new(4);
            f.base.add_face(face, 101);
            occ.add_feature(FoundFeature::Hole(f));
            p.pattern.add_occurrence(occ);
        }
        p.pattern.face_association = vec![vec![3, 7]];
        put_feature_attributes(&mut tags, &FoundFeature::RectangularPattern(Box::new(p)));
        let a = tags.find_pattern_attrib_def(7, 20).expect("tag");
        assert!(a.is_rectangular_pattern());
        assert_eq!(
            (a.data[&20].occurrence_id, a.data[&20].face_association_id),
            (1, 0)
        );
        assert_eq!(tags.get_form_feature_id(3), 12);
    }
}

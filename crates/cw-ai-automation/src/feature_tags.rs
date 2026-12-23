//! The feature tags recognition writes onto a body's faces (§11.2): each face may
//! carry one feature tag (the feature's id, type, the face's role in it and the
//! operation) and pattern tags (per pattern id, the occurrence and the face
//! association the face belongs to). A later recognition run reads them back to
//! re-recognise the features already recorded on the body. Faces are keyed by
//! their persistent tag.

use std::collections::BTreeMap;

/// The feature type of a tag kept when a face is given a new feature tag.
pub const KEPT_FEATURE_TYPE: i32 = 0x0020_0000;

/// A face's feature tag.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FeatureData {
    /// The feature id.
    pub id: i32,
    /// The feature type.
    pub feature_type: i32,
    /// The face's role in the feature.
    pub tag_type: i32,
    /// The feature's operation.
    pub operation: i32,
}

/// One pattern's entry in a face's pattern tag.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PatternData {
    /// The pattern id.
    pub id: i32,
    /// The occurrence the face belongs to.
    pub occurrence_id: i32,
    /// The face association the face belongs to.
    pub face_association_id: i32,
}

/// A tag on a face.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FaceAttrib {
    /// A feature tag.
    Feature(FeatureData),
    /// A pattern tag of one pattern type, holding an entry per pattern id.
    Pattern {
        /// The pattern type: rectangular, circular, mirror or path.
        feature_type: i32,
        /// The entries, by pattern id.
        data: BTreeMap<i32, PatternData>,
    },
}

/// The pattern tag of one pattern type on a face.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PatternAttribDef<'a> {
    /// The pattern type.
    pub feature_type: i32,
    /// The entries, by pattern id.
    pub data: &'a BTreeMap<i32, PatternData>,
}

impl PatternAttribDef<'_> {
    /// `isRectangularPattern`.
    #[must_use]
    pub fn is_rectangular_pattern(&self) -> bool {
        self.feature_type == 0x400
    }

    /// `isCircularPattern`.
    #[must_use]
    pub fn is_circular_pattern(&self) -> bool {
        self.feature_type == 0x800
    }

    /// `isMirror`.
    #[must_use]
    pub fn is_mirror(&self) -> bool {
        self.feature_type == 0x1000
    }

    /// `isPathPattern`.
    #[must_use]
    pub fn is_path_pattern(&self) -> bool {
        self.feature_type == 0x4000
    }
}

/// The tags of a body's faces.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FeatureTags {
    faces: BTreeMap<usize, Vec<FaceAttrib>>,
}

impl FeatureTags {
    /// The tags on `face`, in the order added.
    #[must_use]
    pub fn attribs(&self, face: usize) -> &[FaceAttrib] {
        self.faces.get(&face).map_or(&[], Vec::as_slice)
    }

    fn feature_attribs(&self, face: usize) -> impl Iterator<Item = &FeatureData> {
        self.attribs(face).iter().filter_map(|a| match a {
            FaceAttrib::Feature(d) => Some(d),
            FaceAttrib::Pattern { .. } => None,
        })
    }

    fn pattern_attribs(&self, face: usize) -> impl Iterator<Item = PatternAttribDef<'_>> {
        self.attribs(face).iter().filter_map(|a| match a {
            FaceAttrib::Pattern { feature_type, data } => Some(PatternAttribDef {
                feature_type: *feature_type,
                data,
            }),
            FaceAttrib::Feature(_) => None,
        })
    }

    /// `getFormFeatureId`: the id of the face's first feature tag whose type is not
    /// the kept type; -1 when there is none.
    #[must_use]
    pub fn get_form_feature_id(&self, face: usize) -> i32 {
        self.feature_attribs(face)
            .find(|d| d.feature_type != KEPT_FEATURE_TYPE)
            .map_or(-1, |d| d.id)
    }

    /// `getPatternIds`: the pattern ids of every pattern tag on the face.
    #[must_use]
    pub fn get_pattern_ids(&self, face: usize) -> Vec<i32> {
        self.pattern_attribs(face)
            .flat_map(|p| p.data.keys().copied())
            .collect()
    }

    /// `findFeatureAttrib` / `findFeatureAttribDef`: the face's first feature tag,
    /// or for an id of 1 or more its first tag of that id.
    #[must_use]
    pub fn find_feature_attrib_def(&self, face: usize, id: i32) -> Option<&FeatureData> {
        self.feature_attribs(face).find(|d| id < 1 || d.id == id)
    }

    /// `findPatternAttribDef` by id: the face's first pattern tag holding `id`.
    #[must_use]
    pub fn find_pattern_attrib_def(&self, face: usize, id: i32) -> Option<PatternAttribDef<'_>> {
        self.pattern_attribs(face).find(|p| p.data.contains_key(&id))
    }

    /// `findPatternAttribDef` by type: the face's first pattern tag of `feature_type`.
    #[must_use]
    pub fn find_pattern_attrib_def_by_type(
        &self,
        face: usize,
        feature_type: i32,
    ) -> Option<PatternAttribDef<'_>> {
        self.pattern_attribs(face)
            .find(|p| p.feature_type == feature_type)
    }

    /// `findFeatureFaces`: the faces of `faces` tagged with feature or pattern `id`.
    #[must_use]
    pub fn find_feature_faces(&self, faces: &[usize], id: i32) -> Vec<usize> {
        faces
            .iter()
            .copied()
            .filter(|&f| {
                self.find_feature_attrib_def(f, id).is_some()
                    || self.find_pattern_attrib_def(f, id).is_some()
            })
            .collect()
    }

    /// `createGeneralFeatureAttrib`: replaces the face's feature tags, keeping those
    /// of the kept type, with one of `id`.
    pub fn create_general_feature_attrib(
        &mut self,
        face: usize,
        id: i32,
        feature_type: i32,
        tag_type: i32,
        operation: i32,
    ) {
        let list = self.faces.entry(face).or_default();
        list.retain(|a| match a {
            FaceAttrib::Feature(d) => d.feature_type == KEPT_FEATURE_TYPE,
            FaceAttrib::Pattern { .. } => true,
        });
        list.push(FaceAttrib::Feature(FeatureData {
            id,
            feature_type,
            tag_type,
            operation,
        }));
    }

    /// `createPatternAttrib`: records the face as being in `occurrence` and
    /// `face_association` of pattern `id`, in the face's pattern tag of
    /// `feature_type`, which is added when the face has none.
    pub fn create_pattern_attrib(
        &mut self,
        face: usize,
        id: i32,
        feature_type: i32,
        occurrence: i32,
        face_association: i32,
    ) {
        let entry = PatternData {
            id,
            occurrence_id: occurrence,
            face_association_id: face_association,
        };
        let list = self.faces.entry(face).or_default();
        for a in list.iter_mut() {
            if let FaceAttrib::Pattern {
                feature_type: t,
                data,
            } = a
            {
                if *t == feature_type {
                    data.insert(id, entry);
                    return;
                }
            }
        }
        list.push(FaceAttrib::Pattern {
            feature_type,
            data: BTreeMap::from([(id, entry)]),
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_feature_tag_replaces_the_old_one_but_keeps_the_kept_type() {
        let mut t = FeatureTags::default();
        t.create_general_feature_attrib(3, 7, KEPT_FEATURE_TYPE, 0, 6);
        t.create_general_feature_attrib(3, 1, 1, 2, 6);
        assert_eq!(t.get_form_feature_id(3), 1);
        t.create_general_feature_attrib(3, 2, 4, 101, 6);
        assert_eq!(t.get_form_feature_id(3), 2);
        assert!(t.find_feature_attrib_def(3, 1).is_none());
        assert_eq!(t.find_feature_attrib_def(3, 7).map(|d| d.id), Some(7));
        assert_eq!(t.find_feature_attrib_def(3, 0).map(|d| d.id), Some(7));
        assert_eq!(t.get_form_feature_id(9), -1);
    }

    #[test]
    fn pattern_tags_collect_ids_per_type() {
        let mut t = FeatureTags::default();
        t.create_pattern_attrib(4, 5, 0x400, 0, 1);
        t.create_pattern_attrib(4, 2, 0x400, 1, 0);
        t.create_pattern_attrib(4, 5, 0x400, 2, 2);
        t.create_pattern_attrib(4, 9, 0x1000, 0, 0);
        assert_eq!(t.get_pattern_ids(4), vec![2, 5, 9]);
        let p = t.find_pattern_attrib_def(4, 5).expect("tag");
        assert!(p.is_rectangular_pattern());
        assert_eq!(p.data[&5].occurrence_id, 2);
        assert!(t.find_pattern_attrib_def(4, 9).expect("tag").is_mirror());
        assert_eq!(t.find_feature_faces(&[1, 4], 9), vec![4]);
    }
}

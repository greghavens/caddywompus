//! A recognised feature (§11.3, §11.4): its type, its id, the faces it owns with the
//! role of each, and its profile centre. Each feature kind adds its own parameters.

use std::cell::Cell;
use std::collections::BTreeMap;

use crate::recognition_geometry::V3;

/// The feature type codes.
pub mod types {
    /// Extrude.
    pub const EXTRUDE: i32 = 1;
    /// Revolve.
    pub const REVOLVE: i32 = 2;
    /// Hole.
    pub const HOLE: i32 = 4;
    /// Draft.
    pub const DRAFT: i32 = 0x40;
    /// Shell.
    pub const SHELL: i32 = 0x100;
    /// Sweep.
    pub const SWEEP: i32 = 0x200;
    /// Rectangular pattern.
    pub const RECTANGULAR_PATTERN: i32 = 0x400;
    /// Circular pattern.
    pub const CIRCULAR_PATTERN: i32 = 0x800;
    /// Mirror pattern.
    pub const MIRROR_PATTERN: i32 = 0x1000;
    /// Loft.
    pub const LOFT: i32 = 0x2000;
    /// Path pattern.
    pub const PATH_PATTERN: i32 = 0x4000;
    /// Coil.
    pub const COIL: i32 = 0x0040_0000;
}

thread_local! {
    /// The last feature id handed out. A recognition run stays on one thread and
    /// starts the ids again, so each thread keeps its own count: runs on different
    /// threads never take each other's ids.
    static LAST_ID: Cell<i32> = const { Cell::new(0) };
}

/// The next feature id: ids count up from 1.
pub fn next_feature_id() -> i32 {
    LAST_ID.with(|n| {
        n.set(n.get() + 1);
        n.get()
    })
}

/// Starts feature ids from 1 again.
pub fn reset_feature_id() {
    LAST_ID.with(|n| n.set(0));
}

/// The base of every recognised feature.
#[derive(Clone, Debug, PartialEq)]
pub struct FrFeature {
    /// The feature type code.
    pub feature_type: i32,
    /// The feature id.
    pub id: i32,
    /// The faces in the order they were added; a face added twice appears twice.
    pub faces: Vec<usize>,
    /// The role of each face; the first role given to a face is kept.
    pub face_roles: BTreeMap<usize, i32>,
    /// The profile centre.
    pub profile_center: V3,
    /// The face count a feature reports for itself.
    pub face_count: i32,
    /// The faces a validation turned away, in the order they were turned away.
    pub invalid_faces: Vec<usize>,
}

impl FrFeature {
    /// A feature of `feature_type` with the next id.
    #[must_use]
    pub fn new(feature_type: i32) -> Self {
        Self {
            feature_type,
            id: next_feature_id(),
            faces: Vec::new(),
            face_roles: BTreeMap::new(),
            profile_center: [0.0; 3],
            face_count: 0,
            invalid_faces: Vec::new(),
        }
    }

    /// `addFace`: appends `face`, and records `role` unless the face has one.
    pub fn add_face(&mut self, face: usize, role: i32) {
        self.faces.push(face);
        self.face_roles.entry(face).or_insert(role);
    }

    /// The role of `face`; a face without one gets role 0 recorded and returned.
    pub fn role_of(&mut self, face: usize) -> i32 {
        *self.face_roles.entry(face).or_insert(0)
    }

    /// `contain`: whether `face` is one of the feature's faces.
    #[must_use]
    pub fn contains(&self, face: usize) -> bool {
        self.faces.contains(&face)
    }

    /// `removeFace`: drops every occurrence of `face` and its role.
    pub fn remove_face(&mut self, face: usize) {
        self.faces.retain(|f| *f != face);
        self.face_roles.remove(&face);
    }

    /// `resetFaceMap`: the faces and roles become those of `map`, in face order.
    pub fn reset_face_map(&mut self, map: &BTreeMap<usize, i32>) {
        self.faces.clear();
        self.face_roles.clear();
        for (face, role) in map {
            self.face_roles.entry(*face).or_insert(*role);
            self.faces.push(*face);
        }
    }

    /// `getFaceCount`: the number of faces, or the reported count when there are none.
    #[must_use]
    pub fn get_face_count(&self) -> i32 {
        let n = i32::try_from(self.faces.len()).unwrap_or(i32::MAX);
        if n < 1 { self.face_count } else { n }
    }

    /// `setFaceCount`.
    pub fn set_face_count(&mut self, count: i32) {
        self.face_count = count;
    }

    /// `setFeatureType`.
    pub fn set_feature_type(&mut self, feature_type: i32) {
        self.feature_type = feature_type;
    }

    /// `setFeatureId`.
    pub fn set_feature_id(&mut self, id: i32) {
        self.id = id;
    }

    /// `ToString`: the base text of a feature, which is empty.
    #[must_use]
    pub fn to_text(&self) -> String {
        String::new()
    }

    /// `compare`: by type code, then by id.
    #[must_use]
    pub fn compare(&self, other: &Self) -> std::cmp::Ordering {
        self.feature_type
            .cmp(&other.feature_type)
            .then(self.id.cmp(&other.id))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_face_keeps_its_first_role_and_role_lookup_records_zero() {
        let mut f = FrFeature::new(types::HOLE);
        f.add_face(3, 101);
        f.add_face(3, 102);
        assert_eq!(f.faces, vec![3, 3]);
        assert_eq!(f.role_of(3), 101);
        assert_eq!(f.role_of(9), 0);
        assert!(f.face_roles.contains_key(&9));
        let later = FrFeature::new(types::EXTRUDE);
        assert!(later.id > f.id);
        assert_eq!(f.compare(&later), std::cmp::Ordering::Greater);
    }

    #[test]
    fn removing_a_face_drops_every_copy_and_its_role_and_a_reset_follows_face_order() {
        let mut f = FrFeature::new(types::HOLE);
        f.add_face(5, 101);
        f.add_face(2, 102);
        f.add_face(5, 103);
        f.remove_face(5);
        assert_eq!(f.faces, vec![2]);
        assert!(!f.face_roles.contains_key(&5));
        f.set_face_count(7);
        assert_eq!(f.get_face_count(), 1);
        f.reset_face_map(&BTreeMap::from([(9, 4), (3, 2)]));
        assert_eq!(f.faces, vec![3, 9]);
        assert_eq!(f.face_roles[&9], 4);
        f.reset_face_map(&BTreeMap::new());
        assert_eq!(f.get_face_count(), 7);
        assert_eq!(f.to_text(), "");
    }
}

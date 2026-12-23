//! The recognition run of the feature manager (§11.2, §11.3): for one feature type,
//! a finder searches a working copy of the body again and again, and each feature
//! found has its faces taken off the copy so the next search sees what lies under
//! it.

use std::collections::BTreeMap;

use crate::feature_chamfer_finder::FeatureChamferFinder;
use crate::feature_extrude_finder::FeatureExtrudeFinder;
use crate::feature_fillet_finder::FeatureFilletFinder;
use crate::feature_hole_finder::FeatureHoleFinder;
use crate::feature_revolve_finder::FeatureRevolveFinder;
use crate::found_feature::FoundFeature;
use crate::fr_feature::types;
use crate::fr_feature_manager::FrFeatureManager;
use crate::recognition::flags;
use crate::recognition_geometry::Kernel;
use crate::recognition_graph::FaceGraph;
use crate::recognition_loader::load;

/// The working copy of the body a recognition run takes faces off.
pub trait RecognitionBody {
    /// The geometry of the copy as it stands.
    fn kernel(&self) -> &dyn Kernel;
    /// The faces of `shell`, in the body's order.
    fn shell_faces(&self, shell: usize) -> Vec<usize>;
    /// The faces of the body, in the body's order.
    fn body_faces(&self) -> Vec<usize>;
    /// Deletes `faces` and heals the gap; false when the kernel refuses.
    fn delete_faces(&mut self, faces: &[usize]) -> bool;
    /// Whether the body's shells differ from `shells`.
    fn is_body_shell_change(&self, shells: &[usize]) -> bool;
    /// The persistent tag of `face`.
    fn face_tag(&self, face: usize) -> usize;
}

/// How a recognition run ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RecognitionResult {
    /// The finder found nothing more.
    Done = 0,
    /// The features found cover every face of a one-shell body.
    BodyConsumed = 1,
    /// Taking a feature off split or merged the body's shells.
    ShellChanged = 2,
}

/// The finder a feature type is searched with.
enum Finder {
    Extrude,
    Revolve(FeatureRevolveFinder),
    Hole(FeatureHoleFinder),
    Fillet(FeatureFilletFinder),
    Chamfer,
}

impl Finder {
    /// `getFeatureFinder`: none for a type no finder searches.
    fn for_type(feature_type: i32) -> Option<Self> {
        match feature_type {
            types::EXTRUDE => Some(Self::Extrude),
            types::REVOLVE => Some(Self::Revolve(FeatureRevolveFinder::new())),
            types::HOLE => Some(Self::Hole(FeatureHoleFinder::default())),
            t if t == flags::FILLET as i32 => Some(Self::Fillet(FeatureFilletFinder::new())),
            t if t == flags::CHAMFER as i32 => Some(Self::Chamfer),
            _ => None,
        }
    }

    /// The faces the next search runs on: the removable faces, or for holes the
    /// next candidate's, or for fillets the valid fillet faces by radius.
    fn prepare(&mut self, k: &dyn Kernel, m: &FrFeatureManager, faces: &[usize]) -> Vec<usize> {
        let mut out = Vec::new();
        match self {
            Self::Hole(h) => h.next_candidate(k, m, faces, &mut out),
            Self::Fillet(_) => {
                if let Some(kept) = FeatureFilletFinder::prepare(k, m, faces) {
                    out = kept;
                }
            }
            Self::Extrude | Self::Revolve(_) | Self::Chamfer => {
                m.remove_non_removed_faces(faces, &mut out);
            }
        }
        out
    }

    /// One mode-0 search; true while the finder may find more.
    fn find(
        &mut self,
        k: &dyn Kernel,
        m: &FrFeatureManager,
        graph: &mut FaceGraph,
        out: &mut Vec<FoundFeature>,
    ) -> bool {
        match self {
            Self::Extrude => FeatureExtrudeFinder::find(k, m, graph, 0, out),
            Self::Revolve(r) => {
                let mut found = Vec::new();
                let more = r.find(k, graph, 0, &mut found);
                out.extend(found.into_iter().map(FoundFeature::Revolve));
                more
            }
            Self::Hole(h) => {
                h.find(k, m, graph, out);
                true
            }
            Self::Fillet(f) => {
                let mut found = Vec::new();
                let more = f.find(k, graph, 0, &mut found);
                out.extend(found.into_iter().map(FoundFeature::Fillet));
                more
            }
            Self::Chamfer => {
                let mut found = Vec::new();
                let more = FeatureChamferFinder::find(k, graph, 0, &mut found);
                out.extend(found.into_iter().map(FoundFeature::Chamfer));
                more
            }
        }
    }
}

/// `deleteFaces`: deletes the faces of `faces` still in the body; true when none
/// are left in it or the kernel deletes them.
fn delete_faces(body: &mut dyn RecognitionBody, faces: &[usize]) -> bool {
    let in_body = body.body_faces();
    let doomed: Vec<usize> = faces
        .iter()
        .copied()
        .filter(|f| in_body.contains(f))
        .collect();
    doomed.is_empty() || body.delete_faces(&doomed)
}

/// `recognizeFeature`: searches `shell` for features of `feature_type` until the
/// finder stops. Each feature found is renamed onto the source body's faces and
/// listed in the manager, then its faces are deleted from the copy; faces the
/// copy will not give up are remembered by tag. The run stops early when the
/// features cover a one-shell body or a deletion changes the shells.
pub fn recognize_feature(
    body: &mut dyn RecognitionBody,
    m: &mut FrFeatureManager,
    shell: usize,
    feature_type: i32,
) -> RecognitionResult {
    let Some(mut finder) = Finder::for_type(feature_type) else {
        return RecognitionResult::Done;
    };
    loop {
        let faces = body.shell_faces(shell);
        let picked = finder.prepare(body.kernel(), m, &faces);
        let Some(mut graph) = load(body.kernel(), &picked) else {
            return RecognitionResult::Done;
        };
        let mut found = Vec::new();
        let more = finder.find(body.kernel(), m, &mut graph, &mut found);
        let mut covered: i32 = 0;
        let face_total = faces.len();
        for mut feature in found {
            let mut map = BTreeMap::new();
            for (&face, &role) in &feature.base().face_roles {
                if let Some(src) = m.find_source_face(body.face_tag(face)) {
                    map.entry(src).or_insert(role);
                }
            }
            let own_faces = feature.base().faces.clone();
            let face_count = i32::try_from(own_faces.len()).unwrap_or(i32::MAX);
            m.features.push(feature.clone());
            let last = m.features.len() - 1;
            covered += face_count;
            if m.shells.len() == 1 && usize::try_from(covered).unwrap_or(0) >= face_total {
                m.features[last].base_mut().reset_face_map(&map);
                return RecognitionResult::BodyConsumed;
            }
            if delete_faces(body, &own_faces) {
                feature.base_mut().reset_face_map(&map);
                m.features[last] = feature;
                if body.is_body_shell_change(&m.shells) {
                    return RecognitionResult::ShellChanged;
                }
            } else {
                feature.base_mut().reset_face_map(&map);
                m.features[last] = feature;
                for f in own_faces {
                    m.undeleted_face_tags.push(body.face_tag(f));
                }
            }
        }
        if !more {
            return RecognitionResult::Done;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::feature_extrude_finder::tests::pocket;
    use crate::recognition_testkit::TableKernel;

    /// The pocket body: one shell whose faces go once deleted.
    struct Body {
        k: TableKernel,
        faces: Vec<usize>,
        deleted: Vec<usize>,
        shells_change: bool,
    }

    impl RecognitionBody for Body {
        fn kernel(&self) -> &dyn Kernel {
            &self.k
        }
        fn shell_faces(&self, _shell: usize) -> Vec<usize> {
            self.body_faces()
        }
        fn body_faces(&self) -> Vec<usize> {
            self.faces
                .iter()
                .copied()
                .filter(|f| !self.deleted.contains(f))
                .collect()
        }
        fn delete_faces(&mut self, faces: &[usize]) -> bool {
            self.deleted.extend_from_slice(faces);
            true
        }
        fn is_body_shell_change(&self, _shells: &[usize]) -> bool {
            self.shells_change
        }
        fn face_tag(&self, face: usize) -> usize {
            face
        }
    }

    fn setup(shells_change: bool) -> (Body, FrFeatureManager) {
        let (k, faces) = pocket();
        let m = FrFeatureManager {
            source_faces: faces.iter().copied().collect(),
            shells: vec![0, 1],
            ..FrFeatureManager::default()
        };
        (
            Body {
                k,
                faces,
                deleted: Vec::new(),
                shells_change,
            },
            m,
        )
    }

    #[test]
    fn a_found_pocket_is_listed_on_source_faces_and_taken_off_the_copy() {
        let (mut body, mut m) = setup(false);
        let r = recognize_feature(&mut body, &mut m, 0, types::EXTRUDE);
        assert_eq!(r, RecognitionResult::Done);
        assert_eq!(m.features.len(), 1);
        let FoundFeature::Extrude(e) = &m.features[0] else {
            panic!("an extrude");
        };
        assert_eq!(e.base.faces, vec![1, 2, 3, 4, 5]);
        let mut gone = body.deleted.clone();
        gone.sort_unstable();
        assert_eq!(gone, vec![1, 2, 3, 4, 5]);
    }

    #[test]
    fn a_shell_change_stops_the_run() {
        let (mut body, mut m) = setup(true);
        let r = recognize_feature(&mut body, &mut m, 0, types::EXTRUDE);
        assert_eq!(r, RecognitionResult::ShellChanged);
        assert_eq!(m.features.len(), 1);
    }

    #[test]
    fn a_type_no_finder_searches_finds_nothing() {
        let (mut body, mut m) = setup(false);
        let r = recognize_feature(&mut body, &mut m, 0, types::SWEEP);
        assert_eq!(r, RecognitionResult::Done);
        assert!(m.features.is_empty());
    }
}

//! Fillets found by the geometry kernel's own fillet finder (§11.3): the kernel
//! reports chains of fillet faces by tag, and each chain becomes a fillet on the
//! source body's faces. Recognition uses this in place of the fillet templates.

use std::collections::BTreeSet;

use crate::feature_fillet::{
    ConstantRadiusEdge, FeatureFillet, VariableRadiusEdge, compute_variable_radius,
    is_setback_face, is_valid_face,
};
use crate::fr_feature_manager::FrFeatureManager;
use crate::fr_recognizer::{RecognitionBody, find_feature_source_faces};

/// The role of a face of a fillet the kernel finds.
const FILLET_FACE: i32 = 0x12d;

/// One fillet the kernel finds.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FilletFeatureData {
    /// The tags of the fillet's faces; the first sets the fillet's convexity.
    pub faces: Vec<usize>,
    /// The tags of the faces next to the fillet that may belong to it.
    pub support_faces: Vec<usize>,
    /// Whether the radius is constant.
    pub is_constant: bool,
    /// The radius, when constant.
    pub radius: f64,
}

/// The geometry kernel's fillet finder.
pub trait KernelFilletFinder {
    /// `FindFeatures`: the fillets among `faces`; `non_removed` holds the tags of
    /// faces recognition must not remove, which the finder may add to.
    fn find_features(
        &mut self,
        faces: &[usize],
        non_removed: &mut Vec<usize>,
        out: &mut Vec<FilletFeatureData>,
    );

    /// `FindFeaturesRemoveForChainedNetWork`: as `find_features`, taking chained
    /// fillet networks apart when `remove` is set.
    fn find_features_remove_for_chained_network(
        &mut self,
        remove: bool,
        faces: &[usize],
        non_removed: &mut Vec<usize>,
        out: &mut Vec<FilletFeatureData>,
    );

    /// `getReblendFaceConvexity` of a source-body face.
    fn reblend_face_convexity(&self, face: usize) -> i32;
}

/// The fillets found by the kernel in one recognition run.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FilletsByKernel {
    /// The fillets found, in the order found.
    pub features: Vec<FeatureFillet>,
    /// Source faces already given to a fillet in mode 2.
    used: BTreeSet<usize>,
    /// The search mode.
    mode: i32,
}

impl FilletsByKernel {
    /// An empty search.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Turns the kernel's fillets into fillets on the source body. Each takes its
    /// own faces, then each support face not yet used that is a setback face of no
    /// convexity or shares the first face's convexity; in mode 2 a face taken for
    /// its convexity is used up. The radius is the kernel's when constant, else
    /// computed from the first face. Faces the finder marks as not to be removed
    /// are added to the manager's.
    fn build(
        &mut self,
        finder: &dyn KernelFilletFinder,
        body: &dyn RecognitionBody,
        m: &mut FrFeatureManager,
        data: Vec<FilletFeatureData>,
        non_removed: Vec<usize>,
    ) {
        let source = body.source_kernel();
        for d in data {
            let Some(&first) = d.faces.first() else {
                continue;
            };
            let first_src = m.find_source_face(first);
            let convexity = first_src.map_or(0, |f| finder.reblend_face_convexity(f));
            let mut f = FeatureFillet::new();
            for &tag in &d.faces {
                if let Some(src) = m.find_source_face(tag) {
                    f.base.add_face(src, FILLET_FACE);
                }
            }
            for &tag in &d.support_faces {
                let Some(src) = m.find_source_face(tag) else {
                    continue;
                };
                if self.used.contains(&src) {
                    continue;
                }
                let c = finder.reblend_face_convexity(src);
                if c == 0 && is_setback_face(source, src) {
                    f.base.add_face(src, FILLET_FACE);
                }
                if c == convexity {
                    f.base.add_face(src, FILLET_FACE);
                    if self.mode == 2 {
                        self.used.insert(src);
                    }
                }
            }
            if d.is_constant {
                f.insert_constant_radius_edge(ConstantRadiusEdge {
                    radius: d.radius,
                    ..ConstantRadiusEdge::default()
                });
            } else {
                let mut e = VariableRadiusEdge::default();
                if let Some(src) = first_src {
                    compute_variable_radius(source, src, &mut e.start_radius, &mut e.end_radius);
                }
                f.insert_variable_radius_edge(e);
            }
            let map = find_feature_source_faces(body, m, &f.base);
            f.base.reset_face_map(&map);
            self.features.push(f);
        }
        for tag in non_removed {
            m.add_non_removed_face(tag);
        }
    }

    /// The kernel's fillets among `faces`.
    pub fn find_in_faces(
        &mut self,
        finder: &mut dyn KernelFilletFinder,
        body: &dyn RecognitionBody,
        m: &mut FrFeatureManager,
        faces: &[usize],
    ) {
        let mut non_removed = m.non_removed_faces.clone();
        let mut data = Vec::new();
        finder.find_features(faces, &mut non_removed, &mut data);
        self.build(finder, body, m, data, non_removed);
    }

    /// The kernel's fillets among the faces of `faces` that may be removed and may
    /// be fillet faces, taking chained networks apart when `remove` is set.
    pub fn find_in_faces_chained(
        &mut self,
        finder: &mut dyn KernelFilletFinder,
        body: &dyn RecognitionBody,
        m: &mut FrFeatureManager,
        remove: bool,
        faces: &[usize],
    ) {
        let picked: Vec<usize> = faces
            .iter()
            .copied()
            .filter(|&f| {
                !m.is_in_non_removed_faces(body.face_tag(f)) && is_valid_face(body.kernel(), f)
            })
            .collect();
        let mut non_removed = m.non_removed_faces.clone();
        let mut data = Vec::new();
        finder.find_features_remove_for_chained_network(
            remove,
            &picked,
            &mut non_removed,
            &mut data,
        );
        self.build(finder, body, m, data, non_removed);
    }

    /// Searches the whole working copy in `mode`, and again while a search finds
    /// more. Mode 0 uses the plain search; any other mode starts with no faces
    /// used and uses the chained search, taking networks apart in mode 1.
    pub fn run(
        &mut self,
        finder: &mut dyn KernelFilletFinder,
        body: &dyn RecognitionBody,
        m: &mut FrFeatureManager,
        mode: i32,
    ) {
        self.mode = mode;
        if mode != 0 {
            self.used.clear();
        }
        let mut search = |me: &mut Self, m: &mut FrFeatureManager| {
            let faces = body.body_faces();
            if mode == 0 {
                me.find_in_faces(finder, body, m, &faces);
            } else {
                me.find_in_faces_chained(finder, body, m, mode == 1, &faces);
            }
        };
        let before = self.features.len();
        search(self, m);
        let mut count = self.features.len();
        if before != count {
            loop {
                search(self, m);
                let changed = count != self.features.len();
                count = self.features.len();
                if !changed {
                    break;
                }
            }
        }
    }
}

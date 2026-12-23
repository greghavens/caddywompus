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
use crate::fr_feature_manager::{FrFeatureManager, put_feature_attributes, set_selective_fr};
use crate::kernel_fillet_finder::{FilletsByKernel, KernelFilletFinder};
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
    /// The geometry of the source body the copy was made from.
    fn source_kernel(&self) -> &dyn Kernel;
    /// The shells of the copy, in the body's order.
    fn shells(&self) -> Vec<usize>;
    /// Whether `shell` is an inner shell, a void inside the body.
    fn is_inner_shell(&self, shell: usize) -> bool;
    /// Whether the copy is non-manifold.
    fn is_non_manifold(&self) -> bool;
    /// Drops the copy once recognition is done with it.
    fn delete_body(&mut self);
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

    /// Adds the faces a search starts from at `face`: an extrude's or revolve's
    /// seed, a hole candidate, a fillet chain, or a chamfer's plane or cone.
    fn seed(&mut self, k: &dyn Kernel, m: &FrFeatureManager, face: usize, out: &mut Vec<usize>) {
        match self {
            Self::Extrude => FeatureExtrudeFinder::seed(k, m, face, out),
            Self::Revolve(r) => {
                r.seed(k, m, face, out);
            }
            Self::Hole(h) => {
                h.grow(k, m, face, out);
            }
            Self::Fillet(f) => {
                f.seed(k, face, out);
            }
            Self::Chamfer => {
                if matches!(crate::recognition_geometry::surface_type(k, face), 0 | 3) {
                    out.push(face);
                }
            }
        }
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
            let map = find_feature_source_faces(body, m, feature.base());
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

/// Whether fillets are found by the geometry kernel's own fillet finder rather
/// than by the fillet templates; it is on.
pub const USE_KERNEL_FILLET_FINDER: bool = true;

/// `findFeatureSourceFaces`: the source-body faces of `feature`'s faces, each with
/// the role of the first of its faces found.
pub fn find_feature_source_faces(
    body: &dyn RecognitionBody,
    m: &FrFeatureManager,
    feature: &crate::fr_feature::FrFeature,
) -> BTreeMap<usize, i32> {
    let mut map = BTreeMap::new();
    for (&face, &role) in &feature.face_roles {
        if let Some(src) = m.find_source_face(body.face_tag(face)) {
            map.entry(src).or_insert(role);
        }
    }
    map
}

/// `getTargetFaces`: the working copy's faces with the targeted tags, in target
/// order, leaving out faces recognition must not remove.
pub fn get_target_faces(body: &dyn RecognitionBody, m: &FrFeatureManager) -> Vec<usize> {
    let faces = body.body_faces();
    let mut out = Vec::new();
    for &tag in &m.target_faces {
        if let Some(&f) = faces.iter().find(|&&f| body.face_tag(f) == tag)
            && !m.non_removed_faces.contains(&tag)
        {
            out.push(f);
        }
    }
    out
}

/// `getExistingFeatureInfo`: the working copy's faces tagged with feature or
/// pattern `id`, and the recorded type of the last of them: a pattern's type
/// for a pattern tag, a feature tag's own type for the types recognition knows,
/// and 0 otherwise. None when no face carries the id.
pub fn get_existing_feature_info(
    body: &dyn RecognitionBody,
    m: &FrFeatureManager,
    id: i32,
) -> Option<(Vec<usize>, i32)> {
    let mut faces = Vec::new();
    let mut t = 0;
    for f in body.body_faces() {
        let tag = body.face_tag(f);
        if let Some(d) = m.copy_tags.find_feature_attrib_def(tag, id) {
            faces.push(f);
            t = match d.feature_type {
                x @ (1 | 8 | 4 | 2 | 0x100 | 0x200 | 0x40_0000 | 0x20) => x,
                _ => 0,
            };
        } else if let Some(p) = m.copy_tags.find_pattern_attrib_def(tag, id) {
            faces.push(f);
            if p.is_rectangular_pattern() {
                t = 0x400;
            } else if p.is_circular_pattern() {
                t = 0x800;
            } else if p.is_mirror() {
                t = 0x1000;
            }
        }
    }
    (!faces.is_empty()).then_some((faces, t))
}

/// `deleteFacesWithChecking`: deletes `faces` from the working copy unless an
/// inner loop of one of them borders a face not among them; true when there are
/// none to delete or the kernel deletes them.
pub fn delete_faces_with_checking(body: &mut dyn RecognitionBody, faces: &[usize]) -> bool {
    if faces.is_empty() {
        return true;
    }
    let k = body.kernel();
    for &face in faces {
        for lp in k.face_loops(face) {
            if k.loop_is_external(lp) {
                continue;
            }
            for e in k.loop_edges(lp) {
                let near = k.edge_faces(e);
                let other = match near.first() {
                    Some(&f) if f == face => near.get(1).copied(),
                    f => f.copied(),
                };
                if !other.is_some_and(|o| faces.contains(&o)) {
                    return false;
                }
            }
        }
    }
    body.delete_faces(faces)
}

/// Takes a recorded feature's faces off the working copy; when they cannot go, or
/// they are the whole copy, their tags become faces recognition must not remove.
fn take_off_existing(
    body: &mut dyn RecognitionBody,
    m: &mut FrFeatureManager,
    faces: &[usize],
    body_count: usize,
) {
    if faces.len() < body_count && delete_faces_with_checking(body, faces) {
        return;
    }
    if faces.len() <= body_count {
        protect(body, m, faces);
    }
}

/// Lists the tags of `faces` as faces recognition must not remove.
fn protect(body: &dyn RecognitionBody, m: &mut FrFeatureManager, faces: &[usize]) {
    for &f in faces {
        m.non_removed_faces.push(body.face_tag(f));
    }
}

/// `processExistingFeature`: re-recognises the feature recorded on the body under
/// `id`. A weak feature, and a feature of a type with no finder here, only has its
/// faces taken off. Extrudes, revolves and holes are searched again from their
/// faces: a feature found again with more faces, none of them belonging whole to
/// another recorded feature, is tagged afresh on the source body and listed as
/// modified, recorded features it took part of being listed as modified too;
/// otherwise the faces are taken off. False when no face carries the id.
pub fn process_existing_feature(
    body: &mut dyn RecognitionBody,
    m: &mut FrFeatureManager,
    id: i32,
) -> bool {
    let Some((faces, t)) = get_existing_feature_info(body, m, id) else {
        return false;
    };
    let body_count = body.body_faces().len();
    if m.weak_feature_ids.contains(&id) {
        take_off_existing(body, m, &faces, body_count);
        return true;
    }
    let mut search = faces.clone();
    let mut finder = match t {
        types::EXTRUDE | types::REVOLVE | types::HOLE => {
            let Some(mut f) = Finder::for_type(t) else {
                return true;
            };
            let seeds: &[usize] = if t == types::EXTRUDE {
                &faces
            } else {
                &faces[..1]
            };
            for &face in seeds {
                f.seed(body.kernel(), m, face, &mut search);
            }
            f
        }
        8 if !USE_KERNEL_FILLET_FINDER => Finder::Fillet(FeatureFilletFinder::new()),
        8 | 0x20 | 0x100 | 0x200 | 0x400 | 0x800 | 0x1000 | 0x40_0000 => {
            take_off_existing(body, m, &faces, body_count);
            return true;
        }
        _ => return true,
    };
    let mut found = Vec::new();
    let more = match load(body.kernel(), &search) {
        Some(mut graph) => finder.find(body.kernel(), m, &mut graph, &mut found),
        None => false,
    };
    let failed = if more && !found.is_empty() {
        let f = found.swap_remove(0);
        accept_existing(body, m, id, t, &faces, f)
    } else {
        !delete_faces_with_checking(body, &faces)
    };
    if failed {
        protect(body, m, &faces);
    }
    true
}

/// The end of `processExistingFeature` once a feature `f` is found again: whether
/// the recorded faces must be protected because they could not be taken off.
fn accept_existing(
    body: &mut dyn RecognitionBody,
    m: &mut FrFeatureManager,
    id: i32,
    t: i32,
    faces: &[usize],
    mut f: FoundFeature,
) -> bool {
    if faces.iter().any(|x| !f.base().faces.contains(x)) {
        return !delete_faces_with_checking(body, faces);
    }
    if f.base().faces.len() == faces.len() {
        return !delete_faces_with_checking(body, faces);
    }
    let mut counts: BTreeMap<i32, usize> = BTreeMap::new();
    for &face in &f.base().faces {
        let tag = body.face_tag(face);
        let fid = m.copy_tags.get_form_feature_id(tag);
        if id != -1 && fid != id {
            *counts.entry(fid).or_insert(0) += 1;
        }
        for pid in m.copy_tags.get_pattern_ids(tag) {
            *counts.entry(pid).or_insert(0) += 1;
        }
    }
    let all_tags: Vec<usize> = body
        .body_faces()
        .iter()
        .map(|&x| body.face_tag(x))
        .collect();
    let mut swallowed = false;
    for (&other, &count) in &counts {
        let tagged = m.copy_tags.find_feature_faces(&all_tags, other);
        if tagged.is_empty() {
            continue;
        }
        if tagged.len() == count {
            swallowed = true;
        } else {
            m.modified_features.push(other);
        }
    }
    if swallowed || f.base().feature_type != t {
        return !delete_faces_with_checking(body, faces);
    }
    let map = find_feature_source_faces(body, m, f.base());
    m.modified_features.push(f.base().id);
    let own = f.base().faces.clone();
    if !delete_faces(body, &own) {
        protect(body, m, &own);
    }
    f.base_mut().reset_face_map(&map);
    put_feature_attributes(&mut m.tags, &f);
    false
}

/// `processExistingFeatures`: re-recognises every feature recorded on the
/// targeted faces, or on the whole working copy when no face is targeted: first
/// the feature tags' ids, then the pattern ids, each in ascending order, leaving
/// out filtered ids.
pub fn process_existing_features(body: &mut dyn RecognitionBody, m: &mut FrFeatureManager) {
    let faces = if m.target_faces.is_empty() {
        body.body_faces()
    } else {
        get_target_faces(body, m)
    };
    let mut feature_ids = std::collections::BTreeSet::new();
    let mut pattern_ids = std::collections::BTreeSet::new();
    for f in faces {
        let tag = body.face_tag(f);
        let fid = m.copy_tags.get_form_feature_id(tag);
        if fid != -1 && !m.filter_features.contains(&fid) {
            feature_ids.insert(fid);
        }
        for pid in m.copy_tags.get_pattern_ids(tag) {
            if !m.filter_features.contains(&pid) {
                pattern_ids.insert(pid);
            }
        }
    }
    for id in feature_ids {
        process_existing_feature(body, m, id);
    }
    for id in pattern_ids {
        process_existing_feature(body, m, id);
    }
}

/// `getShellsFromInnerToOuter`: the copy's inner shells, then its other shells,
/// each in the body's order.
#[must_use]
pub fn get_shells_from_inner_to_outer(body: &dyn RecognitionBody) -> Vec<usize> {
    let shells = body.shells();
    let (inner, outer): (Vec<usize>, Vec<usize>) =
        shells.into_iter().partition(|&s| body.is_inner_shell(s));
    inner.into_iter().chain(outer).collect()
}

/// `doRecognition`: recognises the targeted features on the working copy. The
/// features recorded on the body are re-recognised first; fillets are found by
/// the kernel's fillet finder, only fillets being chained apart when they are
/// the only target. Then shell by shell, inner shells first, the targeted kinds
/// (holes, extrudes, revolves, chamfers) are searched in that order, again
/// while a pass finds more. A run that consumes a one-shell body ends the search
/// and one that changes the shells starts again from the first shell; otherwise
/// a finished shell is deleted when the body has more than one shell and is
/// manifold. Last, patterns are searched, features combined, and the list
/// reversed.
pub fn do_recognition(
    body: &mut dyn RecognitionBody,
    m: &mut FrFeatureManager,
    fillets: &mut dyn KernelFilletFinder,
) -> bool {
    const FILLET: i32 = flags::FILLET as i32;
    const CHAMFER: i32 = flags::CHAMFER as i32;
    set_selective_fr(false);
    process_existing_features(body, m);
    if USE_KERNEL_FILLET_FINDER && m.is_in_target_features_map(FILLET) {
        let mode = if m.target_feature_types.len() == 1 {
            2
        } else {
            0
        };
        let mut found = FilletsByKernel::new();
        found.run(fillets, body, m, mode);
        m.features
            .extend(found.features.into_iter().map(FoundFeature::Fillet));
    }
    m.shells = get_shells_from_inner_to_outer(body);
    'shells: while let Some(&shell) = m.shells.first() {
        let mut count = m.features.len();
        loop {
            let mut result = RecognitionResult::Done;
            let order = [FILLET, types::HOLE, types::EXTRUDE, types::REVOLVE, CHAMFER];
            for t in order {
                if t == FILLET && USE_KERNEL_FILLET_FINDER {
                    continue;
                }
                if m.is_in_target_features_map(t) {
                    result = recognize_feature(body, m, shell, t);
                    if result != RecognitionResult::Done {
                        break;
                    }
                }
            }
            match result {
                RecognitionResult::BodyConsumed => break 'shells,
                RecognitionResult::ShellChanged => {
                    m.shells = get_shells_from_inner_to_outer(body);
                    continue 'shells;
                }
                RecognitionResult::Done => {}
            }
            let now = m.features.len();
            if count < now {
                count = now;
            } else {
                break;
            }
        }
        if m.shells.len() < 2 || body.is_non_manifold() {
            break;
        }
        let faces = body.shell_faces(shell);
        body.delete_faces(&faces);
        m.shells = get_shells_from_inner_to_outer(body);
    }
    body.delete_body();
    let targets: Vec<i32> = m.target_feature_types.iter().copied().collect();
    crate::feature_pattern_finder::search_patterns(body.source_kernel(), &targets, &mut m.features);
    combine_features(body.source_kernel(), m);
    m.features.reverse();
    true
}

/// Drops `tag` from the targeted faces.
fn untarget(m: &mut FrFeatureManager, tag: usize) {
    m.target_faces.retain(|&t| t != tag);
}

/// `doRecognition` of `faces` for one feature type. Fillets are found by the
/// kernel's fillet finder among the faces (chained apart when fillets are the
/// only target) and each found is listed with its faces untargeted; false when
/// there are none. Any other type is searched from the faces' seeds, and each
/// feature found that holds one of the faces is listed on the source body's faces,
/// its faces untargeted and taken off the copy (protected when they cannot go).
/// False when no finder searches the type or the seeds are empty.
pub fn do_recognition_of_faces(
    body: &mut dyn RecognitionBody,
    m: &mut FrFeatureManager,
    fillets: &mut dyn KernelFilletFinder,
    faces: &[usize],
    feature_type: i32,
) -> bool {
    const FILLET: i32 = flags::FILLET as i32;
    if faces.is_empty() {
        return true;
    }
    let search = if feature_type == FILLET {
        if USE_KERNEL_FILLET_FINDER {
            let mut found = FilletsByKernel::new();
            if m.target_feature_types.len() == 1 {
                found.find_in_faces_chained(fillets, body, m, false, faces);
            } else {
                found.find_in_faces(fillets, body, m, faces);
            }
            if found.features.is_empty() {
                return false;
            }
            for f in found.features {
                for &face in &f.base.faces {
                    untarget(m, face);
                }
                m.features.push(FoundFeature::Fillet(f));
            }
            return true;
        }
        let mut chain = Vec::new();
        FeatureFilletFinder::new().gather(body.kernel(), faces, &mut chain);
        if chain.is_empty() {
            return false;
        }
        chain
    } else {
        Vec::new()
    };
    let Some(mut finder) = Finder::for_type(feature_type) else {
        return false;
    };
    let mut search = search;
    if feature_type != FILLET {
        for &face in faces {
            finder.seed(body.kernel(), m, face, &mut search);
        }
        if search.is_empty() {
            return false;
        }
    }
    let mut found = Vec::new();
    let ok = match load(body.kernel(), &search) {
        Some(mut graph) => finder.find(body.kernel(), m, &mut graph, &mut found),
        None => false,
    };
    if ok {
        for mut f in found {
            if !f.base().faces.iter().any(|x| faces.contains(x)) {
                continue;
            }
            let map = find_feature_source_faces(body, m, f.base());
            let own = f.base().faces.clone();
            for &face in &own {
                untarget(m, body.face_tag(face));
            }
            if !delete_faces(body, &own) {
                protect(body, m, &own);
            }
            f.base_mut().reset_face_map(&map);
            m.features.push(f);
        }
    }
    true
}

/// `doRecognitionByFaces`: recognises the targeted kinds on the targeted faces
/// only. The feature list starts empty. When `existing` is set the recorded
/// features are re-recognised first and every face still carrying a feature tag
/// is protected; when `only_targets` is set every face not targeted is
/// protected. Then, while faces stay targeted and a pass finds more, fillets,
/// holes, extrudes, revolves and chamfers are each searched on the faces still
/// targeted. Last, patterns are searched, features combined, and the list
/// reversed.
pub fn do_recognition_by_faces(
    body: &mut dyn RecognitionBody,
    m: &mut FrFeatureManager,
    fillets: &mut dyn KernelFilletFinder,
    existing: bool,
    only_targets: bool,
) -> bool {
    const FILLET: i32 = flags::FILLET as i32;
    const CHAMFER: i32 = flags::CHAMFER as i32;
    set_selective_fr(true);
    m.features.clear();
    if existing || only_targets {
        let targets = if only_targets {
            get_target_faces(body, m)
        } else {
            Vec::new()
        };
        if existing {
            process_existing_features(body, m);
        }
        for f in body.body_faces() {
            let tag = body.face_tag(f);
            let recorded = existing && m.copy_tags.find_feature_attrib_def(tag, -1).is_some();
            if recorded || (only_targets && !targets.contains(&f)) {
                m.non_removed_faces.push(tag);
            }
        }
    }
    let mut targets = get_target_faces(body, m);
    let mut last = None;
    while !targets.is_empty() && last != Some(m.features.len()) {
        last = Some(m.features.len());
        if m.is_in_target_features_map(FILLET) {
            do_recognition_of_faces(body, m, fillets, &targets, FILLET);
        }
        for t in [types::HOLE, types::EXTRUDE, types::REVOLVE, CHAMFER] {
            if m.is_in_target_features_map(t) {
                targets = get_target_faces(body, m);
                do_recognition_of_faces(body, m, fillets, &targets, t);
            }
        }
        targets = get_target_faces(body, m);
    }
    let targets: Vec<i32> = m.target_feature_types.iter().copied().collect();
    crate::feature_pattern_finder::search_patterns(body.source_kernel(), &targets, &mut m.features);
    combine_features(body.source_kernel(), m);
    m.features.reverse();
    true
}

/// `areFeaturesIntersecting`: whether the features' faces share a vertex.
#[must_use]
pub fn are_features_intersecting(
    k: &dyn Kernel,
    a: &crate::fr_feature::FrFeature,
    b: &crate::fr_feature::FrFeature,
) -> bool {
    let mine: Vec<usize> = a.faces.iter().flat_map(|f| k.face_vertices(*f)).collect();
    b.faces
        .iter()
        .any(|f| k.face_vertices(*f).iter().any(|v| mine.contains(v)))
}

/// `mergeFeatures`: adds the faces of `from`, with their roles, to `into`.
pub fn merge_features(
    into: &mut crate::fr_feature::FrFeature,
    from: &crate::fr_feature::FrFeature,
) {
    for (face, role) in &from.face_roles {
        into.add_face(*face, *role);
    }
}

/// Folds each feature selected by `pick` into the first earlier kept one `same`
/// matches and whose faces it does not touch; the folded features leave the list.
fn combine_kind(
    k: &dyn Kernel,
    features: &mut Vec<FoundFeature>,
    pick: impl Fn(&FoundFeature) -> bool,
    same: impl Fn(&FoundFeature, &FoundFeature) -> bool,
    check_touch: bool,
) {
    let mut kept: Vec<usize> = Vec::new();
    let mut dropped: Vec<usize> = Vec::new();
    for i in 0..features.len() {
        if !pick(&features[i]) {
            continue;
        }
        let target = kept.iter().copied().find(|&g| {
            same(&features[g], &features[i])
                && (!check_touch
                    || !are_features_intersecting(k, features[g].base(), features[i].base()))
        });
        match target {
            Some(g) => {
                let from = features[i].base().clone();
                merge_features(features[g].base_mut(), &from);
                dropped.push(i);
            }
            None => kept.push(i),
        }
    }
    for i in dropped.into_iter().rev() {
        features.remove(i);
    }
}

/// `combineFeatures`: for each targeted kind, joins features that are one feature
/// in the model: constant fillets of the same radius, chamfers of the same type
/// and distances (two-distance chamfers either way round), when they do not touch;
/// and simple flat-bottomed holes of one diameter on one axis.
pub fn combine_features(k: &dyn Kernel, m: &mut FrFeatureManager) {
    use crate::feature_hole::hole_types;
    use crate::recognition_geometry::{biparallel, equivalent_double_values, sub};
    let near = equivalent_double_values;
    if m.is_in_target_features_map(flags::FILLET as i32) {
        combine_kind(
            k,
            &mut m.features,
            |f| matches!(f, FoundFeature::Fillet(x) if x.get_fillet_type() == 0),
            |g, f| match (g, f) {
                (FoundFeature::Fillet(g), FoundFeature::Fillet(f)) => {
                    let r = f.get_radius_vec().first().copied().unwrap_or(0.0);
                    g.get_radius_vec().first().is_some_and(|gr| near(*gr, r))
                }
                _ => false,
            },
            true,
        );
    }
    if m.is_in_target_features_map(flags::CHAMFER as i32) {
        combine_kind(
            k,
            &mut m.features,
            |f| matches!(f, FoundFeature::Chamfer(c) if c.chamfer_type == 0 || c.chamfer_type == 2),
            |g, f| match (g, f) {
                (FoundFeature::Chamfer(g), FoundFeature::Chamfer(f)) => {
                    if g.chamfer_type != f.chamfer_type {
                        return false;
                    }
                    if f.chamfer_type == 0 {
                        return near(f.major_dist, g.major_dist);
                    }
                    (near(f.major_dist, g.major_dist) && near(f.minor_dist, g.minor_dist))
                        || (near(f.major_dist, g.minor_dist) && near(f.minor_dist, g.major_dist))
                }
                _ => false,
            },
            true,
        );
    }
    if m.is_in_target_features_map(types::HOLE) {
        combine_kind(
            k,
            &mut m.features,
            |f| {
                matches!(f, FoundFeature::Hole(h)
                    if h.hole_type == hole_types::SIMPLE && h.tip_angle == 0.0)
            },
            |g, f| match (g, f) {
                (FoundFeature::Hole(g), FoundFeature::Hole(f)) => {
                    near(f.diameter, g.diameter)
                        && biparallel(f.direction, g.direction, 1e-6)
                        && biparallel(sub(f.center, g.center), g.direction, 1e-6)
                }
                _ => false,
            },
            false,
        );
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
        fn source_kernel(&self) -> &dyn Kernel {
            &self.k
        }
        fn shells(&self) -> Vec<usize> {
            if self.body_faces().is_empty() {
                Vec::new()
            } else {
                vec![0]
            }
        }
        fn is_inner_shell(&self, _shell: usize) -> bool {
            false
        }
        fn is_non_manifold(&self) -> bool {
            false
        }
        fn delete_body(&mut self) {}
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

    fn hole(face: usize, center: [f64; 3]) -> FoundFeature {
        let mut h = crate::feature_hole::FeatureHole::new();
        h.base.add_face(face, 101);
        h.center = center;
        h.direction = [0.0, 0.0, 1.0];
        h.diameter = 0.5;
        FoundFeature::Hole(h)
    }

    #[test]
    fn simple_holes_on_one_axis_are_combined_into_the_first() {
        let k = TableKernel::default();
        let mut m = FrFeatureManager::default();
        m.add_target_feature_type(types::HOLE);
        m.features = vec![
            hole(1, [0.0, 0.0, 0.0]),
            hole(2, [3.0, 0.0, 0.0]),
            hole(3, [0.0, 0.0, 5.0]),
        ];
        combine_features(&k, &mut m);
        assert_eq!(m.features.len(), 2);
        assert_eq!(m.features[0].base().faces, vec![1, 3]);
        assert_eq!(m.features[1].base().faces, vec![2]);
    }

    #[test]
    fn untargeted_kinds_are_not_combined() {
        let k = TableKernel::default();
        let mut m = FrFeatureManager {
            features: vec![hole(1, [0.0, 0.0, 0.0]), hole(3, [0.0, 0.0, 5.0])],
            ..FrFeatureManager::default()
        };
        combine_features(&k, &mut m);
        assert_eq!(m.features.len(), 2);
    }

    /// The pocket body with `faces` of it recorded as extrude 7.
    fn recorded(faces: &[usize]) -> (Body, FrFeatureManager) {
        let (body, mut m) = setup(false);
        let mut tags = crate::feature_tags::FeatureTags::default();
        for &f in faces {
            tags.create_general_feature_attrib(f, 7, types::EXTRUDE, 0, 6);
        }
        let source: Vec<usize> = body.faces.clone();
        m.initialize(&source, tags);
        (body, m)
    }

    #[test]
    fn a_recorded_feature_found_again_unchanged_is_only_taken_off() {
        let (mut body, mut m) = recorded(&[1, 2, 3, 4, 5]);
        process_existing_features(&mut body, &mut m);
        let mut gone = body.deleted.clone();
        gone.sort_unstable();
        assert_eq!(gone, vec![1, 2, 3, 4, 5]);
        assert!(m.modified_features.is_empty());
        assert!(m.features.is_empty());
        assert_eq!(m.tags.get_form_feature_id(1), 7);
    }

    #[test]
    fn a_recorded_feature_found_again_with_more_faces_is_tagged_afresh_as_modified() {
        let (mut body, mut m) = recorded(&[1, 2, 3, 4]);
        process_existing_features(&mut body, &mut m);
        let new_id = m.tags.get_form_feature_id(5);
        assert_ne!(new_id, -1);
        assert_ne!(new_id, 7);
        for f in 1..=5 {
            assert_eq!(m.tags.get_form_feature_id(f), new_id);
        }
        assert_eq!(m.modified_features, vec![-1, new_id]);
        let mut gone = body.deleted.clone();
        gone.sort_unstable();
        assert_eq!(gone, vec![1, 2, 3, 4, 5]);
    }

    #[test]
    fn a_weak_or_filtered_feature_is_not_searched_again() {
        let (mut body, mut m) = recorded(&[1, 2, 3, 4]);
        m.add_weak_feature_id(7);
        process_existing_features(&mut body, &mut m);
        let mut gone = body.deleted.clone();
        gone.sort_unstable();
        assert_eq!(gone, vec![1, 2, 3, 4]);
        assert!(m.modified_features.is_empty());

        let (mut body, mut m) = recorded(&[1, 2, 3, 4]);
        m.add_filter_feature(7);
        process_existing_features(&mut body, &mut m);
        assert!(body.deleted.is_empty());
    }

    /// A kernel fillet finder reporting `data` once, then nothing.
    struct Fillets {
        data: Vec<crate::kernel_fillet_finder::FilletFeatureData>,
        protect: Vec<usize>,
        convexity: Vec<(usize, i32)>,
    }

    impl KernelFilletFinder for Fillets {
        fn find_features(
            &mut self,
            _faces: &[usize],
            non_removed: &mut Vec<usize>,
            out: &mut Vec<crate::kernel_fillet_finder::FilletFeatureData>,
        ) {
            non_removed.append(&mut self.protect);
            out.append(&mut self.data);
        }
        fn find_features_remove_for_chained_network(
            &mut self,
            _remove: bool,
            faces: &[usize],
            non_removed: &mut Vec<usize>,
            out: &mut Vec<crate::kernel_fillet_finder::FilletFeatureData>,
        ) {
            self.find_features(faces, non_removed, out);
        }
        fn reblend_face_convexity(&self, face: usize) -> i32 {
            self.convexity
                .iter()
                .find(|(f, _)| *f == face)
                .map_or(0, |c| c.1)
        }
    }

    fn kernel_fillet(
        faces: Vec<usize>,
        support: Vec<usize>,
    ) -> crate::kernel_fillet_finder::FilletFeatureData {
        crate::kernel_fillet_finder::FilletFeatureData {
            faces,
            support_faces: support,
            is_constant: true,
            radius: 0.5,
        }
    }

    #[test]
    fn kernel_fillets_take_support_faces_of_their_convexity_once_in_mode_two() {
        let (body, mut m) = setup(false);
        let mut finder = Fillets {
            data: vec![
                kernel_fillet(vec![2], vec![3, 4]),
                kernel_fillet(vec![5], vec![3]),
            ],
            protect: vec![9],
            convexity: vec![(2, 1), (3, 1), (4, 2), (5, 1)],
        };
        let mut found = FilletsByKernel::new();
        found.run(&mut finder, &body, &mut m, 2);
        assert_eq!(found.features.len(), 2);
        assert_eq!(found.features[0].base.faces, vec![2, 3]);
        assert_eq!(found.features[0].get_radius_vec(), vec![0.5]);
        assert_eq!(found.features[1].base.faces, vec![5]);
        assert_eq!(m.non_removed_faces, vec![9]);

        let mut finder = Fillets {
            data: vec![
                kernel_fillet(vec![2], vec![3]),
                kernel_fillet(vec![5], vec![3]),
            ],
            protect: Vec::new(),
            convexity: vec![(2, 1), (3, 1), (5, 1)],
        };
        let mut found = FilletsByKernel::new();
        found.run(&mut finder, &body, &mut m, 0);
        assert_eq!(found.features[1].base.faces, vec![3, 5]);
    }

    #[test]
    fn a_recognition_run_finds_kernel_fillets_and_the_pocket_and_lists_them_last_first() {
        let (mut body, mut m) = setup(false);
        let faces = body.faces.clone();
        m.initialize(&faces, crate::feature_tags::FeatureTags::default());
        let mut finder = Fillets {
            data: vec![kernel_fillet(vec![0], Vec::new())],
            protect: vec![0],
            convexity: Vec::new(),
        };
        assert!(do_recognition(&mut body, &mut m, &mut finder));
        assert_eq!(m.features.len(), 2);
        assert!(matches!(m.features[0], FoundFeature::Extrude(_)));
        assert_eq!(m.features[0].base().faces, vec![1, 2, 3, 4, 5]);
        assert!(matches!(m.features[1], FoundFeature::Fillet(_)));
    }

    #[test]
    fn recognition_by_faces_finds_the_pocket_on_its_faces_and_protects_the_rest() {
        let (mut body, mut m) = setup(false);
        m.add_target_feature_type(types::EXTRUDE);
        for f in 1..=5 {
            m.add_target_face(f);
        }
        let mut finder = Fillets {
            data: Vec::new(),
            protect: Vec::new(),
            convexity: Vec::new(),
        };
        assert!(do_recognition_by_faces(
            &mut body,
            &mut m,
            &mut finder,
            false,
            true
        ));
        assert_eq!(m.non_removed_faces, vec![0]);
        assert_eq!(m.features.len(), 1);
        assert_eq!(m.features[0].base().faces, vec![1, 2, 3, 4, 5]);
        assert!(m.target_faces.is_empty());
        let mut gone = body.deleted.clone();
        gone.sort_unstable();
        assert_eq!(gone, vec![1, 2, 3, 4, 5]);
    }

    #[test]
    fn recognition_of_faces_needs_faces_a_finder_and_a_found_fillet() {
        let (mut body, mut m) = setup(false);
        let mut finder = Fillets {
            data: Vec::new(),
            protect: Vec::new(),
            convexity: Vec::new(),
        };
        assert!(do_recognition_of_faces(
            &mut body,
            &mut m,
            &mut finder,
            &[],
            types::EXTRUDE
        ));
        assert!(!do_recognition_of_faces(
            &mut body,
            &mut m,
            &mut finder,
            &[1],
            types::SWEEP
        ));
        assert!(!do_recognition_of_faces(
            &mut body,
            &mut m,
            &mut finder,
            &[1],
            flags::FILLET as i32
        ));
        m.add_target_face(1);
        assert!(do_recognition_of_faces(
            &mut body,
            &mut m,
            &mut finder,
            &[1],
            types::EXTRUDE
        ));
        assert_eq!(m.features.len(), 1);
        assert!(m.target_faces.is_empty());
    }
}

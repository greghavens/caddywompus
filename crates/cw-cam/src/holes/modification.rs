//! The staged edits of the Hole Manager (`HoleGroupsModification` and its kinds): each names
//! the group it changes by a hole signature and an instance number (the how-many-th group whose
//! first hole that signature matches), so the edits can be stored and replayed after the holes
//! are recognised again. Each edit keeps, per group and hole, the signature the hole had before
//! any segment was removed or the holes were turned round, so the change can be undone.

use cw_math::Vector3;

use super::group_signature::HoleGroupSignature;
use super::hole_group::{GroupHole, HoleGroup};
use super::hole_signature::{HoleMatchingOptions, HoleSignature};
use super::pmi::BadOptionalAccess;
use super::segment::{TemplateError, stoi};
use crate::additive::fea::format_f;
use crate::xml::Element;

/// The holes each group had before its segments were removed or its holes turned round: one
/// list per group, one entry per hole, none while the hole is unchanged.
pub type OriginalSignatures = Vec<Vec<Option<GroupHole>>>;

/// The kind of an edit (`HoleGroupsModification::ModificationType`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ModificationType {
    SplitHoleGroups = 0,
    SplitByOrientation = 1,
    MergeHoleGroups = 2,
    RemoveTopSegment = 3,
    RemoveBottomSegment = 4,
    RestoreRemovedSegments = 5,
    ReverseHoles = 6,
}

impl ModificationType {
    /// `modificationTypeToWString`.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::SplitHoleGroups => "SplitHoleGroups",
            Self::SplitByOrientation => "SplitByOrientation",
            Self::MergeHoleGroups => "MergeHoleGroups",
            Self::RemoveTopSegment => "RemoveTopSegment",
            Self::RemoveBottomSegment => "RemoveBottomSegment",
            Self::RestoreRemovedSegments => "RestoreRemovedSegments",
            Self::ReverseHoles => "ReverseHoles",
        }
    }

    /// `wstringToModificationType` (exact, case-sensitive).
    #[must_use]
    pub fn from_name(s: &str) -> Option<Self> {
        [
            Self::SplitHoleGroups,
            Self::SplitByOrientation,
            Self::MergeHoleGroups,
            Self::RemoveTopSegment,
            Self::RemoveBottomSegment,
            Self::RestoreRemovedSegments,
            Self::ReverseHoles,
        ]
        .into_iter()
        .find(|t| t.as_str() == s)
    }
}

/// A hole picked for a split: where its top is and which way it points.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SplitHole {
    pub top: Vector3,
    pub normal: Vector3,
}

/// What an edit does, with its own data.
#[derive(Debug, Clone, PartialEq)]
pub enum ModificationKind {
    /// The picked holes move to a group of their own.
    Split(Vec<SplitHole>),
    /// One group per hole direction.
    SplitByOrientation,
    /// The instances of the other groups merged into this one, ascending.
    Merge(Vec<u64>),
    RemoveTopSegment,
    RemoveBottomSegment,
    RestoreRemovedSegments,
    ReverseHoles,
}

/// Why a stored edit could not be read.
#[derive(Debug, Clone, PartialEq)]
pub enum ModificationError {
    /// The element is not a complete edit of its kind.
    Invalid,
    /// The hole signature could not be read.
    Signature(TemplateError),
    /// A number the standard conversions refuse.
    Number(String),
}

impl From<TemplateError> for ModificationError {
    fn from(e: TemplateError) -> Self {
        match e {
            TemplateError::Number(s) => Self::Number(s),
            e => Self::Signature(e),
        }
    }
}

/// A staged edit of the hole groups (`HoleGroupsModification`).
#[derive(Debug, Clone, PartialEq)]
pub struct HoleGroupsModification {
    /// The first hole of the group the edit applies to, without source geometry.
    pub signature: HoleSignature,
    /// Which of the groups that signature matches.
    pub instance: u64,
    pub kind: ModificationKind,
}

/// The options edits match groups with: colours and the split-face warnings count, value
/// against value.
fn edit_matching_options() -> HoleMatchingOptions {
    HoleMatchingOptions {
        color: true,
        symmetric: true,
        check_split_face: true,
        ..HoleMatchingOptions::default()
    }
}

/// Whether `sig` matches the first hole of `group` (an empty group never matches).
fn matches_group(sig: &HoleSignature, group: &HoleGroup) -> Result<bool, BadOptionalAccess> {
    if group.is_empty() {
        return Ok(false);
    }
    HoleSignature::matches_view(sig, group.front(), &edit_matching_options())
}

/// `createDefaultOriginalSignatures`: no hole of any group changed.
#[must_use]
pub fn default_original_signatures(groups: &[HoleGroup]) -> OriginalSignatures {
    groups.iter().map(|g| vec![None; g.len()]).collect()
}

/// `getGroupInstances`: for each group index (ascending), how many non-empty groups before it
/// have a first hole that `sig` matches.
pub fn group_instances(
    sig: &HoleSignature,
    groups: &[HoleGroup],
    indices: &[usize],
) -> Result<Vec<u64>, BadOptionalAccess> {
    let mut out = Vec::with_capacity(indices.len());
    let (mut j, mut count) = (0usize, 0u64);
    for &idx in indices {
        while j < idx {
            if matches_group(sig, &groups[j])? {
                count += 1;
            }
            j += 1;
        }
        out.push(count);
    }
    Ok(out)
}

/// `Vector3D::isEqual`: the distance below the tolerance.
fn vec_is_equal(a: Vector3, b: Vector3, t: f64) -> bool {
    let d = (a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2);
    d < t * t
}

/// `Vector3D::approximatelyEqual`: each coordinate within the tolerance.
fn vec_approx_equal(a: Vector3, b: Vector3, t: f64) -> bool {
    (a.x - b.x).abs() < t && (a.y - b.y).abs() < t && (a.z - b.z).abs() < t
}

impl HoleGroupsModification {
    /// An edit of the group whose first hole is `signature`, the `instance`-th such group;
    /// the signature's source geometry is dropped.
    #[must_use]
    pub fn new(mut signature: HoleSignature, instance: u64, kind: ModificationKind) -> Self {
        signature.remove_source_geometry();
        Self {
            signature,
            instance,
            kind,
        }
    }

    /// `getType`.
    #[must_use]
    pub fn modification_type(&self) -> ModificationType {
        match self.kind {
            ModificationKind::Split(_) => ModificationType::SplitHoleGroups,
            ModificationKind::SplitByOrientation => ModificationType::SplitByOrientation,
            ModificationKind::Merge(_) => ModificationType::MergeHoleGroups,
            ModificationKind::RemoveTopSegment => ModificationType::RemoveTopSegment,
            ModificationKind::RemoveBottomSegment => ModificationType::RemoveBottomSegment,
            ModificationKind::RestoreRemovedSegments => ModificationType::RestoreRemovedSegments,
            ModificationKind::ReverseHoles => ModificationType::ReverseHoles,
        }
    }

    /// `isEqual`: the same kind, instance and signature; merges also the same instances,
    /// splits the same holes (each coordinate within 1e-9).
    pub fn is_equal(&self, o: &Self) -> Result<bool, BadOptionalAccess> {
        if self.modification_type() != o.modification_type() || self.instance != o.instance {
            return Ok(false);
        }
        if !self.signature.is_equal(&o.signature)? {
            return Ok(false);
        }
        Ok(match (&self.kind, &o.kind) {
            (ModificationKind::Merge(a), ModificationKind::Merge(b)) => a == b,
            (ModificationKind::Split(a), ModificationKind::Split(b)) => {
                a.len() == b.len()
                    && a.iter().zip(b).all(|(p, q)| {
                        vec_approx_equal(p.top, q.top, 1e-9)
                            && vec_approx_equal(p.normal, q.normal, 1e-9)
                    })
            }
            _ => true,
        })
    }

    /// `getGroupsToApplyModificationTo`: the index of the group each instance names, or -1.
    pub fn groups_to_apply_to(
        &self,
        groups: &[HoleGroup],
        instances: &[u64],
    ) -> Result<Vec<i32>, BadOptionalAccess> {
        let mut out = vec![-1; instances.len()];
        let Some(&max) = instances.iter().max() else {
            return Ok(out);
        };
        let mut found: Vec<usize> = Vec::new();
        for (j, g) in groups.iter().enumerate() {
            if (found.len() as u64) > max {
                break;
            }
            if matches_group(&self.signature, g)? {
                found.push(j);
            }
        }
        for (k, &inst) in instances.iter().enumerate() {
            if let Some(&j) = usize::try_from(inst).ok().and_then(|i| found.get(i)) {
                out[k] = i32::try_from(j).unwrap_or(-1);
            }
        }
        Ok(out)
    }

    /// `getGroupToApplyModificationTo`: the group this edit names, or -1.
    pub fn group_to_apply_to(&self, groups: &[HoleGroup]) -> Result<i32, BadOptionalAccess> {
        Ok(self.groups_to_apply_to(groups, &[self.instance])?[0])
    }

    /// `applyModification`: applies the edit to `groups`, keeping `originals` in step. False
    /// when the named groups are not there or the edit changes nothing.
    pub fn apply(
        &self,
        groups: &mut Vec<HoleGroup>,
        originals: &mut OriginalSignatures,
    ) -> Result<bool, BadOptionalAccess> {
        match &self.kind {
            ModificationKind::Merge(others) => self.apply_merge(others, groups, originals),
            ModificationKind::Split(holes) => self.apply_split(holes, groups, originals),
            ModificationKind::SplitByOrientation => {
                self.apply_split_by_orientation(groups, originals)
            }
            ModificationKind::RemoveTopSegment
            | ModificationKind::RemoveBottomSegment
            | ModificationKind::ReverseHoles => {
                let Some(t) = self.target(groups, originals)? else {
                    return Ok(false);
                };
                let group = &mut groups[t];
                for (i, h) in group.holes.iter().enumerate() {
                    if originals[t][i].is_none() {
                        originals[t][i] = Some(h.clone());
                    }
                }
                match self.kind {
                    ModificationKind::RemoveTopSegment => group.delete_segment(true, true),
                    ModificationKind::RemoveBottomSegment => group.delete_segment(false, true),
                    _ => {
                        group.reverse_holes();
                        group.standardize_current_direction();
                    }
                }
                Ok(true)
            }
            ModificationKind::RestoreRemovedSegments => {
                let Some(t) = self.target(groups, originals)? else {
                    return Ok(false);
                };
                let Some(Some(_)) = originals[t].first() else {
                    return Ok(false);
                };
                let restored: Vec<GroupHole> = std::mem::take(&mut originals[t])
                    .into_iter()
                    .flatten()
                    .collect();
                groups[t].restore_holes(restored, true);
                originals[t] = vec![None; groups[t].len()];
                Ok(true)
            }
        }
    }

    /// The group this edit names, when it and its original list exist.
    fn target(
        &self,
        groups: &[HoleGroup],
        originals: &OriginalSignatures,
    ) -> Result<Option<usize>, BadOptionalAccess> {
        let t = self.group_to_apply_to(groups)?;
        Ok(usize::try_from(t)
            .ok()
            .filter(|&t| t < groups.len() && t < originals.len()))
    }

    fn apply_merge(
        &self,
        others: &[u64],
        groups: &mut Vec<HoleGroup>,
        originals: &mut OriginalSignatures,
    ) -> Result<bool, BadOptionalAccess> {
        let mut instances = vec![self.instance];
        instances.extend_from_slice(others);
        let idx = self.groups_to_apply_to(groups, &instances)?;
        if idx.iter().any(|&i| i < 0) {
            return Ok(false);
        }
        let idx: Vec<usize> = idx.into_iter().map(|i| i as usize).collect();
        let (first, rest) = (idx[0], &idx[1..]);
        let other_groups: Vec<&HoleGroup> = rest.iter().map(|&i| &groups[i]).collect();
        let (merged, sources) = HoleGroup::merge_groups_with_sources(&groups[first], &other_groups);
        let merged_originals: Vec<Option<GroupHole>> = sources
            .iter()
            .map(|&(g, i)| {
                let gi = if g == 0 { first } else { rest[g - 1] };
                originals[gi][i].take()
            })
            .collect();
        groups[first] = merged;
        originals[first] = merged_originals;
        for &g in rest.iter().rev() {
            groups.remove(g);
            originals.remove(g);
        }
        Ok(true)
    }

    fn apply_split(
        &self,
        picked: &[SplitHole],
        groups: &mut Vec<HoleGroup>,
        originals: &mut OriginalSignatures,
    ) -> Result<bool, BadOptionalAccess> {
        let Some(t) = self.target(groups, originals)? else {
            return Ok(false);
        };
        let group = &groups[t];
        let indices: std::collections::BTreeSet<usize> = group
            .holes
            .iter()
            .enumerate()
            .filter(|(_, h)| {
                picked.iter().any(|p| {
                    vec_is_equal(h.signature.top, p.top, 1e-5)
                        && vec_is_equal(h.signature.normal, p.normal, 1e-5)
                })
            })
            .map(|(i, _)| i)
            .collect();
        if indices.is_empty() || indices.len() == group.len() {
            return Ok(false);
        }
        let (rest, split) = group.split_group(&indices);
        let mut old = std::mem::take(&mut originals[t]);
        let mut rest_orig = Vec::new();
        let mut split_orig = Vec::new();
        for (i, o) in old.iter_mut().enumerate() {
            if indices.contains(&i) {
                split_orig.push(o.take());
            } else {
                rest_orig.push(o.take());
            }
        }
        groups[t] = rest;
        groups.insert(t + 1, split);
        originals[t] = rest_orig;
        originals.insert(t + 1, split_orig);
        Ok(true)
    }

    fn apply_split_by_orientation(
        &self,
        groups: &mut Vec<HoleGroup>,
        originals: &mut OriginalSignatures,
    ) -> Result<bool, BadOptionalAccess> {
        let Some(t) = self.target(groups, originals)? else {
            return Ok(false);
        };
        if groups[t].orientation_count(&std::collections::BTreeSet::new()) <= 1 {
            return Ok(false);
        }
        let parts = groups[t].split_by_orientation();
        let mut old = std::mem::take(&mut originals[t]);
        let mut new_groups = Vec::new();
        let mut new_orig = Vec::new();
        for (g, idx) in parts {
            new_orig.push(
                idx.iter()
                    .map(|&i| old.get_mut(i).and_then(Option::take))
                    .collect::<Vec<_>>(),
            );
            new_groups.push(g);
        }
        groups.remove(t);
        originals.remove(t);
        for (k, (g, o)) in new_groups.into_iter().zip(new_orig).enumerate() {
            groups.insert(t + k, g);
            originals.insert(t + k, o);
        }
        Ok(true)
    }

    /// `getAsXmlFragment`: a `Modification` element with the kind and instance, the signature,
    /// and the merge instances or the split holes.
    pub fn to_xml(&self) -> Result<Element, BadOptionalAccess> {
        let mut e = Element::new("Modification")
            .attr("type", self.modification_type().as_str())
            .attr("instance", self.instance.to_string())
            .child(self.signature.to_xml()?);
        match &self.kind {
            ModificationKind::Merge(others) => {
                let mut m = Element::new("mergeInstances");
                for i in others {
                    m = m.child(Element::new("mergeGroup").attr("instance", i.to_string()));
                }
                e = e.child(m);
            }
            ModificationKind::Split(holes) => {
                let point = |name: &str, v: Vector3| {
                    Element::new(name)
                        .attr("x", format_f(v.x))
                        .attr("y", format_f(v.y))
                        .attr("z", format_f(v.z))
                };
                let mut s = Element::new("holesToSplit");
                for h in holes {
                    s = s.child(
                        Element::new("hole")
                            .child(point("top", h.top))
                            .child(point("normal", h.normal)),
                    );
                }
                e = e.child(s);
            }
            _ => {}
        }
        Ok(e)
    }

    /// `createFromXmlFragment`: none when the element lacks `type` or `instance`, names an
    /// unknown kind, or is a split by orientation (which is not stored).
    pub fn from_xml(e: &Element) -> Result<Option<Self>, ModificationError> {
        let (Some(t), Some(_)) = (e.get("type"), e.get("instance")) else {
            return Ok(None);
        };
        let t = match ModificationType::from_name(t) {
            None | Some(ModificationType::SplitByOrientation) => return Ok(None),
            Some(t) => t,
        };
        let (signature, instance) = read_base(e)?;
        let kind = match t {
            ModificationType::SplitHoleGroups => ModificationKind::Split(read_split_holes(e)?),
            ModificationType::MergeHoleGroups => ModificationKind::Merge(read_merge_instances(e)?),
            ModificationType::RemoveTopSegment => ModificationKind::RemoveTopSegment,
            ModificationType::RemoveBottomSegment => ModificationKind::RemoveBottomSegment,
            ModificationType::RestoreRemovedSegments => ModificationKind::RestoreRemovedSegments,
            ModificationType::ReverseHoles => ModificationKind::ReverseHoles,
            ModificationType::SplitByOrientation => return Ok(None),
        };
        Ok(Some(Self {
            signature,
            instance,
            kind,
        }))
    }
}

/// The signature (the last `holeSignature` child, which must be valid) and the instance (not
/// negative).
fn read_base(e: &Element) -> Result<(HoleSignature, u64), ModificationError> {
    let mut signature = None;
    for c in e.children.iter().filter(|c| c.name == "holeSignature") {
        signature = Some(HoleSignature::from_xml(c)?);
    }
    let signature = signature
        .filter(HoleSignature::is_valid)
        .ok_or(ModificationError::Invalid)?;
    let instance = stoi(e.get("instance").unwrap_or(""))?;
    let instance = u64::try_from(instance).map_err(|_| ModificationError::Invalid)?;
    Ok((signature, instance))
}

/// The `mergeGroup` instances under every `mergeInstances` child, sorted; there must be one.
fn read_merge_instances(e: &Element) -> Result<Vec<u64>, ModificationError> {
    let mut out = Vec::new();
    for m in e.children.iter().filter(|c| c.name == "mergeInstances") {
        for g in m.children.iter().filter(|c| c.name == "mergeGroup") {
            if let Some(v) = g.get("instance") {
                let v = stoi(v)?;
                out.push(u64::try_from(v).map_err(|_| ModificationError::Invalid)?);
            }
        }
    }
    out.sort_unstable();
    if out.is_empty() {
        return Err(ModificationError::Invalid);
    }
    Ok(out)
}

/// The holes under each `holesToSplit` child: a hole counts when it has both a `top` and a
/// `normal`; a `holesToSplit` with none is refused.
fn read_split_holes(e: &Element) -> Result<Vec<SplitHole>, ModificationError> {
    let mut out = Vec::new();
    for s in e.children.iter().filter(|c| c.name == "holesToSplit") {
        for h in s.children.iter().filter(|c| c.name == "hole") {
            let (mut top, mut normal) = (None, None);
            for c in &h.children {
                if c.name == "top" {
                    top = Some(read_point(c)?);
                } else if c.name == "normal" {
                    normal = Some(read_point(c)?);
                }
            }
            if let (Some(top), Some(normal)) = (top, normal) {
                out.push(SplitHole { top, normal });
            }
        }
        if out.is_empty() {
            return Err(ModificationError::Invalid);
        }
    }
    Ok(out)
}

/// `x`, `y` and `z`, each required, read with `stod`.
fn read_point(e: &Element) -> Result<Vector3, ModificationError> {
    let mut v = [0.0; 3];
    for (i, k) in ["x", "y", "z"].iter().enumerate() {
        let t = e.get(k).ok_or(ModificationError::Invalid)?;
        v[i] = super::dimension::stod(t).map_err(|err| match err {
            super::dimension::NumberError::Invalid(_) => {
                ModificationError::Number("invalid stod argument".into())
            }
            super::dimension::NumberError::OutOfRange(_) => {
                ModificationError::Number("stod argument out of range".into())
            }
        })?;
    }
    Ok(Vector3::new(v[0], v[1], v[2]))
}

/// The signature edits store for a group: its first hole's, as a plain signature.
#[must_use]
pub fn group_signature_of(front: &HoleGroupSignature) -> HoleSignature {
    front.signature.clone()
}

#[cfg(test)]
pub(crate) mod tests {
    use super::super::group_signature::NoDesign;
    use super::super::recognition::{Hole, RadialChange, Segment, SegmentKind};
    use super::*;

    /// A through bore of the given radius at `x`, pointing along `normal`.
    pub(crate) fn bore(radius: f64, x: f64, normal: [f64; 3], id: u32) -> GroupHole {
        let s = Segment {
            kind: SegmentKind::Cylinder,
            faces: vec![1],
            top_radius: radius,
            bottom_radius: radius,
            top_point: [x, 0.0, 0.0],
            bottom_point: [x - 10.0 * normal[0], -10.0 * normal[1], -10.0 * normal[2]],
            flat_normal: normal,
            torus: None,
            radial_change: RadialChange::Constant,
            id: 0,
            codes: Vec::new(),
            split: false,
            boss: false,
            ends: (1, 1),
        };
        let h = Hole {
            body: 0,
            segments: vec![s],
            top: [x, 0.0, 0.0],
            normal,
            hole_type: 1,
            codes: Vec::new(),
            partial: false,
        };
        GroupHole {
            signature: HoleGroupSignature::from_recognised(&h, &NoDesign, None),
            id,
        }
    }

    pub(crate) fn group(holes: Vec<GroupHole>, name: &str) -> HoleGroup {
        let mut it = holes.into_iter();
        let mut g = HoleGroup::new(it.next().unwrap(), name);
        g.holes.extend(it);
        g
    }

    #[test]
    fn type_names_round_trip_and_split_by_orientation_is_not_stored() {
        for t in [
            ModificationType::SplitHoleGroups,
            ModificationType::MergeHoleGroups,
            ModificationType::ReverseHoles,
        ] {
            assert_eq!(ModificationType::from_name(t.as_str()), Some(t));
        }
        assert_eq!(ModificationType::from_name("reverseholes"), None);
        let sig = bore(3.0, 0.0, [0.0, 0.0, 1.0], 1).signature.signature;
        let m = HoleGroupsModification::new(sig, 0, ModificationKind::SplitByOrientation);
        let e = m.to_xml().unwrap();
        assert_eq!(e.get("type"), Some("SplitByOrientation"));
        assert_eq!(HoleGroupsModification::from_xml(&e).unwrap(), None);
        let no_instance = Element::new("Modification").attr("type", "ReverseHoles");
        assert_eq!(
            HoleGroupsModification::from_xml(&no_instance).unwrap(),
            None
        );
    }

    #[test]
    fn merge_and_split_edits_round_trip_through_xml() {
        let sig = bore(3.0, 0.0, [0.0, 0.0, 1.0], 1).signature.signature;
        let merge =
            HoleGroupsModification::new(sig.clone(), 2, ModificationKind::Merge(vec![0, 4]));
        let e = merge.to_xml().unwrap();
        assert_eq!(e.get("instance"), Some("2"));
        let back = HoleGroupsModification::from_xml(&e).unwrap().unwrap();
        assert!(back.is_equal(&merge).unwrap());
        let split = HoleGroupsModification::new(
            sig,
            0,
            ModificationKind::Split(vec![SplitHole {
                top: Vector3::new(1.5, 0.0, 0.0),
                normal: Vector3::new(0.0, 0.0, 1.0),
            }]),
        );
        let e = split.to_xml().unwrap();
        let top = e
            .find("holesToSplit")
            .unwrap()
            .find("hole")
            .unwrap()
            .find("top")
            .unwrap();
        assert_eq!(top.get("x"), Some("1.500000"));
        let back = HoleGroupsModification::from_xml(&e).unwrap().unwrap();
        assert!(back.is_equal(&split).unwrap());
        assert!(!back.is_equal(&merge).unwrap());
    }

    #[test]
    fn a_merge_without_instances_or_a_negative_instance_is_refused() {
        let sig = bore(3.0, 0.0, [0.0, 0.0, 1.0], 1).signature.signature;
        let mut e = HoleGroupsModification::new(sig, 0, ModificationKind::Merge(vec![1]))
            .to_xml()
            .unwrap();
        e.children.retain(|c| c.name != "mergeInstances");
        assert_eq!(
            HoleGroupsModification::from_xml(&e),
            Err(ModificationError::Invalid)
        );
        e.set_attr("type", "ReverseHoles");
        e.set_attr("instance", "-1");
        assert_eq!(
            HoleGroupsModification::from_xml(&e),
            Err(ModificationError::Invalid)
        );
    }

    #[test]
    fn instances_count_matching_groups_before_each_index() {
        let small = |x, id| bore(3.0, x, [0.0, 0.0, 1.0], id);
        let groups = vec![
            group(vec![small(0.0, 1)], "1"),
            group(vec![bore(5.0, 0.0, [0.0, 0.0, 1.0], 2)], "2"),
            group(vec![small(20.0, 3)], "3"),
            group(vec![small(30.0, 4)], "4"),
        ];
        let sig = groups[0].front().signature.clone();
        assert_eq!(
            group_instances(&sig, &groups, &[0, 2, 3]).unwrap(),
            vec![0, 1, 2]
        );
        let m = HoleGroupsModification::new(sig, 0, ModificationKind::Merge(vec![1, 2]));
        assert_eq!(
            m.groups_to_apply_to(&groups, &[0, 1, 2, 3]).unwrap(),
            vec![0, 2, 3, -1]
        );
    }

    #[test]
    fn merge_moves_the_holes_and_their_originals_into_the_first_group() {
        let small = |x, id| bore(3.0, x, [0.0, 0.0, 1.0], id);
        let mut groups = vec![
            group(vec![small(5.0, 1)], "1.1"),
            group(vec![small(0.0, 2)], "1.2"),
        ];
        let mut originals = default_original_signatures(&groups);
        originals[1][0] = Some(small(0.0, 9));
        let sig = groups[0].front().signature.clone();
        let m = HoleGroupsModification::new(sig, 0, ModificationKind::Merge(vec![1]));
        assert!(m.apply(&mut groups, &mut originals).unwrap());
        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].name, "1");
        // Ordered by position: the hole at x = 0 first, and its original with it.
        assert_eq!(
            groups[0].holes.iter().map(|h| h.id).collect::<Vec<_>>(),
            vec![2, 1]
        );
        assert_eq!(
            originals[0]
                .iter()
                .map(|o| o.as_ref().map(|h| h.id))
                .collect::<Vec<_>>(),
            vec![Some(9), None]
        );
        let missing = HoleGroupsModification::new(
            groups[0].front().signature.clone(),
            0,
            ModificationKind::Merge(vec![5]),
        );
        assert!(!missing.apply(&mut groups, &mut originals).unwrap());
    }

    #[test]
    fn split_takes_the_picked_holes_into_a_second_group() {
        let small = |x, id| bore(3.0, x, [0.0, 0.0, 1.0], id);
        let mut groups = vec![group(
            vec![small(0.0, 1), small(10.0, 2), small(20.0, 3)],
            "4",
        )];
        let mut originals = default_original_signatures(&groups);
        let sig = groups[0].front().signature.clone();
        let pick = |x: f64| SplitHole {
            top: Vector3::new(x + 1e-6, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
        };
        let m =
            HoleGroupsModification::new(sig.clone(), 0, ModificationKind::Split(vec![pick(10.0)]));
        assert!(m.apply(&mut groups, &mut originals).unwrap());
        assert_eq!(
            groups.iter().map(|g| g.name.as_str()).collect::<Vec<_>>(),
            vec!["4.1", "4.2"]
        );
        assert_eq!(
            groups[1].holes.iter().map(|h| h.id).collect::<Vec<_>>(),
            vec![2]
        );
        assert_eq!(
            originals.iter().map(Vec::len).collect::<Vec<_>>(),
            vec![2, 1]
        );
        // Picking every hole, or none, changes nothing.
        let all = HoleGroupsModification::new(sig, 1, ModificationKind::Split(vec![pick(10.0)]));
        assert!(!all.apply(&mut groups, &mut originals).unwrap());
    }

    #[test]
    fn removing_a_segment_keeps_the_original_and_restore_brings_it_back() {
        let mut groups = vec![group(vec![bore(3.0, 0.0, [0.0, 0.0, 1.0], 1)], "1")];
        let mut originals = default_original_signatures(&groups);
        let sig = groups[0].front().signature.clone();
        let before = groups[0].holes.clone();
        let rev = HoleGroupsModification::new(sig.clone(), 0, ModificationKind::ReverseHoles);
        assert!(rev.apply(&mut groups, &mut originals).unwrap());
        assert_eq!(originals[0][0].as_ref(), Some(&before[0]));
        assert!(!groups[0].reversed);
        let restore = HoleGroupsModification::new(
            groups[0].front().signature.clone(),
            0,
            ModificationKind::RestoreRemovedSegments,
        );
        assert!(restore.apply(&mut groups, &mut originals).unwrap());
        assert_eq!(groups[0].holes, before);
        assert_eq!(originals[0], vec![None]);
        let again = HoleGroupsModification::new(sig, 0, ModificationKind::RestoreRemovedSegments);
        assert!(!again.apply(&mut groups, &mut originals).unwrap());
    }

    #[test]
    fn split_by_orientation_needs_two_directions() {
        let up = bore(3.0, 0.0, [0.0, 0.0, 1.0], 1);
        let side = bore(3.0, 10.0, [1.0, 0.0, 0.0], 2);
        let mut groups = vec![group(
            vec![up.clone(), side, bore(3.0, 20.0, [0.0, 0.0, 1.0], 3)],
            "2",
        )];
        let mut originals = default_original_signatures(&groups);
        let m = HoleGroupsModification::new(
            up.signature.signature.clone(),
            0,
            ModificationKind::SplitByOrientation,
        );
        assert!(m.apply(&mut groups, &mut originals).unwrap());
        assert_eq!(
            groups.iter().map(|g| g.name.as_str()).collect::<Vec<_>>(),
            vec!["2.1", "2.2"]
        );
        assert_eq!(
            groups[0].holes.iter().map(|h| h.id).collect::<Vec<_>>(),
            vec![1, 3]
        );
        assert!(!m.apply(&mut groups, &mut originals).unwrap());
    }
}

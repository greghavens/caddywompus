//! Groups of recognised holes that share a signature (`HoleGroup`): how holes are grouped,
//! ordered, merged, split and turned round; the hole templates that fit a group and the action
//! chosen for it; and the stable numeric ids of holes and groups (`HoleIdGenerator`).
//!
//! Lengths are in millimetres, as in [`super::recognition`].

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::sync::Arc;

use cw_math::Vector3;

use super::filters::hole_orientation;
use super::group_signature::HoleGroupSignature;
use super::hole_signature::{HoleMatchingOptions, HoleSignature, HoleSignatureView};
use super::operation::HoleGeometryIndex;
use super::pmi::BadOptionalAccess;
use super::recognition::{self, SegmentKind as RecognisedKind};
use super::thread_data::{ThreadData, ThreadDataLibrary, thread_data_library};
use crate::template::CamTemplate;

/// The tolerance of hole positions (`HoleGroupSignature::EPS_MM`).
pub const EPS_MM: f64 = 1e-9;
/// The tolerance of hole orientations (`HoleOrientation::EPS_RAD`).
pub const EPS_RAD: f64 = 1e-9;
/// The tolerance of hole normals within a group: the square root of the machine epsilon.
pub fn normal_tolerance() -> f64 {
    f64::EPSILON.sqrt()
}
/// The priority tolerance of hole templates (single-precision epsilon).
const PRIORITY_EPS: f64 = 1.192_092_895_507_812_5e-7;

/// What is done with a group of holes (`HoleGroup::Action`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum HoleGroupAction {
    KeepExisting = 0,
    CombineWith = 1,
    SimpleDrill = 2,
    HoleTemplate = 3,
    #[default]
    Ignore = 4,
}

impl HoleGroupAction {
    /// `actionToString`.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::KeepExisting => "KeepExisting",
            Self::CombineWith => "CombineWith",
            Self::SimpleDrill => "SimpleDrill",
            Self::HoleTemplate => "HoleTemplate",
            Self::Ignore => "Ignore",
        }
    }

    /// `stringToAction`; `isValidAction` is whether this gives a value.
    #[must_use]
    pub fn from_name(s: &str) -> Option<Self> {
        [
            Self::KeepExisting,
            Self::CombineWith,
            Self::SimpleDrill,
            Self::Ignore,
            Self::HoleTemplate,
        ]
        .into_iter()
        .find(|a| a.as_str() == s)
    }
}

/// A hole template with the signature it matches holes by (`HoleTemplateDocument`).
#[derive(Debug, Clone, PartialEq)]
pub struct HoleTemplate {
    pub template: CamTemplate,
    pub signature: HoleSignature,
    /// The library URL the template was loaded from (`TemplateDocument::getOriginalUrl`).
    pub original_url: Option<String>,
}

impl HoleTemplate {
    /// Reads the hole signature of a hole template; none when it has none or it is invalid.
    #[must_use]
    pub fn new(template: CamTemplate) -> Option<Self> {
        let e = template.hole_signature.as_ref()?;
        let signature = HoleSignature::from_xml(e).ok()?;
        Some(Self {
            template,
            signature,
            original_url: None,
        })
    }

    /// Whether two templates are the same document: the same object, or both loaded from the
    /// same URL, or neither from any URL.
    #[must_use]
    pub fn same_document(a: &Arc<HoleTemplate>, b: &Arc<HoleTemplate>) -> bool {
        Arc::ptr_eq(a, b) || a.original_url == b.original_url
    }

    /// `getMachiningTypes`: the bit mask of the operations' `multiAxisMachiningType` values
    /// (1 `three_axis`, 2 `four_axis`, 4 `five_axis`).
    #[must_use]
    pub fn machining_types(&self) -> i32 {
        let mut mask = 0;
        for op in &self.template.operations {
            let Some(p) = op
                .parameters
                .iter()
                .find(|p| p.name == "multiAxisMachiningType")
            else {
                continue;
            };
            let v = p.expression.trim().trim_matches(|c| c == '\'' || c == '"');
            mask |= match v {
                "three_axis" => 1,
                "four_axis" => 2,
                "five_axis" => 4,
                _ => 0,
            };
        }
        mask
    }

    /// `getHighestMachiningType`: the highest bit of [`Self::machining_types`], 0 when none.
    #[must_use]
    pub fn highest_machining_type(&self) -> i32 {
        let t = self.machining_types();
        if t == 0 {
            return 0;
        }
        1 << (31 - t.leading_zeros())
    }

    /// `getThreadIndices`: the geometry of the first operation that taps or mills a thread,
    /// none when no operation does.
    #[must_use]
    pub fn thread_indices(&self) -> BTreeSet<HoleGeometryIndex> {
        self.template
            .operations
            .iter()
            .find(|o| o.hole_data.is_tap() || o.hole_data.is_thread())
            .map(|o| o.hole_data.mapping.clone())
            .unwrap_or_default()
    }

    /// `hasTapOrThread`: an operation taps or mills a thread.
    #[must_use]
    pub fn has_tap_or_thread(&self) -> bool {
        self.template
            .operations
            .iter()
            .any(|o| o.hole_data.is_tap() || o.hole_data.is_thread())
    }

    /// `HoleTemplateDocument::lessThan`: templates with a priority come first, lower
    /// priorities first; then by name, ignoring case.
    #[must_use]
    pub fn less_than(&self, o: &Self) -> bool {
        match (self.template.priority, o.template.priority) {
            (Some(_), None) => return true,
            (None, Some(_)) => return false,
            (Some(a), Some(b)) => {
                if b < a - PRIORITY_EPS {
                    return false;
                }
                if a < b - PRIORITY_EPS {
                    return true;
                }
            }
            (None, None) => {}
        }
        self.template.name.to_lowercase() < o.template.name.to_lowercase()
    }
}

/// One step of the id hash (`hash_combine` with the 64-bit mixer).
fn hash_step(h: u64, v: i64) -> u64 {
    let mut x = h.wrapping_add(v as u64).wrapping_add(0x9e37_79b9);
    x = ((x >> 32) ^ x).wrapping_mul(0x0e98_46af_9b1a_615d);
    x = ((x >> 32) ^ x).wrapping_mul(0x0e98_46af_9b1a_615d);
    (x >> 28) ^ x
}

/// `addToHash`: a value rounded to steps of 1e-4.
fn hash_value(h: u64, v: f64) -> u64 {
    #[allow(clippy::cast_possible_truncation)]
    hash_step(h, (v / 0.0001).round() as i64)
}

/// `getSegmentId`: the top point, length, top and bottom diameters and axis direction.
#[must_use]
pub fn segment_id(s: &recognition::Segment) -> u64 {
    let length = {
        let d = [
            s.top_point[0] - s.bottom_point[0],
            s.top_point[1] - s.bottom_point[1],
            s.top_point[2] - s.bottom_point[2],
        ];
        (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
    };
    let axis = s.axis();
    let mut h = 0;
    for v in [
        s.top_point[0],
        s.top_point[1],
        s.top_point[2],
        length,
        2.0 * s.top_radius,
        2.0 * s.bottom_radius,
        axis[0],
        axis[1],
        axis[2],
    ] {
        h = hash_value(h, v);
    }
    h
}

/// `getHoleLineId`: the hole's axis line from its top along its length.
fn hole_line_id(top: Vector3, normal: Vector3, length: f64) -> u64 {
    let bottom = Vector3::new(
        top.x - normal.x * length,
        top.y - normal.y * length,
        top.z - normal.z * length,
    );
    let mut h = 0;
    for v in [top.x, top.y, top.z, bottom.x, bottom.y, bottom.z] {
        h = hash_value(h, v);
    }
    h
}

/// `HoleIdGenerator::getHoleId`: the hashed ids of the hole's segments (flats aside), or the
/// hash of its axis line when it has none.
#[must_use]
pub fn hole_id(hole: &recognition::Hole) -> u32 {
    let shaped: Vec<&recognition::Segment> = hole
        .segments
        .iter()
        .filter(|s| s.kind != RecognisedKind::Flat)
        .collect();
    let h = if shaped.is_empty() {
        let top = Vector3::new(hole.top[0], hole.top[1], hole.top[2]);
        let n = Vector3::new(hole.normal[0], hole.normal[1], hole.normal[2]);
        hole_line_id(top, n, hole.total_length())
    } else {
        shaped.iter().fold(0, |h, s| {
            #[allow(clippy::cast_possible_wrap)]
            hash_step(h, segment_id(s) as i64)
        })
    };
    #[allow(clippy::cast_possible_truncation)]
    {
        h as u32
    }
}

/// `HoleIdGenerator::getGroupId`: the hole ids hashed in order.
#[must_use]
pub fn group_id(hole_ids: &[u32]) -> u32 {
    let h = hole_ids
        .iter()
        .fold(0, |h, &id| hash_step(h, i64::from(id)));
    #[allow(clippy::cast_possible_truncation)]
    {
        h as u32
    }
}

/// A recognised hole in a group: its signature and its stable id.
#[derive(Debug, Clone, PartialEq)]
pub struct GroupHole {
    pub signature: HoleGroupSignature,
    pub id: u32,
}

/// A group of holes that share a signature.
#[derive(Debug, Clone, PartialEq)]
pub struct HoleGroup {
    /// The holes, ordered.
    pub holes: Vec<GroupHole>,
    /// The group's name, as dotted numbers ("3", "3.1", "3.2").
    pub name: String,
    pub action: HoleGroupAction,
    /// The group combined with, when the action is CombineWith.
    pub combine_index: i32,
    /// The selected template, when the action is HoleTemplate.
    pub template_index: i32,
    /// The templates the group is matched against.
    pub templates: Option<Arc<Vec<Arc<HoleTemplate>>>>,
    /// The templates that fit every hole, ordered.
    pub matching_templates: Vec<Arc<HoleTemplate>>,
    /// The threads the selected template allows (an entry is none when a template's own
    /// thread is not in the library).
    pub matching_threads: Vec<Option<ThreadData>>,
    /// How far the thread diameter may lie outside a thread's diameters.
    pub thread_diameter_tolerance: f64,
    /// The chosen thread, or -1.
    pub thread_index: i32,
    /// Holes of the group to machine (all when empty).
    pub holes_to_machine: BTreeSet<usize>,
    pub template_version_mismatch: bool,
    pub excluded_by_direction: bool,
    /// Colours take part in matching.
    pub matching_color: bool,
    /// Templates may match the holes turned round.
    pub allow_match_reverse: bool,
    /// The holes were turned round to fit the template.
    pub reversed: bool,
    pub include_simple_drill: bool,
    /// The groups this group can be combined with (`getCombinableGroups`), by index.
    pub combinable_groups: Vec<usize>,
}

impl HoleGroup {
    /// A group of one hole (`HoleGroup(signature, name)`).
    #[must_use]
    pub fn new(hole: GroupHole, name: &str) -> Self {
        Self {
            holes: vec![hole],
            name: name.to_string(),
            action: HoleGroupAction::Ignore,
            combine_index: -1,
            template_index: -1,
            templates: None,
            matching_templates: Vec::new(),
            matching_threads: Vec::new(),
            thread_diameter_tolerance: 0.0,
            thread_index: -1,
            holes_to_machine: BTreeSet::new(),
            template_version_mismatch: false,
            excluded_by_direction: false,
            matching_color: true,
            allow_match_reverse: false,
            reversed: false,
            include_simple_drill: true,
            combinable_groups: Vec::new(),
        }
    }

    /// `shallowCopy`: the same settings with no holes.
    #[must_use]
    pub fn shallow_copy(&self) -> Self {
        Self {
            holes: Vec::new(),
            matching_templates: Vec::new(),
            ..self.clone()
        }
    }

    /// `size`.
    #[must_use]
    pub fn len(&self) -> usize {
        self.holes.len()
    }

    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.holes.is_empty()
    }

    /// `front`: the first hole's signature.
    #[must_use]
    pub fn front(&self) -> &HoleGroupSignature {
        &self.holes[0].signature
    }

    /// `getGroupId`.
    #[must_use]
    pub fn group_id(&self) -> u32 {
        group_id(&self.holes.iter().map(|h| h.id).collect::<Vec<_>>())
    }

    /// `addHole`: appends, then orders the holes by x, then y, then z (z decides).
    pub fn add_hole(&mut self, hole: GroupHole) {
        self.holes.push(hole);
        let key =
            |h: &GroupHole, c: usize| [h.signature.top.x, h.signature.top.y, h.signature.top.z][c];
        for c in 0..3 {
            self.holes
                .sort_by(|a, b| eps_order(key(a, c), key(b, c), EPS_MM));
        }
    }

    /// `orderHoles`: by position (z, then y, then x), then by direction in the frame `wcs`
    /// (rows are the frame axes): the tilt from Z, then the turn, both in steps of 1e-4 rad.
    pub fn order_holes(&mut self, wcs: &[Vector3; 3]) {
        let order = hole_order(&self.holes, wcs);
        let mut old: Vec<Option<GroupHole>> = std::mem::take(&mut self.holes)
            .into_iter()
            .map(Some)
            .collect();
        self.holes = order
            .iter()
            .map(|&i| old[i].take().expect("each hole once"))
            .collect();
    }

    /// `HoleGroup::matches(signature, options, allowReverse)`: the signature matches every
    /// hole, or, with `allow_reverse`, matches the ones it does not the other way round.
    pub fn matches_signature(
        &self,
        sig: &dyn HoleSignatureView,
        opts: &HoleMatchingOptions,
        allow_reverse: bool,
    ) -> Result<bool, BadOptionalAccess> {
        for h in &self.holes {
            if HoleSignature::matches_view(sig, &h.signature, opts)? {
                continue;
            }
            if !allow_reverse || !matches_reverse(sig, &h.signature, opts)? {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// `areAllHolesThrough`.
    #[must_use]
    pub fn are_all_holes_through(&self) -> bool {
        self.holes
            .iter()
            .all(|h| h.signature.signature.is_through())
    }

    /// `isPartial`: every hole is partial.
    #[must_use]
    pub fn is_partial(&self) -> bool {
        self.holes.iter().all(|h| h.signature.split)
    }

    /// `isValid`: every hole's signature is valid.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        self.holes.iter().all(|h| h.signature.signature.is_valid())
    }

    /// `hasErrors` / `hasWarnings` of the holes.
    #[must_use]
    pub fn has_errors(&self) -> bool {
        self.holes.iter().any(|h| h.signature.has_errors())
    }

    #[must_use]
    pub fn has_warnings(&self) -> bool {
        self.holes.iter().any(|h| h.signature.has_warnings())
    }

    /// `getMaxDiameter`: the largest hole diameter, 0 for no holes.
    #[must_use]
    pub fn max_diameter(&self) -> f64 {
        self.holes.iter().fold(0.0, |m, h| {
            let d = max_diameter(&h.signature);
            if d <= m { m } else { d }
        })
    }

    fn hole_indices(&self) -> Vec<usize> {
        if self.holes_to_machine.is_empty() {
            (0..self.holes.len()).collect()
        } else {
            self.holes_to_machine
                .iter()
                .copied()
                .filter(|&i| i < self.holes.len())
                .collect()
        }
    }

    /// `orientationCount`: the number of changes of normal along the given holes (all when
    /// `indices` is empty), with the group tolerance.
    #[must_use]
    pub fn orientation_count(&self, indices: &BTreeSet<usize>) -> usize {
        let list: Vec<usize> = if indices.is_empty() {
            (0..self.holes.len()).collect()
        } else {
            indices
                .iter()
                .copied()
                .filter(|&i| i < self.holes.len())
                .collect()
        };
        let Some((&first, rest)) = list.split_first() else {
            return 0;
        };
        let mut count = 1;
        let mut current = self.holes[first].signature.normal;
        for &i in rest {
            let n = self.holes[i].signature.normal;
            if !normals_equal(n, current) {
                count += 1;
                current = n;
            }
        }
        count
    }

    /// `bucketByOrientation`: the holes to machine in buckets of equal normal, in order of
    /// first appearance.
    #[must_use]
    pub fn bucket_by_orientation(&self) -> Vec<BTreeSet<usize>> {
        let mut buckets: Vec<BTreeSet<usize>> = Vec::new();
        for i in self.hole_indices() {
            let n = self.holes[i].signature.normal;
            match buckets.iter_mut().find(|b| {
                let first = *b.iter().next().expect("buckets are not empty");
                normals_equal(self.holes[first].signature.normal, n)
            }) {
                Some(b) => {
                    b.insert(i);
                }
                None => buckets.push(BTreeSet::from([i])),
            }
        }
        buckets
    }

    /// `reverseHoles`: every hole turned round, the templates matched again, and the group
    /// marked as turned round (or back).
    pub fn reverse_holes(&mut self) {
        for h in &mut self.holes {
            h.signature.reverse_hole();
        }
        self.match_templates();
        self.reversed = !self.reversed;
    }

    /// `deleteTopSegment` / `deleteBottomSegment`.
    pub fn delete_segment(&mut self, top: bool, rematch: bool) {
        for h in &mut self.holes {
            if top {
                h.signature.signature.remove_top_segment();
            } else {
                h.signature.signature.remove_bottom_segment();
            }
        }
        if rematch {
            self.match_templates();
        }
    }

    /// `canSimpleDrill`: the first hole decomposes into simple drill operations and simple
    /// drilling is included.
    #[must_use]
    pub fn can_simple_drill(&self) -> bool {
        !self.holes.is_empty()
            && self.include_simple_drill
            && !HoleSignature::decompose_into_simple_drill_operation_groups_view(
                &self.holes[0].signature,
            )
            .is_empty()
    }

    /// `getSelectedTemplate`.
    #[must_use]
    pub fn selected_template(&self) -> Option<&Arc<HoleTemplate>> {
        if self.action != HoleGroupAction::HoleTemplate || self.template_index < 0 {
            return None;
        }
        self.matching_templates
            .get(usize::try_from(self.template_index).ok()?)
    }

    /// `getTemplateIndex`: the position of a template among the matching ones, or -1.
    #[must_use]
    pub fn template_index_of(&self, t: &Arc<HoleTemplate>) -> i32 {
        self.matching_templates
            .iter()
            .position(|m| Arc::ptr_eq(m, t))
            .and_then(|i| i32::try_from(i).ok())
            .unwrap_or(-1)
    }

    /// `getDefaultTemplateIndex`: for a threaded hole the first template that taps or mills
    /// a thread, else 0.
    #[must_use]
    pub fn default_template_index(&self) -> i32 {
        if !self.holes.is_empty()
            && self.holes[0].signature.signature.is_threaded()
            && let Some(i) = self
                .matching_templates
                .iter()
                .position(|t| t.has_tap_or_thread())
        {
            return i32::try_from(i).unwrap_or(0);
        }
        0
    }

    fn template_options(&self) -> HoleMatchingOptions {
        HoleMatchingOptions {
            color: self.matching_color,
            check_split_face: true,
            ..HoleMatchingOptions::default()
        }
    }

    /// `setTemplates`.
    pub fn set_templates(&mut self, templates: Arc<Vec<Arc<HoleTemplate>>>) {
        self.templates = Some(templates);
        self.match_templates();
    }

    /// `matchTemplates`: the templates that fit every hole (the other way round too when
    /// allowed), ordered by [`HoleTemplate::less_than`] with tapping and threading templates
    /// after the others; a selected template stays selected when it still fits.
    pub fn match_templates(&mut self) {
        let Some(all) = self.templates.clone() else {
            return;
        };
        if self.holes.is_empty() {
            return;
        }
        let selected = self.selected_template().cloned();
        let opts = self.template_options();
        let mut matching: Vec<Arc<HoleTemplate>> = all
            .iter()
            .filter(|t| {
                self.matches_signature(&t.signature, &opts, self.allow_match_reverse)
                    .unwrap_or(false)
            })
            .cloned()
            .collect();
        matching.sort_by(|a, b| {
            if a.less_than(b) {
                Ordering::Less
            } else if b.less_than(a) {
                Ordering::Greater
            } else {
                Ordering::Equal
            }
        });
        matching.sort_by_key(|t| t.has_tap_or_thread());
        self.matching_templates = matching;
        self.template_index = -1;
        if let Some(s) = selected {
            let i = self.template_index_of(&s);
            self.template_index = if i >= 0 {
                i
            } else {
                self.default_template_index()
            };
        }
    }

    /// `selectedTemplateMatchesBothDirections`: every hole is through, and the selected
    /// template fits every hole both ways.
    #[must_use]
    pub fn selected_template_matches_both_directions(&self) -> bool {
        let Some(t) = self.selected_template() else {
            return false;
        };
        if !self.are_all_holes_through() {
            return false;
        }
        let opts = self.template_options();
        let forward = self.holes.iter().all(|h| {
            HoleSignature::matches_view(&t.signature, &h.signature, &opts).unwrap_or(false)
        });
        let backward = self
            .holes
            .iter()
            .all(|h| matches_reverse(&t.signature, &h.signature, &opts).unwrap_or(false));
        forward && backward
    }

    /// `setAction`: the action alone (the combine and template indices are kept), then the
    /// threads matched again.
    pub fn set_action(&mut self, action: HoleGroupAction) {
        self.action = action;
        self.match_threads();
    }

    /// `setActionToCombine`: combined with the group at `index`.
    pub fn set_action_to_combine(&mut self, index: i32) {
        self.action = HoleGroupAction::CombineWith;
        self.combine_index = index;
        self.match_threads();
    }

    /// `initializeAction(fromOperations, useDefaultTemplate, ignoreWarnings)`: the action a group
    /// starts with. With `use_default_template` the default template index is the candidate
    /// (otherwise the group's current action, combine and template indices are); with
    /// `from_operations` a group whose holes all carry operations keeps its existing machining.
    /// A group with warnings (unless they are ignored) is ignored. Otherwise: a valid combine
    /// index combines, a valid template index takes that template, a group with matching
    /// templates and no candidate takes the default template, and a group that can be simple
    /// drilled is simple drilled; anything else is ignored.
    pub fn initialize_action(
        &mut self,
        from_operations: bool,
        use_default_template: bool,
        ignore_warnings: bool,
    ) {
        let (action, combine, template) = if use_default_template {
            (0, 0, self.default_template_index())
        } else {
            (self.action as i32, self.combine_index, self.template_index)
        };
        if (use_default_template || action < 1)
            && from_operations
            && self.holes.iter().all(|h| h.signature.has_operations())
        {
            self.set_action(HoleGroupAction::KeepExisting);
            return;
        }
        if ignore_warnings || !self.has_warnings() {
            let n_templates = self.matching_templates.len();
            if action < 2 {
                if combine >= 0 && (combine as usize) < self.combinable_groups.len() {
                    self.set_action_to_combine(combine);
                    return;
                }
                if template >= 0 && (template as usize) < n_templates {
                    self.set_action_to_template(template);
                    return;
                }
            } else if action < 4 && template >= 0 && (template as usize) < n_templates {
                self.set_action_to_template(template);
                return;
            }
            if !from_operations && template == -1 && n_templates > 0 {
                let d = self.default_template_index();
                self.set_action_to_template(d);
                return;
            }
            if action < 4 && self.can_simple_drill() {
                self.set_action(HoleGroupAction::SimpleDrill);
                return;
            }
        }
        self.set_action(HoleGroupAction::Ignore);
    }

    /// `setActionToTemplate`: the template at `index` among the matching ones; holes it does
    /// not fit as they stand are turned round.
    pub fn set_action_to_template(&mut self, index: i32) {
        self.action = HoleGroupAction::HoleTemplate;
        self.template_index = index;
        self.combine_index = -1;
        if self.allow_match_reverse {
            if self.reversed {
                self.reverse_holes();
            }
            if let Some(t) = self.selected_template().cloned() {
                let opts = self.template_options();
                let misfits = self
                    .holes
                    .iter()
                    .filter(|h| {
                        !HoleSignature::matches_view(&t.signature, &h.signature, &opts)
                            .unwrap_or(false)
                    })
                    .count();
                for _ in 0..misfits {
                    self.reverse_holes();
                }
            }
        }
        self.match_threads();
    }

    /// `matchThreads` with the shared thread library.
    pub fn match_threads(&mut self) {
        self.match_threads_in(&thread_data_library());
    }

    /// `matchThreads`: the threads the selected template allows the group, and the one
    /// chosen. A template whose thread is set names that thread alone. Otherwise the threads
    /// whose diameters take in the hole's thread diameter (within the tolerance) are listed,
    /// with the hole's PMI thread added in library designation order when it is missing. The
    /// earlier choice is kept when it is still listed (else the first); with no earlier
    /// choice the PMI thread is chosen, else the modelled thread when listed, else the tap
    /// recommended for the thread diameter when listed, else the first.
    pub fn match_threads_in(&mut self, library: &ThreadDataLibrary) {
        let previous = usize::try_from(self.thread_index)
            .ok()
            .and_then(|i| self.matching_threads.get(i))
            .cloned()
            .flatten();
        self.matching_threads.clear();
        self.thread_index = -1;
        if self.action != HoleGroupAction::HoleTemplate || self.holes.is_empty() {
            return;
        }
        let Some(template) = usize::try_from(self.template_index)
            .ok()
            .and_then(|i| self.matching_templates.get(i))
            .cloned()
        else {
            return;
        };
        let indices = template.thread_indices();
        if indices.is_empty() {
            return;
        }
        let own = template.signature.thread_signature();
        if own.is_threaded && own.has_valid_designation() {
            self.matching_threads = vec![
                library
                    .thread_data(&own.category, &own.designation, &own.thread_class)
                    .cloned(),
            ];
            self.thread_index = 0;
            return;
        }
        let front = &self.holes[0].signature;
        let diameter = front.thread_diameter(&indices);
        if let Some(d) = diameter {
            self.matching_threads = library
                .all_matching(d, self.thread_diameter_tolerance)
                .into_iter()
                .cloned()
                .map(Some)
                .collect();
        }
        let pmi = front.pmi_thread_data(library).cloned();
        let listed = |list: &[Option<ThreadData>], designation: &str| {
            list.iter()
                .position(|t| t.as_ref().is_some_and(|t| t.designation == designation))
        };
        if let Some(p) = &pmi
            && listed(&self.matching_threads, &p.designation).is_none()
        {
            let all = library.all_designations();
            if let Some(mut k) = all.iter().position(|d| *d == p.designation) {
                let mut at = 0;
                while k > 0 {
                    if let Some(i) = listed(&self.matching_threads, &all[k]) {
                        at = i + 1;
                        break;
                    }
                    k -= 1;
                }
                self.matching_threads.insert(at, Some(p.clone()));
            }
        }
        if self.matching_threads.is_empty() {
            return;
        }
        let len = i32::try_from(self.matching_threads.len()).unwrap_or(i32::MAX);
        let index_of = |i: usize| i32::try_from(i).unwrap_or(i32::MAX);
        if let Some(prev) = previous {
            self.thread_index = self
                .matching_threads
                .iter()
                .position(|t| t.as_ref().is_some_and(|t| prev.equals(t)))
                .map_or(0, index_of);
            return;
        }
        self.thread_index = 0;
        if let Some(p) = &pmi {
            self.thread_index =
                listed(&self.matching_threads, &p.designation).map_or(len, index_of);
            return;
        }
        if let Some(i) = front
            .thread_data()
            .and_then(|t| listed(&self.matching_threads, &t.designation))
        {
            self.thread_index = index_of(i);
            return;
        }
        let d = diameter.expect("threads are listed only for a thread diameter or a PMI thread");
        let recommended = library.find_recommended_thread(d);
        if let Some(i) = self
            .matching_threads
            .iter()
            .position(|t| t.as_ref() == recommended)
        {
            self.thread_index = index_of(i);
        }
    }

    /// `setThreadDiameter`: every hole's thread diameter (the threads are not matched again).
    pub fn set_thread_diameter(&mut self, diameter: f64) {
        for h in &mut self.holes {
            h.signature.set_thread_diameter(diameter);
        }
    }

    /// `setThreadDiameterTolerance`, then the threads are matched again.
    pub fn set_thread_diameter_tolerance(&mut self, tolerance: f64) {
        self.thread_diameter_tolerance = tolerance;
        self.match_threads();
    }

    /// `setThread`: the chosen thread, -1 when `index` is out of range.
    pub fn set_thread(&mut self, index: i32) {
        let n = self.matching_threads.len();
        self.thread_index = if usize::try_from(index).is_ok_and(|i| i < n) {
            index
        } else {
            -1
        };
    }

    /// `getSelectedThread`.
    #[must_use]
    pub fn selected_thread(&self) -> Option<&ThreadData> {
        usize::try_from(self.thread_index)
            .ok()
            .and_then(|i| self.matching_threads.get(i))?
            .as_ref()
    }

    /// `getSelectedThreadName`: the chosen thread's designation, empty when none.
    #[must_use]
    pub fn selected_thread_name(&self) -> String {
        self.selected_thread()
            .map(|t| t.designation.clone())
            .unwrap_or_default()
    }

    /// `splitGroup`: the listed holes go to a group named `<name>.2`, the rest to one named
    /// `<name>.1`.
    #[must_use]
    pub fn split_group(&self, indices: &BTreeSet<usize>) -> (HoleGroup, HoleGroup) {
        let mut rest = self.shallow_copy();
        rest.name.push_str(".1");
        let mut split = self.shallow_copy();
        split.name.push_str(".2");
        for (i, h) in self.holes.iter().enumerate() {
            if indices.contains(&i) {
                split.holes.push(h.clone());
            } else {
                rest.holes.push(h.clone());
            }
        }
        (rest, split)
    }

    /// `mergeGroups`: `target`'s settings with every group's holes, ordered by position and
    /// direction in the identity frame, named by the longest name prefix all share (without a
    /// trailing dot).
    #[must_use]
    pub fn merge_groups(target: &HoleGroup, others: &[&HoleGroup]) -> HoleGroup {
        let mut merged = target.shallow_copy();
        let mut names: Vec<&str> = vec![target.name.as_str()];
        merged.holes.extend(target.holes.iter().cloned());
        for g in others {
            merged.holes.extend(g.holes.iter().cloned());
            names.push(g.name.as_str());
        }
        merged.order_holes(&identity());
        names.sort_unstable();
        let first: Vec<char> = names[0].chars().collect();
        let mut n = 0;
        while n < first.len() && names.iter().all(|s| s.chars().nth(n) == Some(first[n])) {
            n += 1;
        }
        if n > 0 && first[n - 1] == '.' {
            n -= 1;
        }
        merged.name = first[..n].iter().collect();
        merged
    }
}

/// The order `orderHoles` puts holes in, as indices into `holes`: by position (z, then y,
/// then x), then by direction in the frame `wcs`.
fn hole_order(holes: &[GroupHole], wcs: &[Vector3; 3]) -> Vec<usize> {
    let mut order: Vec<usize> = (0..holes.len()).collect();
    order.sort_by(|&a, &b| position_order(&holes[a].signature, &holes[b].signature));
    let quantised = |n: Vector3| {
        let v = Vector3::new(n.dot(wcs[0]), n.dot(wcs[1]), n.dot(wcs[2]));
        let tilt = (v.z / v.length()).acos();
        #[allow(clippy::cast_possible_truncation)]
        (
            (tilt * 10000.0).floor() as i32,
            (v.y.atan2(v.x) * 10000.0).floor() as i32,
        )
    };
    order.sort_by(|&a, &b| {
        quantised(holes[a].signature.normal).cmp(&quantised(holes[b].signature.normal))
    });
    order
}

impl HoleGroup {
    /// [`HoleGroup::merge_groups`], also giving where each merged hole came from: (0 for
    /// `target`, `k + 1` for `others[k]`; the hole's index there).
    #[must_use]
    pub fn merge_groups_with_sources(
        target: &HoleGroup,
        others: &[&HoleGroup],
    ) -> (HoleGroup, Vec<(usize, usize)>) {
        let mut all: Vec<GroupHole> = Vec::new();
        let mut sources = Vec::new();
        for (g, group) in std::iter::once(target)
            .chain(others.iter().copied())
            .enumerate()
        {
            for (i, h) in group.holes.iter().enumerate() {
                all.push(h.clone());
                sources.push((g, i));
            }
        }
        let order = hole_order(&all, &identity());
        let merged = Self::merge_groups(target, others);
        (merged, order.iter().map(|&i| sources[i]).collect())
    }

    /// `splitByOrientation`: one group per orientation bucket, named `<name>.1`, `<name>.2`, …
    /// in bucket order, each holding its bucket's holes in index order; with the indices the
    /// holes had here.
    #[must_use]
    pub fn split_by_orientation(&self) -> Vec<(HoleGroup, Vec<usize>)> {
        self.bucket_by_orientation()
            .into_iter()
            .enumerate()
            .map(|(k, bucket)| {
                let mut g = self.shallow_copy();
                g.name = format!("{}.{}", self.name, k + 1);
                let idx: Vec<usize> = bucket.into_iter().collect();
                g.holes = idx.iter().map(|&i| self.holes[i].clone()).collect();
                (g, idx)
            })
            .collect()
    }

    /// `standardizeCurrentDirection`: the holes are taken as they now face.
    pub fn standardize_current_direction(&mut self) {
        self.reversed = false;
    }

    /// `restoreHoles`: the holes replaced by `originals`, then, with `rematch`, the templates
    /// matched again.
    pub fn restore_holes(&mut self, originals: Vec<GroupHole>, rematch: bool) {
        self.holes = originals;
        if rematch {
            self.match_templates();
        }
    }
}

fn identity() -> [Vector3; 3] {
    [
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
    ]
}

fn normals_equal(a: Vector3, b: Vector3) -> bool {
    let t = normal_tolerance();
    let d = (a.x - b.x).powi(2) + (a.y - b.y).powi(2) + (a.z - b.z).powi(2);
    -(t * t) < d && d < t * t
}

/// `a < b` within a tolerance as an ordering for a stable sort.
fn eps_order(a: f64, b: f64, eps: f64) -> Ordering {
    if a - b < -eps {
        Ordering::Less
    } else if b - a < -eps {
        Ordering::Greater
    } else {
        Ordering::Equal
    }
}

/// `compareGroupSignaturePosition`: by z, then y, then x, each within [`EPS_MM`].
fn position_order(a: &HoleGroupSignature, b: &HoleGroupSignature) -> Ordering {
    eps_order(a.top.z, b.top.z, EPS_MM)
        .then_with(|| eps_order(a.top.y, b.top.y, EPS_MM))
        .then_with(|| eps_order(a.top.x, b.top.x, EPS_MM))
}

fn max_diameter(s: &HoleGroupSignature) -> f64 {
    s.signature
        .segments
        .iter()
        .map(|seg| 2.0 * seg.max_radius().nominal)
        .fold(0.0, f64::max)
}

/// `matchesReverse` of a template against a found hole, through a reversible copy.
fn matches_reverse(
    sig: &dyn HoleSignatureView,
    found: &HoleGroupSignature,
    opts: &HoleMatchingOptions,
) -> Result<bool, BadOptionalAccess> {
    let mut copy = found.clone();
    HoleSignature::matches_reverse(sig, found, &mut copy, opts)
}

/// `groupBySignature`: each hole joins the first group whose first hole it matches (or, when
/// orientation does not matter and both are through, matches turned round, in which case it is
/// turned round), else starts a group. The groups are then ordered in the frame `wcs` and
/// named "1", "2", … in that order.
pub fn group_by_signature(
    holes: Vec<GroupHole>,
    wcs: &[Vector3; 3],
    opts: &HoleMatchingOptions,
) -> Result<Vec<HoleGroup>, BadOptionalAccess> {
    let mut groups: Vec<HoleGroup> = Vec::new();
    for mut h in holes {
        let mut target = None;
        for (gi, g) in groups.iter().enumerate() {
            let front = g.front();
            if HoleGroupSignature::matches(front, &h.signature, opts)? {
                target = Some((gi, false));
                break;
            }
            if !opts.orientation
                && front.signature.is_through()
                && h.signature.signature.is_through()
                && matches_reverse(front, &h.signature, opts)?
            {
                target = Some((gi, true));
                break;
            }
        }
        match target {
            None => groups.push(HoleGroup::new(h, "")),
            Some((gi, reversed)) => {
                if reversed {
                    h.signature.reverse_hole();
                }
                groups[gi].add_hole(h);
            }
        }
    }
    order_hole_groups(&mut groups, wcs);
    for (i, g) in groups.iter_mut().enumerate() {
        g.name = (i + 1).to_string();
        g.matching_color = opts.color;
    }
    Ok(groups)
}

/// `orderHoleGroups`: each group's holes ordered, then the groups by their first hole: x, then
/// y, then z, then the turn and then the tilt of its orientation in `wcs` (the last decides).
pub fn order_hole_groups(groups: &mut [HoleGroup], wcs: &[Vector3; 3]) {
    for g in groups.iter_mut() {
        g.order_holes(wcs);
    }
    let top = |g: &HoleGroup, c: usize| [g.front().top.x, g.front().top.y, g.front().top.z][c];
    for c in 0..3 {
        groups.sort_by(|a, b| eps_order(top(a, c), top(b, c), EPS_MM));
    }
    let orient = |g: &HoleGroup| hole_orientation(g.front().normal, wcs[0], wcs[1], wcs[2]);
    groups.sort_by(|a, b| eps_order(orient(a).1, orient(b).1, EPS_RAD));
    groups.sort_by(|a, b| eps_order(orient(a).0, orient(b).0, EPS_RAD));
}

#[cfg(test)]
mod tests {
    use super::super::group_signature::NoDesign;
    use super::super::operation::{GeometryType, HoleOperationType};
    use super::super::recognition::{Hole, RadialChange, Segment};
    use super::*;
    use crate::template::TemplateOperation;

    /// A 6 mm through bore 10 deep.
    fn bore() -> GroupHole {
        let s = Segment {
            kind: RecognisedKind::Cylinder,
            faces: vec![1],
            top_radius: 3.0,
            bottom_radius: 3.0,
            top_point: [0.0, 0.0, 0.0],
            bottom_point: [0.0, 0.0, -10.0],
            flat_normal: [0.0, 0.0, 1.0],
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
            top: [0.0, 0.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            hole_type: 1,
            codes: Vec::new(),
            partial: false,
        };
        GroupHole {
            signature: HoleGroupSignature::from_recognised(&h, &NoDesign, None),
            id: 1,
        }
    }

    fn tapping_template(signature: HoleSignature) -> Arc<HoleTemplate> {
        let mut op = TemplateOperation::new("drill").unwrap();
        op.hole_data.valid = true;
        op.hole_data.operation_type = HoleOperationType::RightTap;
        op.hole_data
            .mapping
            .insert(HoleGeometryIndex::new(0, 0, GeometryType::CircularFace));
        let template = CamTemplate {
            name: "Tap".into(),
            operations: vec![op],
            ..CamTemplate::default()
        };
        Arc::new(HoleTemplate {
            template,
            signature,
            original_url: None,
        })
    }

    fn library() -> ThreadDataLibrary {
        let set = super::super::thread_data::ThreadDataSet::from_bytes(
            b"Units,mm\nCategory,Metric\nh\nM6x1,6H,4.917,5.153,6,1\nM7x1,6H,5.917,6.153,7,1\nM8x1.25,6H,6.647,6.912,8,1.25\n",
            std::path::Path::new("m.csv"),
        )
        .unwrap();
        ThreadDataLibrary::from_sets(vec![set])
    }

    #[test]
    fn threads_fit_the_tapped_diameter_and_keep_the_earlier_choice() {
        let lib = library();
        let hole = bore();
        let mut g = HoleGroup::new(hole.clone(), "1");
        g.matching_templates = vec![tapping_template(hole.signature.signature.clone())];
        g.action = HoleGroupAction::HoleTemplate;
        g.template_index = 0;
        g.match_threads_in(&lib);
        let names: Vec<_> = g
            .matching_threads
            .iter()
            .map(|t| t.as_ref().unwrap().designation.clone())
            .collect();
        assert_eq!(names, vec!["M6x1".to_string(), "M7x1".to_string()]);
        // No PMI or modelled thread, and no recommendation from a category the design tables
        // do not know: the first is chosen.
        assert_eq!(g.selected_thread_name(), "M6x1");
        g.set_thread(1);
        g.match_threads_in(&lib);
        assert_eq!(g.selected_thread_name(), "M7x1");
        g.set_thread(5);
        assert_eq!(
            (g.thread_index, g.selected_thread_name()),
            (-1, String::new())
        );
        // A wider tolerance takes in M8x1.25 too (its minor diameter is 0.647 above 6).
        g.thread_diameter_tolerance = 0.7;
        g.match_threads_in(&lib);
        assert_eq!(g.matching_threads.len(), 3);
        // A thread diameter set by hand replaces the measured one.
        g.set_thread_diameter(7.5);
        g.thread_diameter_tolerance = 0.0;
        g.match_threads_in(&lib);
        let names: Vec<_> = g
            .matching_threads
            .iter()
            .map(|t| t.as_ref().unwrap().designation.clone())
            .collect();
        assert_eq!(names, vec!["M8x1.25".to_string()]);
        // Without a template action there are no threads.
        g.action = HoleGroupAction::Ignore;
        g.match_threads_in(&lib);
        assert!(g.matching_threads.is_empty() && g.thread_index == -1);
    }
}

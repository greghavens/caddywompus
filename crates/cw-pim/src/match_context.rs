//! What matching a recipe against a model runs under: the history, the candidate bodies,
//! the match options and version, the reparent operation ids, and the caches one match
//! fills.

use std::collections::{BTreeMap, BTreeSet};

use crate::tag_info::{TagInfo, local_tag_data_equal};
use crate::tags::TagData;
use crate::uv_data::FaceUvDataComputer;

/// The match options of a context made without bodies.
pub const DEFAULT_MATCH_OPTIONS: u32 = 5;

/// The option bit that makes matching compare secondary ids.
pub const MATCH_SECONDARY_IDS: u32 = 2;

/// The match version of a new context.
pub const DEFAULT_MATCH_VERSION: u32 = 2;

/// One result of matching a naming information: the entity found and how confidently it
/// matched.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RichMatchResult<E> {
    /// The entity found.
    pub entity: E,
    /// The confidence of the match: 1 exact, 2 a level-5 match, 4 partial.
    pub confidence: u32,
}

/// What matching runs under. A copy carries every field, the caches included.
#[derive(Clone, Debug)]
pub struct MatchContext<E: Ord> {
    /// The history the model lives in.
    pub hs: Option<u64>,
    /// The bodies to look in, in the order given.
    pub bodies: Vec<E>,
    /// The same bodies as a set.
    pub body_set: BTreeSet<E>,
    /// The histories the bodies live in.
    pub bodies_hs: BTreeSet<u64>,
    /// The match options.
    pub match_options: u32,
    /// The entities a match may return.
    pub candidate_entities: Vec<E>,
    /// The operation ids (primary ids) that make a body a primary match.
    pub primary_body_operation_ids: Vec<Vec<u8>>,
    /// The match version.
    pub match_version: u32,
    /// Whether local modifiers are ignored.
    pub ignore_local_modifier: bool,
    /// The reparent operation ids naming entries are compared with while matching.
    pub reparent_operation_ids: BTreeSet<u64>,
    /// The cached entity information: an entity and an index for each entity.
    entity_info: BTreeMap<E, (E, i32)>,
    /// The cached own naming information of entities.
    entity_generic_tag_info: BTreeMap<E, TagInfo>,
    /// The results recorded for naming information.
    tag_info_results: BTreeMap<TagInfoKey, Vec<RichMatchResult<E>>>,
    /// The results recorded for each tag index; cleared at the start of each match.
    pub tag_index_result_map: BTreeMap<i32, Vec<RichMatchResult<E>>>,
    /// The edges found for each face.
    face_edges: BTreeMap<E, BTreeSet<E>>,
    /// The entries of naming information kept for matching at one level, by naming
    /// information, positive-only flag and level.
    local_tag_data_cache: BTreeMap<(TagInfoKey, bool, u32), Vec<TagData>>,
    /// The parameter-direction computer vertex matching uses; without one, each vertex
    /// match makes its own.
    pub uv_computer: Option<FaceUvDataComputer<E>>,
}

/// Naming information as a map key, ordered the way naming information orders.
#[derive(Clone, Debug)]
pub(crate) struct TagInfoKey(pub(crate) TagInfo);

impl PartialEq for TagInfoKey {
    fn eq(&self, other: &Self) -> bool {
        !self.0.less_than(&other.0) && !other.0.less_than(&self.0)
    }
}

impl Eq for TagInfoKey {}

impl PartialOrd for TagInfoKey {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for TagInfoKey {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        if self.0.less_than(&other.0) {
            std::cmp::Ordering::Less
        } else if other.0.less_than(&self.0) {
            std::cmp::Ordering::Greater
        } else {
            std::cmp::Ordering::Equal
        }
    }
}

impl<E: Ord + Copy> Default for MatchContext<E> {
    fn default() -> Self {
        Self {
            hs: None,
            bodies: Vec::new(),
            body_set: BTreeSet::new(),
            bodies_hs: BTreeSet::new(),
            match_options: DEFAULT_MATCH_OPTIONS,
            candidate_entities: Vec::new(),
            primary_body_operation_ids: Vec::new(),
            match_version: DEFAULT_MATCH_VERSION,
            ignore_local_modifier: false,
            reparent_operation_ids: BTreeSet::new(),
            entity_info: BTreeMap::new(),
            entity_generic_tag_info: BTreeMap::new(),
            tag_info_results: BTreeMap::new(),
            tag_index_result_map: BTreeMap::new(),
            face_edges: BTreeMap::new(),
            local_tag_data_cache: BTreeMap::new(),
            uv_computer: None,
        }
    }
}

impl<E: Ord + Copy> MatchContext<E> {
    /// A context for `bodies` in history `hs` with `match_options`. `history_of` gives the
    /// history each body lives in.
    pub fn new(
        hs: Option<u64>,
        bodies: Vec<E>,
        match_options: u32,
        history_of: impl Fn(E) -> Option<u64>,
    ) -> Self {
        let body_set = bodies.iter().copied().collect();
        let bodies_hs = bodies.iter().filter_map(|&b| history_of(b)).collect();
        Self {
            hs,
            bodies,
            body_set,
            bodies_hs,
            match_options,
            ..Self::default()
        }
    }

    /// The history the model lives in.
    pub fn get_hs(&self) -> Option<u64> {
        self.hs
    }

    /// The bodies to look in.
    pub fn get_bodies(&self) -> &[E] {
        &self.bodies
    }

    /// The bodies to look in, as a set.
    pub fn get_body_set(&self) -> &BTreeSet<E> {
        &self.body_set
    }

    /// The histories the bodies live in.
    pub fn get_bodies_hs(&self) -> &BTreeSet<u64> {
        &self.bodies_hs
    }

    /// The match options.
    pub fn get_match_options(&self) -> u32 {
        self.match_options
    }

    /// Sets the match options.
    pub fn set_match_options(&mut self, options: u32) {
        self.match_options = options;
    }

    /// Makes matching compare secondary ids.
    pub fn match_secondary_ids(&mut self) {
        self.match_options |= MATCH_SECONDARY_IDS;
    }

    /// The match version.
    pub fn match_version(&self) -> u32 {
        self.match_version
    }

    /// Sets the match version.
    pub fn set_match_version(&mut self, version: u32) {
        self.match_version = version;
    }

    /// Whether local modifiers are ignored.
    pub fn ignore_local_modifer(&self) -> bool {
        self.ignore_local_modifier
    }

    /// Sets whether local modifiers are ignored.
    pub fn set_ignore_local_modifer(&mut self, on: bool) {
        self.ignore_local_modifier = on;
    }

    /// The entries of `info` kept for matching at `level` (with `positive_only`), made
    /// and kept on first use: an entry is left out when one kept before it already
    /// matches it at that level.
    pub fn find_local_tag_data_set(
        &mut self,
        info: &TagInfo,
        positive_only: bool,
        level: u32,
    ) -> &[TagData] {
        self.local_tag_data_cache
            .entry((TagInfoKey(info.clone()), positive_only, level))
            .or_insert_with(|| {
                let mut kept: Vec<TagData> = Vec::new();
                for e in info.iter() {
                    if !kept
                        .iter()
                        .any(|k| local_tag_data_equal(e, k, level, positive_only))
                    {
                        kept.push(e.clone());
                    }
                }
                kept
            })
    }

    /// Forgets every entry set [`Self::find_local_tag_data_set`] kept.
    pub fn clear_local_tag_data_cache(&mut self) {
        self.local_tag_data_cache.clear();
    }

    /// The parameter-direction computer vertex matching uses.
    pub fn uv_computer(&self) -> Option<&FaceUvDataComputer<E>> {
        self.uv_computer.as_ref()
    }

    /// Sets the parameter-direction computer vertex matching uses.
    pub fn set_uv_computer(&mut self, computer: Option<FaceUvDataComputer<E>>) {
        self.uv_computer = computer;
    }

    /// The entities a match may return.
    pub fn candidate_entities(&mut self) -> &mut Vec<E> {
        &mut self.candidate_entities
    }

    /// The operation ids that make a body a primary match.
    pub fn primary_body_operation_ids(&self) -> &[Vec<u8>] {
        &self.primary_body_operation_ids
    }

    /// Sets the operation ids that make a body a primary match.
    pub fn set_primary_body_operation_ids(&mut self, ids: Vec<Vec<u8>>) {
        self.primary_body_operation_ids = ids;
    }

    /// The reparent operation ids.
    pub fn get_reparent_operation_ids(&self) -> &BTreeSet<u64> {
        &self.reparent_operation_ids
    }

    /// Sets the reparent operation ids.
    pub fn set_reparent_operation_ids(&mut self, ids: &BTreeSet<u64>) {
        self.reparent_operation_ids = ids.clone();
    }

    /// Caches an entity's information.
    pub fn cache_entity_info(&mut self, entity: E, info: (E, i32)) {
        self.entity_info.insert(entity, info);
    }

    /// The cached information of an entity.
    pub fn find_entity_info(&self, entity: E) -> Option<(E, i32)> {
        self.entity_info.get(&entity).copied()
    }

    /// Caches an entity's own naming information.
    pub fn cache_entity_generic_tag_info(&mut self, entity: E, info: TagInfo) {
        self.entity_generic_tag_info.insert(entity, info);
    }

    /// The cached own naming information of an entity.
    pub fn find_entity_generic_tag_info(&self, entity: E) -> Option<&TagInfo> {
        self.entity_generic_tag_info.get(&entity)
    }

    /// The edges recorded for a face; an empty set is made for a face seen first.
    pub fn find_face_edges(&mut self, face: E) -> &mut BTreeSet<E> {
        self.face_edges.entry(face).or_default()
    }

    /// Records the results for naming information. Information without entries is not
    /// recorded; information already recorded keeps its first results.
    pub fn record_tag_info_result_map(&mut self, info: &TagInfo, results: &[RichMatchResult<E>]) {
        if info.is_empty() {
            return;
        }
        self.tag_info_results
            .entry(TagInfoKey(info.clone()))
            .or_insert_with(|| results.to_vec());
    }

    /// The results recorded for naming information.
    pub fn find_tag_info_result_map(&self, info: &TagInfo) -> Option<&[RichMatchResult<E>]> {
        self.tag_info_results
            .get(&TagInfoKey(info.clone()))
            .map(Vec::as_slice)
    }

    /// Records the results for a tag index. Index -1 is not recorded; an index already
    /// recorded keeps its first results.
    pub fn record_tag_index_result_map(&mut self, index: i32, results: &[RichMatchResult<E>]) {
        if index == -1 {
            return;
        }
        self.tag_index_result_map
            .entry(index)
            .or_insert_with(|| results.to_vec());
    }

    /// The results recorded for a tag index.
    pub fn find_tag_index_result_map(&self, index: i32) -> Option<&[RichMatchResult<E>]> {
        self.tag_index_result_map.get(&index).map(Vec::as_slice)
    }

    /// The results recorded for each tag index.
    pub fn tag_index_result_map(&mut self) -> &mut BTreeMap<i32, Vec<RichMatchResult<E>>> {
        &mut self.tag_index_result_map
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_context_has_the_default_options_and_version() {
        let c: MatchContext<u32> = MatchContext::default();
        assert_eq!(c.get_match_options(), 5);
        assert_eq!(c.match_version(), 2);
        assert!(!c.ignore_local_modifer());
    }

    #[test]
    fn bodies_make_the_set_and_their_histories() {
        let mut c = MatchContext::new(Some(9), vec![3, 1, 3], 0, |b| Some(b as u64 * 10));
        assert_eq!(c.get_bodies(), &[3, 1, 3]);
        assert_eq!(c.get_body_set().len(), 2);
        assert_eq!(
            c.get_bodies_hs().iter().copied().collect::<Vec<_>>(),
            vec![10, 30]
        );
        c.match_secondary_ids();
        assert_eq!(c.get_match_options(), 2);
    }

    #[test]
    fn results_are_recorded_once_and_not_for_empty_information() {
        let mut c: MatchContext<u32> = MatchContext::default();
        let info = TagInfo::from(vec![TagData::new(b"a", 0, vec![1], 0)]);
        let r = [RichMatchResult {
            entity: 4,
            confidence: 1,
        }];
        c.record_tag_info_result_map(&info, &r);
        c.record_tag_info_result_map(&info, &[]);
        assert_eq!(c.find_tag_info_result_map(&info), Some(&r[..]));
        c.record_tag_info_result_map(&TagInfo::new(), &r);
        assert!(c.find_tag_info_result_map(&TagInfo::new()).is_none());
    }

    #[test]
    fn entity_caches_and_face_edges() {
        let mut c: MatchContext<u32> = MatchContext::default();
        assert!(c.find_entity_info(1).is_none());
        c.cache_entity_info(1, (2, 3));
        assert_eq!(c.find_entity_info(1), Some((2, 3)));
        c.find_face_edges(7).insert(8);
        assert!(c.find_face_edges(7).contains(&8));
    }

    #[test]
    fn tag_index_results_skip_minus_one_and_keep_the_first() {
        let mut c: MatchContext<u32> = MatchContext::default();
        let r = |e| RichMatchResult {
            entity: e,
            confidence: 1,
        };
        c.record_tag_index_result_map(-1, &[r(1)]);
        assert!(c.find_tag_index_result_map(-1).is_none());
        c.record_tag_index_result_map(3, &[r(1)]);
        c.record_tag_index_result_map(3, &[r(2)]);
        assert_eq!(c.find_tag_index_result_map(3), Some(&[r(1)][..]));
        let copy = c.clone();
        assert_eq!(copy.find_tag_index_result_map(3), Some(&[r(1)][..]));
    }

    #[test]
    fn local_tag_data_sets_drop_entries_matched_by_one_kept_earlier() {
        let mut c: MatchContext<u32> = MatchContext::default();
        let info = TagInfo::from(vec![
            TagData::new(b"7", 1, vec![4], 0),
            TagData::new(b"7", 2, vec![4], 0),
            TagData::new(b"8", 1, vec![4], 0),
        ]);
        // Level 1 compares names (and approach ids) only.
        assert_eq!(c.find_local_tag_data_set(&info, false, 1).len(), 2);
        // Level 3 also compares secondary ids.
        assert_eq!(c.find_local_tag_data_set(&info, false, 3).len(), 3);
        c.clear_local_tag_data_cache();
        assert_eq!(
            c.find_local_tag_data_set(&info, false, 1)[1].primary_id,
            b"8"
        );
    }

    #[test]
    fn the_uv_computer_can_be_set_and_cleared() {
        let mut c: MatchContext<u32> = MatchContext::default();
        assert!(c.uv_computer().is_none());
        c.set_uv_computer(Some(FaceUvDataComputer::default()));
        assert!(c.uv_computer().is_some());
        c.set_uv_computer(None);
        assert!(c.uv_computer().is_none());
    }
}

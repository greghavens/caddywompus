//! The naming information of one entity: its list of naming entries ([`TagData`]) and a
//! partial-matching mark.
//!
//! A naming tag ([`crate::tags::GenericTagAttribDef`]) holds one of these. The list reads
//! like a vector of entries; the methods here are the edits the tracking layer makes to
//! all entries at once.

use std::collections::{BTreeMap, BTreeSet};
use std::ops::{Deref, DerefMut};

use crate::asm_interface::TextIn;
use crate::asm_operation_context::ASMOperationContext;
use crate::enums::OperationType;
use crate::restore_context::RestoreContext;
use crate::tags::{IRecipeStream, TagData, TagError, TagReader, TagWriter};

/// Match level bit: equal primary ids and approach ids.
pub const MATCH_PRIMARY: u32 = 1;
/// Match level bit: equal secondary ids.
pub const MATCH_SECONDARY: u32 = 2;
/// Match level bit: equal operation ids.
pub const MATCH_OPERATIONS: u32 = 4;
/// Match level bit: during a join, every stored operation id present (either sign) in the
/// probe's.
pub const MATCH_JOIN_OPERATIONS: u32 = 8;
/// The level a match is raised to when partial matching is on.
pub const MATCH_PARTIAL_LEVEL: u32 = MATCH_PRIMARY | MATCH_SECONDARY | MATCH_JOIN_OPERATIONS;
/// The level that counts every matching entry.
pub const MATCH_ALL_LEVEL: u32 = MATCH_PRIMARY | MATCH_SECONDARY | MATCH_OPERATIONS;

/// Whether a probe entry matches a stored entry at a level. Level 0 means primary plus
/// operations. With `positive_only`, operation lists are compared on their positive ids
/// alone.
pub fn local_tag_data_equal(
    probe: &TagData,
    stored: &TagData,
    level: u32,
    positive_only: bool,
) -> bool {
    let level = if level == 0 {
        MATCH_PRIMARY | MATCH_OPERATIONS
    } else {
        level
    };
    if level & MATCH_PRIMARY != 0
        && (probe.approach_id != stored.approach_id
            || probe.primary_id_len != stored.primary_id_len
            || probe.primary_id != stored.primary_id)
    {
        return false;
    }
    if level & MATCH_SECONDARY != 0 && probe.secondary_id != stored.secondary_id {
        return false;
    }
    if level & MATCH_OPERATIONS != 0 {
        let same = if positive_only {
            let pos = |ops: &[i32]| ops.iter().copied().filter(|&o| o > 0).collect::<Vec<_>>();
            pos(&probe.operation_ids) == pos(&stored.operation_ids)
        } else {
            probe.operation_ids == stored.operation_ids
        };
        if !same {
            return false;
        }
    }
    if level & MATCH_JOIN_OPERATIONS != 0
        && ASMOperationContext::is_current_operation(OperationType::Join.code())
        && !stored.operation_ids.is_empty()
    {
        let probe_ops = &probe.operation_ids;
        return stored
            .operation_ids
            .iter()
            .all(|&u| probe_ops.iter().any(|&p| p == u || p == u.wrapping_neg()));
    }
    true
}

/// The naming entries of one entity.
///
/// Equality compares the entries in order; the partial-matching mark is not part of it.
#[derive(Clone, Debug, Default)]
pub struct TagInfo {
    tag_data: Vec<TagData>,
    partial_matching: bool,
}

impl PartialEq for TagInfo {
    fn eq(&self, other: &Self) -> bool {
        self.tag_data.len() == other.tag_data.len()
            && self
                .tag_data
                .iter()
                .zip(&other.tag_data)
                .all(|(a, b)| a == b)
    }
}

impl Deref for TagInfo {
    type Target = Vec<TagData>;
    fn deref(&self) -> &Vec<TagData> {
        &self.tag_data
    }
}

impl DerefMut for TagInfo {
    fn deref_mut(&mut self) -> &mut Vec<TagData> {
        &mut self.tag_data
    }
}

impl From<Vec<TagData>> for TagInfo {
    fn from(tag_data: Vec<TagData>) -> Self {
        Self {
            tag_data,
            partial_matching: false,
        }
    }
}

impl<'a> IntoIterator for &'a TagInfo {
    type Item = &'a TagData;
    type IntoIter = std::slice::Iter<'a, TagData>;
    fn into_iter(self) -> Self::IntoIter {
        self.tag_data.iter()
    }
}

impl FromIterator<TagData> for TagInfo {
    fn from_iter<I: IntoIterator<Item = TagData>>(iter: I) -> Self {
        Self::from(iter.into_iter().collect::<Vec<_>>())
    }
}

impl From<TagData> for TagInfo {
    /// Information with one entry.
    fn from(tag_data: TagData) -> Self {
        Self::from(vec![tag_data])
    }
}

impl TagInfo {
    /// Information with no entries.
    pub fn new() -> Self {
        Self::default()
    }

    /// Whether there are no entries.
    pub fn is_empty(&self) -> bool {
        self.tag_data.is_empty()
    }

    /// The number of entries.
    pub fn get_number_of_tag_data(&self) -> usize {
        self.tag_data.len()
    }

    /// A copy of the entries.
    pub fn get_tag_data_list(&self) -> Vec<TagData> {
        self.tag_data.clone()
    }

    /// Removes every entry.
    pub fn empty_tag_data(&mut self) {
        self.tag_data.clear();
    }

    /// Adds an entry; with `unique` set, only when no equal entry is present.
    pub fn add_tag_data(&mut self, tag_data: TagData, unique: bool) {
        if unique && self.tag_data.contains(&tag_data) {
            return;
        }
        self.tag_data.push(tag_data);
    }

    /// Whether any entry has operation ids.
    pub fn has_operation_ids(&self) -> bool {
        self.tag_data.iter().any(|t| !t.operation_ids.is_empty())
    }

    /// Whether the partial-matching mark is set.
    pub fn is_partial_matching_on(&self) -> bool {
        self.partial_matching
    }

    /// Sets the partial-matching mark.
    pub fn set_partial_matching(&mut self, on: bool) {
        self.partial_matching = on;
    }

    /// Gives every entry the same operation ids.
    pub fn set_operation_ids(&mut self, ids: &[i32]) {
        for t in &mut self.tag_data {
            t.set_operation_id(ids);
        }
    }

    /// Adds an operation id at the end of every entry's list (despite the name).
    pub fn prepend_operation_id(&mut self, id: i32) {
        for t in &mut self.tag_data {
            t.prepend_operation_id(id);
        }
    }

    /// For each entry and each id in turn: removes the id's first occurrence, then adds
    /// it at the end.
    pub fn prepend_operation_ids(&mut self, ids: &[i32]) {
        if ids.is_empty() {
            return;
        }
        for t in &mut self.tag_data {
            for &id in ids {
                t.strip_operation_id(id);
                t.operation_ids.push(id);
            }
        }
    }

    /// Adds to `out` every negative operation id it does not hold yet, in entry order.
    pub fn get_negative_operation_ids(&self, out: &mut Vec<i32>) {
        for t in &self.tag_data {
            for &op in &t.operation_ids {
                if op < 0 && !out.contains(&op) {
                    out.push(op);
                }
            }
        }
    }

    /// Adds every operation id to a set.
    pub fn get_all_operation_ids_set(&self, out: &mut BTreeSet<i32>) {
        for t in &self.tag_data {
            out.extend(t.operation_ids.iter().copied());
        }
    }

    /// Adds every operation id to a list, repeats included.
    pub fn get_all_operation_ids(&self, out: &mut Vec<i32>) {
        for t in &self.tag_data {
            out.extend(t.operation_ids.iter().copied());
        }
    }

    /// Removes the first occurrence of an operation id from every entry.
    pub fn strip_operation_id(&mut self, id: i32) {
        for t in &mut self.tag_data {
            t.strip_operation_id(id);
        }
    }

    /// Removes a set of operation ids, rebuilding the list without repeats.
    ///
    /// With `by_primary_id` set, an entry whose primary id reads as a number in the set is
    /// dropped whole. Every other entry loses the listed operation ids, except that an
    /// entry left with none keeps its ids unchanged. An entry equal to one already kept
    /// is dropped. An empty set changes nothing.
    pub fn strip_operation_ids(&mut self, ids: &BTreeSet<i32>, by_primary_id: bool) {
        if ids.is_empty() {
            return;
        }
        let old = std::mem::take(&mut self.tag_data);
        for mut t in old {
            if by_primary_id {
                let mut n = -1;
                to_int_id(&t.primary_id, &mut n);
                if ids.contains(&n) {
                    continue;
                }
            }
            let kept: Vec<i32> = t
                .operation_ids
                .iter()
                .copied()
                .filter(|op| !ids.contains(op))
                .collect();
            if !kept.is_empty() {
                t.operation_ids = kept;
            }
            if !self.tag_data.contains(&t) {
                self.tag_data.push(t);
            }
        }
    }

    /// Replaces every occurrence of `from` with `to` in every entry.
    pub fn update_operation_id(&mut self, from: i32, to: i32) {
        for t in &mut self.tag_data {
            t.update_operation_id(from, to);
        }
    }

    /// Maps the operation ids by magnitude, keeping signs.
    ///
    /// An empty map clears every entry's ids. Otherwise an id with no mapping is kept when
    /// `keep_unmapped` is set and dropped when it is not.
    pub fn update_operation_ids(&mut self, map: &BTreeMap<i32, i32>, keep_unmapped: bool) {
        if map.is_empty() {
            self.set_operation_ids(&[]);
            return;
        }
        for t in &mut self.tag_data {
            let mut out = Vec::with_capacity(t.operation_ids.len());
            for &op in &t.operation_ids {
                match map.get(&op.wrapping_abs()) {
                    Some(&to) => out.push(if op < 0 { to.wrapping_neg() } else { to }),
                    None if keep_unmapped => out.push(op),
                    None => {}
                }
            }
            t.operation_ids = out;
        }
    }

    /// Replaces the primary id `from` with `to` in every entry that has it.
    pub fn update_primary_id(&mut self, from: &[u8], to: &[u8]) {
        for t in &mut self.tag_data {
            t.update_primary_id(from, to);
        }
    }

    /// Replaces each entry's primary id by the first pair whose first part equals it.
    pub fn update_primary_id_pairs(&mut self, pairs: &[(Vec<u8>, Vec<u8>)]) {
        for t in &mut self.tag_data {
            t.update_primary_id_pairs(pairs);
        }
    }

    /// The order: fewer entries first; with equal counts, the first entry that differs
    /// decides.
    pub fn less_than(&self, other: &Self) -> bool {
        if self.tag_data.len() != other.tag_data.len() {
            return self.tag_data.len() < other.tag_data.len();
        }
        for (a, b) in self.tag_data.iter().zip(&other.tag_data) {
            if a.less_than(b) {
                return true;
            }
            if a != b {
                return false;
            }
        }
        false
    }

    /// Neither equal nor ordered before.
    pub fn greater_than(&self, other: &Self) -> bool {
        self != other && !self.less_than(other)
    }

    fn match_entries(
        &self,
        other: &Self,
        mut level: u32,
        positive_only: bool,
        mut out: Option<&mut Vec<TagData>>,
        stop_at_first: bool,
    ) -> u32 {
        if self == other {
            if let Some(out) = out {
                *out = self.tag_data.clone();
            }
            return self.tag_data.len() as u32;
        }
        let partial = |info: &Self| {
            info.partial_matching && info.tag_data.iter().any(TagData::is_partial_matching_on)
        };
        if if self.partial_matching {
            partial(self)
        } else {
            partial(other)
        } {
            level = MATCH_PARTIAL_LEVEL;
        }
        let mut count = 0u32;
        for probe in &other.tag_data {
            let found = self
                .tag_data
                .iter()
                .any(|stored| local_tag_data_equal(probe, stored, level, positive_only));
            if found {
                count += 1;
                match out.as_deref_mut() {
                    None if stop_at_first => break,
                    None => {}
                    Some(out) => out.push(probe.clone()),
                }
                if level == MATCH_ALL_LEVEL {
                    continue;
                }
            }
            if out.is_none() && count > 0 {
                break;
            }
        }
        count
    }

    /// How many of `other`'s entries match one of these at `level`: every entry when the
    /// lists are equal; otherwise, unless the level counts every match, the search stops
    /// at the first. Partial matching on this information (or, when it is off here, on
    /// `other`) with a marked entry raises the level to the partial level.
    pub fn match_tag_info(
        &self,
        other: &Self,
        level: u32,
        positive_only: bool,
        stop_at_first: bool,
    ) -> u32 {
        self.match_entries(other, level, positive_only, None, stop_at_first)
    }

    /// Collects `other`'s entries that match one of these at `level` (all of these when
    /// the lists are equal).
    pub fn match_tag_info_into(
        &self,
        other: &Self,
        level: u32,
        positive_only: bool,
        out: &mut Vec<TagData>,
    ) {
        self.match_entries(other, level, positive_only, Some(out), false);
    }

    /// A diagnostic description: each entry, numbered, with its own description.
    pub fn debug(&self) -> String {
        let mut out = String::new();
        for (i, t) in self.tag_data.iter().enumerate() {
            out.push_str(&format!("\tentry [{i}]\n"));
            out.push_str(&t.debug());
        }
        out
    }

    /// Appends each entry's one-line description.
    pub fn debug_output(&self, out: &mut String) {
        for t in &self.tag_data {
            t.debug_output(out);
        }
    }

    /// Appends the text form: a space and the entry count, then for each entry a space
    /// and its text form.
    pub fn save_to_string(&self, out: &mut Vec<u8>) -> bool {
        out.extend_from_slice(format!(" {}", self.tag_data.len()).as_bytes());
        for t in &self.tag_data {
            out.push(b' ');
            if !t.save_to_string(out) {
                return false;
            }
        }
        true
    }

    /// Replaces the entries with those of the text form: an unsigned count, then that
    /// many entries. After a failed entry the rest are added empty without reading.
    pub fn restore_from_string(
        &mut self,
        t: &mut TextIn<'_>,
        version: i32,
        ctx: &mut RestoreContext,
    ) -> Result<bool, TagError> {
        let mut count = 0u64;
        t.read_u64(&mut count);
        self.tag_data.clear();
        let mut ok = true;
        for _ in 0..count {
            let mut entry = TagData::default();
            if ok {
                ok = entry.restore_from_string(t, version, ctx)?;
            }
            self.tag_data.push(entry);
        }
        Ok(ok)
    }

    /// Writes the entry count, then each entry, to a recipe stream.
    pub fn save_recipe(&self, stream: &mut dyn IRecipeStream) {
        stream.write_int(self.tag_data.len() as i32);
        for t in &self.tag_data {
            t.save_recipe(stream);
        }
    }

    /// Reads an entry count (zero or below reads none) and that many entries from a
    /// recipe stream, adding them after the entries already held.
    pub fn restore_recipe(&mut self, stream: &mut dyn IRecipeStream) {
        let mut count = 0i32;
        stream.read_int(&mut count);
        for _ in 0..count.max(0) {
            let mut t = TagData::default();
            t.restore_recipe(stream);
            self.tag_data.push(t);
        }
    }

    /// Writes the entry count, then each entry, in the body-file form.
    pub fn save(&self, writer: &mut TagWriter) -> Result<(), TagError> {
        writer.write_int(self.tag_data.len() as i32);
        for t in &self.tag_data {
            t.save(writer)?;
        }
        Ok(())
    }

    /// Replaces the entries with an entry count and that many entries read in the
    /// body-file form; a negative count fails the load.
    pub fn restore(
        &mut self,
        reader: &mut TagReader<'_>,
        outer_version: i32,
    ) -> Result<(), TagError> {
        self.tag_data.clear();
        let count = usize::try_from(reader.read_int()?).map_err(|_| TagError::NegativeCount)?;
        for _ in 0..count {
            self.tag_data.push(TagData::restore(reader, outer_version)?);
        }
        Ok(())
    }
}

/// Reads a primary id as a number: only the digits 0–9 are accepted, and up to 19 of
/// them; anything else leaves `out` unchanged and fails. An empty id reads as 0. The
/// value saturates at the 32-bit limit.
pub fn to_int_id(id: &[u8], out: &mut i32) -> bool {
    if id.len() >= 20 || !id.iter().all(u8::is_ascii_digit) {
        return false;
    }
    let mut v: i64 = 0;
    for d in id {
        v = (v * 10 + i64::from(d - b'0')).min(i64::from(i32::MAX));
    }
    *out = v as i32;
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(id: &str, ops: &[i32]) -> TagData {
        TagData::new(id.as_bytes(), 0, ops.to_vec(), 0)
    }

    #[test]
    fn unique_adds_skip_equal_entries() {
        let mut info = TagInfo::new();
        info.add_tag_data(entry("1", &[2]), true);
        info.add_tag_data(entry("1", &[2]), true);
        assert_eq!(info.get_number_of_tag_data(), 1);
        info.add_tag_data(entry("1", &[2]), false);
        assert_eq!(info.len(), 2);
        info.empty_tag_data();
        assert!(info.is_empty());
        assert!(!info.has_operation_ids());
    }

    #[test]
    fn equality_ignores_the_mark() {
        let mut a = TagInfo::from(entry("1", &[2]));
        let b = TagInfo::from(entry("1", &[2]));
        a.set_partial_matching(true);
        assert!(a.is_partial_matching_on());
        assert_eq!(a, b);
        let longer = TagInfo::from(vec![entry("1", &[2]), entry("0", &[])]);
        assert!(a.less_than(&longer) && longer.greater_than(&a));
        let other = TagInfo::from(entry("2", &[2]));
        assert!(a.less_than(&other) && !other.less_than(&a));
    }

    #[test]
    fn operation_id_edits() {
        let mut info = TagInfo::from(vec![entry("1", &[5, -3, 5]), entry("2", &[])]);
        info.prepend_operation_ids(&[5, 8]);
        assert_eq!(info[0].operation_ids, vec![-3, 5, 5, 8]);
        assert_eq!(info[1].operation_ids, vec![5, 8]);
        let mut neg = vec![-9];
        info.get_negative_operation_ids(&mut neg);
        assert_eq!(neg, vec![-9, -3]);
        let mut all = Vec::new();
        info.get_all_operation_ids(&mut all);
        assert_eq!(all.len(), 6);
        let mut set = BTreeSet::new();
        info.get_all_operation_ids_set(&mut set);
        assert_eq!(set, BTreeSet::from([-3, 5, 8]));

        info.update_operation_ids(&BTreeMap::from([(3, 30)]), false);
        assert_eq!(info[0].operation_ids, vec![-30]);
        assert!(info[1].operation_ids.is_empty());
        info.update_operation_ids(&BTreeMap::new(), true);
        assert!(!info.has_operation_ids());
    }

    #[test]
    fn stripping_a_set_keeps_lone_ids_drops_repeats_and_named_entries() {
        let mut info = TagInfo::from(vec![
            entry("1", &[4, 7]),
            entry("1", &[7]),
            entry("2", &[4]),
            entry("9", &[1]),
        ]);
        info.strip_operation_ids(&BTreeSet::from([4, 9]), true);
        // "1" [4,7] becomes [7]; the second "1" [7] then repeats it; "2" keeps its lone 4;
        // "9" is named by the set.
        assert_eq!(info.len(), 2);
        assert_eq!(info[0].operation_ids, vec![7]);
        assert_eq!(info[1].operation_ids, vec![4]);
    }

    #[test]
    fn matching_levels() {
        let mine = TagInfo::from(vec![entry("1", &[4, -5]), entry("2", &[6])]);
        let theirs = TagInfo::from(vec![entry("1", &[4]), entry("2", &[6]), entry("3", &[])]);
        // Primary and secondary only: "1" and "2" match; without collecting, the first is
        // enough.
        assert_eq!(mine.match_tag_info(&theirs, 3, false, false), 1);
        assert_eq!(
            mine.match_tag_info(&theirs, MATCH_ALL_LEVEL, false, false),
            1
        );
        assert_eq!(
            mine.match_tag_info(&theirs, MATCH_ALL_LEVEL, true, false),
            2
        );
        let mut out = Vec::new();
        mine.match_tag_info_into(&theirs, 3, false, &mut out);
        assert_eq!(out.len(), 2);
        assert_eq!(mine.match_tag_info(&mine.clone(), 0, false, false), 2);
        let mut same = Vec::new();
        mine.match_tag_info_into(&mine.clone(), 0, false, &mut same);
        assert_eq!(same, mine.get_tag_data_list());
        // Level 0 is primary plus operations.
        assert_eq!(mine.match_tag_info(&theirs, 0, false, false), 1);
        assert_eq!(
            mine.match_tag_info(&TagInfo::from(entry("1", &[9])), 0, false, false),
            0
        );
    }

    #[test]
    fn partial_marks_raise_the_level() {
        let mut mine = TagInfo::from(entry("1", &[4]));
        let other = TagInfo::from(entry("1", &[7]));
        assert_eq!(mine.match_tag_info(&other, 0, false, false), 0);
        mine.set_partial_matching(true);
        mine[0].set_partial_matching(true);
        assert_eq!(mine.match_tag_info(&other, 0, false, false), 1);
    }

    #[test]
    fn text_form_round_trips_and_repairs_broken_ids() {
        let info = TagInfo::from(vec![
            TagData::new(b"ab", 3, vec![1234, -5], 7),
            TagData::new(b"", 0, vec![], 0),
        ]);
        let mut text = Vec::new();
        assert!(info.save_to_string(&mut text));
        assert_eq!(text, b" 2  2 a b 3 2 1234 -5 7  0 0 0 0".to_vec());
        let mut back = TagInfo::from(entry("old", &[]));
        let mut ctx = RestoreContext::new();
        let mut t = TextIn::from_bytes(&text);
        assert_eq!(back.restore_from_string(&mut t, 3, &mut ctx), Ok(true));
        assert_eq!(back, info);
        assert!(!ctx.detected_bad_oper_id());

        let mut repaired = TagData::default();
        let mut ctx = RestoreContext::new();
        ctx.set_need_repair_oper_id_on_load(true);
        let broken = b" 1 7 0 1 12,345 9";
        assert_eq!(
            repaired.restore_from_string(&mut TextIn::from_bytes(broken), 3, &mut ctx),
            Ok(true)
        );
        assert!(ctx.detected_bad_oper_id());
        assert_eq!(repaired.operation_ids, vec![12_345]);
        assert_eq!(repaired.approach_id, 9);

        let mut v1 = TagData::default();
        let mut ctx = RestoreContext::new();
        let old = b" 42 5 1 8 99";
        assert_eq!(
            v1.restore_from_string(&mut TextIn::from_bytes(old), 1, &mut ctx),
            Ok(true)
        );
        assert_eq!(v1.primary_id, b"42");
        assert_eq!(v1.secondary_id, 5);
        assert_eq!(v1.operation_ids, vec![8]);
        assert_eq!(v1.approach_id, 0);
    }

    #[test]
    fn debug_lists_every_entry() {
        let info = TagInfo::from(vec![entry("7", &[1, -2]), entry("8", &[])]);
        let text = info.debug();
        assert!(text.contains("entry [1]"));
        assert!(text.contains("operations: [ 1 -2 ]"));
    }

    #[test]
    fn primary_ids_read_as_digits_only() {
        let mut n = -1;
        assert!(to_int_id(b"", &mut n) && n == 0);
        assert!(to_int_id(b"99999999999", &mut n) && n == i32::MAX);
        n = -1;
        assert!(!to_int_id(b"-1", &mut n) && n == -1);
        assert!(!to_int_id(b"12345678901234567890", &mut n));
    }

    #[test]
    fn the_body_form_replaces_the_entries_and_refuses_a_negative_count() {
        let info = TagInfo::from(vec![
            TagData::new(b"7", 1, vec![4, -2], 0),
            TagData::new(b"8", 0, vec![], 3),
        ]);
        let mut w = TagWriter::new();
        info.save(&mut w).unwrap();
        let bytes = w.into_bytes();
        let mut back = TagInfo::from(vec![TagData::new(b"old", 0, vec![], 0)]);
        back.restore(&mut TagReader::new(&bytes), 3).unwrap();
        assert_eq!(back, info);
        let mut w = TagWriter::new();
        w.write_int(-1);
        let neg = w.into_bytes();
        assert_eq!(
            back.restore(&mut TagReader::new(&neg), 3),
            Err(TagError::NegativeCount)
        );
    }

    #[test]
    fn the_compact_description_lists_each_entry_on_its_own_line() {
        let info = TagInfo::from(vec![
            TagData::new(b"7", 1, vec![4, -2], 0),
            TagData::new(b"8", 0, vec![], 3),
        ]);
        let mut out = String::new();
        info.debug_output(&mut out);
        assert_eq!(
            out,
            "primary=7 secondary=1 approach=0 ops=[4,-2,]\nprimary=8 secondary=0 approach=3 ops=[]\n"
        );
    }
}

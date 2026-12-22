//! Timeline queries (design-structure.md §5.1–§5.3): the items the timeline currently
//! represents, marker positions, roll targets and reorder windows.
//!
//! The timeline holds nodes in timeline order: features, sketches, occurrence creations,
//! snapshots and group nodes (a group's node sits before its first member). The
//! *represented* items are what `Timeline.item`/`count` show: a collapsed group is one
//! item and hides its members; an expanded group's own node is not represented (index
//! −1) and its members are shown one by one.
//!
//! The marker is kept as a flattened node position. `markerPosition` counts the leading
//! represented items that are not rolled back (a group is rolled back only when all its
//! members are); setting a position rolls forward to just
//! after the item at `value − 1` or backward to just before the item at `value`, so a
//! collapsed group rolls as a unit and an expanded group's members can be separated.

use std::collections::BTreeSet;

use crate::state::{EntryData, Node, State};

impl State {
    /// Whether entry `index` is shown as its own timeline item.
    pub fn is_represented(&self, index: u64) -> bool {
        let Some(e) = self.entry(index) else {
            return false;
        };
        match &e.data {
            EntryData::Group { collapsed, .. } => *collapsed,
            _ => match e.parent_group {
                Some(g) => matches!(
                    self.entry(g).map(|g| &g.data),
                    Some(EntryData::Group {
                        collapsed: false,
                        ..
                    })
                ),
                None => true,
            },
        }
    }

    /// The represented items in timeline order, by entry index.
    pub fn represented(&self) -> Vec<u64> {
        self.entries
            .iter()
            .map(|e| e.index)
            .filter(|i| self.is_represented(*i))
            .collect()
    }

    /// `TimelineObject.index`: the item index, or −1 when the entry is not represented.
    pub fn item_index(&self, index: u64) -> i64 {
        self.represented()
            .iter()
            .position(|i| *i == index)
            .map_or(-1, |p| i64::try_from(p).unwrap_or(i64::MAX))
    }

    /// The item that shows entry `index`: the entry itself, or its collapsed group.
    pub fn item_of(&self, index: u64) -> Option<u64> {
        if self.is_represented(index) {
            return Some(index);
        }
        let e = self.entry(index)?;
        if e.is_group() {
            return None;
        }
        e.parent_group.filter(|g| self.is_represented(*g))
    }

    /// The first and last flattened positions of an item.
    pub fn item_bounds(&self, index: u64) -> Option<(usize, usize)> {
        let span = self.span_positions(index);
        Some((*span.first()?, *span.last()?))
    }

    /// `Timeline.markerPosition`: the number of leading represented items that are not
    /// rolled back. A collapsed group counts as live while any member is live, so a group
    /// collapsed with the marker between its members counts as live.
    pub fn marker_position(&self) -> usize {
        self.represented()
            .into_iter()
            .take_while(|i| !self.is_rolled_back(*i))
            .count()
    }

    /// The flattened marker for an item position: forward rolls to just after the item
    /// at `position − 1`, backward to just before the item at `position`; `count` is the
    /// end.
    pub fn flat_marker_for(&self, position: usize) -> Option<usize> {
        let items = self.represented();
        if position > items.len() {
            return None;
        }
        if position == items.len() {
            return Some(self.entries.len());
        }
        let current = self.marker_position();
        if position > current {
            let (_, last) = self.item_bounds(items[position - 1])?;
            Some(last + 1)
        } else {
            let (first, _) = self.item_bounds(items[position])?;
            Some(first)
        }
    }

    /// The flattened marker for `rollTo`: before (`true`) or after (`false`) the item.
    pub fn roll_target(&self, index: u64, before: bool) -> Option<usize> {
        let (first, last) = self.item_bounds(index)?;
        Some(if before { first } else { last + 1 })
    }

    /// The entries an entry consumes: recorded dependencies and the owners of the
    /// parameters its own parameters reference.
    pub fn suppliers_of(&self, index: u64) -> BTreeSet<u64> {
        let mut out: BTreeSet<u64> = self
            .deps
            .iter()
            .filter(|d| d.consumer == index)
            .map(|d| d.supplier)
            .collect();
        for p in self.params.owned_by(index) {
            for q in self.param_closure_dependencies(p) {
                if let Some(owner) = self.param_owner_entry(q)
                    && owner != index
                {
                    out.insert(owner);
                }
            }
        }
        out
    }

    /// The entries that consume an entry.
    pub fn consumers_of(&self, index: u64) -> BTreeSet<u64> {
        self.entries
            .iter()
            .map(|e| e.index)
            .filter(|e| *e != index && self.suppliers_of(*e).contains(&index))
            .collect()
    }

    /// The parameters `index` references, transitively.
    fn param_closure_dependencies(&self, index: u64) -> BTreeSet<u64> {
        let mut seen = BTreeSet::new();
        let mut stack = self.params.dependencies(index);
        while let Some(p) = stack.pop() {
            if seen.insert(p) {
                stack.extend(self.params.dependencies(p));
            }
        }
        seen
    }

    /// The entry that owns a model parameter.
    pub fn param_owner_entry(&self, index: u64) -> Option<u64> {
        match &self.params.record(index)?.owner {
            crate::params::ParamOwner::Model { entry, .. } => *entry,
            crate::params::ParamOwner::User => None,
        }
    }

    /// The entries an item moves as a unit: a collapsed group's shown members (and the
    /// group), otherwise the entry.
    pub fn item_members(&self, index: u64) -> Vec<u64> {
        self.span_positions(index)
            .into_iter()
            .map(|p| self.entries[p].index)
            .collect()
    }

    /// The legal `beforeIndex` window of an item, in item indices (inclusive): after
    /// every item it consumes and no later than the first item that consumes it.
    /// `None` when the window is empty.
    pub fn reorder_window(&self, index: u64) -> Option<(usize, usize)> {
        let items = self.represented();
        let members = self.item_members(index);
        let mut lower = 0usize;
        let mut upper = items.len();
        for m in &members {
            for s in self.suppliers_of(*m) {
                if members.contains(&s) {
                    continue;
                }
                if let Some(item) = self.item_of(s)
                    && let Some(p) = items.iter().position(|i| *i == item)
                {
                    lower = lower.max(p + 1);
                }
            }
            for c in self.consumers_of(*m) {
                if members.contains(&c) {
                    continue;
                }
                if let Some(item) = self.item_of(c)
                    && let Some(p) = items.iter().position(|i| *i == item)
                {
                    upper = upper.min(p);
                }
            }
        }
        (lower <= upper).then_some((lower, upper))
    }

    /// The flattened target of a reorder to `before` (an item index, or the end).
    pub fn reorder_target(&self, before: Option<usize>) -> Option<usize> {
        let items = self.represented();
        match before {
            None => None,
            Some(b) if b >= items.len() => None,
            Some(b) => self.item_bounds(items[b]).map(|(first, _)| first),
        }
    }

    /// The timeline groups in creation order.
    pub fn groups(&self) -> Vec<u64> {
        let mut g: Vec<u64> = self
            .entries
            .iter()
            .filter(|e| e.is_group())
            .map(|e| e.index)
            .collect();
        g.sort_unstable();
        g
    }

    /// The nodes of the dependency graph in list order: parameters in evaluation order,
    /// then entries in timeline order.
    pub fn node_list(&self) -> Vec<Node> {
        let mut out: Vec<Node> = self
            .params
            .table()
            .evaluation_order()
            .iter()
            .filter_map(|id| self.params.index_of(*id))
            .map(Node::Param)
            .collect();
        out.extend(
            self.entries
                .iter()
                .filter(|e| !e.is_group())
                .map(|e| Node::Entry(e.index)),
        );
        out
    }
}

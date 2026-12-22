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
        self.suppliers_with(index, u16::MAX)
    }

    /// The entries an entry consumes through edges whose bits meet `mask`: recorded
    /// dependencies with such bits, and the owners of the parameters its own parameters
    /// reference (parameter edges carry the input bit, which every selector follows).
    pub fn suppliers_with(&self, index: u64, mask: u16) -> BTreeSet<u64> {
        let mut out: BTreeSet<u64> = self
            .deps
            .iter()
            .filter(|d| d.consumer == index && d.bits & mask != 0)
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
        self.consumers_with(index, u16::MAX)
    }

    /// The entries that consume an entry through edges whose bits meet `mask`.
    pub fn consumers_with(&self, index: u64, mask: u16) -> BTreeSet<u64> {
        self.entries
            .iter()
            .map(|e| e.index)
            .filter(|e| *e != index && self.suppliers_with(*e, mask).contains(&index))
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

    /// The legal `beforeIndex` window of an item, in item indices (inclusive), following
    /// the reorder selector's dependency bits. For every entry the item moves (a
    /// collapsed group moves with its members) the nearest supplier before it and the
    /// nearest consumer after it are found, ignoring the moved entries; the latest supplier
    /// is the lower bound and the earliest consumer the upper bound. A supplier between two
    /// moved entries, or a lower bound not before the upper bound, leaves no window. The
    /// bounds become the indices of the items that show them (a bound hidden in a collapsed
    /// group is that group's index; no supplier is 0, no consumer is `count`). The lower
    /// index is inclusive: the item may go directly before its nearest supplier's item.
    /// Equal indices leave no window. `None` when the window is empty.
    pub fn reorder_window(&self, index: u64) -> Option<(usize, usize)> {
        let mask = crate::recompute::supported_dependencies(crate::recompute::REORDER_SELECTOR);
        let items = self.represented();
        let members = self.item_members(index);
        let member_positions: Vec<usize> = members.iter().filter_map(|m| self.pos(*m)).collect();
        let (first, last) = (
            member_positions.iter().copied().min()?,
            member_positions.iter().copied().max()?,
        );
        let mut lower: Option<usize> = None;
        let mut upper: Option<usize> = None;
        for m in &members {
            for s in self.suppliers_with(*m, mask) {
                if members.contains(&s) {
                    continue;
                }
                let Some(p) = self.pos(s) else { continue };
                if p > first && p < last {
                    return None;
                }
                lower = Some(lower.map_or(p, |l| l.max(p)));
            }
            for c in self.consumers_with(*m, mask) {
                if members.contains(&c) {
                    continue;
                }
                let Some(p) = self.pos(c) else { continue };
                upper = Some(upper.map_or(p, |u| u.min(p)));
            }
        }
        if let (Some(l), Some(u)) = (lower, upper)
            && l >= u
        {
            return None;
        }
        let item_index = |pos: usize| -> Option<usize> {
            let entry = self.entries.get(pos)?.index;
            let item = self.item_of(entry)?;
            items.iter().position(|i| *i == item)
        };
        let lower = match lower {
            Some(p) => item_index(p)?,
            None => 0,
        };
        let upper = match upper {
            Some(p) => item_index(p)?,
            None => items.len(),
        };
        (lower < upper).then_some((lower, upper))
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

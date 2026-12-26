//! Browser groups (design-structure.md §9): body, sketch and construction groups of a
//! component.
//!
//! Groups organise the browser only: they make no timeline entries. Every family keeps
//! the same model. A group holds its child groups and its items in two ordered lists:
//! `item(i)` lists the child groups first, then the items, each in the order they were
//! added. A new child group goes after the existing child groups, an item moved in goes
//! to the very end, and an item already in the group moves to the end of its section.
//! The component's top level lists its top-level groups in the same way.
//!
//! An unnamed group stores no name and reads as `Group<n>`, where `n` comes from one
//! counter per component and family that only goes up (top-level and nested groups of a
//! family share it; undo of a creation rolls it back). Deleting a group moves its
//! contents to its parent and deletes nothing else. A group's light bulb is its own
//! flag: it never writes the bulbs of what the group holds, and an item is shown only
//! when every enclosing group's bulb is on.

use crate::design::Design;
use crate::error::{DesignError, DesignResult, ErrorCode, api};
use crate::events::DesignEvent;
use crate::journal::{BulbTarget, GroupMember, Op};
use crate::state::{EntryData, State};
use crate::types::{BodyKey, ComponentKey, GroupFamily, GroupItem, GroupKey};

/// One browser group.
#[derive(Clone, Debug)]
pub(crate) struct BrowserGroup {
    /// The component that owns the group.
    pub component: u64,
    /// The family.
    pub family: GroupFamily,
    /// The group it is nested in, `None` at the component's top level.
    pub parent: Option<u64>,
    /// The stored name; `None` reads as the default name.
    pub name: Option<String>,
    /// The group number of the default name.
    pub number: u64,
    /// The group's own light bulb.
    pub light_bulb: bool,
    /// The child groups, in order.
    pub groups: Vec<u64>,
    /// The items, in order.
    pub items: Vec<GroupMember>,
}

impl BrowserGroup {
    /// The name (the default name when none is stored).
    pub fn display_name(&self) -> String {
        self.name
            .clone()
            .unwrap_or_else(|| format!("Group{}", self.number))
    }
}

/// The family a member belongs to, given the state (groups by their own family).
fn member_family(state: &State, member: GroupMember) -> Option<GroupFamily> {
    match member {
        GroupMember::Body(..) => Some(GroupFamily::Body),
        GroupMember::Sketch(_) => Some(GroupFamily::Sketch),
        GroupMember::Construction(_) => Some(GroupFamily::Construction),
        GroupMember::Group(g) => state.browser_groups.get(&g).map(|g| g.family),
    }
}

impl State {
    /// Whether a group exists: it is recorded and its component exists.
    pub fn group_live(&self, group: u64) -> bool {
        self.browser_groups
            .get(&group)
            .is_some_and(|g| self.component_live(g.component))
    }

    /// Whether a member exists at the current marker.
    pub fn member_live(&self, member: GroupMember) -> bool {
        match member {
            GroupMember::Body(source, ordinal) => self
                .bodies()
                .iter()
                .any(|b| b.source == source && b.ordinal == ordinal),
            GroupMember::Sketch(e) => {
                matches!(
                    self.entry(e).map(|e| &e.data),
                    Some(EntryData::Sketch { .. })
                ) && !self.is_rolled_back(e)
            }
            // A user construction entity that exists at the marker (a timeline feature
            // the marker does not roll back, or an entity without history).
            GroupMember::Construction(e) => self.construction_live(e),
            GroupMember::Group(g) => self.group_live(g),
        }
    }

    /// The top-level groups of a component and family that exist.
    pub fn top_level_groups(&self, component: u64, family: GroupFamily) -> Vec<u64> {
        self.top_groups
            .get(&(component, family.index()))
            .map(|l| l.iter().copied().filter(|g| self.group_live(*g)).collect())
            .unwrap_or_default()
    }

    /// The direct children of a group that exist: the child groups, then the items.
    pub fn group_children(&self, group: u64) -> Vec<GroupMember> {
        let Some(g) = self.browser_groups.get(&group) else {
            return Vec::new();
        };
        g.groups
            .iter()
            .map(|c| GroupMember::Group(*c))
            .chain(g.items.iter().copied())
            .filter(|m| self.member_live(*m))
            .collect()
    }

    /// The group that holds a member directly, if any.
    pub fn holding_group(&self, member: GroupMember) -> Option<u64> {
        if let GroupMember::Group(g) = member {
            return self.browser_groups.get(&g).and_then(|g| g.parent);
        }
        self.browser_groups
            .iter()
            .find(|(_, g)| g.items.contains(&member))
            .map(|(i, _)| *i)
    }

    /// Whether `inner` is `outer` or nested at any depth inside it.
    pub fn group_within(&self, inner: u64, outer: u64) -> bool {
        let mut at = Some(inner);
        while let Some(g) = at {
            if g == outer {
                return true;
            }
            at = self.browser_groups.get(&g).and_then(|g| g.parent);
        }
        false
    }

    /// Whether every group enclosing a member has its light bulb on.
    pub fn enclosing_groups_on(&self, member: GroupMember) -> bool {
        let mut at = self.holding_group(member);
        while let Some(g) = at {
            let Some(group) = self.browser_groups.get(&g) else {
                return true;
            };
            if !group.light_bulb {
                return false;
            }
            at = group.parent;
        }
        true
    }

    /// Detaches a member from the group or top-level list that holds it.
    fn detach(&mut self, member: GroupMember) {
        match member {
            GroupMember::Group(g) => {
                let Some(group) = self.browser_groups.get(&g).cloned() else {
                    return;
                };
                match group.parent {
                    Some(p) => {
                        if let Some(p) = self.browser_groups.get_mut(&p) {
                            p.groups.retain(|c| *c != g);
                        }
                    }
                    None => {
                        if let Some(l) = self
                            .top_groups
                            .get_mut(&(group.component, group.family.index()))
                        {
                            l.retain(|c| *c != g);
                        }
                    }
                }
            }
            _ => {
                for g in self.browser_groups.values_mut() {
                    g.items.retain(|m| *m != member);
                }
            }
        }
    }

    /// Sets the component of a group and every group nested in it.
    fn rehome(&mut self, group: u64, component: u64) {
        let children = match self.browser_groups.get_mut(&group) {
            Some(g) => {
                g.component = component;
                g.groups.clone()
            }
            None => return,
        };
        for c in children {
            self.rehome(c, component);
        }
    }

    /// Moves a member to the end of its section of a group.
    fn move_into(&mut self, group: u64, member: GroupMember) -> DesignResult<()> {
        let target = self
            .browser_groups
            .get(&group)
            .ok_or_else(|| DesignError::internal("move into an unknown group"))?
            .clone();
        if member_family(self, member) != Some(target.family) {
            return Err(DesignError::internal("member of another family"));
        }
        if let GroupMember::Group(g) = member
            && self.group_within(group, g)
        {
            return Err(DesignError::internal("group moved into itself"));
        }
        self.detach(member);
        if let GroupMember::Group(g) = member {
            self.rehome(g, target.component);
            if let Some(c) = self.browser_groups.get_mut(&g) {
                c.parent = Some(group);
            }
        }
        if let Some(t) = self.browser_groups.get_mut(&group) {
            match member {
                GroupMember::Group(g) => t.groups.push(g),
                m => t.items.push(m),
            }
        }
        Ok(())
    }

    /// Applies a browser-group operation.
    pub(crate) fn apply_group_op(
        &mut self,
        op: &Op,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let component = match op {
            Op::AddBrowserGroup {
                component,
                family,
                parent,
                name,
                items,
            } => {
                if !self.component_live(*component) {
                    return Err(DesignError::internal("group in a missing component"));
                }
                let counter = self
                    .group_counters
                    .entry((*component, family.index()))
                    .or_insert(0);
                *counter += 1;
                let number = *counter;
                let index = self.alloc();
                self.browser_groups.insert(
                    index,
                    BrowserGroup {
                        component: *component,
                        family: *family,
                        parent: *parent,
                        name: name.clone(),
                        number,
                        light_bulb: true,
                        groups: Vec::new(),
                        items: Vec::new(),
                    },
                );
                match parent {
                    Some(p) => self
                        .browser_groups
                        .get_mut(p)
                        .ok_or_else(|| DesignError::internal("group in an unknown group"))?
                        .groups
                        .push(index),
                    None => self
                        .top_groups
                        .entry((*component, family.index()))
                        .or_default()
                        .push(index),
                }
                for item in items {
                    self.move_into(index, *item)?;
                }
                *component
            }
            Op::MoveIntoGroup { group, member } => {
                self.move_into(*group, *member)?;
                self.browser_groups[group].component
            }
            Op::RenameBrowserGroup(group, name) => {
                let g = self
                    .browser_groups
                    .get_mut(group)
                    .ok_or_else(|| DesignError::internal("rename of an unknown group"))?;
                g.name = Some(name.clone());
                g.component
            }
            Op::DeleteBrowserGroup(group) => {
                let g = self
                    .browser_groups
                    .remove(group)
                    .ok_or_else(|| DesignError::internal("delete of an unknown group"))?;
                match g.parent {
                    Some(p) => {
                        let parent = self
                            .browser_groups
                            .get_mut(&p)
                            .ok_or_else(|| DesignError::internal("group without a parent"))?;
                        parent.groups.retain(|c| c != group);
                        parent.groups.extend(g.groups.iter().copied());
                        parent.items.extend(g.items.iter().copied());
                    }
                    None => {
                        // At the top level the items return to the component itself;
                        // the child groups join the top-level groups.
                        let list = self
                            .top_groups
                            .entry((g.component, g.family.index()))
                            .or_default();
                        list.retain(|c| c != group);
                        list.extend(g.groups.iter().copied());
                    }
                }
                for c in &g.groups {
                    if let Some(c) = self.browser_groups.get_mut(c) {
                        c.parent = g.parent;
                    }
                }
                g.component
            }
            _ => return Err(DesignError::internal("not a browser-group operation")),
        };
        self.touch(component);
        events.push(DesignEvent::ComponentChanged {
            component: ComponentKey {
                design: self.uid,
                index: component,
            },
        });
        Ok(())
    }
}

/// Which collection a group lookup or creation addresses: a component's top level or a
/// group's child groups.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GroupCollection {
    /// The top-level groups of a component.
    Component(ComponentKey, GroupFamily),
    /// The child groups of a group.
    Group(GroupKey),
}

impl Design {
    /// Resolves a group handle: another design's group is code 3, a deleted one code 4.
    fn browser_group_index(&self, key: GroupKey) -> DesignResult<u64> {
        if key.design != self.state.uid {
            return Err(DesignError::bad_call("the group belongs to another design"));
        }
        if !self.state.group_live(key.index) {
            return Err(DesignError::new(
                ErrorCode::ObjectDeleted,
                "the group no longer exists",
            ));
        }
        Ok(key.index)
    }

    fn browser_group_key(&self, index: u64) -> GroupKey {
        GroupKey {
            design: self.state.uid,
            index,
        }
    }

    fn member_item(&self, member: GroupMember) -> GroupItem {
        let design = self.state.uid;
        match member {
            GroupMember::Body(source, ordinal) => GroupItem::Body(BodyKey {
                design,
                source,
                ordinal,
            }),
            GroupMember::Sketch(e) => GroupItem::Sketch(self.state.entry_key(e)),
            GroupMember::Construction(e) => GroupItem::Construction(self.state.entry_key(e)),
            GroupMember::Group(g) => GroupItem::Group(self.browser_group_key(g)),
        }
    }

    /// Resolves an item for a group of `family`: an item of another design, one that no
    /// longer exists, or one of another family is code 3.
    fn group_member(&self, item: GroupItem, family: GroupFamily) -> DesignResult<GroupMember> {
        let wrong = || DesignError::bad_call("the item cannot be placed in this kind of group");
        let member = match item {
            GroupItem::Body(b) => {
                if b.design != self.state.uid {
                    return Err(wrong());
                }
                GroupMember::Body(b.source, b.ordinal)
            }
            GroupItem::Sketch(e) | GroupItem::Construction(e) => {
                if e.design != self.state.uid {
                    return Err(wrong());
                }
                match item {
                    GroupItem::Sketch(_) => GroupMember::Sketch(e.index),
                    _ => GroupMember::Construction(e.index),
                }
            }
            GroupItem::Group(g) => {
                if g.design != self.state.uid {
                    return Err(wrong());
                }
                GroupMember::Group(g.index)
            }
        };
        if !self.state.member_live(member) || member_family(&self.state, member) != Some(family) {
            return Err(wrong());
        }
        Ok(member)
    }

    fn collection_target(
        &self,
        collection: GroupCollection,
    ) -> DesignResult<(u64, GroupFamily, Option<u64>)> {
        match collection {
            GroupCollection::Component(c, family) => Ok((self.component_index(c)?, family, None)),
            GroupCollection::Group(g) => {
                let i = self.browser_group_index(g)?;
                let group = &self.state.browser_groups[&i];
                Ok((group.component, group.family, Some(i)))
            }
        }
    }

    /// The groups of a collection: a component's top-level groups of a family
    /// (`Component.bodyGroups` and its siblings) or a group's child groups
    /// (`Group.groups`), in order.
    ///
    /// # Errors
    /// Code 3 for a handle of another design or a deleted component; code 4 for a
    /// deleted group.
    pub fn browser_groups(&self, collection: GroupCollection) -> DesignResult<Vec<GroupKey>> {
        api(|| {
            let (component, family, parent) = self.collection_target(collection)?;
            let list = match parent {
                None => self.state.top_level_groups(component, family),
                Some(p) => self
                    .state
                    .group_children(p)
                    .into_iter()
                    .filter_map(|m| match m {
                        GroupMember::Group(g) => Some(g),
                        _ => None,
                    })
                    .collect(),
            };
            Ok(list
                .into_iter()
                .map(|g| self.browser_group_key(g))
                .collect())
        })
    }

    /// `Groups.itemByName(name)`: every group of the collection with exactly this name,
    /// in order.
    ///
    /// # Errors
    /// Code 3 for an empty name; otherwise as [`Design::browser_groups`].
    pub fn browser_groups_by_name(
        &self,
        collection: GroupCollection,
        name: &str,
    ) -> DesignResult<Vec<GroupKey>> {
        api(|| {
            if name.is_empty() {
                return Err(DesignError::bad_call("the group name is empty"));
            }
            let all = self.browser_groups(collection)?;
            Ok(all
                .into_iter()
                .filter(|g| self.state.browser_groups[&g.index].display_name() == name)
                .collect())
        })
    }

    /// `Groups.add(name, items)`: a new group at the end of the collection's groups; the
    /// items move into it in order. An empty name gives the default name. Every item is
    /// checked before anything changes.
    ///
    /// # Errors
    /// Code 3 for an item of the wrong family or one that no longer exists, and for a
    /// group item that is the collection's group or encloses it; otherwise as
    /// [`Design::browser_groups`].
    pub fn add_browser_group(
        &mut self,
        collection: GroupCollection,
        name: &str,
        items: &[GroupItem],
    ) -> DesignResult<GroupKey> {
        api(|| {
            let (component, family, parent) = self.collection_target(collection)?;
            let mut members = Vec::with_capacity(items.len());
            for item in items {
                let m = self.group_member(*item, family)?;
                if let (GroupMember::Group(g), Some(p)) = (m, parent)
                    && self.state.group_within(p, g)
                {
                    return Err(DesignError::bad_call(
                        "a group cannot be moved into a group it encloses",
                    ));
                }
                members.push(m);
            }
            let index = self.state.next_index;
            self.commit(
                "create group",
                true,
                vec![Op::AddBrowserGroup {
                    component,
                    family,
                    parent,
                    name: (!name.is_empty()).then(|| name.to_owned()),
                    items: members,
                }],
            )?;
            Ok(self.browser_group_key(index))
        })
    }

    /// `Group.add(item)`: moves an item or a group into the group (to the end of its
    /// section; an item already there moves to the end).
    ///
    /// # Errors
    /// Code 4 for a deleted group; code 3 for an item of the wrong family, one that no
    /// longer exists, or a group moved into itself or a group it encloses.
    pub fn browser_group_add(&mut self, group: GroupKey, item: GroupItem) -> DesignResult<bool> {
        api(|| {
            let g = self.browser_group_index(group)?;
            let family = self.state.browser_groups[&g].family;
            let member = self.group_member(item, family)?;
            if let GroupMember::Group(m) = member
                && self.state.group_within(g, m)
            {
                return Err(DesignError::bad_call(
                    "a group cannot be moved into itself or a group it encloses",
                ));
            }
            self.commit(
                "move to group",
                true,
                vec![Op::MoveIntoGroup { group: g, member }],
            )?;
            Ok(true)
        })
    }

    /// `Group.count`: the number of direct children (child groups and items).
    ///
    /// # Errors
    /// As [`Design::browser_group_add`].
    pub fn browser_group_count(&self, group: GroupKey) -> DesignResult<usize> {
        api(|| {
            Ok(self
                .state
                .group_children(self.browser_group_index(group)?)
                .len())
        })
    }

    /// `Group.item(i)`: the child groups first, then the items, each in added order.
    ///
    /// # Errors
    /// Code 3 for an index at or past the count; otherwise as [`Design::browser_group_add`].
    pub fn browser_group_item(&self, group: GroupKey, index: usize) -> DesignResult<GroupItem> {
        api(|| {
            let children = self.state.group_children(self.browser_group_index(group)?);
            children
                .get(index)
                .map(|m| self.member_item(*m))
                .ok_or_else(|| DesignError::bad_call("the index is out of range"))
        })
    }

    /// `Group.name`.
    ///
    /// # Errors
    /// As [`Design::browser_group_add`].
    pub fn browser_group_name(&self, group: GroupKey) -> DesignResult<String> {
        api(|| Ok(self.state.browser_groups[&self.browser_group_index(group)?].display_name()))
    }

    /// `Group.name` setter.
    ///
    /// # Errors
    /// As [`Design::browser_group_add`].
    pub fn set_browser_group_name(&mut self, group: GroupKey, name: &str) -> DesignResult<bool> {
        api(|| {
            let g = self.browser_group_index(group)?;
            self.commit(
                "rename",
                true,
                vec![Op::RenameBrowserGroup(g, name.to_owned())],
            )?;
            Ok(true)
        })
    }

    /// `Group.parentComponent`.
    ///
    /// # Errors
    /// As [`Design::browser_group_add`].
    pub fn browser_group_component(&self, group: GroupKey) -> DesignResult<ComponentKey> {
        api(|| {
            let g = self.browser_group_index(group)?;
            Ok(self.component_key(self.state.browser_groups[&g].component))
        })
    }

    /// The family of a group.
    ///
    /// # Errors
    /// As [`Design::browser_group_add`].
    pub fn browser_group_family(&self, group: GroupKey) -> DesignResult<GroupFamily> {
        api(|| Ok(self.state.browser_groups[&self.browser_group_index(group)?].family))
    }

    /// `Group.isLightBulbOn`.
    ///
    /// # Errors
    /// As [`Design::browser_group_add`].
    pub fn browser_group_light_bulb(&self, group: GroupKey) -> DesignResult<bool> {
        api(|| Ok(self.state.browser_groups[&self.browser_group_index(group)?].light_bulb))
    }

    /// `Group.isLightBulbOn` setter: one undo step for a real change, nothing for the
    /// current value.
    ///
    /// # Errors
    /// As [`Design::browser_group_add`].
    pub fn set_browser_group_light_bulb(
        &mut self,
        group: GroupKey,
        on: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let g = self.browser_group_index(group)?;
            if self.state.browser_groups[&g].light_bulb == on {
                return Ok(true);
            }
            self.commit(
                "change visibility",
                true,
                vec![Op::SetLightBulbs(vec![(BulbTarget::Group(g), on)])],
            )?;
            Ok(true)
        })
    }

    /// `Group.deleteMe()`: removes the group; its child groups and items move to its
    /// parent (the component's top level for a top-level group).
    ///
    /// # Errors
    /// As [`Design::browser_group_add`].
    pub fn delete_browser_group(&mut self, group: GroupKey) -> DesignResult<bool> {
        api(|| {
            let g = self.browser_group_index(group)?;
            self.commit("delete", true, vec![Op::DeleteBrowserGroup(g)])?;
            Ok(true)
        })
    }

    /// The group that holds an item directly, if any.
    ///
    /// # Errors
    /// Code 3 for an item of another design or one that no longer exists.
    pub fn browser_item_group(&self, item: GroupItem) -> DesignResult<Option<GroupKey>> {
        api(|| {
            let family = match item {
                GroupItem::Body(_) => GroupFamily::Body,
                GroupItem::Sketch(_) => GroupFamily::Sketch,
                GroupItem::Construction(_) => GroupFamily::Construction,
                GroupItem::Group(g) => self.browser_group_family(g)?,
            };
            let member = self.group_member(item, family)?;
            Ok(self
                .state
                .holding_group(member)
                .filter(|g| self.state.group_live(*g))
                .map(|g| self.browser_group_key(g)))
        })
    }
}

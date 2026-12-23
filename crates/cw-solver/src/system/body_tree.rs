//! The body tree the solve walks.
//!
//! Every body has a parent. The system itself is the root super-body: the user bodies are
//! its leaf bodies, and so are the internal helper bodies that compound constraints and
//! group constraints make. A helper made by a group constraint is marked as a group helper.
//! Bodies are named by their global index: user bodies first, then the helpers in creation
//! order (as the solve numbers them).
//!
//! The two lookups follow the parent links: [`ConstraintSystem::child_under`] climbs from a
//! body until it reaches the body whose parent is the given ancestor, and
//! [`ConstraintSystem::top_below_root`] climbs to the last body below the root.

use super::ConstraintSystem;

/// A node of the body tree, by what it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyNode {
    /// The system itself: the root super-body.
    Root,
    /// A user body (global index).
    Leaf(usize),
    /// An internal helper of a compound constraint (global index).
    Helper(usize),
    /// An internal helper of a group constraint (global index).
    GroupHelper(usize),
}

impl BodyNode {
    /// The global body index, none for the root.
    #[must_use]
    pub fn index(self) -> Option<usize> {
        match self {
            Self::Root => None,
            Self::Leaf(i) | Self::Helper(i) | Self::GroupHelper(i) => Some(i),
        }
    }
}

impl ConstraintSystem {
    /// The node of global body index `body`, none past the last helper.
    #[must_use]
    pub fn body_node(&self, body: usize) -> Option<BodyNode> {
        let users = self.bodies.len();
        if body < users {
            return Some(BodyNode::Leaf(body));
        }
        let h = self.helpers.get(body - users)?;
        Some(if h.group {
            BodyNode::GroupHelper(body)
        } else {
            BodyNode::Helper(body)
        })
    }

    /// The parent of a node: every body hangs from the root; the root has none.
    #[must_use]
    pub fn body_parent(&self, node: BodyNode) -> Option<BodyNode> {
        match node {
            BodyNode::Root => None,
            _ => Some(BodyNode::Root),
        }
    }

    /// The ancestor of `body` (itself included) whose parent is `ancestor`; none when the
    /// climb reaches the top without meeting `ancestor`.
    #[must_use]
    pub fn child_under(&self, body: usize, ancestor: BodyNode) -> Option<BodyNode> {
        let mut node = self.body_node(body)?;
        loop {
            let parent = self.body_parent(node)?;
            if parent == ancestor {
                return Some(node);
            }
            node = parent;
        }
    }

    /// The last ancestor of `body` (itself included) below the root.
    #[must_use]
    pub fn top_below_root(&self, body: usize) -> Option<BodyNode> {
        let mut node = self.body_node(body)?;
        while let Some(parent) = self.body_parent(node) {
            if parent == BodyNode::Root {
                return Some(node);
            }
            node = parent;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::BodyNode;
    use crate::rigid::RigidBody;
    use crate::system::ConstraintSystem;

    #[test]
    fn user_bodies_hang_from_the_root() {
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 1.0, 0.0, 0.0));
        assert_eq!(s.body_node(1), Some(BodyNode::Leaf(1)));
        assert_eq!(s.body_node(2), None);
        assert_eq!(s.body_parent(BodyNode::Leaf(1)), Some(BodyNode::Root));
        assert_eq!(s.child_under(1, BodyNode::Root), Some(BodyNode::Leaf(1)));
        assert_eq!(s.child_under(1, BodyNode::Leaf(0)), None);
        assert_eq!(s.top_below_root(0), Some(BodyNode::Leaf(0)));
    }
}

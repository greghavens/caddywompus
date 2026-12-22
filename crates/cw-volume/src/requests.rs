//! `requests`: the undoable graph edit requests and the per-graph request log.
//!
//! Every mutating graph operation is an undoable edit. Each mutator of
//! [`crate::graph::Graph`] runs its argument checks, appends the request to the log and
//! applies the edit.
//! The log is the local model of the request stack: it records what ran, in order, and is
//! the surface a real undo/redo implementation would replay. The request *logic* itself is
//! the same code the mutators run — there is no separate document store.

/// One undoable graph edit request.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GraphRequest {
    /// Add a node of the given type under the given name.
    AddNode {
        /// The node name.
        name: String,
        /// The registry node type.
        node_type: String,
    },
    /// Delete the node with the given id and all of its connections (never a built-in
    /// output node).
    DeleteNode {
        /// The node's stable id.
        node: crate::graph::NodeId,
    },
    /// Connect two pins: the new connector replaces the input pin's existing one; if the new
    /// connector is refused, the earlier connector stays.
    Connect {
        /// The source (output) pin.
        source: crate::graph::PinRef,
        /// The target (input) pin.
        target: crate::graph::PinRef,
    },
}

/// The per-graph request log: the graph edit requests that ran on the graph, in order.
///
/// The crate's model of the undo stack — the surface a real undo/redo would replay.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RequestLog {
    entries: Vec<GraphRequest>,
}

impl RequestLog {
    /// An empty log.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Appends a request after its checks passed and its logic ran.
    pub fn push(&mut self, request: GraphRequest) {
        self.entries.push(request);
    }

    /// `count`: how many requests ran.
    #[cfg(test)]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The requests in run order.
    #[cfg(test)]
    pub fn entries(&self) -> &[GraphRequest] {
        &self.entries
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn log_records_requests_in_order() {
        let mut log = RequestLog::new();
        assert_eq!(log.count(), 0);
        assert!(log.entries().is_empty());
        log.push(GraphRequest::AddNode {
            name: "sphere".to_owned(),
            node_type: "SphereSDF".to_owned(),
        });
        log.push(GraphRequest::Connect {
            source: crate::graph::PinRef {
                model: 1,
                graph: crate::types::GraphTypes::Primary,
                node: 7,
                is_input: false,
                index: 0,
            },
            target: crate::graph::PinRef {
                model: 1,
                graph: crate::types::GraphTypes::Primary,
                node: 1,
                is_input: true,
                index: 0,
            },
        });
        assert_eq!(log.count(), 2);
        assert!(matches!(log.entries()[0], GraphRequest::AddNode { .. }));
        assert!(matches!(log.entries()[1], GraphRequest::Connect { .. }));
        // The log is owned by the graph; equality is structural.
        assert_eq!(log.clone(), log);
    }
}

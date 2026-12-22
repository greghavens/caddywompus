//! `requests`: the undoable graph edit requests of `NaVF::VolFieldGraph*Request` and the
//! per-graph request log (section 10.4).
//!
//! The original runs every mutating graph operation through a document request — the
//! undoable `NaVF::VolFieldGraphAddNodeRequest`, `…DeleteNodeRequest` and
//! `…ConnectRequest` classes (dispatch structure recorded in the registry). This crate models that flow
//! locally: each mutator of [`crate::graph::Graph`] first runs the API-layer checks, then
//! appends the request to the log and executes its own re-checks inside the request body.
//! The log is the local model of the request stack: it records what ran, in order, and is
//! the surface a real undo/redo implementation would replay. The request *logic* itself is
//! the same code the mutators run — there is no separate document store.

/// One undoable graph edit request (`NaVF::VolFieldGraph*Request`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum GraphRequest {
    /// `VolFieldGraphAddNodeRequest`: add a node of the given type under the given name.
    /// The request re-checks the duplicate name and the unknown type before creating the
    /// node.
    AddNode {
        /// The node name.
        name: String,
        /// The registry node type.
        node_type: String,
    },
    /// `VolFieldGraphDeleteNodeRequest`: delete the node with the given id and all of its
    /// connections. The request re-checks that the node exists and is not a built-in
    /// output node.
    DeleteNode {
        /// The node's stable id.
        node: crate::graph::NodeId,
    },
    /// `VolFieldGraphConnectRequest`: connect two pins; the connection replacement removes
    /// the input pin's existing connector and the new connector takes its place (the request
    /// sequence recorded in the registry). The request runs the AVK `add_connector` checks (section 10.6); if
    /// AVK refuses the new connector the request fails and the removed connector comes
    /// back (inferred: the undoable transaction rolls back).
    Connect {
        /// The source (output) pin.
        source: crate::graph::PinRef,
        /// The target (input) pin.
        target: crate::graph::PinRef,
    },
}

/// The per-graph request log: the graph edit requests that ran on the graph, in order.
///
/// Local model of the timeline's request stack — the surface a real undo/redo would replay.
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
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The requests in run order.
    #[must_use]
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
                graph: crate::types::GraphTypes::Primary,
                node: 7,
                is_input: false,
                index: 0,
            },
            target: crate::graph::PinRef {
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

//! `requests`: the undoable graph edit requests and the per-graph request log.
//!
//! Every mutating graph operation is an undoable edit. Each mutator of
//! [`crate::graph::Graph`] runs its argument checks, appends the request to the log and
//! applies the edit.
//! The log is the local model of the request stack: it records what ran, in order, and is
//! the surface a real undo/redo implementation would replay. The request *logic* itself is
//! the same code the mutators run — there is no separate document store.
//!
//! The product request stack hangs off a generic `Ns::Request` base: the constructor takes
//! the owning `Ns::Asset*`, and each request overrides the virtual lifecycle hooks
//! `onPreExecute`, `onExecute`, `onPostExecute`, `onCancel`, `onPreDelete`, `onToString`
//! and `onValidateInput`; the base's own fields are not recoverable from the dump. Besides
//! the graph edit requests the product declares document-level requests — a node property
//! update, a model delete and a model remove, a worker run and a visibility toggle —
//! modelled below. None of them has a mutator in this crate; the log only ever holds
//! [`GraphRequest`] entries.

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
    /// Disconnect two pins: remove the connector that currently joins them (either argument
    /// order). The product `VolFieldGraphDisconnectRequest` stores the shared graph, the
    /// output node's UUID and pin offset and the input node's UUID and pin offset; its
    /// `onExecute` matches the connector record against those four values and removes it.
    #[allow(dead_code)]
    Disconnect {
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

/// `VolFieldNodePropertyUpdateRequest<T>`: updates one node property.
///
/// The product constructor takes the asset, a shared `avksdk::FieldGraph`, the node's
/// `AvkUuid`, the property name and the new value; the request also carries a passive
/// feature reference and an object path for document tracking. The template is
/// instantiated with `int`, `double`, `bool`, `basic_string`, `AvkUuid`,
/// `avk::Tensor<3,double>`, `avk::Tensor<4,double>`, `avk::Tensor<268435524,double>`,
/// `avksdk::ControlPointMap<double>` and
/// `avksdk::ControlPointMap<avk::Tensor<4,double>>`. No mutator of this crate routes a
/// property write through the log: [`crate::properties::NodeProperties::set_value`]
/// applies the edit directly.
#[allow(dead_code)]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NodePropertyUpdateRequest<T> {
    /// The node whose property is updated.
    pub node: crate::graph::NodeId,
    /// The property's non-localised name.
    pub property: String,
    /// The new value.
    pub value: T,
}

/// `VolFieldDeleteModelRequest`: deletes models from the document.
///
/// The product has two constructors: one copies a `std::vector` of `VolFieldModel*` into
/// the request, the other wraps a single model into a one-element vector. This crate has
/// no model pointers to hold; the models are identified by their ids.
#[allow(dead_code)]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeleteModelRequest {
    /// The models to delete.
    pub models: Vec<crate::graph::ModelId>,
}

/// `VolFieldRemoveModelRequest`: removes one model from the document.
///
/// The product factory takes the asset and a strong reference to the `VolFieldModel` and
/// stores that reference; `onExecute` removes the model from the document. The private
/// constructor takes the asset only and default-constructs the stored reference.
#[allow(dead_code)]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RemoveModelRequest {
    /// The model to remove.
    pub model: crate::graph::ModelId,
}

/// `VolFieldWorkerRequest`: an undoable request that runs a volume worker.
///
/// The product factory takes the asset, a flag and a `VolFieldWorkerBase*`; `worker()`
/// returns the worker and `getCreatedFeature()` the design-capture feature the run
/// created. The remaining fields are not recoverable from the dump, and this crate has no
/// worker or feature types to hold.
#[allow(dead_code)]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WorkerRequest;

/// `VisibilityToggleRequest`: toggles a visibility.
///
/// No constructor or body for this request is in the dump — the type is a placeholder —
/// so the fields are not recoverable.
#[allow(dead_code)]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VisibilityToggleRequest;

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

    #[test]
    fn disconnect_request_records_the_two_pins() {
        let mut log = RequestLog::new();
        log.push(GraphRequest::Disconnect {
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
        assert_eq!(log.count(), 1);
        assert!(matches!(
            log.entries()[0],
            GraphRequest::Disconnect {
                source,
                target
            } if !source.is_input && target.is_input
        ));
    }

    #[test]
    fn document_requests_carry_the_recovered_fields() {
        // The property-update template takes the product's value types: an int, a double
        // and a control-point map.
        let int_value = NodePropertyUpdateRequest {
            node: 7,
            property: "op".to_owned(),
            value: 3i64,
        };
        assert_eq!(
            int_value,
            NodePropertyUpdateRequest {
                node: 7,
                property: "op".to_owned(),
                value: 3i64,
            }
        );
        assert_ne!(
            int_value,
            NodePropertyUpdateRequest {
                node: 7,
                property: "op".to_owned(),
                value: 4i64,
            }
        );
        let double_value = NodePropertyUpdateRequest {
            node: 7,
            property: "size".to_owned(),
            value: 0.5f64,
        };
        assert_eq!(double_value.value, 0.5f64);
        let map_value = NodePropertyUpdateRequest {
            node: 1,
            property: "values".to_owned(),
            value: crate::properties::ControlPointMap::<f64>::new(),
        };
        assert_eq!(
            map_value,
            NodePropertyUpdateRequest {
                node: 1,
                property: "values".to_owned(),
                value: crate::properties::ControlPointMap::<f64>::new(),
            }
        );
        let delete = DeleteModelRequest { models: vec![1, 2] };
        assert_eq!(delete.models, [1, 2]);
        let remove = RemoveModelRequest { model: 3 };
        assert_eq!(remove.model, 3);
        // The worker and visibility requests carry no recoverable fields.
        assert_eq!(WorkerRequest, WorkerRequest);
        assert_eq!(VisibilityToggleRequest, VisibilityToggleRequest);
    }
}

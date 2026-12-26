//! Local execution of dataflow graphs. Missing values are absent map entries,
//! distinct from explicit JSON nulls. Wires deliver both as null.
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

pub mod session;

pub type Values = BTreeMap<String, Value>;
pub type Result<T> = std::result::Result<T, String>;

#[derive(Debug, Default, Deserialize, Serialize)]
#[serde(rename_all = "camelCase", default)]
pub struct Graph {
    pub nodes: Vec<Node>,
    pub edges: Vec<Edge>,
    pub terminals: Vec<String>,
    pub package_details: BTreeMap<String, Package>,
}

#[derive(Debug, Default, Deserialize, Serialize)]
#[serde(rename_all = "camelCase", default)]
pub struct Package {
    pub relative_path: String,
}

#[derive(Debug, Default, Deserialize, Serialize)]
pub struct Node {
    pub id: String,
    #[serde(rename = "type")]
    pub kind: String,
    #[serde(default)]
    pub properties: Values,
    #[serde(default)]
    pub specialization: Value,
    pub subgraph: Option<Box<Graph>>,
}

#[derive(Debug, Deserialize, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Edge {
    pub source: String,
    pub source_handle: String,
    pub target: String,
    pub target_handle: String,
}

impl Edge {
    fn control(&self) -> bool {
        self.source_handle == "execution_flow_control_output"
            || self.target_handle == "execution_flow_control_input"
    }
}

#[derive(Debug, Default)]
pub struct Port {
    pub name: String,
    pub max_count: Option<i32>,
    pub default: Option<Value>,
}

#[derive(Debug)]
pub enum Handler {
    Simple(fn(&Values) -> Result<Option<Value>>),
    Advanced(fn(&mut Execution<'_, '_>) -> Result<()>),
}

#[derive(Debug)]
pub struct Module {
    pub inputs: Vec<Port>,
    pub outputs: Vec<String>,
    pub handler: Handler,
}

#[derive(Debug, Default)]
pub struct Registry(
    BTreeMap<String, Module>,
    Option<std::cell::RefCell<session::Monitor>>,
);
impl Registry {
    pub fn register(&mut self, package: &str, kind: &str, module: Module) -> Result<()> {
        if kind.is_empty() {
            return Err("missing node type".into());
        }
        let key = format!("{package}/{kind}");
        if self.0.contains_key(&key) {
            return Err(format!("duplicate node type {key}"));
        }
        self.0.insert(key, module);
        Ok(())
    }
}

fn assign(keys: &[String], value: Option<Value>) -> Values {
    let mut outputs = Values::new();
    let Some(value) = value else { return outputs };
    if let [key] = keys {
        let value = value.get(key).cloned().unwrap_or(value);
        outputs.insert(key.clone(), value);
    } else if let Value::Object(object) = value {
        for (key, v) in object {
            if keys.contains(&key) {
                outputs.insert(key, v);
            }
        }
    }
    outputs
}

/// Completed nodes and a suspended subgraph, if any.
#[derive(Debug, Default, Serialize, Deserialize)]
pub struct State {
    #[serde(default, rename = "nodeId")]
    suspended: String,
    outputs: BTreeMap<String, Values>,
    path: Vec<Frame>,
}
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
struct Frame {
    node_id: String,
    index: usize,
    loop_results: Vec<Values>,
    state: State,
}
#[derive(Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Suspension {
    pub node_id: String,
    pub inputs: Values,
    pub state: State,
}

#[derive(Debug)]
pub enum Outcome {
    Done(Values),
    Suspended(Suspension),
}

impl Suspension {
    pub fn resume(
        mut self,
        graph: &Graph,
        registry: &Registry,
        node_id: &str,
        results: Result<Values>,
    ) -> Result<Outcome> {
        if node_id != self.node_id {
            return Err(format!("unexpected resume for {node_id}"));
        }
        let results = results.map_err(|e| format!("foreign subgraph {node_id} failed: {e}"))?;
        let mut state = &mut self.state;
        while let Some(frame) = state.path.first_mut() {
            state = &mut frame.state;
        }
        state.outputs.insert(node_id.to_owned(), results);
        graph.execute(registry, &Values::new(), Some(self.state))
    }
}

#[derive(Debug)]
struct Run<'g> {
    graph: &'g Graph,
    registry: &'g Registry,
    nodes: BTreeMap<&'g str, &'g Node>,
    incoming: BTreeMap<&'g str, Vec<&'g Edge>>,
    cache: BTreeMap<String, Values>,
    pending: BTreeSet<String>,
    path: Vec<Frame>,
    suspend: Option<Suspension>,
}

#[derive(Debug)]
pub struct Execution<'a, 'g> {
    pub node: &'g Node,
    module: Option<&'g Module>,
    run: &'a mut Run<'g>,
    outputs: Values,
}

impl Execution<'_, '_> {
    pub fn resource(&self, path: &str) -> Result<String> {
        let kind = &self.node.kind;
        let rel = &self
            .run
            .graph
            .package_details
            .get(kind)
            .ok_or_else(|| format!("missing package for {kind}"))?
            .relative_path;
        let mut parts = rel.strip_prefix("./").unwrap_or(rel).split('/');
        let base = [
            parts.next().unwrap_or_default(),
            parts.next().unwrap_or_default(),
        ];
        if base
            .iter()
            .any(|s| s.is_empty() || *s == ".." || s.contains('\\'))
        {
            return Err(format!("invalid package path {rel}"));
        }
        let normalized = path.replace('\\', "/");
        let name = normalized.trim_start_matches('/');
        if name.is_empty() || name.split('/').any(|part| part == "..") {
            return Err(format!("invalid resource {path}"));
        }
        Ok(format!("{}/{name}", base.join("/")))
    }

    pub fn input(&mut self, name: &str) -> Result<Option<Value>> {
        let spec = self
            .module
            .and_then(|m| m.inputs.iter().find(|p| p.name == name));
        let many = spec
            .and_then(|s| s.max_count)
            .is_some_and(|n| !(0..=1).contains(&n));
        let mut values = vec![];
        for wire in self.run.wires(&self.node.id) {
            if wire.control() || wire.target_handle != name {
                continue;
            }
            self.run.ensure(&wire.source)?;
            values.push(
                self.run.cache[&wire.source]
                    .get(&wire.source_handle)
                    .cloned()
                    .unwrap_or(Value::Null),
            );
        }
        Ok(match values.len() {
            0 => self
                .node
                .properties
                .get(name)
                .cloned()
                .or_else(|| spec?.default.clone())
                .or_else(|| many.then(|| Value::Array(vec![]))),
            1 if !many => values.pop(),
            _ => Some(Value::Array(values)),
        })
    }
    pub fn output(&mut self, name: &str, value: Value) {
        self.outputs.insert(name.to_owned(), value);
    }

    fn collect(&mut self) -> Result<Values> {
        let mut values = Values::new();
        if let Some(module) = self.module {
            for port in &module.inputs {
                if let Some(value) = self.input(&port.name)? {
                    values.insert(port.name.clone(), value);
                }
            }
        } else {
            values.clone_from(&self.node.properties);
            for wire in self.run.wires(&self.node.id) {
                if !wire.control()
                    && let Some(value) = self.input(&wire.target_handle)?
                {
                    values.insert(wire.target_handle.clone(), value);
                }
            }
        }
        Ok(values)
    }
}

impl<'g> Run<'g> {
    fn wires(&self, id: &str) -> Vec<&'g Edge> {
        self.incoming.get(id).cloned().unwrap_or_default()
    }
    fn nested(&mut self, node: &Node, graph: &Graph, mut inputs: Values) -> Result<Values> {
        let spec = &node.specialization;
        let kind = spec.as_str().unwrap_or_default();
        let each = kind.eq_ignore_ascii_case("foreach")
            || spec.get("forEach").is_some()
            || spec.get("foreach").is_some();
        let repeat = kind.eq_ignore_ascii_case("while") || spec.get("while").is_some();
        let limit = if repeat {
            inputs
                .remove("MaxIterations")
                .and_then(|v| v.as_f64())
                .filter(|v| *v > 0.)
                .unwrap_or(10000.)
        } else {
            1.
        };
        let items = if each {
            Some(
                inputs
                    .remove("Items")
                    .filter(Value::is_array)
                    .ok_or("missing Items array")?,
            )
        } else {
            None
        };
        // Avoid serializing an ever-growing history when no input reads it.
        let reads_history = graph
            .edges
            .iter()
            .any(|edge| edge.source_handle == "LoopResults")
            || graph
                .nodes
                .iter()
                .any(|n| n.kind == "graphInputs" && graph.terminals.contains(&n.id));
        let mut index = 0;
        let mut results = vec![];
        let mut saved = None;
        if self.path.first().is_some_and(|f| f.node_id == node.id) {
            let frame = self.path.remove(0);
            index = frame.index;
            results = frame.loop_results;
            saved = Some(frame.state);
        }
        loop {
            if let Some(items) = &items {
                let Some(item) = items.get(index) else { break };
                inputs.insert("Item".into(), item.clone());
            } else if index as f64 >= limit {
                break;
            }
            if each || repeat {
                inputs.insert("Index".into(), Value::from(index));
                if reads_history {
                    inputs.insert(
                        "LoopResults".into(),
                        serde_json::to_value(&results).map_err(|e| e.to_string())?,
                    );
                }
            }
            match graph.execute(self.registry, &inputs, saved.take())? {
                Outcome::Suspended(mut request) => {
                    self.path.push(Frame {
                        node_id: node.id.clone(),
                        index,
                        loop_results: results,
                        state: std::mem::take(&mut request.state),
                    });
                    self.suspend = Some(request);
                    return Err("suspended".into());
                }
                Outcome::Done(values) => {
                    if !each && !repeat {
                        return Ok(values);
                    }
                    let stop = repeat && values.get("Continue") == Some(&Value::Bool(false));
                    results.push(values);
                    if stop {
                        break;
                    }
                    index += 1;
                }
            }
        }
        Ok(Values::from([(
            "LoopResults".into(),
            serde_json::to_value(results).map_err(|e| e.to_string())?,
        )]))
    }

    fn ensure(&mut self, id: &str) -> Result<()> {
        if self.cache.contains_key(id) {
            return Ok(());
        }
        if let Some(observer) = &self.registry.1 {
            observer.borrow_mut().checkpoint()?;
        }
        let start = std::time::Instant::now();
        let result = self.compute(id);
        if self.suspend.is_none()
            && let Some(observer) = &self.registry.1
        {
            observer.borrow_mut().record(
                id,
                self.nodes.get(id).copied(),
                start.elapsed(),
                self.cache.get(id),
                result.as_ref().err(),
            );
        }
        result
    }
    fn compute(&mut self, id: &str) -> Result<()> {
        if self.pending.len() >= 128 || !self.pending.insert(id.into()) {
            return Err(format!("cyclic or excessively deep dependency at {id}"));
        }
        let node = *self
            .nodes
            .get(id)
            .ok_or_else(|| format!("unknown node {id}"))?;
        for edge in self.wires(id) {
            if edge.control() {
                self.ensure(&edge.source)?;
            }
        }
        let module = self.registry.0.get(&node.kind);
        let mut ctx = Execution {
            run: self,
            node,
            module,
            outputs: Values::new(),
        };
        let outputs = if node.kind == "graphOutputs" {
            ctx.collect()?
        } else if node.specialization.get("product").is_some() {
            let inputs = ctx.collect()?;
            self.suspend = Some(Suspension {
                node_id: id.into(),
                inputs,
                state: State::default(),
            });
            return Err("suspended".into());
        } else if let Some(child) = &node.subgraph {
            let inputs = ctx.collect()?;
            self.nested(node, child, inputs)?
        } else {
            let module = module.ok_or_else(|| format!("unknown node type {}", node.kind))?;
            match module.handler {
                Handler::Simple(f) => assign(&module.outputs, f(&ctx.collect()?)?),
                Handler::Advanced(f) => {
                    f(&mut ctx)?;
                    ctx.outputs
                }
            }
        };
        self.pending.remove(id);
        self.cache.insert(id.into(), outputs);
        Ok(())
    }
}

impl Graph {
    /// Evaluate requested terminals in order, falling back to graph outputs and sinks.
    pub fn run(&self, registry: &Registry, inputs: &Values) -> Result<Values> {
        match self.execute(registry, inputs, None)? {
            Outcome::Done(outputs) => Ok(outputs),
            Outcome::Suspended(request) => Err(format!("suspended at {}", request.node_id)),
        }
    }

    pub fn execute(
        &self,
        registry: &Registry,
        inputs: &Values,
        saved: Option<State>,
    ) -> Result<Outcome> {
        let fresh = saved.is_none();
        let State { outputs, path, .. } = saved.unwrap_or_default();
        let mut run = Run {
            graph: self,
            registry,
            nodes: BTreeMap::new(),
            incoming: BTreeMap::new(),
            cache: outputs,
            path,
            suspend: None,
            pending: BTreeSet::new(),
        };
        let mut sources = BTreeSet::new();
        for node in &self.nodes {
            if run.nodes.insert(&node.id, node).is_some() {
                return Err(format!("duplicate node {}", node.id));
            }
            if fresh && node.kind == "graphInputs" {
                run.cache.insert(node.id.clone(), inputs.clone());
            }
        }
        for wire in &self.edges {
            run.incoming.entry(&wire.target).or_default().push(wire);
            sources.insert(&wire.source);
        }
        let mut terminals: Vec<_> = self.terminals.iter().collect();
        if terminals.is_empty() {
            terminals.extend(
                self.nodes
                    .iter()
                    .filter(|n| {
                        n.kind == "graphOutputs"
                            || (n.kind != "graphInputs" && !sources.contains(&n.id))
                    })
                    .map(|n| &n.id),
            );
        }
        let mut values = Values::new();
        for id in terminals {
            let result = run.ensure(id);
            if let Some(mut request) = run.suspend.take() {
                request.state = State {
                    suspended: request.node_id.clone(),
                    outputs: run.cache,
                    path: run.path,
                };
                return Ok(Outcome::Suspended(request));
            }
            result?;
            values.extend(run.cache[id].clone());
        }
        Ok(Outcome::Done(values))
    }
}

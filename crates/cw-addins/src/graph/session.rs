//! Run a graph against a local execution directory. The caller owns the
//! directory and dispatches any suspended product request.
use super::{Graph, Node, Outcome, Registry, Result, State, Suspension, Values};
use serde_json::{Value, json};
use std::{
    fs,
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

#[derive(Debug)]
pub(super) struct Monitor {
    root: PathBuf,
    last_poll: Option<Instant>,
    stopped: bool,
    tokens: f64,
    last_fill: Instant,
    remaining: usize,
    warned: bool,
    report_values: bool,
    batches: Vec<Vec<Value>>,
    bytes: usize,
}

impl Monitor {
    pub(super) fn checkpoint(&mut self) -> Result<()> {
        if self.stopped {
            return Err("stopped".into());
        }
        if self
            .last_poll
            .is_some_and(|t| t.elapsed() < Duration::from_millis(500))
        {
            return Ok(());
        }
        self.last_poll = Some(Instant::now());
        let Ok(dir) = fs::read_dir(self.root.join("commands")) else {
            return Ok(());
        };
        let mut paths: Vec<_> = dir
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|s| s == "json"))
            .collect();
        paths.sort_by(|a, b| {
            a.to_string_lossy()
                .encode_utf16()
                .cmp(b.to_string_lossy().encode_utf16())
        });
        for path in paths {
            let bytes = fs::read(path).map_err(|e| e.to_string())?;
            if let Ok(message) = serde_json::from_slice::<Value>(&bytes)
                && message["type"] == "stop"
            {
                self.stopped = true;
                return Err("stopped".into());
            }
        }
        Ok(())
    }
    fn allow(&mut self, id: &str) -> bool {
        let now = Instant::now();
        self.tokens =
            (self.tokens + now.duration_since(self.last_fill).as_secs_f64() * 125.).min(500.);
        self.last_fill = now;
        if self.remaining > 0 && self.tokens >= 1. {
            self.remaining -= 1;
            self.tokens -= 1.;
            return true;
        }
        if !self.warned {
            self.warned = true;
            self.push(json!({"type":"node","status":"warning","nodeId":id,"message":"Diagnostics limited"}));
        }
        false
    }
    fn push(&mut self, row: Value) {
        let len = row.to_string().len();
        if self
            .batches
            .last()
            .is_none_or(|v| v.len() >= 300 || self.bytes + len > 256 * 1024)
        {
            self.batches.push(vec![]);
            self.bytes = 0;
        }
        self.bytes += len;
        self.batches.last_mut().unwrap().push(row);
    }
    pub(super) fn record(
        &mut self,
        id: &str,
        node: Option<&Node>,
        elapsed: Duration,
        outputs: Option<&Values>,
        error: Option<&String>,
    ) {
        if self.stopped {
            return;
        }
        if error.is_some() || self.allow(id) {
            self.push(json!({"type":"node","nodeId":id,"nodeType":node.map(|n|&n.kind),"status":if error.is_some(){"error"}else{"success"},"elapsedMs":elapsed.as_secs_f64()*1000.,"error":error}));
        }
        if let Some(values) = outputs {
            for (port, value) in values {
                if !self.allow(id) {
                    break;
                }
                let mut row = json!({"type":"handle","status":"info","nodeId":id,"handle":port,"shape":shape(value,0)});
                if self.report_values {
                    let mut cut = false;
                    if let Some(v) = capture(value, 0, &mut cut) {
                        if v.to_string().len() <= 4096 {
                            row["value"] = v;
                        } else {
                            cut = true;
                        }
                    }
                    if cut {
                        row["truncated"] = Value::Bool(true);
                    }
                }
                self.push(row);
            }
        }
    }
}

fn shape(v: &Value, depth: usize) -> String {
    if depth >= 8 {
        return "…".into();
    }
    match v {
        Value::Bool(_) => "boolean".into(),
        Value::String(_) => "string".into(),
        Value::Number(_) => "number".into(),
        Value::Null => "null".into(),
        Value::Array(values) => {
            let kinds: std::collections::BTreeSet<_> = values
                .iter()
                .take(32)
                .map(|v| shape(v, depth + 1))
                .collect();
            format!(
                "[{}; {}]",
                kinds.into_iter().collect::<Vec<_>>().join("|"),
                values.len()
            )
        }
        Value::Object(values) => format!(
            "{{{}}}",
            values
                .iter()
                .take(8)
                .map(|(k, v)| format!("{k}:{}", shape(v, depth + 1)))
                .collect::<Vec<_>>()
                .join(",")
        ),
    }
}
fn capture(v: &Value, depth: usize, cut: &mut bool) -> Option<Value> {
    match v {
        Value::Object(_) => None,
        Value::String(s) => {
            *cut |= s.chars().count() > 256;
            Some(Value::String(s.chars().take(256).collect()))
        }
        Value::Array(a) => {
            if depth >= 3 {
                *cut = true;
                return None;
            }
            *cut |= a.len() > 64;
            Some(Value::Array(
                a.iter()
                    .take(64)
                    .map(|v| capture(v, depth + 1, cut))
                    .collect::<Option<_>>()?,
            ))
        }
        _ => Some(v.clone()),
    }
}

#[derive(Debug)]
pub struct Report {
    pub diagnostics: Vec<Vec<Value>>,
    pub stopped: bool,
    pub request: Option<Value>,
}

fn read(path: &Path) -> Result<Value> {
    serde_json::from_slice(&fs::read(path).map_err(|e| e.to_string())?).map_err(|e| e.to_string())
}
fn write(path: &Path, value: &Value) -> Result<()> {
    fs::write(path, serde_json::to_vec(value).map_err(|e| e.to_string())?)
        .map_err(|e| e.to_string())
}

pub fn execute(
    root: &Path,
    graph: &Graph,
    registry: &mut Registry,
    resuming: bool,
) -> Result<Report> {
    let parameters = read(&root.join("parameters.json"))?;
    let monitor = Monitor {
        root: root.into(),
        last_poll: None,
        stopped: false,
        tokens: 500.,
        last_fill: Instant::now(),
        remaining: 1600,
        warned: false,
        report_values: parameters["reportHandleValues"] == true,
        batches: vec![],
        bytes: 0,
    };
    registry.1 = Some(monitor.into());
    let run = || -> Result<Outcome> {
        if resuming {
            let state: State = serde_json::from_value(read(&root.join("state.json"))?)
                .map_err(|e| e.to_string())?;
            let data = read(&root.join("resume.json"))?;
            let node_id = data["nodeId"].as_str().ok_or("missing resume node")?;
            let results = if let Some(error) = data["error"].as_str() {
                Err(error.to_string())
            } else {
                values(&data["results"])
            };
            let request = Suspension {
                node_id: state.suspended.clone(),
                state,
                inputs: Values::new(),
            };
            request.resume(graph, registry, node_id, results)
        } else {
            graph.execute(registry, &values(&parameters["inputs"])?, None)
        }
    };
    let result = run();
    let monitor = registry.1.take().unwrap().into_inner();
    let mut report = Report {
        diagnostics: monitor.batches,
        stopped: monitor.stopped,
        request: None,
    };
    if !report.stopped {
        let final_path = root.join("finalResult.json");
        match result {
            Ok(Outcome::Done(outputs)) => write(&final_path, &json!({"outputs":outputs}))?,
            Err(error) => write(&final_path, &json!({"error":error}))?,
            Ok(Outcome::Suspended(request)) => {
                write(&root.join("state.json"), &json!(request.state))?;
                report.request = Some(
                    json!({"stateId":parameters["stateId"],"nodeId":request.node_id,"inputs":request.inputs}),
                );
            }
        }
    }
    Ok(report)
}
fn values(v: &Value) -> Result<Values> {
    if v.is_null() {
        return Ok(Values::new());
    }
    serde_json::from_value(v.clone()).map_err(|e| e.to_string())
}

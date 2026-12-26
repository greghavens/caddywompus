use cw_addins::graph::*;
use serde_json::{Value, json};
use std::cell::RefCell;

thread_local! {static VISITS: RefCell<Vec<String>>=const{RefCell::new(Vec::new())};}
fn module() -> Module {
    Module {
        inputs: vec![],
        outputs: vec![],
        handler: Handler::Advanced(|ctx| {
            VISITS.with_borrow_mut(|v| v.push(ctx.node.id.clone()));
            if ctx.node.id == "end" {
                assert_eq!(ctx.resource("\\icons\\x.svg")?, "std/1/icons/x.svg");
                assert!(ctx.resource("a/../x").is_err());
                let input = ctx.input("read")?.unwrap();
                ctx.output("value", input);
            } else {
                ctx.output("value", json!(ctx.node.id));
            }
            Ok(())
        }),
    }
}
fn evaluate(data: Value) -> Result<Values> {
    let mut registry = Registry::default();
    registry.register("std", "visit", module())?;
    assert!(registry.register("std", "visit", module()).is_err());
    let graph: Graph = serde_json::from_value(data).unwrap();
    graph.run(&registry, &Values::new())
}
#[test]
fn sequential_lazy_demand() {
    let data = json!({"nodes":[{"id":"end","type":"std/visit"},{"id":"first","type":"std/visit"},{"id":"second","type":"std/visit"},{"id":"unused","type":"unknown"}],
    "terminals":["end"],
    "packageDetails":{"std/visit":{"relativePath":"./std/1/task.ts"}},
    "edges":[
    {"source":"second","sourceHandle":"value","target":"end","targetHandle":"read"},
    {"source":"unused","sourceHandle":"value","target":"end","targetHandle":"ignore"},
    {"source":"first","sourceHandle":"execution_flow_control_output","target":"end","targetHandle":"execution_flow_control_input"},
    {"source":"first","sourceHandle":"value","target":"end","targetHandle":"read"}
    ]});
    assert_eq!(evaluate(data).unwrap()["value"], json!(["second", "first"]));
    VISITS.with_borrow(|v| assert_eq!(*v, ["first", "end", "second"]));
}
#[test]
fn cycle_is_an_error() {
    assert!(evaluate(json!({"nodes":[{"id":"a","type":"graphOutputs"}],"edges":[{"source":"a","sourceHandle":"x","target":"a","targetHandle":"y"}]})).unwrap_err().contains("cyclic"));
}
#[test]
fn port_defaults_null_and_fan_in() {
    let mut registry = Registry::default();
    let inputs = [
        "one",
        "two",
        "empty",
        "fallback",
        "explicit",
        "undefined",
        "absent",
    ]
    .map(|name| Port {
        name: name.into(),
        max_count: match name {
            "two" => Some(-1),
            "empty" => Some(2),
            _ => None,
        },
        default: matches!(name, "fallback" | "explicit").then(|| json!(7)),
    });
    registry
        .register(
            "std",
            "join",
            Module {
                inputs: inputs.into(),
                outputs: vec!["data".into()],
                handler: Handler::Simple(|values| Ok(Some(json!({"data":values,"ignore":0})))),
            },
        )
        .unwrap();
    let graph:Graph=serde_json::from_value(json!({"nodes":[{"id":"a","type":"graphInputs"},{"id":"b","type":"std/join","properties":{"explicit":null}},{"id":"c","type":"graphOutputs"}],
 "edges":[
 {"source":"a","sourceHandle":"x","target":"b","targetHandle":"one"},
 {"source":"a","sourceHandle":"x","target":"b","targetHandle":"two"},
 {"source":"a","sourceHandle":"missing","target":"b","targetHandle":"undefined"},
 {"source":"b","sourceHandle":"data","target":"c","targetHandle":"result"}
 ]})).unwrap();
    assert_eq!(
        graph
            .run(&registry, &Values::from([("x".into(), json!(1))]))
            .unwrap()["result"],
        json!({"one":1,"two":[1],"empty":[],"fallback":7,"explicit":null,"undefined":null})
    );
}

#[test]
fn resume_inside_a_fractional_while_loop() {
    let graph:Graph=serde_json::from_value(json!({"nodes":[{"id":"outer","type":"subgraph","specialization":"while","properties":{"MaxIterations":2.5,"constant":4},"subgraph":{
 "nodes":[{"id":"inputs","type":"graphInputs"},{"id":"local","type":"std/visit"},{"id":"foreign","type":"task","specialization":{"product":"other"}}],
 "edges":[
 {"source":"local","sourceHandle":"value","target":"foreign","targetHandle":"cached"},
 {"source":"inputs","sourceHandle":"Index","target":"foreign","targetHandle":"index"},
 {"source":"inputs","sourceHandle":"LoopResults","target":"foreign","targetHandle":"previous"},
 {"source":"inputs","sourceHandle":"constant","target":"foreign","targetHandle":"constant"}
 ]}}]})).unwrap();
    let mut registry = Registry::default();
    registry.register("std", "visit", module()).unwrap();
    let mut outcome = graph.execute(&registry, &Values::new(), None).unwrap();
    for index in 0..3 {
        let Outcome::Suspended(request) = outcome else {
            panic!("early exit")
        };
        let bytes = serde_json::to_vec(&request).unwrap();
        let request: Suspension = serde_json::from_slice(&bytes).unwrap();
        assert_eq!(request.inputs["index"], json!(index));
        assert_eq!(request.inputs["previous"].as_array().unwrap().len(), index);
        assert_eq!(request.inputs["constant"], json!(4));
        assert_eq!(request.inputs["cached"], json!("local"));
        outcome = request
            .resume(
                &graph,
                &registry,
                "foreign",
                Ok(Values::from([("out".into(), json!(index))])),
            )
            .unwrap();
    }
    let Outcome::Done(result) = outcome else {
        panic!("extra iteration")
    };
    assert_eq!(
        result["LoopResults"],
        json!([{"out":0},{"out":1},{"out":2}])
    );
    VISITS.with_borrow(|v| assert_eq!(*v, ["local", "local", "local"]));
}

#[test]
fn foreach_seeds_an_isolated_graph_per_item() {
    let graph:Graph=serde_json::from_value(json!({"nodes":[{"id":"each","type":"loop","specialization":{"forEach":{}},"properties":{"Items":["a","b"]},"subgraph":{
 "nodes":[{"id":"inputs","type":"graphInputs"},{"id":"outputs","type":"graphOutputs"}],
 "edges":[{"source":"inputs","sourceHandle":"Item","target":"outputs","targetHandle":"name"}]}}]})).unwrap();
    let values = graph.run(&Registry::default(), &Values::new()).unwrap();
    assert_eq!(values["LoopResults"], json!([{"name":"a"},{"name":"b"}]));
}

#[test]
fn while_limits_without_a_history_consumer() {
    for (properties, expected) in [
        (json!({}), 10000),
        (json!({"MaxIterations":0}), 10000),
        (json!({"MaxIterations":20000}), 20000),
    ] {
        let graph:Graph=serde_json::from_value(json!({"nodes":[{"id":"bounded","type":"loop","specialization":"WHILE","properties":properties,"subgraph":{
 "nodes":[{"id":"inputs","type":"graphInputs"},{"id":"outputs","type":"graphOutputs"}],
 "edges":[{"source":"inputs","sourceHandle":"Index","target":"outputs","targetHandle":"index"}]}}]})).unwrap();
        let values = graph.run(&Registry::default(), &Values::new()).unwrap();
        let rows = values["LoopResults"].as_array().unwrap();
        assert_eq!(rows.len(), expected);
        assert_eq!(rows.last().unwrap()["index"], json!(expected - 1));
    }
}

#[test]
fn file_stop_suspend_and_resume() {
    use std::fs;
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    let mut registry = Registry::default();
    let graph: Graph = serde_json::from_value(
        json!({"nodes":[{"id":"other","type":"task","specialization":{"product":"external"}}]}),
    )
    .unwrap();
    fs::write(root.join("parameters.json"), r#"{"stateId":"123"}"#).unwrap();
    fs::create_dir(root.join("commands")).unwrap();
    fs::write(root.join("commands/a.json"), b"{").unwrap();
    let stop = root.join("commands/b.json");
    fs::write(&stop, r#"{"type":"stop"}"#).unwrap();
    let result = root.join("finalResult.json");
    let run =
        |registry: &mut Registry, resume| session::execute(root, &graph, registry, resume).unwrap();
    assert!(run(&mut registry, false).stopped);
    assert!(!result.exists());
    fs::remove_file(stop).unwrap();
    let request = run(&mut registry, false).request.unwrap();
    assert_eq!(request["stateId"], "123");
    assert_eq!(request["nodeId"], "other");
    assert!(!result.exists());
    let final_data = || serde_json::from_slice::<Value>(&fs::read(&result).unwrap()).unwrap();
    fs::write(root.join("resume.json"), r#"{"nodeId":"bad"}"#).unwrap();
    run(&mut registry, true);
    assert!(final_data()["error"].is_string());
    fs::write(
        root.join("resume.json"),
        r#"{"nodeId":"other","results":{"answer":5}}"#,
    )
    .unwrap();
    run(&mut registry, true);
    assert_eq!(final_data(), json!({"outputs":{"answer":5}}));
}
#[test]
fn diagnostics_are_batched_and_limited() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    std::fs::write(
        root.join("parameters.json"),
        r#"{"reportHandleValues":true}"#,
    )
    .unwrap();
    let nodes:Vec<_>=(0..1000).map(|i|json!({"id":i.to_string(),"type":"graphOutputs","properties":{"text":"a".repeat(257)}})).collect();
    let graph: Graph = serde_json::from_value(json!({"nodes":nodes})).unwrap();
    let report = session::execute(root, &graph, &mut Registry::default(), false).unwrap();
    assert!(report.diagnostics.iter().all(|batch| batch.len() <= 300));
    let rows: Vec<_> = report.diagnostics.iter().flatten().collect();
    assert_eq!(
        rows.iter().filter(|row| row["status"] == "warning").count(),
        1
    );
    assert_eq!(rows[1]["value"], "a".repeat(256));
    assert_eq!(rows[1]["truncated"], true);
}

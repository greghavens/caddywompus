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

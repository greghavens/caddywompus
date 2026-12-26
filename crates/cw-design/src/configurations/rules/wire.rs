//! The rule wire format (design-structure.md §18.5): the descriptor JSON that
//! `ConfigurationRule.fromJson` / `toJson` and the rules session read and write.
//!
//! - A rule descriptor has `id` (omitted for a new rule), `name`, `comment`, `active` and
//!   `body` (an array of statement blocks).
//! - Every block has `type` and may carry `id`. `set` and `get` have `columnId`, `op` and
//!   `value`; `if` has `condition`, `then`, optional `elseIf` (`{condition, then}`
//!   objects) and optional `else`; `and` / `or` have `left` and `right`; `not` has
//!   `operand`; `comment` has `comment`. Any other type is kept verbatim as a raw block.
//! - An operator code this version does not know is kept and written back unchanged.
//! - Values are decoded by shape (see [`decode_value`]); a shape that does not decode is
//!   kept verbatim as an unknown value.

use serde_json::{Map, Value as Json, json};

use super::model::{
    ColumnBlock, Condition, GetOperator, GetRangeValue, IfBlock, IfBranch, NumberSelectionEntry,
    RangeBound, Rule, RuleValue, SetOperator, SetRangeValue, Statement,
};

/// Whether a value belongs to a get block or a set block (decoding depends on it).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlockSide {
    /// A get block (condition).
    Get,
    /// A set block (statement).
    Set,
}

fn string_of(o: &Map<String, Json>, key: &str) -> String {
    o.get(key)
        .and_then(Json::as_str)
        .unwrap_or_default()
        .to_owned()
}

/// Decodes a range bound of a get range: a number, `null` (absent) or
/// `{expression: "<text>"}` with a non-empty text. `Err` when undecodable.
fn decode_get_bound(v: Option<&Json>) -> Result<Option<RangeBound>, ()> {
    match v {
        None | Some(Json::Null) => Ok(None),
        Some(Json::Number(n)) => n.as_f64().map(|x| Some(RangeBound::Number(x))).ok_or(()),
        Some(Json::Object(o)) if o.len() == 1 => match o.get("expression") {
            Some(Json::String(s)) if !s.is_empty() => Ok(Some(RangeBound::Expression(s.clone()))),
            _ => Err(()),
        },
        _ => Err(()),
    }
}

/// Decodes a value by shape:
///
/// - string → string; number → number; boolean → boolean;
/// - an array whose entries are all strings, or an empty array → string list;
/// - an array of numbers and/or `{value, selected}` objects → number selection (a bare
///   number is selected; an object entry whose `value` is missing or not a number is
///   skipped; a missing `selected` key means selected);
/// - `{expression: "<text>"}` (exactly that key) → expression;
/// - for `get` with `RANGE`: `{min, max}` with each bound a number, `null` or an expression
///   object → get range (an empty expression or an `increment` key does not decode);
/// - for `set` with `RANGE`: `{min?, max?, increment?}` of numbers → set range;
/// - anything else → unknown, kept verbatim.
#[must_use]
pub fn decode_value(v: &Json, side: BlockSide, op: &str) -> RuleValue {
    match v {
        Json::String(s) => RuleValue::String(s.clone()),
        Json::Bool(b) => RuleValue::Boolean(*b),
        Json::Number(n) => n
            .as_f64()
            .map_or_else(|| RuleValue::Unknown(v.clone()), RuleValue::Number),
        Json::Array(items) => decode_array(v, items),
        Json::Object(o) => decode_object(v, o, side, op),
        Json::Null => RuleValue::Unknown(Json::Null),
    }
}

fn decode_array(whole: &Json, items: &[Json]) -> RuleValue {
    if items.iter().all(Json::is_string) {
        return RuleValue::StringList(
            items
                .iter()
                .filter_map(|s| s.as_str().map(str::to_owned))
                .collect(),
        );
    }
    if items.iter().all(|e| e.is_number() || e.is_object()) {
        let mut entries = Vec::new();
        for e in items {
            match e {
                Json::Number(n) => {
                    if let Some(x) = n.as_f64() {
                        entries.push(NumberSelectionEntry::create(x, true));
                    }
                }
                Json::Object(o) => {
                    let Some(x) = o.get("value").and_then(Json::as_f64) else {
                        continue;
                    };
                    let selected = o.get("selected").and_then(Json::as_bool).unwrap_or(true);
                    entries.push(NumberSelectionEntry::create(x, selected));
                }
                _ => {}
            }
        }
        return RuleValue::NumberSelection(entries);
    }
    RuleValue::Unknown(whole.clone())
}

fn decode_object(whole: &Json, o: &Map<String, Json>, side: BlockSide, op: &str) -> RuleValue {
    if o.len() == 1
        && let Some(Json::String(e)) = o.get("expression")
    {
        return RuleValue::Expression(e.clone());
    }
    if op == "RANGE" {
        match side {
            BlockSide::Get => {
                let only_bounds = o.keys().all(|k| k == "min" || k == "max");
                if only_bounds
                    && let (Ok(min), Ok(max)) = (
                        decode_get_bound(o.get("min")),
                        decode_get_bound(o.get("max")),
                    )
                {
                    return RuleValue::GetRange(GetRangeValue::from_bounds(min, max));
                }
            }
            BlockSide::Set => {
                let only_keys = o
                    .keys()
                    .all(|k| k == "min" || k == "max" || k == "increment");
                let num = |k: &str| -> Result<Option<f64>, ()> {
                    match o.get(k) {
                        None => Ok(None),
                        Some(Json::Number(n)) => n.as_f64().map(Some).ok_or(()),
                        Some(_) => Err(()),
                    }
                };
                if only_keys
                    && let (Ok(min), Ok(max), Ok(inc)) = (num("min"), num("max"), num("increment"))
                {
                    return RuleValue::SetRange(SetRangeValue::decoded(min, max, inc));
                }
            }
        }
    }
    RuleValue::Unknown(whole.clone())
}

fn number_json(x: f64) -> Json {
    serde_json::Number::from_f64(x).map_or(Json::Null, Json::Number)
}

fn bound_json(b: Option<RangeBound>) -> Json {
    match b {
        None => Json::Null,
        Some(RangeBound::Number(x)) => number_json(x),
        Some(RangeBound::Expression(e)) => json!({ "expression": e }),
    }
}

/// Encodes a value. A get range writes both bounds (`null` when absent); a set range
/// writes only the bounds that are present.
#[must_use]
pub fn encode_value(v: &RuleValue) -> Json {
    match v {
        RuleValue::Boolean(b) => Json::Bool(*b),
        RuleValue::Number(x) => number_json(*x),
        RuleValue::String(s) => Json::String(s.clone()),
        RuleValue::StringList(l) => Json::Array(l.iter().cloned().map(Json::String).collect()),
        RuleValue::Expression(e) => json!({ "expression": e }),
        RuleValue::NumberSelection(entries) => Json::Array(
            entries
                .iter()
                .map(|e| json!({ "value": number_json(e.value), "selected": e.is_selected }))
                .collect(),
        ),
        RuleValue::GetRange(r) => json!({
            "min": bound_json(r.min_bound()),
            "max": bound_json(r.max_bound()),
        }),
        RuleValue::SetRange(r) => {
            let mut m = Map::new();
            if r.has_min() {
                m.insert("min".into(), number_json(r.min()));
            }
            if r.has_max() {
                m.insert("max".into(), number_json(r.max()));
            }
            if r.has_increment() {
                m.insert("increment".into(), number_json(r.increment()));
            }
            Json::Object(m)
        }
        RuleValue::Unknown(j) => j.clone(),
    }
}

fn decode_column_block(o: &Map<String, Json>, side: BlockSide) -> ColumnBlock {
    let op_code = string_of(o, "op");
    let value = o
        .get("value")
        .filter(|v| !v.is_null())
        .map(|v| decode_value(v, side, &op_code));
    ColumnBlock {
        block_id: string_of(o, "id"),
        column_id: string_of(o, "columnId"),
        op_code,
        value,
    }
}

fn decode_statements(v: Option<&Json>) -> Vec<Statement> {
    v.and_then(Json::as_array)
        .map(|a| a.iter().map(decode_statement).collect())
        .unwrap_or_default()
}

fn decode_condition_opt(v: Option<&Json>) -> Option<Condition> {
    v.filter(|c| !c.is_null()).map(decode_condition)
}

fn boxed(v: Option<&Json>) -> Option<Box<Condition>> {
    decode_condition_opt(v).map(Box::new)
}

/// Decodes a statement block; a block of any other kind becomes a raw statement.
#[must_use]
pub fn decode_statement(v: &Json) -> Statement {
    let Some(o) = v.as_object() else {
        return Statement::Raw(v.clone());
    };
    match o.get("type").and_then(Json::as_str) {
        Some("set") => Statement::Set(decode_column_block(o, BlockSide::Set)),
        Some("if") => {
            let branches = o
                .get("elseIf")
                .and_then(Json::as_array)
                .map(|a| {
                    a.iter()
                        .map(|b| IfBranch {
                            condition: decode_condition_opt(b.get("condition")),
                            then_blocks: decode_statements(b.get("then")),
                        })
                        .collect()
                })
                .unwrap_or_default();
            Statement::If(Box::new(IfBlock {
                block_id: string_of(o, "id"),
                condition: decode_condition_opt(o.get("condition")),
                then_blocks: decode_statements(o.get("then")),
                else_if_branches: branches,
                else_blocks: decode_statements(o.get("else")),
            }))
        }
        Some("comment") => Statement::Comment {
            block_id: string_of(o, "id"),
            comment: string_of(o, "comment"),
        },
        _ => Statement::Raw(v.clone()),
    }
}

/// Decodes a condition block; a block of any other kind becomes a raw condition.
#[must_use]
pub fn decode_condition(v: &Json) -> Condition {
    let Some(o) = v.as_object() else {
        return Condition::Raw(v.clone());
    };
    match o.get("type").and_then(Json::as_str) {
        Some("get") => Condition::Get(decode_column_block(o, BlockSide::Get)),
        Some("and") => Condition::And {
            block_id: string_of(o, "id"),
            left: boxed(o.get("left")),
            right: boxed(o.get("right")),
        },
        Some("or") => Condition::Or {
            block_id: string_of(o, "id"),
            left: boxed(o.get("left")),
            right: boxed(o.get("right")),
        },
        Some("not") => Condition::Not {
            block_id: string_of(o, "id"),
            operand: boxed(o.get("operand")),
        },
        _ => Condition::Raw(v.clone()),
    }
}

fn with_id(mut m: Map<String, Json>, kind: &str, id: &str) -> Map<String, Json> {
    m.insert("type".into(), Json::String(kind.to_owned()));
    if !id.is_empty() {
        m.insert("id".into(), Json::String(id.to_owned()));
    }
    m
}

fn encode_column_block(b: &ColumnBlock, kind: &str) -> Json {
    let mut m = Map::new();
    m.insert("columnId".into(), Json::String(b.column_id.clone()));
    m.insert("op".into(), Json::String(b.op_code.clone()));
    m.insert(
        "value".into(),
        b.value.as_ref().map_or(Json::Null, encode_value),
    );
    Json::Object(with_id(m, kind, &b.block_id))
}

fn encode_statements(list: &[Statement]) -> Json {
    Json::Array(list.iter().map(encode_statement).collect())
}

fn encode_condition_opt(c: Option<&Condition>) -> Json {
    c.map_or(Json::Null, encode_condition)
}

/// Encodes a statement.
#[must_use]
pub fn encode_statement(s: &Statement) -> Json {
    match s {
        Statement::Set(b) => encode_column_block(b, "set"),
        Statement::If(b) => {
            let mut m = Map::new();
            m.insert(
                "condition".into(),
                encode_condition_opt(b.condition.as_ref()),
            );
            m.insert("then".into(), encode_statements(&b.then_blocks));
            if !b.else_if_branches.is_empty() {
                m.insert(
                    "elseIf".into(),
                    Json::Array(
                        b.else_if_branches
                            .iter()
                            .map(|br| {
                                json!({
                                    "condition": encode_condition_opt(br.condition.as_ref()),
                                    "then": encode_statements(&br.then_blocks),
                                })
                            })
                            .collect(),
                    ),
                );
            }
            if !b.else_blocks.is_empty() {
                m.insert("else".into(), encode_statements(&b.else_blocks));
            }
            Json::Object(with_id(m, "if", &b.block_id))
        }
        Statement::Comment { block_id, comment } => {
            let mut m = Map::new();
            // An empty comment clears the wire field.
            if !comment.is_empty() {
                m.insert("comment".into(), Json::String(comment.clone()));
            }
            Json::Object(with_id(m, "comment", block_id))
        }
        Statement::Raw(j) => j.clone(),
    }
}

/// Encodes a condition.
#[must_use]
pub fn encode_condition(c: &Condition) -> Json {
    let pair = |kind: &str, id: &str, l: &Option<Box<Condition>>, r: &Option<Box<Condition>>| {
        let mut m = Map::new();
        m.insert("left".into(), encode_condition_opt(l.as_deref()));
        m.insert("right".into(), encode_condition_opt(r.as_deref()));
        Json::Object(with_id(m, kind, id))
    };
    match c {
        Condition::Get(b) => encode_column_block(b, "get"),
        Condition::And {
            block_id,
            left,
            right,
        } => pair("and", block_id, left, right),
        Condition::Or {
            block_id,
            left,
            right,
        } => pair("or", block_id, left, right),
        Condition::Not { block_id, operand } => {
            let mut m = Map::new();
            m.insert("operand".into(), encode_condition_opt(operand.as_deref()));
            Json::Object(with_id(m, "not", block_id))
        }
        Condition::Raw(j) => j.clone(),
    }
}

/// Decodes a rule descriptor. `None` when the text is not a JSON object.
#[must_use]
pub fn decode_rule(v: &Json) -> Option<Rule> {
    let o = v.as_object()?;
    Some(Rule {
        id: string_of(o, "id"),
        name: string_of(o, "name"),
        comment: string_of(o, "comment"),
        is_active: o.get("active").and_then(Json::as_bool).unwrap_or(true),
        body: decode_statements(o.get("body")),
    })
}

/// Encodes a rule descriptor (`id` omitted while empty).
#[must_use]
pub fn encode_rule(r: &Rule) -> Json {
    let mut m = Map::new();
    if !r.id.is_empty() {
        m.insert("id".into(), Json::String(r.id.clone()));
    }
    m.insert("name".into(), Json::String(r.name.clone()));
    m.insert("comment".into(), Json::String(r.comment.clone()));
    m.insert("active".into(), Json::Bool(r.is_active));
    m.insert("body".into(), encode_statements(&r.body));
    Json::Object(m)
}

impl Rule {
    /// `ConfigurationRule.fromJson(json)`: `None` when the text is not a JSON object.
    #[must_use]
    pub fn from_json(text: &str) -> Option<Self> {
        let v: Json = serde_json::from_str(text).ok()?;
        decode_rule(&v)
    }

    /// `ConfigurationRule.toJson()`.
    #[must_use]
    pub fn to_json(&self) -> String {
        encode_rule(self).to_string()
    }
}

/// The operator a get block reports.
#[must_use]
pub fn get_operator_of(b: &ColumnBlock) -> GetOperator {
    b.get_operator()
}

/// The operator a set block reports.
#[must_use]
pub fn set_operator_of(b: &ColumnBlock) -> SetOperator {
    b.set_operator()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_invented_operator_round_trips_and_reports_unknown() {
        let text = r#"{"name":"R","comment":"","active":true,"body":[
            {"type":"set","id":"b1","columnId":"c1","op":"FROBNICATE","value":3}]}"#;
        let rule = Rule::from_json(text).unwrap();
        let Statement::Set(b) = &rule.body[0] else {
            panic!("set block expected")
        };
        assert_eq!(b.set_operator(), SetOperator::Unknown);
        let back: Json = serde_json::from_str(&rule.to_json()).unwrap();
        assert_eq!(back["body"][0]["op"], "FROBNICATE");
    }

    #[test]
    fn values_decode_by_shape() {
        let d = |v: Json, side, op| decode_value(&v, side, op);
        assert_eq!(
            d(json!("a"), BlockSide::Set, "EQUALS"),
            RuleValue::String("a".into())
        );
        assert_eq!(
            d(json!(2.5), BlockSide::Set, "EQUALS"),
            RuleValue::Number(2.5)
        );
        assert_eq!(
            d(json!(true), BlockSide::Get, "EQUALS"),
            RuleValue::Boolean(true)
        );
        assert_eq!(
            d(json!([]), BlockSide::Get, "EQUALS"),
            RuleValue::StringList(vec![])
        );
        assert_eq!(
            d(json!(["a", "b"]), BlockSide::Get, "EQUALS"),
            RuleValue::StringList(vec!["a".into(), "b".into()])
        );
        // A missing `selected` key means selected; an entry without a number is skipped.
        assert_eq!(
            d(
                json!([1, {"value": 2}, {"value": 3, "selected": false}, {"selected": true}]),
                BlockSide::Get,
                "ANY_OF"
            ),
            RuleValue::NumberSelection(vec![
                NumberSelectionEntry::create(1.0, true),
                NumberSelectionEntry::create(2.0, true),
                NumberSelectionEntry::create(3.0, false),
            ])
        );
        assert_eq!(
            d(json!({"expression": "2"}), BlockSide::Set, "EQUALS"),
            RuleValue::Expression("2".into())
        );
        // Mixed arrays and other objects stay unknown.
        assert!(matches!(
            d(json!(["a", {"p": 1}]), BlockSide::Set, "EQUALS"),
            RuleValue::Unknown(_)
        ));
        assert!(matches!(
            d(json!({}), BlockSide::Set, "EQUALS"),
            RuleValue::Unknown(_)
        ));
    }

    #[test]
    fn ranges_decode_only_for_their_side_and_shape() {
        let g = decode_value(
            &json!({"min": 1, "max": {"expression": "d1"}}),
            BlockSide::Get,
            "RANGE",
        );
        let RuleValue::GetRange(r) = &g else {
            panic!("get range expected")
        };
        assert!(r.has_min() && r.has_max());
        assert_eq!(r.max_expression(), "d1");
        // Both bounds are always written for a get range.
        assert_eq!(
            encode_value(&RuleValue::GetRange(GetRangeValue::create(
                true, 1.0, false, 0.0
            ))),
            json!({"min": 1.0, "max": null})
        );
        assert!(matches!(
            decode_value(&json!({"min": 1, "increment": 1}), BlockSide::Get, "RANGE"),
            RuleValue::Unknown(_)
        ));
        assert!(matches!(
            decode_value(&json!({"min": {"expression": ""}}), BlockSide::Get, "RANGE"),
            RuleValue::Unknown(_)
        ));
        let s = decode_value(
            &json!({"max": 4, "increment": 0.5}),
            BlockSide::Set,
            "RANGE",
        );
        assert_eq!(encode_value(&s), json!({"max": 4.0, "increment": 0.5}));
        assert!(matches!(
            decode_value(
                &json!({"min": {"expression": "d1"}}),
                BlockSide::Set,
                "RANGE"
            ),
            RuleValue::Unknown(_)
        ));
        // Outside RANGE an object of bounds is unknown.
        assert!(matches!(
            decode_value(&json!({"min": 1, "max": 2}), BlockSide::Get, "EQUALS"),
            RuleValue::Unknown(_)
        ));
    }

    #[test]
    fn raw_blocks_round_trip_with_their_extra_keys() {
        let text = r#"{"id":"r1","name":"N","comment":"c","active":false,"body":[
            {"type":"loop","id":"x","times":3},
            {"type":"if","id":"i","condition":{"type":"xor","a":1},"then":[{"type":"comment","id":"k","comment":""}]}]}"#;
        let rule = Rule::from_json(text).unwrap();
        assert!(!rule.is_active);
        assert!(matches!(rule.body[0], Statement::Raw(_)));
        let Statement::If(b) = &rule.body[1] else {
            panic!("if expected")
        };
        assert!(matches!(b.condition, Some(Condition::Raw(_))));
        let back: Json = serde_json::from_str(&rule.to_json()).unwrap();
        assert_eq!(back["body"][0], json!({"type":"loop","id":"x","times":3}));
        assert_eq!(back["body"][1]["condition"], json!({"type":"xor","a":1}));
        // An empty comment clears the wire field.
        assert!(back["body"][1]["then"][0].get("comment").is_none());
        assert_eq!(back["id"], "r1");
    }

    #[test]
    fn a_new_rule_omits_its_id() {
        let r = Rule::create();
        let j: Json = serde_json::from_str(&r.to_json()).unwrap();
        assert!(j.get("id").is_none());
        assert_eq!(
            j,
            json!({"name": "", "comment": "", "active": true, "body": []})
        );
        assert!(Rule::from_json("[1]").is_none());
        assert!(Rule::from_json("not json").is_none());
    }

    #[test]
    fn if_blocks_keep_their_branches() {
        let text = r#"{"name":"","body":[{"type":"if","condition":{"type":"and","left":{"type":"get","columnId":"c","op":"GREATER_THAN","value":1},"right":null},
            "then":[],"elseIf":[{"condition":{"type":"not","operand":null},"then":[{"type":"set","columnId":"d","op":"MINIMUM","value":2}]}],"else":[{"type":"comment","comment":"x"}]}]}"#;
        let rule = Rule::from_json(text).unwrap();
        let Statement::If(b) = &rule.body[0] else {
            panic!("if expected")
        };
        assert_eq!(b.else_if_branches.len(), 1);
        assert_eq!(b.else_blocks.len(), 1);
        let Some(Condition::And { left, right, .. }) = &b.condition else {
            panic!("and expected")
        };
        assert!(right.is_none());
        let Some(Condition::Get(g)) = left.as_deref() else {
            panic!("get expected")
        };
        assert_eq!(g.get_operator(), GetOperator::GreaterThan);
        let again = Rule::from_json(&rule.to_json()).unwrap();
        assert_eq!(again, rule);
    }
}

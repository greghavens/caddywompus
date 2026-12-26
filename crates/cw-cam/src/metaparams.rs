//! Custom-strategy metaparameter files (`Data/customstrategy/*.json`): named, reusable groups
//! of CAM parameters taken from an original strategy.
//!
//! A file is a JSON array. Element 0 is an object holding a `comment`; every other element is
//! a group with `metaParameterName` (string), `originalStrategy` (a strategy name),
//! `parameters` (the ordered CAM parameter names of the group) and an optional `properties`
//! list (strategy property flags the group implies). The files are read from the user's
//! installation at run time.

use serde_json::Value;

use crate::strategy::Strategy;

/// One metaparameter group.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MetaParameterGroup {
    /// Group name.
    pub name: String,
    /// Strategy the parameters come from.
    pub original_strategy: String,
    /// Parameter names, in file order.
    pub parameters: Vec<String>,
    /// Implied strategy property flags, in file order (empty when absent).
    pub properties: Vec<String>,
}

/// A parsed metaparameter file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MetaParameterFile {
    /// The comment of element 0.
    pub comment: String,
    /// Groups in file order.
    pub groups: Vec<MetaParameterGroup>,
}

/// Why a metaparameter file is rejected.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MetaParameterError {
    /// Not JSON.
    Json(String),
    /// The top level is not an array.
    NotAnArray,
    /// Element 0 is missing or is not an object with a string `comment`.
    MissingComment,
    /// The element at this index is not a valid group.
    BadGroup(usize),
}

impl std::fmt::Display for MetaParameterError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            MetaParameterError::Json(e) => write!(f, "not valid JSON: {e}"),
            MetaParameterError::NotAnArray => f.write_str("a metaparameter file must be an array"),
            MetaParameterError::MissingComment => {
                f.write_str("the first element must be an object with a comment")
            }
            MetaParameterError::BadGroup(i) => {
                write!(f, "element {i} is not a metaparameter group")
            }
        }
    }
}

impl std::error::Error for MetaParameterError {}

fn strings(v: Option<&Value>) -> Option<Vec<String>> {
    v?.as_array()?
        .iter()
        .map(|s| s.as_str().map(str::to_string))
        .collect()
}

/// Parses a metaparameter file.
///
/// # Errors
/// See [`MetaParameterError`].
pub fn parse(text: &str) -> Result<MetaParameterFile, MetaParameterError> {
    let v: Value =
        serde_json::from_str(text).map_err(|e| MetaParameterError::Json(e.to_string()))?;
    let items = v.as_array().ok_or(MetaParameterError::NotAnArray)?;
    let comment = items
        .first()
        .and_then(|c| c.get("comment"))
        .and_then(Value::as_str)
        .ok_or(MetaParameterError::MissingComment)?
        .to_string();
    let mut groups = Vec::with_capacity(items.len().saturating_sub(1));
    for (i, g) in items.iter().enumerate().skip(1) {
        let bad = || MetaParameterError::BadGroup(i);
        let name = g
            .get("metaParameterName")
            .and_then(Value::as_str)
            .ok_or_else(bad)?;
        let original = g
            .get("originalStrategy")
            .and_then(Value::as_str)
            .ok_or_else(bad)?;
        let parameters = strings(g.get("parameters")).ok_or_else(bad)?;
        let properties = match g.get("properties") {
            None => Vec::new(),
            Some(p) => strings(Some(p)).ok_or_else(bad)?,
        };
        groups.push(MetaParameterGroup {
            name: name.to_string(),
            original_strategy: original.to_string(),
            parameters,
            properties,
        });
    }
    Ok(MetaParameterFile { comment, groups })
}

impl MetaParameterGroup {
    /// The original strategy from the catalogue, when it is a known strategy. The files name
    /// strategies by internal name or by public name (`three_plus_two`), so the internal name
    /// is tried first.
    #[must_use]
    pub fn strategy(&self) -> Option<Strategy> {
        Strategy::from_internal(&self.original_strategy)
            .or_else(|| Strategy::from_name(&self.original_strategy).ok())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_groups_in_order() {
        let f = parse(
            r#"[{"comment": "c"},
                {"metaParameterName": "toolTab", "originalStrategy": "contour2d",
                 "parameters": ["tab_tool"]},
                {"metaParameterName": "defaults", "originalStrategy": "drill",
                 "parameters": ["a", "b"], "properties": ["supportsTool", "requiresSetup"]}]"#,
        )
        .unwrap();
        assert_eq!(f.comment, "c");
        assert_eq!(f.groups.len(), 2);
        assert_eq!(f.groups[0].parameters, vec!["tab_tool"]);
        assert!(f.groups[0].properties.is_empty());
        assert_eq!(f.groups[1].properties[1], "requiresSetup");
        assert!(f.groups[1].strategy().is_some());
    }

    #[test]
    fn every_documented_original_strategy_resolves() {
        for name in [
            "contour2d",
            "face",
            "multiaxis_finishing",
            "rotary_pocket",
            "drill",
            "chamfer2d",
            "three_plus_two",
        ] {
            let g = MetaParameterGroup {
                name: String::new(),
                original_strategy: name.to_string(),
                parameters: Vec::new(),
                properties: Vec::new(),
            };
            assert!(g.strategy().is_some(), "{name}");
        }
        let unknown = MetaParameterGroup {
            name: String::new(),
            original_strategy: "nope".to_string(),
            parameters: Vec::new(),
            properties: Vec::new(),
        };
        assert!(unknown.strategy().is_none());
    }

    #[test]
    fn rejects_malformed_files() {
        assert!(matches!(parse("{"), Err(MetaParameterError::Json(_))));
        assert_eq!(parse("{}"), Err(MetaParameterError::NotAnArray));
        assert_eq!(parse("[]"), Err(MetaParameterError::MissingComment));
        assert_eq!(
            parse("[{\"comment\": 1}]"),
            Err(MetaParameterError::MissingComment)
        );
        assert_eq!(
            parse(r#"[{"comment": ""}, {"metaParameterName": "x", "parameters": []}]"#),
            Err(MetaParameterError::BadGroup(1))
        );
        assert_eq!(
            parse(
                r#"[{"comment": ""}, {"metaParameterName": "x", "originalStrategy": "drill",
                    "parameters": [1]}]"#
            ),
            Err(MetaParameterError::BadGroup(1))
        );
        assert_eq!(parse(r#"[{"comment": ""}]"#).unwrap().groups.len(), 0);
    }
}

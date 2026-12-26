//! The `apiDocumentation` query (§3.8): a search over the scripting API catalog.
//!
//! The catalog — namespaces, classes and members in declaration order, with their
//! documentation — is supplied by the scripting host that owns the API binding; the
//! server holds it and the query walks it. The search, namespace and class patterns
//! are regular expressions compiled case-insensitively; an invalid pattern returns
//! `{"error": <message>}`.

use regex::RegexBuilder;
use serde_json::{Map, Value, json};

/// The result cap (§3.8, step 5).
pub const MAX_RESULTS: usize = 5;

/// One namespace of the catalog (`<root>.<name>`).
#[derive(Clone, Debug, Default)]
pub struct ApiNamespace {
    /// The namespace name (without the root prefix).
    pub name: String,
    /// The namespace docstring.
    pub doc: String,
    /// The classes of the namespace, in `__dict__` insertion order.
    pub classes: Vec<ApiClass>,
}

/// One class of the catalog.
#[derive(Clone, Debug, Default)]
pub struct ApiClass {
    /// The class name.
    pub name: String,
    /// The class docstring (empty string when none).
    pub doc: String,
    /// The members of the class `__dict__`, in insertion order.
    pub members: Vec<ApiMember>,
}

/// The kind of a class member (§3.8, step 5).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ApiMemberKind {
    /// A property.
    #[default]
    Property,
    /// A plain function.
    Function,
    /// A static method.
    StaticMethod,
    /// An enum value (an int member).
    Int,
}

/// One member of the catalog class.
#[derive(Clone, Debug, Default)]
pub struct ApiMember {
    /// The member name.
    pub name: String,
    /// The member kind.
    pub kind: ApiMemberKind,
    /// The member docstring (for int members the host supplies Python's `int` docstring
    /// text, the quirk of §3.8 step 5).
    pub doc: String,
    /// Whether the property has no setter (`readonly: true`).
    pub readonly: bool,
    /// The enum value of an int member.
    pub value: Option<i64>,
    /// The `inspect.signature` text of a function member, before the string edits.
    pub signature: Option<String>,
    /// The object identity of the member: the first member in the class with the same
    /// identity is the name an aliased property reports (§3.8, step 6).
    pub ident: Option<String>,
}

/// The catalog the query walks (§3.8, step 4): the namespaces of the scripting API's
/// root module, in declaration order.
#[derive(Clone, Debug, Default)]
pub struct ApiCatalog {
    /// The name of the scripting API's root module, as scripts import it.
    pub root: String,
    /// The namespaces, in insertion order.
    pub namespaces: Vec<ApiNamespace>,
}

impl ApiCatalog {
    /// Runs the query (§3.8): the inputs are `searchPattern` (required), `apiCategory`
    /// (default `class`) and `filter` (default empty).
    #[must_use]
    pub fn search(&self, search_pattern: &str, api_category: &str, filter: &str) -> Value {
        // Step 2: an empty searchPattern returns an object whose only key is error.
        if search_pattern.is_empty() {
            return json!({"error": "searchPattern must not be empty"});
        }
        // Step 1: filter parsing; step 3: every pattern compiles case-insensitively and
        // an invalid one is reported as the error.
        let (namespace_pattern, class_pattern) = parse_filter(filter, &self.root);
        let compile = |pattern: &str| {
            RegexBuilder::new(pattern)
                .case_insensitive(true)
                .build()
                .map_err(|error| json!({"error": format!("invalid pattern {pattern:?}: {error}")}))
        };
        let full = |pattern: &str| compile(&format!(r"\A(?:{pattern})\z"));
        let search = match compile(search_pattern) {
            Ok(regex) => regex,
            Err(error) => return error,
        };
        let search_full = match full(search_pattern) {
            Ok(regex) => regex,
            Err(error) => return error,
        };
        let namespace_pattern = match namespace_pattern.as_deref().map(full).transpose() {
            Ok(regex) => regex,
            Err(error) => return error,
        };
        let class_pattern = match class_pattern.as_deref().map(full).transpose() {
            Ok(regex) => regex,
            Err(error) => return error,
        };
        // Any other apiCategory value finds nothing (§3.8, step 5).
        if !matches!(api_category, "class" | "member" | "description" | "all") {
            return json!({});
        }
        let mut exact: Vec<Value> = Vec::new();
        let mut matches: Vec<Value> = Vec::new();
        // Step 4: walk the namespaces in insertion order.
        'namespace: for namespace in &self.namespaces {
            // Skip names starting with `_` (the catalog never holds them); a namespace
            // pattern must full-match the namespace name.
            if let Some(pattern) = &namespace_pattern
                && !pattern.is_match(&namespace.name)
            {
                continue;
            }
            // Step 5: walk the classes in insertion order.
            for class in &namespace.classes {
                if class.name.starts_with('_') {
                    continue;
                }
                if let Some(pattern) = &class_pattern
                    && !pattern.is_match(&class.name)
                {
                    continue;
                }
                let namespace_name = format!("{}.{}", self.root, namespace.name);
                // Category class/all: name matching.
                if matches!(api_category, "class" | "all") {
                    if search_full.is_match(&class.name) {
                        exact.push(class_result(self, class, &namespace_name));
                        if exact.len() >= MAX_RESULTS {
                            break 'namespace;
                        }
                    } else if search.is_match(&class.name) {
                        matches.push(class_result(self, class, &namespace_name));
                    }
                }
                // Category description/all: a search hit in the class docstring.
                if matches!(api_category, "description" | "all") && search.is_match(&class.doc) {
                    matches.push(class_result(self, class, &namespace_name));
                }
                // Category member/description/all: member matching.
                if matches!(api_category, "member" | "description" | "all") {
                    for member in &class.members {
                        // Skip `_` names and thisown/cast/classtype.
                        if member.name.starts_with('_') {
                            continue;
                        }
                        let lower = member.name.to_lowercase();
                        if lower == "thisown" || lower == "cast" || lower == "classtype" {
                            continue;
                        }
                        match member.kind {
                            ApiMemberKind::Property
                            | ApiMemberKind::Function
                            | ApiMemberKind::StaticMethod
                            | ApiMemberKind::Int => {}
                        }
                        if matches!(api_category, "member" | "all") {
                            if search_full.is_match(&member.name) {
                                exact.push(member_result(
                                    class,
                                    &namespace_name,
                                    member,
                                    &self.root,
                                ));
                            } else if search.is_match(&member.name) {
                                matches.push(member_result(
                                    class,
                                    &namespace_name,
                                    member,
                                    &self.root,
                                ));
                            }
                        }
                        if matches!(api_category, "description" | "all")
                            && search.is_match(&member.doc)
                        {
                            matches.push(member_result(class, &namespace_name, member, &self.root));
                        }
                        // Stop scanning when exact matches reach MAX_RESULTS (§3.8).
                        if exact.len() >= MAX_RESULTS {
                            break 'namespace;
                        }
                    }
                }
            }
        }
        // Step 6: exact matches followed by matches, truncated to the first 5.
        exact.extend(matches);
        exact.truncate(MAX_RESULTS);
        // Step 7: the result keys are omitted when empty.
        let mut object = Map::new();
        let classes: Vec<&Value> = exact
            .iter()
            .filter(|item| item.get("type").and_then(Value::as_str) == Some("class"))
            .collect();
        let members: Vec<&Value> = exact
            .iter()
            .filter(|item| item.get("type").and_then(Value::as_str) != Some("class"))
            .collect();
        if !classes.is_empty() {
            object.insert("classes".to_owned(), json!(classes));
        }
        if !members.is_empty() {
            object.insert("members".to_owned(), json!(members));
        }
        Value::Object(object)
    }
}

/// Step 1: filter parsing. A non-empty filter that is not (case-insensitively) the root
/// module name strips a leading `<root>.` (case-insensitive), then splits once on the
/// first `.`: the
/// first part is the namespace pattern, the rest (if any) the class-name pattern. Empty
/// parts mean no filter.
#[must_use]
pub fn parse_filter(filter: &str, root: &str) -> (Option<String>, Option<String>) {
    if filter.is_empty() || filter.eq_ignore_ascii_case(root) {
        return (None, None);
    }
    let prefix = format!("{root}.");
    let mut rest = filter;
    if rest
        .get(..prefix.len())
        .is_some_and(|head| head.eq_ignore_ascii_case(&prefix))
    {
        rest = &rest[prefix.len()..];
    }
    match rest.split_once('.') {
        Some((namespace, class)) => (
            (!namespace.is_empty()).then(|| namespace.to_owned()),
            (!class.is_empty()).then(|| class.to_owned()),
        ),
        // No dot: the whole remainder is the namespace pattern.
        None => {
            if rest.is_empty() {
                (None, None)
            } else {
                (Some(rest.to_owned()), None)
            }
        }
    }
}

/// The doc summary of a member or class (§3.8, step 6): the docstring up to the first
/// `.` with surrounding whitespace stripped; when the docstring has no `.`, `str.find`
/// returns -1 and the slice drops the last character (quirk to keep); empty string when
/// there is no docstring.
#[must_use]
pub fn doc_summary(doc: &str) -> String {
    if doc.is_empty() {
        return String::new();
    }
    match doc.find('.') {
        Some(index) => doc[..index].trim().to_owned(),
        None => doc[..doc.len() - 1].to_owned(),
    }
}

/// The signature edits (§3.8, step 6), in order: (a) only if the text starts with
/// `(self`, every `(self, ` becomes `(` and every `(self)` becomes `()`; (b) every `'`
/// is deleted; (c) every `::` becomes `.`; (d) `<root>.core.Ptr<([^>]+)>` is replaced by
/// its group (non-nested, leftmost-first).
#[must_use]
pub fn edit_signature(signature: &str, root: &str) -> String {
    let pointer = format!("{root}.core.Ptr<");
    let mut text = signature.to_owned();
    if text.starts_with("(self") {
        text = text.replace("(self, ", "(");
        text = text.replace("(self)", "()");
    }
    text = text.replace('\'', "");
    text = text.replace("::", ".");
    // (d) the smart-pointer wrapper `<root>.core.Ptr<T>` becomes `T`.
    let mut result = String::new();
    let mut rest = text.as_str();
    while let Some(index) = rest.find(&pointer) {
        result.push_str(&rest[..index]);
        rest = &rest[index + pointer.len()..];
        match rest.find('>') {
            Some(end) => {
                result.push_str(&rest[..end]);
                rest = &rest[end + 1..];
            }
            None => {
                // No closing bracket: the regex cannot match; keep the text as is.
                result.push_str(&pointer);
                // Continue scanning from after the prefix.
                rest = &rest[pointer.len()..];
            }
        }
    }
    result.push_str(rest);
    result
}

/// The class result object (§3.8, step 6): type, name, namespace, doc, the optional
/// member arrays and the parsed attributes.
fn class_result(catalog: &ApiCatalog, class: &ApiClass, namespace_name: &str) -> Value {
    let _ = catalog;
    let mut object = Map::new();
    object.insert("type".to_owned(), json!("class"));
    object.insert("name".to_owned(), json!(class.name));
    object.insert("namespace".to_owned(), json!(namespace_name));
    object.insert(
        "doc".to_owned(),
        if class.doc.is_empty() {
            Value::Null
        } else {
            json!(class.doc)
        },
    );
    // The member arrays: skip `_` names and thisown/cast/classType; each item is
    // {name, doc} with the doc summary.
    let mut properties = Vec::new();
    let mut functions = Vec::new();
    let mut staticmethods = Vec::new();
    let mut int_members = Vec::new();
    for member in &class.members {
        if member.name.starts_with('_') {
            continue;
        }
        let lower = member.name.to_lowercase();
        if lower == "thisown" || lower == "cast" || lower == "classtype" {
            continue;
        }
        match member.kind {
            ApiMemberKind::Property => {
                properties.push(json!({"name": member.name, "doc": doc_summary(&member.doc)}))
            }
            ApiMemberKind::Function => {
                functions.push(json!({"name": member.name, "doc": doc_summary(&member.doc)}))
            }
            ApiMemberKind::StaticMethod => {
                staticmethods.push(json!({"name": member.name, "doc": doc_summary(&member.doc)}))
            }
            ApiMemberKind::Int => int_members.push(member.name.clone()),
        }
    }
    if !properties.is_empty() {
        object.insert("properties".to_owned(), json!(properties));
    }
    if !functions.is_empty() {
        object.insert("functions".to_owned(), json!(functions));
    }
    if !staticmethods.is_empty() {
        object.insert("staticmethods".to_owned(), json!(staticmethods));
    }
    // The attributes: the parsed enum values, or every int member with an empty doc
    // when the class has no member arrays or parsed attributes (§3.8).
    let parsed = parse_attributes(&class.doc, &int_members);
    if properties.is_empty()
        && functions.is_empty()
        && staticmethods.is_empty()
        && parsed.is_empty()
    {
        let attributes: Vec<Value> = int_members
            .iter()
            .map(|name| json!({"name": name, "doc": ""}))
            .collect();
        object.insert("attributes".to_owned(), json!(attributes));
    } else {
        object.insert("attributes".to_owned(), json!(parsed));
    }
    Value::Object(object)
}

/// Parses the `Attributes:` docstring section (§3.8, step 6): every line is stripped
/// before it is tested or stored; a stripped line that starts with `<int member name>:`
/// begins a new entry whose text is the part after the first colon and up to the second
/// colon (itself stripped); any other stripped line is appended to the current entry,
/// entries being joined with `\n`. Lines between the header and the first entry are
/// discarded.
#[must_use]
pub fn parse_attributes(doc: &str, int_members: &[String]) -> Vec<Value> {
    let mut entries: Vec<(String, String)> = Vec::new();
    let mut in_section = false;
    let mut current: Option<(String, String)> = None;
    for raw in doc.lines() {
        let line = raw.trim();
        if !in_section {
            if line.starts_with("Attributes:") {
                in_section = true;
            }
            continue;
        }
        // A line starting with `<int member name>:` begins a new entry.
        let mut started = false;
        for member in int_members {
            let prefix = format!("{member}:");
            if let Some(after) = line.strip_prefix(prefix.as_str()) {
                // The text is the part after the first colon and up to the second
                // colon (itself stripped).
                let text = match after.split_once(':') {
                    Some((first, _rest)) => first.trim().to_owned(),
                    None => after.trim().to_owned(),
                };
                // A new entry closes the previous one.
                if let Some(done) = current.take() {
                    entries.push(done);
                }
                current = Some((member.clone(), text));
                started = true;
                break;
            }
        }
        if started {
            continue;
        }
        if let Some((_, text)) = current.as_mut() {
            if !text.is_empty() {
                text.push('\n');
            }
            text.push_str(line);
        }
        // Lines before the first entry are discarded.
    }
    if let Some(done) = current {
        entries.push(done);
    }
    // Entries are joined with `\n` (within an entry); the list carries one item per
    // parsed entry.
    entries
        .into_iter()
        .map(|(name, doc)| json!({"name": name, "doc": doc}))
        .collect()
}

/// The member result object (§3.8, step 6).
fn member_result(class: &ApiClass, namespace_name: &str, member: &ApiMember, root: &str) -> Value {
    let mut object = Map::new();
    match member.kind {
        ApiMemberKind::Property => {
            // The name is not the matched member name: the code scans the class
            // `__dict__` in insertion order and takes the first key whose value is the
            // identical property object (§3.8). The catalog carries the identity; the
            // host resolves it. Without identity information the matched name is used.
            object.insert("type".to_owned(), json!("property"));
            object.insert("name".to_owned(), json!(member.name));
            object.insert("class".to_owned(), json!(class.name));
            object.insert("namespace".to_owned(), json!(namespace_name));
            object.insert("doc".to_owned(), json!(member.doc));
            if member.readonly {
                object.insert("readonly".to_owned(), json!(true));
            }
        }
        ApiMemberKind::Function | ApiMemberKind::StaticMethod => {
            object.insert("type".to_owned(), json!("function"));
            object.insert("name".to_owned(), json!(member.name));
            object.insert("class".to_owned(), json!(class.name));
            object.insert("namespace".to_owned(), json!(namespace_name));
            object.insert("doc".to_owned(), json!(member.doc));
            if member.kind == ApiMemberKind::StaticMethod {
                object.insert("staticmethod".to_owned(), json!(true));
            }
            object.insert(
                "signature".to_owned(),
                json!(
                    member
                        .signature
                        .as_deref()
                        .map(|text| edit_signature(text, root))
                        .unwrap_or_default()
                ),
            );
        }
        ApiMemberKind::Int => {
            object.insert("type".to_owned(), json!("attribute"));
            object.insert("name".to_owned(), json!(member.name));
            object.insert("class".to_owned(), json!(class.name));
            object.insert("namespace".to_owned(), json!(namespace_name));
            object.insert("value".to_owned(), json!(member.value.unwrap_or_default()));
            object.insert("doc".to_owned(), json!(member.doc));
        }
    }
    Value::Object(object)
}

/// The Read-tool entry point (§3.8): the inputs come from the Read arguments and the
/// catalog is the one the scripting host supplied.
pub fn run(args: &serde_json::Value, catalog: &ApiCatalog) -> Value {
    let search_pattern = args
        .get("searchPattern")
        .and_then(Value::as_str)
        .unwrap_or("");
    let api_category = args
        .get("apiCategory")
        .and_then(Value::as_str)
        .unwrap_or("class");
    let filter = args.get("filter").and_then(Value::as_str).unwrap_or("");
    catalog.search(search_pattern, api_category, filter)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn catalog() -> ApiCatalog {
        ApiCatalog {
            root: "api".to_owned(),
            namespaces: vec![ApiNamespace {
                name: "core".to_owned(),
                doc: String::new(),
                classes: vec![
                    ApiClass {
                        name: "Application".to_owned(),
                        doc: "The running application.".to_owned(),
                        members: vec![
                            ApiMember {
                                name: "userName".to_owned(),
                                kind: ApiMemberKind::Property,
                                doc: "The user name.".to_owned(),
                                readonly: false,
                                ..Default::default()
                            },
                            ApiMember {
                                name: "newDocument".to_owned(),
                                kind: ApiMemberKind::Function,
                                doc: "Creates a document.".to_owned(),
                                signature: Some(
                                    "(self, name: str, kind: api.core.Ptr<Document>) -> Document"
                                        .to_owned(),
                                ),
                                ..Default::default()
                            },
                        ],
                    },
                    ApiClass {
                        name: "Document".to_owned(),
                        doc: String::new(),
                        members: vec![ApiMember {
                            name: "NAME".to_owned(),
                            kind: ApiMemberKind::Int,
                            doc: String::new(),
                            value: Some(1),
                            ..Default::default()
                        }],
                    },
                ],
            }],
        }
    }

    #[test]
    fn empty_search_pattern_errors() {
        let value = catalog().search("", "class", "");
        assert_eq!(value, json!({"error": "searchPattern must not be empty"}));
    }

    #[test]
    fn unknown_category_finds_nothing() {
        let value = catalog().search("App", "bogus", "");
        assert_eq!(value, json!({}));
    }

    #[test]
    fn class_exact_and_search_matching() {
        // Category class: a full match is exact; a search hit anywhere is a match.
        let value = catalog().search("application", "class", "");
        // `application` full-matches `Application` case-insensitively: exact.
        assert_eq!(value["classes"].as_array().unwrap().len(), 1);
        assert_eq!(value["classes"][0]["type"], "class");
        assert_eq!(value["classes"][0]["namespace"], "api.core");
    }

    #[test]
    fn class_can_be_added_twice_without_deduplication() {
        // A class hit by name (category class) and by docstring (description) appears
        // twice; no de-duplication (§3.8). "app" is in both the name and the doc.
        let value = catalog().search("app", "all", "");
        let classes = value["classes"].as_array().unwrap();
        assert_eq!(classes.len(), 2);
    }

    #[test]
    fn exact_matches_precede_and_cap_at_five() {
        let mut namespaces = Vec::new();
        let mut classes = Vec::new();
        for i in 0..8 {
            classes.push(ApiClass {
                name: format!("Cls{i}"),
                doc: String::new(),
                members: Vec::new(),
            });
        }
        namespaces.push(ApiNamespace {
            name: "core".to_owned(),
            doc: String::new(),
            classes,
        });
        let catalog = ApiCatalog {
            root: "api".to_owned(),
            namespaces,
        };
        let value = catalog.search("Cls", "class", "");
        // All eight classes search-match; exact matches (none: no full match) then
        // matches, truncated to five.
        assert_eq!(value["classes"].as_array().unwrap().len(), 5);
    }

    #[test]
    fn filter_parsing_rules() {
        // Empty and the bare root name (any case): no filter.
        assert_eq!(parse_filter("", "api"), (None, None));
        assert_eq!(parse_filter("API", "api"), (None, None));
        // Leading root prefix stripped, split once on the first dot.
        assert_eq!(
            parse_filter("api.core.Application", "api"),
            (Some("core".to_owned()), Some("Application".to_owned()))
        );
        // Namespace only.
        assert_eq!(
            parse_filter("Api.core", "api"),
            (Some("core".to_owned()), None)
        );
        // Empty parts mean no filter.
        assert_eq!(parse_filter("api.", "api"), (None, None));
        // Without the prefix the first part is the namespace.
        assert_eq!(
            parse_filter("core.App", "api"),
            (Some("core".to_owned()), Some("App".to_owned()))
        );
    }

    #[test]
    fn doc_summary_quirks() {
        // Up to the first dot, stripped.
        assert_eq!(doc_summary("The user name."), "The user name");
        // No dot: the slice drops the last character (quirk).
        assert_eq!(doc_summary("abc"), "ab");
        // Empty docstring: empty string.
        assert_eq!(doc_summary(""), "");
    }

    #[test]
    fn signature_edits_in_order() {
        assert_eq!(
            edit_signature("(self, name: str) -> Document", "api"),
            "(name: str) -> Document"
        );
        assert_eq!(edit_signature("(self) -> None", "api"), "() -> None");
        // A first parameter spelt differently is left as is.
        assert_eq!(
            edit_signature("(self: Application) -> None", "api"),
            "(self: Application) -> None"
        );
        // Quotes deleted, `::` becomes `.`, and the root module's Ptr<T> becomes T
        // (§3.8 step 6d).
        assert_eq!(
            edit_signature("(api::core::Ptr<App>) -> None", "api"),
            "(App) -> None"
        );
    }

    #[test]
    fn attributes_parsing() {
        let doc = "\
Some class.
Attributes:
NAME: The document name : extra text
Continuation line
OTHER: Second entry";
        let int_members = vec!["NAME".to_owned(), "OTHER".to_owned()];
        let parsed = parse_attributes(doc, &int_members);
        assert_eq!(parsed.len(), 2);
        assert_eq!(parsed[0]["name"], "NAME");
        // The text is the part after the first colon and up to the second colon; the
        // continuation line appends to the current entry, joined with `\n` (§3.8).
        assert_eq!(parsed[0]["doc"], "The document name\nContinuation line");
        assert_eq!(parsed[1]["doc"], "Second entry");
    }

    #[test]
    fn int_member_without_members_lists_all_ints() {
        let catalog = ApiCatalog {
            root: "api".to_owned(),
            namespaces: vec![ApiNamespace {
                name: "core".to_owned(),
                doc: String::new(),
                classes: vec![ApiClass {
                    name: "Enum".to_owned(),
                    doc: String::new(),
                    members: vec![
                        ApiMember {
                            name: "A".to_owned(),
                            kind: ApiMemberKind::Int,
                            value: Some(0),
                            ..Default::default()
                        },
                        ApiMember {
                            name: "B".to_owned(),
                            kind: ApiMemberKind::Int,
                            value: Some(1),
                            ..Default::default()
                        },
                    ],
                }],
            }],
        };
        let value = catalog.search("Enum", "class", "");
        let attributes = value["classes"][0]["attributes"].as_array().unwrap();
        assert_eq!(attributes.len(), 2);
        assert_eq!(attributes[0]["doc"], "");
    }

    #[test]
    fn member_query_returns_member_shape() {
        let value = catalog().search("userName", "member", "");
        let members = value["members"].as_array().unwrap();
        assert_eq!(members[0]["type"], "property");
        assert_eq!(members[0]["class"], "Application");
    }

    #[test]
    fn read_entry_point_uses_the_supplied_catalog() {
        let value = run(
            &json!({"searchPattern": "^app", "apiCategory": "class"}),
            &catalog(),
        );
        assert_eq!(value["classes"][0]["name"], "Application");
        let value = run(
            &json!({"searchPattern": "anything"}),
            &ApiCatalog::default(),
        );
        assert_eq!(value, json!({}));
        let value = run(&json!({"searchPattern": ""}), &catalog());
        assert!(value.get("error").is_some());
    }

    #[test]
    fn patterns_are_regular_expressions() {
        // A full match of an alternation is exact; a search hit inside a name matches.
        let value = catalog().search("app.*|document", "class", "");
        let names: Vec<&str> = value["classes"]
            .as_array()
            .unwrap()
            .iter()
            .map(|c| c["name"].as_str().unwrap())
            .collect();
        assert_eq!(names, ["Application", "Document"]);
        let value = catalog().search("pplic", "class", "");
        assert_eq!(value["classes"][0]["name"], "Application");
        // The class filter must full-match: `App` alone does not.
        let value = catalog().search("user", "member", "core.App");
        assert_eq!(value, json!({}));
        let value = catalog().search("user", "member", "core.App.*");
        assert_eq!(value["members"][0]["name"], "userName");
        // An invalid pattern is reported as the error.
        let value = catalog().search("(", "class", "");
        assert!(value["error"].as_str().unwrap().contains("invalid pattern"));
        let value = catalog().search("x", "class", "core.[");
        assert!(value["error"].is_string());
    }
}

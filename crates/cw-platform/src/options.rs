//! Application defaults, region overlays and per-user preview settings.
use roxmltree::{Document, Node};
use serde_json::Value;
use std::{collections::BTreeMap, io};

#[derive(Clone, Debug, Default, PartialEq)]
pub struct ApplicationOptions {
    pub source: String,
    pub shared: BTreeMap<String, Value>,
    pub regions: BTreeMap<String, Region>,
}
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Region {
    pub name: String,
    pub localized: BTreeMap<String, String>,
    pub options: BTreeMap<String, Value>,
    pub stores: BTreeMap<String, BTreeMap<String, Value>>,
}
fn options(array: &Value) -> BTreeMap<String, Value> {
    array
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|v| Some((v.get("name")?.as_str()?.to_owned(), v.get("value")?.clone())))
        .collect()
}
impl ApplicationOptions {
    pub fn parse(input: &[u8]) -> serde_json::Result<Self> {
        let root: Value =
            serde_json::from_slice(input.strip_prefix(&[239, 187, 191]).unwrap_or(input))?;
        let mut regions = BTreeMap::new();
        for region in root["regions"].as_array().into_iter().flatten() {
            let Some(id) = region["regionId"].as_str().filter(|s| !s.is_empty()) else {
                continue;
            };
            let localized = region["localizedNames"]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(|v| {
                    Some((
                        v["localeId"].as_str()?.to_owned(),
                        v["localizedName"].as_str()?.to_owned(),
                    ))
                })
                .collect();
            let stores = ["Atlas", "Fremont"]
                .into_iter()
                .filter(|k| region[*k].is_array())
                .map(|k| (k.into(), options(&region[k])))
                .collect();
            regions.insert(
                id.to_owned(),
                Region {
                    name: region["regionName"].as_str().unwrap_or_default().into(),
                    localized,
                    options: options(&region["configuration"]),
                    stores,
                },
            );
        }
        Ok(Self {
            source: root["SourceFile"].as_str().unwrap_or_default().into(),
            shared: options(&root["global-configuration"]),
            regions,
        })
    }
    /// Only an absent key falls back. Explicit empty values shadow the shared value.
    pub fn get(&self, region: &str, key: &str) -> Option<&Value> {
        self.regions
            .get(region)
            .and_then(|region| region.options.get(key))
            .or_else(|| self.shared.get(key))
    }
}

fn invalid() -> io::Error {
    io::ErrorKind::InvalidData.into()
}
pub(crate) fn decode(data: &[u8]) -> io::Result<String> {
    if let Some(bytes) = data.strip_prefix(&[255, 254]) {
        let (pairs, remainder) = bytes.as_chunks::<2>();
        if !remainder.is_empty() {
            return Err(invalid());
        }
        let units = pairs
            .iter()
            .copied()
            .map(u16::from_le_bytes)
            .collect::<Vec<_>>();
        return String::from_utf16(&units).map_err(|_| invalid());
    }
    String::from_utf8(data.to_vec()).map_err(|_| invalid())
}
pub(crate) fn boolean(s: &str) -> Option<bool> {
    match s.to_ascii_lowercase().as_str() {
        "true" | "1" | "on" => Some(true),
        "false" | "0" | "off" => Some(false),
        _ => None,
    }
}
fn escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('"', "&quot;")
        .replace('\r', "&#13;")
        .replace('\n', "&#10;")
        .replace('\t', "&#9;")
}
fn element(key: &str, value: bool) -> String {
    let value = if value { "True" } else { "False" };
    if key != "dynamicStub"
        && key.starts_with("fp.")
        && key
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '.' | '-'))
    {
        format!(r#"<{key} Value="{value}"/>"#)
    } else {
        format!(r#"<dynamicStub Id="{}" Value="{value}"/>"#, escape(key))
    }
}
fn child<'a, 'i>(node: Node<'a, 'i>, name: &str) -> Option<Node<'a, 'i>> {
    node.children().find(|n| n.has_tag_name(name))
}
fn id(node: Node<'_, '_>) -> Option<String> {
    let name = node.tag_name().name();
    let key = if name == "dynamicStub" {
        node.attribute("Id")?
    } else {
        name
    };
    key.starts_with("fp.").then(|| key.to_owned())
}

#[derive(Clone, Debug)]
pub struct PreviewOptions {
    text: String,
    utf16: bool,
    pub values: BTreeMap<String, bool>,
}
impl Default for PreviewOptions {
    fn default() -> Self {
        Self {
            text: "<?xml version=\"1.0\" encoding=\"UTF-16\"?>\n<OptionGroups/>\n".into(),
            utf16: true,
            values: BTreeMap::new(),
        }
    }
}
impl PreviewOptions {
    pub fn parse(data: &[u8]) -> io::Result<Self> {
        let text = decode(data)?;
        let doc = Document::parse(&text).map_err(|_| invalid())?;
        let root = doc.root_element();
        if !root.has_tag_name("OptionGroups") {
            return Err(invalid());
        }
        let mut values = BTreeMap::new();
        if let Some(stubs) =
            child(root, "NewPreviewOptionGroup").and_then(|g| child(g, "DynamicStubs"))
        {
            for stub in stubs.children().filter(Node::is_element) {
                if let Some(key) = id(stub)
                    && let Some(value) = stub.attribute("Value").and_then(boolean)
                {
                    values.insert(key, value);
                }
            }
        }
        Ok(Self {
            text,
            utf16: data.starts_with(&[255, 254]),
            values,
        })
    }

    /// Replace known preview choices in place. Retain other groups, unknown stubs,
    /// comments, and the document's encoding.
    pub fn encode(&self) -> io::Result<Vec<u8>> {
        let mut text = self.text.clone();
        let doc = Document::parse(&self.text).map_err(|_| invalid())?;
        let root = doc.root_element();
        let group = child(root, "NewPreviewOptionGroup");
        let stubs = group.and_then(|g| child(g, "DynamicStubs"));
        let parent = stubs.or(group).unwrap_or(root);
        let mut remaining = self.values.clone();
        let mut edits = Vec::new();
        if let Some(stubs) = stubs {
            for node in stubs.children().filter(Node::is_element) {
                if let Some(key) = id(node)
                    && let Some(value) = node.attribute("Value").and_then(boolean)
                {
                    match remaining.remove(&key) {
                        None => edits.push((node.range(), String::new())),
                        Some(next) if next != value => edits.push((
                            node.attribute_node("Value").unwrap().range_value(),
                            if next { "True".into() } else { "False".into() },
                        )),
                        _ => {}
                    }
                }
            }
        }
        let mut add = remaining
            .iter()
            .map(|(key, &value)| element(key, value))
            .collect::<String>();
        if !add.is_empty() {
            if stubs.is_none() {
                add = format!("<DynamicStubs>{add}</DynamicStubs>")
            }
            if group.is_none() {
                add = format!("<NewPreviewOptionGroup>{add}</NewPreviewOptionGroup>")
            }
            let range = parent.range();
            let part = &self.text[range.clone()];
            if part.ends_with("/>") {
                edits.push((
                    range.end - 2..range.end,
                    format!(">{add}</{}>", parent.tag_name().name()),
                ));
            } else {
                let end = range.start + part.rfind("</").ok_or_else(invalid)?;
                edits.push((end..end, add));
            }
        }
        for (range, value) in edits.into_iter().rev() {
            text.replace_range(range, &value)
        }
        Document::parse(&text).map_err(|_| invalid())?;
        Ok(if self.utf16 {
            std::iter::once(0xfeff)
                .chain(text.encode_utf16())
                .flat_map(u16::to_le_bytes)
                .collect()
        } else {
            text.into_bytes()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn region_overrides_and_object_values() {
        let config=ApplicationOptions::parse(br#"{"global-configuration":[{"name":"channel","value":"local"},{"name":"tools","value":{"revision":2}}],"regions":[{"regionId":"west","configuration":[{"name":"channel","value":""}]}]}"#).unwrap();
        assert_eq!(config.get("west", "channel").unwrap(), "");
        assert_eq!(config.get("west", "tools").unwrap()["revision"], 2);
        assert_eq!(config.get("unknown", "channel").unwrap(), "local");
    }
    #[test]
    fn dynamic_stubs_and_encoding() {
        let mut options = PreviewOptions::default();
        for name in ["fp.test.item", "fp.test.a & b"] {
            options.values.insert(name.into(), true);
        }
        let data = options.encode().unwrap();
        assert!(data.starts_with(&[255, 254]));
        let text = decode(&data).unwrap();
        assert!(
            text.contains("<fp.test.item ")
                && text.contains("dynamicStub Id=\"fp.test.a &amp; b\"")
        );
        assert_eq!(PreviewOptions::parse(&data).unwrap().values, options.values);
    }
    #[test]
    fn unrelated_xml_survives() {
        let xml=br#"<OptionGroups><Other/><NewPreviewOptionGroup><DynamicStubs><!--keep--><other Value="1"/><fp.p.a Extra="ok" Value="True"/><fp.p.b Value="False"/></DynamicStubs></NewPreviewOptionGroup></OptionGroups>"#;
        let mut options = PreviewOptions::parse(xml).unwrap();
        options.values.remove("fp.p.b");
        options.values.insert("fp.p.a".into(), false);
        options.values.insert("fp.p.c".into(), true);
        let text = String::from_utf8(options.encode().unwrap()).unwrap();
        assert!(text.contains(r#"<Other/><NewPreviewOptionGroup><DynamicStubs><!--keep--><other Value="1"/><fp.p.a Extra="ok" Value="False"/>"#));
        assert_eq!(
            PreviewOptions::parse(text.as_bytes()).unwrap().values,
            options.values
        );
    }
}

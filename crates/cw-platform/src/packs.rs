//! Local optional features. Visibility, the saved choice and the active session
//! are distinct so a hidden preview can still be enabled after a restart.
use crate::options::{PreviewOptions, boolean, decode};
use roxmltree::{Document, Node};
use std::{collections::BTreeMap, io};

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Label {
    pub id: String,
    pub text: String,
    pub link: Option<String>,
}
fn label(parent: Node<'_, '_>, tag: &str) -> Label {
    let Some(node) = parent.children().find(|n| n.has_tag_name(tag)) else {
        return Label::default();
    };
    Label {
        id: node
            .attribute("_LCLZId")
            .or_else(|| node.attribute("Id"))
            .unwrap_or_default()
            .into(),
        text: node
            .attribute("_LCLZText")
            .or_else(|| node.attribute("Text"))
            .or_else(|| node.text())
            .unwrap_or_default()
            .into(),
        link: node
            .descendants()
            .find_map(|n| n.attribute("href").map(str::to_owned)),
    }
}
fn yes(node: Node<'_, '_>, key: &str) -> bool {
    node.attribute(key).and_then(boolean).unwrap_or(false)
}
fn identifier(node: Node<'_, '_>) -> io::Result<String> {
    node.attribute("Id")
        .filter(|s| !s.is_empty())
        .map(str::to_owned)
        .ok_or_else(|| io::ErrorKind::InvalidData.into())
}
#[derive(Clone, Debug, Default)]
pub struct Feature {
    pub id: String,
    pub title: Label,
    pub description: Label,
    pub preview: bool,
    pub default: bool,
    pub restart: bool,
    pub hidden: bool,
    pub advanced: bool,
    pub flag: String,
    pub legacy: String,
    pub visibility_check: String,
    pub disabled_check: String,
}
#[derive(Clone, Debug, Default)]
pub struct Pack {
    pub id: String,
    pub title: Label,
    pub description: Label,
    pub footer: Label,
    pub preview: bool,
    pub extension: bool,
    pub group: String,
    pub flag: String,
    pub defaults_when_disabled: bool,
    pub features: Vec<Feature>,
}

pub fn parse(data: &[u8]) -> io::Result<Vec<Pack>> {
    let text = decode(data)?;
    let doc = Document::parse(&text).map_err(|_| io::ErrorKind::InvalidData)?;
    let root = doc.root_element();
    if !root.has_tag_name("FeaturePacks") {
        return Err(io::ErrorKind::InvalidData.into());
    }
    let mut result = Vec::new();
    for node in root.children().filter(|n| n.has_tag_name("FeaturePack")) {
        let mut features = Vec::new();
        for n in node
            .children()
            .filter(|n| n.has_tag_name("Features"))
            .flat_map(|n| n.children())
            .filter(|n| n.has_tag_name("Feature"))
        {
            let attr = |name: &str| n.attribute(name).unwrap_or_default().to_owned();
            features.push(Feature {
                id: identifier(n)?,
                title: label(n, "Title"),
                description: label(n, "Description"),
                preview: yes(n, "Preview"),
                default: yes(n, "Default"),
                restart: yes(n, "RequireRestart"),
                hidden: yes(n, "Hidden"),
                advanced: yes(n, "Advanced"),
                flag: attr("FeatureFlag"),
                legacy: attr("LegacyPreviewId"),
                visibility_check: attr("CustomVisibilityCheck"),
                disabled_check: attr("CustomDisabledCheck"),
            });
        }
        result.push(Pack {
            id: identifier(node)?,
            title: label(node, "Title"),
            description: label(node, "Description"),
            footer: label(node, "Footer"),
            preview: yes(node, "Preview"),
            extension: yes(node, "estore"),
            group: node.attribute("ExtensionGroup").unwrap_or_default().into(),
            flag: node.attribute("FeatureFlag").unwrap_or_default().into(),
            defaults_when_disabled: yes(node, "UseDefaultsIfDisabled"),
            features,
        });
    }
    Ok(result)
}

#[derive(Clone, Debug)]
struct Choice {
    pack: usize,
    feature: usize,
    start: bool,
    value: bool,
}
#[derive(Clone, Debug, Default)]
pub struct Packs {
    packs: Vec<Pack>,
    entries: BTreeMap<String, Choice>,
    options: PreviewOptions,
    legacy: BTreeMap<String, bool>,
    pub flags: BTreeMap<String, bool>,
}
impl Packs {
    pub fn new(options: PreviewOptions, legacy: BTreeMap<String, bool>) -> Self {
        Self {
            options,
            legacy,
            ..Self::default()
        }
    }
    pub fn register(&mut self, pack: Pack) {
        for (index, feature) in pack.features.iter().enumerate() {
            let name = format!("{}.{}", pack.id, feature.id);
            if self.entries.contains_key(&name) {
                continue;
            }
            let key = format!("fp.{name}");
            let saved = self.options.values.get(&key).copied();
            let value = saved
                .or_else(|| self.legacy.get(&feature.legacy).copied())
                .unwrap_or(feature.default);
            if let Some(old) = self.legacy.get_mut(&feature.legacy) {
                *old = value
            }
            if value == feature.default {
                self.options.values.remove(&key);
            } else {
                self.options.values.insert(key, value);
            }
            self.entries.insert(
                name,
                Choice {
                    pack: self.packs.len(),
                    feature: index,
                    start: value,
                    value,
                },
            );
        }
        self.packs.push(pack);
    }
    pub fn options(&self) -> &PreviewOptions {
        &self.options
    }
    pub fn legacy(&self) -> &BTreeMap<String, bool> {
        &self.legacy
    }
    pub fn iter(&self) -> impl Iterator<Item = &Pack> {
        self.packs.iter()
    }
    pub fn feature(&self, name: &str) -> Option<(&Pack, &Feature)> {
        let choice = self.entries.get(name)?;
        let pack = &self.packs[choice.pack];
        Some((pack, &pack.features[choice.feature]))
    }
    pub fn visible(&self, name: &str, group: &str, check: impl FnOnce(&str) -> bool) -> bool {
        let Some((pack, f)) = self.feature(name) else {
            return false;
        };
        (pack.preview || f.preview)
            && pack.id != "PreviewTeamFunctionsGroup"
            && (group.is_empty() || group == pack.id)
            && !f.hidden
            && !f.advanced
            && (f.visibility_check.is_empty() || check(&f.visibility_check))
    }
    pub fn disabled(&self, name: &str, check: impl FnOnce(&str) -> bool) -> bool {
        self.feature(name)
            .is_none_or(|(_, f)| !f.disabled_check.is_empty() && check(&f.disabled_check))
    }
    pub fn choice(&self, name: &str) -> Option<bool> {
        self.entries.get(name).map(|c| c.value)
    }
    pub fn set(&mut self, name: &str, value: bool) -> bool {
        let Some(c) = self.entries.get_mut(name) else {
            return false;
        };
        let f = &self.packs[c.pack].features[c.feature];
        c.value = value;
        let key = format!("fp.{name}");
        if value == f.default {
            self.options.values.remove(&key);
        } else {
            self.options.values.insert(key, value);
        }
        if let Some(old) = self.legacy.get_mut(&f.legacy) {
            *old = value;
        }
        true
    }
    pub fn enabled(&self, name: &str) -> bool {
        self.evaluate(name, true, true)
    }
    pub fn evaluate(&self, name: &str, current_session: bool, check_feature_flag: bool) -> bool {
        let Some((pack, f)) = self.feature(name) else {
            return false;
        };
        let pass = |flag: &str| flag.is_empty() || self.flags.get(flag).copied().unwrap_or(false);
        if !pass(&pack.flag) {
            return pack.defaults_when_disabled && f.default;
        }
        if check_feature_flag && !pass(&f.flag) {
            return false;
        }
        if pack.extension && !pack.preview && !f.preview {
            return true;
        }
        let c = &self.entries[name];
        if current_session && f.restart {
            c.start
        } else {
            c.value
        }
    }
    pub fn restricts_commit(&self, name: &str, non_default: bool) -> bool {
        non_default && self.entries.contains_key(name) && !self.enabled(name)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const XML:&[u8]=br#"<FeaturePacks><FeaturePack Id="test" Preview="True" FeatureFlag="pack" UseDefaultsIfDisabled="True">
    <Title Id="title" Text="Test"/><Features><Feature Id="a" RequireRestart="True" Default="True" LegacyPreviewId="old" FeatureFlag="gate" CustomVisibilityCheck="show"><Title _LCLZId="a" _LCLZText="A"/></Feature>
    <Feature Id="b" Hidden="True"/><Feature Id="c" Advanced="True"/></Features></FeaturePack>
    <FeaturePack Id="local" estore="True"><Features><Feature Id="operation"/></Features></FeaturePack></FeaturePacks>"#;
    #[test]
    fn choices_flags_and_restart() {
        let mut options = PreviewOptions::default();
        options.values.insert("fp.test.a".into(), false);
        let mut packs = Packs::new(options, BTreeMap::from([("old".into(), true)]));
        for p in parse(XML).unwrap() {
            packs.register(p)
        }
        assert!(!packs.legacy()["old"]);
        assert!(packs.enabled("test.a"));
        packs.flags.insert("pack".into(), true);
        assert!(!packs.enabled("test.a"));
        assert!(packs.set("test.a", true));
        assert!(packs.options().values.is_empty());
        assert!(!packs.evaluate("test.a", false, true));
        assert!(packs.evaluate("test.a", false, false));
        packs.flags.insert("gate".into(), true);
        assert!(!packs.enabled("test.a"));
        assert!(packs.restricts_commit("test.a", true));
        assert!(!packs.restricts_commit("test.a", false));
        let mut next = Packs::new(packs.options().clone(), packs.legacy().clone());
        next.flags = packs.flags.clone();
        for p in packs.iter() {
            next.register(p.clone())
        }
        assert!(next.enabled("test.a"));
        assert!(next.enabled("local.operation"));
    }
    #[test]
    fn list_filter_is_independent_of_activation() {
        let mut packs = Packs::default();
        for p in parse(XML).unwrap() {
            packs.register(p)
        }
        let (pack, f) = packs.feature("test.a").unwrap();
        assert_eq!((&*pack.title.text, &*f.title.text), ("Test", "A"));
        assert!(packs.visible("test.a", "test", |key| key == "show"));
        assert!(!packs.visible("test.a", "Test", |_| true));
        assert!(!packs.visible("test.a", "", |_| false));
        for key in ["test.b", "test.c"] {
            assert!(!packs.visible(key, "", |_| true));
        }
        assert!(parse(b"").is_err());
    }
}

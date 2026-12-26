//! Local feature flag evaluation and CAM catalogue lookup.
use crate::{options::decode, packs::Packs};
use serde_json::Value;
use std::{collections::BTreeMap, io};

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Exposure {
    Internal,
    Private,
    Extension,
    Hidden,
    Insider,
    Optional,
    Shadow,
    Released,
    Debug,
}

fn invalid() -> io::Error {
    io::ErrorKind::InvalidData.into()
}
#[derive(Clone, Debug)]
pub struct Flag {
    pub name: String,
    pub exposure: Exposure,
    pub description: String,
    pub default: bool,
    pub preview: bool,
    pub priority: i64,
    pub feature: Option<String>,
    pub option: Option<String>,
    stored: bool,
}
impl Flag {
    pub fn default_for_users(&mut self, value: bool) {
        self.default = value;
        self.stored = value;
    }
    pub fn stored(&self) -> bool {
        self.stored
    }
}

#[derive(Clone, Debug, Default)]
pub struct Catalogue(BTreeMap<String, String>);
impl Catalogue {
    pub fn parse(data: &[u8]) -> io::Result<Self> {
        let text = decode(data)?;
        let doc = roxmltree::Document::parse(&text).map_err(|_| invalid())?;
        let root = doc.root_element();
        if root.tag_name().name() != "locale" {
            return Err(invalid());
        }
        let mut entries = BTreeMap::new();
        for message in root
            .children()
            .filter(|n| n.is_element() && n.tag_name().name() == "message")
        {
            if let Some(key) = message.attribute("name") {
                let value = message
                    .descendants()
                    .filter(|n| n.is_text())
                    .filter_map(|n| n.text())
                    .collect::<String>();
                if !value.is_empty() {
                    entries.insert(key.into(), value);
                }
            }
        }
        Ok(Self(entries))
    }
    pub fn with_fallback(&self, base: &Self) -> Self {
        let mut result = base.clone();
        result.0.extend(self.0.clone());
        result
    }
    pub fn label<'a>(&'a self, flag: &'a Flag) -> (&'a str, &'a str, Option<&'a str>) {
        let find = |suffix: &str| {
            self.0
                .get(&format!("{}-{suffix}", flag.name))
                .map(String::as_str)
        };
        (
            find("name").unwrap_or(&flag.name),
            find("desc").unwrap_or(&flag.description),
            find("contextid"),
        )
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Query {
    pub stored_only: bool,
    pub skip_feature: bool,
}

type Callback = Box<dyn Fn(&str, bool)>;
#[derive(Default)]
pub struct Flags {
    pub packs: Packs,
    pub options: BTreeMap<String, bool>,
    entries: BTreeMap<String, Flag>,
    revision: u64,
    callbacks: Vec<Callback>,
}
impl std::fmt::Debug for Flags {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Flags")
            .field("entries", &self.entries)
            .field("revision", &self.revision)
            .finish_non_exhaustive()
    }
}

impl Flags {
    pub fn parse(input: &[u8], platform: &str) -> io::Result<Self> {
        let doc: Value = serde_json::from_slice(input).map_err(|_| invalid())?;
        let mut flags = Self::default();
        for entry in doc["featureFlags"].as_array().ok_or_else(invalid)? {
            if let Some(os) = entry["platform"].as_str()
                && !os.split('|').any(|v| v == platform)
            {
                continue;
            }
            let name = entry["name"]
                .as_str()
                .filter(|s| !s.is_empty())
                .ok_or_else(invalid)?
                .to_owned();
            let exposure = match entry["type"].as_str().ok_or_else(invalid)? {
                "INTERNAL" => Exposure::Internal,
                "PRIVATE" => Exposure::Private,
                "EXTENSION" => Exposure::Extension,
                "HIDDEN" => Exposure::Hidden,
                "INSIDER" => Exposure::Insider,
                "OPTIONAL_FEATURE" => Exposure::Optional,
                "SHADOW" => Exposure::Shadow,
                "RELEASED" => Exposure::Released,
                "DEBUG" => Exposure::Debug,
                _ => return Err(invalid()),
            };
            let default = entry["enabledByDefault"].as_bool().unwrap_or(false);
            let preview = entry["extensionOptions"]["isPreview"]
                .as_bool()
                .unwrap_or(false);
            let flag = Flag {
                name: name.clone(),
                exposure,
                default,
                stored: default,
                preview,
                priority: entry["extensionOptions"]["priority"]
                    .as_i64()
                    .unwrap_or_default(),
                feature: None,
                option: (exposure == Exposure::Optional).then(|| name.clone()),
                description: entry["description"].as_str().unwrap_or_default().into(),
            };
            if flags.entries.insert(name, flag).is_some() {
                return Err(invalid());
            }
        }
        Ok(flags)
    }
    pub fn iter(&self) -> impl Iterator<Item = &Flag> {
        self.entries.values()
    }
    pub fn get_mut(&mut self, key: &str) -> Option<&mut Flag> {
        self.entries.get_mut(key)
    }
    pub fn enabled(&self, name: &str, query: Query) -> bool {
        let Some(flag) = self.entries.get(name) else {
            return false;
        };
        if flag.exposure == Exposure::Released {
            return true;
        }
        if query.stored_only {
            return flag.stored;
        }
        if let Some(feature) = &flag.feature {
            return if query.skip_feature {
                flag.stored
            } else {
                self.packs.enabled(feature)
            };
        }
        if let Some(key) = &flag.option
            && let Some(value) = self.options.get(key)
        {
            return *value;
        }
        if flag.exposure == Exposure::Extension && !flag.preview && !query.skip_feature {
            return true;
        }
        flag.stored
    }
    pub fn snapshot(&self) -> BTreeMap<String, bool> {
        self.entries
            .keys()
            .map(|k| (k.clone(), self.enabled(k, Query::default())))
            .collect()
    }
    pub fn revision(&self) -> u64 {
        self.revision
    }
    pub fn observe(&mut self, observer: impl Fn(&str, bool) + 'static) {
        self.callbacks.push(Box::new(observer));
    }
    pub fn set(&mut self, name: &str, value: bool, user_edit: bool) -> bool {
        let Some(flag) = self.entries.get_mut(name) else {
            return false;
        };
        if flag.exposure == Exposure::Extension && user_edit {
            return false;
        }
        flag.stored = value;
        if let Some(feature) = &flag.feature {
            self.packs.set(feature, value);
        }
        self.revision = self.revision.wrapping_add(1);
        for listener in &self.callbacks {
            listener(name, value);
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn local_bindings_and_precedence() {
        let mut flags = Flags::parse(
            br#"{"featureFlags":[
            {"name":"fixed","type":"RELEASED"},
            {"name":"extra","type":"OPTIONAL_FEATURE","enabledByDefault":true},
            {"name":"local","type":"EXTENSION"},
            {"name":"arch","type":"SHADOW","platform":"darwin|linux"},
            {"name":"arch","type":"INSIDER","platform":"windows"}]}"#,
            "linux",
        )
        .unwrap();
        let query = Query::default();
        assert_eq!(flags.iter().count(), 4);
        assert!(flags.enabled("fixed", query));
        assert!(flags.enabled("extra", query));
        assert!(flags.enabled("local", query));
        assert!(!flags.set("local", false, true));
        assert!(!flags.enabled("unknown", query));
        let calls = std::rc::Rc::new(std::cell::Cell::new(0));
        let count = calls.clone();
        flags.observe(move |_, _| count.set(count.get() + 1));
        for _ in 0..2 {
            assert!(flags.set("arch", true, true));
        }
        assert!(flags.enabled("arch", query));
        assert_eq!((flags.revision(), calls.get()), (2, 2));
        flags.options.insert("extra".into(), false);
        assert!(!flags.enabled("extra", query));
        let mut pack = crate::packs::Pack {
            id: "p".into(),
            ..Default::default()
        };
        pack.features.push(crate::packs::Feature {
            id: "item".into(),
            default: true,
            ..Default::default()
        });
        flags.packs.register(pack);
        flags.get_mut("extra").unwrap().feature = Some("p.item".into());
        assert!(flags.enabled("extra", query));
        flags.set("extra", false, true);
        assert!(!flags.packs.enabled("p.item"));
    }
    #[test]
    fn fallback_per_message() {
        let flags = Flags::parse(
            br#"{"featureFlags":[{"name":"a","type":"HIDDEN","description":"original"}]}"#,
            "linux",
        )
        .unwrap();
        let base=Catalogue::parse(br#"<locale xmlns="urn:test"><message name="a-name">Base</message><message name="a-contextid">context</message></locale>"#).unwrap();
        let locale=Catalogue::parse(br#"<locale><message name="a-name">Local</message><message name="a-contextid"/></locale>"#).unwrap().with_fallback(&base);
        assert_eq!(
            locale.label(flags.iter().next().unwrap()),
            ("Local", "original", Some("context"))
        );
    }
}

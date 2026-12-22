//! Support scripts: an ordered list of support actions with their options and face-group
//! restrictions, read from and written to the support kernel's script XML, plus the
//! factory-configuration document built from the factory tables.

use super::support::{ENTITY_TYPES, action_options, factory_options};
use crate::xml::{self, Element};

/// Support action types (the `id` of a `supportaction` element).
pub mod action {
    /// Area support (volume entities).
    pub const AREA: u32 = 0;
    /// Edge support.
    pub const EDGE: u32 = 1;
    /// Bar support on areas.
    pub const BAR_AREA: u32 = 2;
    /// Point and down-point support.
    pub const POINT: u32 = 3;
    /// Polyline area support.
    pub const POLYLINE_AREA: u32 = 4;
    /// Polyline for volume support.
    pub const POLYLINE_FOR_VOLUME: u32 = 5;
    /// Polyline skeleton support.
    pub const POLYLINE_SKELETON: u32 = 6;
    /// Polyline contour support.
    pub const POLYLINE_CONTOUR: u32 = 7;
    /// Delete supports.
    pub const DELETE: u32 = 9;
    /// Base plate.
    pub const BASE_PLATE: u32 = 10;
    /// Bars on areas with an adaptive lattice.
    pub const ADAPTIVE_LATTICE: u32 = 11;
    /// Modify supports.
    pub const MODIFY: u32 = 12;
    /// Bars on edges.
    pub const BAR_EDGE: u32 = 13;
    /// Setter.
    pub const SETTER: u32 = 14;
    /// Soft jaw.
    pub const SOFT_JAW: u32 = 15;
}

/// Entity type numbers.
pub mod entity {
    /// No entity (delete and modify actions).
    pub const NONE: u32 = 0;
    /// Bar.
    pub const BAR: u32 = 1;
    /// Polyline.
    pub const POLYLINE: u32 = 2;
    /// Volume.
    pub const VOLUME: u32 = 4;
    /// Mesh.
    pub const MESH: u32 = 5;
    /// Base plate.
    pub const BASE_PLATE: u32 = 6;
}

/// The entity type an action produces (`None` for an unknown action type).
#[must_use]
pub fn output_entity(action_type: u32) -> Option<u32> {
    use action::*;
    Some(match action_type {
        AREA => entity::VOLUME,
        EDGE | POLYLINE_AREA | POLYLINE_FOR_VOLUME | POLYLINE_CONTOUR | POLYLINE_SKELETON => {
            entity::POLYLINE
        }
        BAR_AREA | POINT | ADAPTIVE_LATTICE | BAR_EDGE => entity::BAR,
        BASE_PLATE | SETTER | SOFT_JAW => entity::MESH,
        DELETE | MODIFY => entity::NONE,
        _ => return None,
    })
}

/// Entity types that have a registered factory (none counts).
#[must_use]
pub fn has_entity_factory(entity_type: u32) -> bool {
    entity_type == entity::NONE || ENTITY_TYPES.contains(&entity_type)
}

/// One option setting of an action.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ActionOption {
    /// Option id.
    pub id: String,
    /// Enabled.
    pub enabled: bool,
    /// Further attributes as read (kept for writing back).
    pub attrs: Vec<(String, String)>,
}

/// A face group restriction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FaceGroup {
    /// Face group id.
    pub id: i32,
    /// Collection.
    pub collection: i32,
}

/// One action of a script.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SupportAction {
    /// Action type.
    pub action_type: u32,
    /// Persistent serial number of the instance within its script.
    pub serial: u32,
    /// Enabled (disabled actions are skipped when the script runs).
    pub enabled: bool,
    /// Option settings in order.
    pub options: Vec<ActionOption>,
    /// Face groups the action is restricted to.
    pub face_groups: Vec<FaceGroup>,
}

/// A support script.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SupportScript {
    /// Caption.
    pub caption: String,
    /// Read-only (also forced by origin 1 or 3).
    pub read_only: bool,
    /// Copyable.
    pub copyable: bool,
    /// Origin (default 2; read but never written).
    pub origin: i32,
    /// Actions in order (their position is their index here).
    pub actions: Vec<SupportAction>,
    next_serial: u32,
}

impl Default for SupportScript {
    fn default() -> Self {
        SupportScript {
            caption: String::new(),
            read_only: false,
            copyable: false,
            origin: 2,
            actions: Vec::new(),
            next_serial: 0,
        }
    }
}

/// Why a script could not be read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScriptError(pub String);

fn int_attr(e: &Element, k: &str) -> Option<i64> {
    e.get(k).and_then(|v| v.trim().parse().ok())
}

impl SupportScript {
    /// A new empty script.
    #[must_use]
    pub fn new(caption: &str) -> Self {
        SupportScript {
            caption: caption.to_string(),
            ..SupportScript::default()
        }
    }

    /// Appends an action of `action_type` with the next serial number; `None` for a type that
    /// is not registered.
    pub fn add_action(&mut self, action_type: u32) -> Option<&mut SupportAction> {
        action_options(action_type)?;
        let serial = self.next_serial;
        self.next_serial += 1;
        self.actions.push(SupportAction {
            action_type,
            serial,
            enabled: true,
            options: Vec::new(),
            face_groups: Vec::new(),
        });
        self.actions.last_mut()
    }

    /// Removes the action at `index`; the following actions move up.
    pub fn remove_action(&mut self, index: usize) -> bool {
        if index < self.actions.len() {
            self.actions.remove(index);
            true
        } else {
            false
        }
    }

    /// Reads a script from XML: the `supportscript` element, or the given root itself when it
    /// has a `caption`. Actions of an unregistered or disabled type are skipped; actions whose
    /// output entity has no factory are removed after reading. `enabled_types` reports whether
    /// the configuration enables an action type.
    ///
    /// # Errors
    /// Invalid XML, or no script element.
    pub fn from_xml(text: &str, enabled_types: &dyn Fn(u32) -> bool) -> Result<Self, ScriptError> {
        let root = xml::parse(text).map_err(|e| ScriptError(format!("invalid XML: {e}")))?;
        let node = if root.name == "supportscript" {
            &root
        } else if let Some(n) = root.find("supportscript") {
            n
        } else if root.get("caption").is_some() {
            &root
        } else {
            return Err(ScriptError("no support script found".into()));
        };
        let mut s = SupportScript {
            caption: node.get("caption").unwrap_or("").to_string(),
            ..SupportScript::default()
        };
        if node.get("copyable").is_some() {
            s.copyable = int_attr(node, "copyable") == Some(1);
        }
        s.read_only = int_attr(node, "readonly") == Some(1);
        s.origin = int_attr(node, "origin").map_or(2, |v| v as i32);
        if matches!(s.origin, 1 | 3) {
            s.read_only = true;
        }
        for a in node.find_all("supportaction") {
            let Some(t) = int_attr(a, "id").and_then(|v| u32::try_from(v).ok()) else {
                continue;
            };
            if action_options(t).is_none() || !enabled_types(t) {
                continue;
            }
            let fresh = s.next_serial;
            s.next_serial += 1;
            let serial = int_attr(a, "supportaction_id")
                .and_then(|v| u32::try_from(v).ok())
                .unwrap_or(fresh);
            s.next_serial = s.next_serial.max(serial + 1);
            let enabled = a.get("enabled").is_none_or(|v| v == "1" || v == "true");
            let options = a
                .find_all("supportoption")
                .map(|o| ActionOption {
                    id: o.get("id").unwrap_or("").to_string(),
                    enabled: o.get("enabled").is_none_or(|v| v == "1" || v == "true"),
                    attrs: o
                        .attrs
                        .iter()
                        .filter(|(k, _)| k != "id" && k != "enabled")
                        .cloned()
                        .collect(),
                })
                .collect();
            let face_groups = a
                .find("face_groups")
                .map(|g| {
                    g.find_all("face_group")
                        .filter_map(|f| {
                            Some(FaceGroup {
                                id: int_attr(f, "id")? as i32,
                                collection: int_attr(f, "collection").unwrap_or(0) as i32,
                            })
                        })
                        .collect()
                })
                .unwrap_or_default();
            s.actions.push(SupportAction {
                action_type: t,
                serial,
                enabled,
                options,
                face_groups,
            });
        }
        // Remove actions whose output entity has no factory (in reverse; positions follow).
        for i in (0..s.actions.len()).rev() {
            if !output_entity(s.actions[i].action_type).is_some_and(has_entity_factory) {
                s.actions.remove(i);
            }
        }
        Ok(s)
    }

    /// Writes the script: a comment with `timestamp` (`YYYY-MM-DD HH:MM`), a comment with the
    /// library version and build, then `supportscript` with caption and read-only state and
    /// the actions in order (type, enabled state, serial number, options and face groups).
    #[must_use]
    pub fn to_xml(&self, timestamp: &str) -> String {
        let flag = |b: bool| if b { "1" } else { "0" };
        let mut root = Element::new("supportscript")
            .attr("caption", self.caption.clone())
            .attr("readonly", flag(self.read_only));
        for a in &self.actions {
            let mut e = Element::new("supportaction")
                .attr("id", a.action_type.to_string())
                .attr("enabled", flag(a.enabled))
                .attr("supportaction_id", a.serial.to_string());
            for o in &a.options {
                let mut oe = Element::new("supportoption")
                    .attr("id", o.id.clone())
                    .attr("enabled", flag(o.enabled));
                for (k, v) in &o.attrs {
                    oe.set_attr(k, v.clone());
                }
                e = e.child(oe);
            }
            if !a.face_groups.is_empty() {
                let ids: Vec<String> = a.face_groups.iter().map(|g| g.id.to_string()).collect();
                e = e.child(Element::new("face_group_ids").with_text(ids.join(", ")));
                let mut groups = Element::new("face_groups");
                for g in &a.face_groups {
                    groups = groups.child(
                        Element::new("face_group")
                            .attr("id", g.id.to_string())
                            .attr("collection", g.collection.to_string()),
                    );
                }
                e = e.child(groups);
            }
            root = root.child(e);
        }
        let doc = root.to_document();
        let (decl, body) = doc.split_once('\n').unwrap_or(("", &doc));
        format!(
            "{decl}\n<!-- {} -->\n<!-- support library {} build {BUILD} -->\n{body}",
            xml::escape(timestamp),
            env!("CARGO_PKG_VERSION"),
        )
    }
}

/// Build number written into script files.
pub const BUILD: u32 = 6220;

/// The factory configuration document: `root` > `factory_settings` > `factory_set` >
/// `factory` (per entity type) > one element per option (`default`, `min`, `max`,
/// `visible`, and `visible_<n>` per choice; groups carry `visible` only), then
/// `script_config` > `supportaction` per action type with each option as an element whose
/// text is its enabled flag. Booleans are written as 1 and 0.
#[must_use]
pub fn factory_configuration_xml() -> String {
    let mut set = Element::new("factory_set")
        .attr("description", "default")
        .attr("id", "0");
    for t in ENTITY_TYPES {
        let mut f = Element::new("factory").attr("entity_type", t.to_string());
        for o in factory_options(t) {
            let mut e = Element::new(o.name);
            if !o.is_group() {
                e = e.attr("default", o.default);
                if !o.min.is_empty() {
                    e = e.attr("min", o.min);
                }
                if !o.max.is_empty() {
                    e = e.attr("max", o.max);
                }
            }
            e = e.attr("visible", if o.hidden { "0" } else { "1" });
            for n in 0..o.choices {
                e = e.attr(&format!("visible_{n}"), "1");
            }
            f = f.child(e);
        }
        set = set.child(f);
    }
    let mut script = Element::new("script_config");
    for id in super::support::action_ids() {
        let mut a = Element::new("supportaction")
            .attr("supportaction_id", id.to_string())
            .attr("enabled", "1");
        for o in action_options(id).unwrap_or(&[]) {
            a = a.child(Element::new(o).with_text("1"));
        }
        script = script.child(a);
    }
    Element::new("root")
        .child(Element::new("factory_settings").child(set))
        .child(script)
        .to_document()
}

/// One factory entry: an id with its named groups of key/value settings.
pub type FactoryEntry = (u32, Vec<(String, Vec<(String, String)>)>);

/// Reads a factory configuration document: per entity type, option id to its attributes.
/// The root name is not checked; `factory_settings` and `factory_set` are looked up below it
/// (the parent stands in when `factory_set` is missing), and a factory's `id` overrides its
/// `entity_type`.
///
/// # Errors
/// Invalid XML or no `factory_settings`.
pub fn read_factory_configuration(text: &str) -> Result<Vec<FactoryEntry>, ScriptError> {
    let root = xml::parse(text).map_err(|e| ScriptError(format!("invalid XML: {e}")))?;
    let settings = root
        .find("factory_settings")
        .ok_or_else(|| ScriptError("no factory settings".into()))?;
    let set = settings.find("factory_set").unwrap_or(settings);
    Ok(set
        .find_all("factory")
        .filter_map(|f| {
            let t = int_attr(f, "id").or_else(|| int_attr(f, "entity_type"))?;
            Some((
                u32::try_from(t).ok()?,
                f.children
                    .iter()
                    .map(|o| (o.name.clone(), o.attrs.clone()))
                    .collect(),
            ))
        })
        .collect())
}

/// Whether a choice of an option is visible: its `visible_<n>` attribute is 1, or missing.
#[must_use]
pub fn choice_visible(attrs: &[(String, String)], n: u32) -> bool {
    let key = format!("visible_{n}");
    attrs
        .iter()
        .find(|(k, _)| *k == key)
        .is_none_or(|(_, v)| v.trim() == "1")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn all(_: u32) -> bool {
        true
    }

    #[test]
    fn action_table() {
        assert_eq!(output_entity(action::AREA), Some(entity::VOLUME));
        assert_eq!(output_entity(action::DELETE), Some(entity::NONE));
        assert_eq!(output_entity(action::SOFT_JAW), Some(entity::MESH));
        assert_eq!(output_entity(8), None);
        assert!(has_entity_factory(entity::BASE_PLATE));
        assert!(!has_entity_factory(3));
    }

    #[test]
    fn script_round_trip() {
        let mut s = SupportScript::new("bars & walls");
        s.read_only = true;
        let a = s.add_action(action::BAR_AREA).unwrap();
        a.options.push(ActionOption {
            id: "bar_area_anchor_distance".into(),
            enabled: false,
            attrs: vec![("value".into(), "4".into())],
        });
        a.face_groups = vec![
            FaceGroup {
                id: 3,
                collection: 1,
            },
            FaceGroup {
                id: 7,
                collection: 0,
            },
        ];
        s.add_action(action::EDGE).unwrap().enabled = false;
        assert!(s.add_action(8).is_none());
        let text = s.to_xml("2026-12-22 09:30");
        assert!(text.contains("<!-- 2026-12-22 09:30 -->"));
        assert!(text.contains("build 6220"));
        assert!(text.contains("<face_group_ids>3, 7</face_group_ids>"));
        assert!(!text.contains("origin"));
        let back = SupportScript::from_xml(&text, &all).unwrap();
        assert_eq!(back.caption, "bars & walls");
        assert!(back.read_only);
        assert_eq!(back.actions, s.actions);
        // Serials survive removal; positions move up.
        let mut b = back.clone();
        b.remove_action(0);
        assert_eq!(b.actions[0].serial, 1);
        assert_eq!(b.add_action(action::SETTER).unwrap().serial, 2);
    }

    #[test]
    fn reading_rules() {
        let text = r#"<doc caption="x"><supportaction id="0" supportaction_id="9"/>
            <supportaction id="8"/><supportaction id="1" enabled="0"/>
            <supportaction id="2" enabled="true"/><supportaction id="14"/></doc>"#;
        let s = SupportScript::from_xml(text, &|t| t != 14).unwrap();
        assert_eq!(s.caption, "x");
        // Type 8 is not registered and 14 is disabled by the configuration: skipped.
        let types: Vec<u32> = s.actions.iter().map(|a| a.action_type).collect();
        assert_eq!(types, vec![0, 1, 2]);
        assert_eq!(s.actions[0].serial, 9);
        assert!(!s.actions[1].enabled && s.actions[2].enabled);
        let ro = SupportScript::from_xml(
            r#"<supportscript caption="c" origin="3" readonly="0"/>"#,
            &all,
        )
        .unwrap();
        assert!(ro.read_only);
        assert_eq!(ro.origin, 3);
        let plain = SupportScript::from_xml(
            r#"<supportscript caption="c" readonly="true" copyable="1"/>"#,
            &all,
        )
        .unwrap();
        assert!(!plain.read_only && plain.copyable && plain.origin == 2);
        assert!(SupportScript::from_xml("<nothing/>", &all).is_err());
    }

    #[test]
    fn factory_configuration() {
        let text = factory_configuration_xml();
        let read = read_factory_configuration(&text).unwrap();
        assert_eq!(read.len(), 5);
        let bars = &read.iter().find(|(t, _)| *t == 1).unwrap().1;
        assert_eq!(bars.len(), 21);
        let (_, contur) = bars.iter().find(|(n, _)| n == "bar_contur").unwrap();
        assert!(
            choice_visible(contur, 0) && choice_visible(contur, 1) && choice_visible(contur, 5)
        );
        let group = &bars.iter().find(|(n, _)| n == "bar_pad_group").unwrap().1;
        assert_eq!(group.len(), 1);
        assert!(!choice_visible(&[("visible_2".into(), "0".into())], 2));
        let alt = r#"<x><factory_settings><factory id="2" entity_type="1"><a default="1"/></factory></factory_settings></x>"#;
        assert_eq!(read_factory_configuration(alt).unwrap()[0].0, 2);
    }
}

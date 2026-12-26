//! Attributes (§15): meta attributes of libraries, device sets, devices and
//! technologies, of documents (board, schematic) and of parts, plus the placed
//! attributes of elements and instances.
//!
//! Library values live on four levels, from broad to narrow: library, device set,
//! device, technology. A technology sees its own values and inherits the rest; the
//! `level` of a listed attribute says where its value comes from. The `constant`
//! flag belongs to a name across all levels of one library.

use crate::enums::{AttributeDisplayModes, AttributeLevels};
use crate::error::EcadError;
use crate::ids::{DeviceId, DeviceSetId};
use crate::names::{attribute_name_ok, store_upper};
use crate::primitives::Text;

fn caller(text: impl Into<String>) -> EcadError {
    EcadError::caller(text)
}

/// True for CATEGORY_L1..CATEGORY_L4, which only device sets may hold.
#[must_use]
pub fn is_category_name(name: &str) -> bool {
    matches!(
        name.to_ascii_uppercase().as_str(),
        "CATEGORY_L1" | "CATEGORY_L2" | "CATEGORY_L3" | "CATEGORY_L4"
    )
}

fn check_name(name: &str) -> Result<String, EcadError> {
    if !attribute_name_ok(name) {
        return Err(caller(format!("{name:?} is not a valid attribute name")));
    }
    Ok(store_upper(name))
}

/// The owner of a library-side value.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum AttrOwner {
    /// The library itself.
    Library,
    /// A device set.
    DeviceSet(DeviceSetId),
    /// A device of a device set.
    Device(DeviceSetId, DeviceId),
    /// A technology of a device (by name, upper case).
    Technology(DeviceSetId, DeviceId, String),
}

impl AttrOwner {
    /// The level of this owner.
    #[must_use]
    pub fn level(&self) -> AttributeLevels {
        match self {
            Self::Library => AttributeLevels::LibraryAttributeLevel,
            Self::DeviceSet(_) => AttributeLevels::DeviceSetAttributeLevel,
            Self::Device(..) => AttributeLevels::DeviceAttributeLevel,
            Self::Technology(..) => AttributeLevels::TechnologyAttributeLevel,
        }
    }

    /// The owners broader than this one, nearest first.
    #[must_use]
    pub fn broader(&self) -> Vec<Self> {
        match self {
            Self::Library => Vec::new(),
            Self::DeviceSet(_) => vec![Self::Library],
            Self::Device(s, _) => vec![Self::DeviceSet(*s), Self::Library],
            Self::Technology(s, d, _) => {
                vec![Self::Device(*s, *d), Self::DeviceSet(*s), Self::Library]
            }
        }
    }

    fn same(&self, o: &Self) -> bool {
        match (self, o) {
            (Self::Technology(a, b, t), Self::Technology(c, d, u)) => {
                a == c && b == d && t.eq_ignore_ascii_case(u)
            }
            _ => self == o,
        }
    }
}

/// One own value.
#[derive(Clone, Debug, PartialEq, Eq)]
struct OwnValue {
    owner: AttrOwner,
    name: String,
    value: String,
}

/// A listed library attribute: its effective value and where it comes from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MetaAttribute {
    /// Name (upper case).
    pub name: String,
    /// Value in effect for the owner asked about.
    pub value: String,
    /// The level the value comes from.
    pub level: AttributeLevels,
    /// The constant flag of the name.
    pub constant: bool,
    /// The value the next broader level supplies ("" if none).
    pub default_value: String,
    /// Always true in a library.
    pub from_device: bool,
}

/// The attribute values of one library across its levels.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LibraryAttributes {
    values: Vec<OwnValue>,
    constants: Vec<String>,
}

impl LibraryAttributes {
    fn own(&self, owner: &AttrOwner, name: &str) -> Option<&OwnValue> {
        self.values
            .iter()
            .find(|v| v.owner.same(owner) && v.name.eq_ignore_ascii_case(name))
    }

    fn broader_value(&self, owner: &AttrOwner, name: &str) -> Option<&OwnValue> {
        owner.broader().iter().find_map(|o| self.own(o, name))
    }

    /// Whether `name` is constant in this library.
    #[must_use]
    pub fn is_constant(&self, name: &str) -> bool {
        self.constants.iter().any(|c| c.eq_ignore_ascii_case(name))
    }

    /// `MetaAttributes.add(name, value)` on `owner`.
    pub fn add(&mut self, owner: &AttrOwner, name: &str, value: &str) -> Result<(), EcadError> {
        let name = check_name(name)?;
        if self.own(owner, &name).is_some() {
            return Err(caller(format!("{name} already has a value here")));
        }
        if is_category_name(&name) && !matches!(owner, AttrOwner::DeviceSet(_)) {
            return Err(caller("category attributes belong to device sets only"));
        }
        let technology = matches!(owner, AttrOwner::Technology(..));
        if value.is_empty() && !technology && self.broader_value(owner, &name).is_some() {
            return Err(caller(format!(
                "{name} needs a value because a broader level supplies one"
            )));
        }
        if let AttrOwner::Technology(s, d, _) = owner {
            let device = AttrOwner::Device(*s, *d);
            if self.own(&device, &name).is_none() && self.broader_value(&device, &name).is_none() {
                self.values.push(OwnValue {
                    owner: device,
                    name: name.clone(),
                    value: String::new(),
                });
            }
        }
        self.values.push(OwnValue {
            owner: owner.clone(),
            name,
            value: value.to_owned(),
        });
        Ok(())
    }

    /// The attributes `owner` sees: own values first claim a name, then the broader
    /// levels, nearest first. For a technology, the names its sibling technologies
    /// got through the device are listed too.
    #[must_use]
    pub fn list(&self, owner: &AttrOwner) -> Vec<MetaAttribute> {
        let mut chain = vec![owner.clone()];
        chain.extend(owner.broader());
        let mut out: Vec<MetaAttribute> = Vec::new();
        for o in &chain {
            for v in self.values.iter().filter(|v| v.owner.same(o)) {
                if out.iter().any(|m| m.name.eq_ignore_ascii_case(&v.name)) {
                    continue;
                }
                let default_value = self
                    .broader_value(o, &v.name)
                    .map(|b| b.value.clone())
                    .unwrap_or_default();
                out.push(MetaAttribute {
                    name: v.name.clone(),
                    value: v.value.clone(),
                    level: o.level(),
                    constant: self.is_constant(&v.name),
                    default_value,
                    from_device: true,
                });
            }
        }
        out
    }

    /// `itemByName` on `owner` (case-insensitive).
    #[must_use]
    pub fn get(&self, owner: &AttrOwner, name: &str) -> Option<MetaAttribute> {
        self.list(owner)
            .into_iter()
            .find(|m| m.name.eq_ignore_ascii_case(name))
    }

    /// Sets the value of `name` on `owner` as an own value. A technology keeps an
    /// empty value; the other levels refuse it when a broader level has a value.
    pub fn set_value(
        &mut self,
        owner: &AttrOwner,
        name: &str,
        value: &str,
    ) -> Result<(), EcadError> {
        if self.get(owner, name).is_none() {
            return Err(caller(format!("there is no attribute {name}")));
        }
        if is_category_name(name) && !matches!(owner, AttrOwner::DeviceSet(_)) {
            return Err(caller("category attributes belong to device sets only"));
        }
        let technology = matches!(owner, AttrOwner::Technology(..));
        if value.is_empty() && !technology && self.broader_value(owner, name).is_some() {
            return Err(caller(format!(
                "{name} needs a value because a broader level supplies one"
            )));
        }
        let upper = store_upper(name);
        match self
            .values
            .iter_mut()
            .find(|v| v.owner.same(owner) && v.name.eq_ignore_ascii_case(name))
        {
            Some(v) => value.clone_into(&mut v.value),
            None => self.values.push(OwnValue {
                owner: owner.clone(),
                name: upper,
                value: value.to_owned(),
            }),
        }
        Ok(())
    }

    /// Renames `name` on every level and device. Renaming to or from a category
    /// name works only for names held by device sets alone.
    pub fn rename(&mut self, name: &str, new_name: &str) -> Result<(), EcadError> {
        let new_name = check_name(new_name)?;
        let holders: Vec<&OwnValue> = self
            .values
            .iter()
            .filter(|v| v.name.eq_ignore_ascii_case(name))
            .collect();
        if holders.is_empty() {
            return Err(caller(format!("there is no attribute {name}")));
        }
        if (is_category_name(name) || is_category_name(&new_name))
            && holders
                .iter()
                .any(|v| !matches!(v.owner, AttrOwner::DeviceSet(_)))
        {
            return Err(caller(
                "only device-set attributes can take a category name",
            ));
        }
        if !new_name.eq_ignore_ascii_case(name)
            && self
                .values
                .iter()
                .any(|v| v.name.eq_ignore_ascii_case(&new_name))
        {
            return Err(caller(format!("{new_name} is already used")));
        }
        for v in &mut self.values {
            if v.name.eq_ignore_ascii_case(name) {
                v.name.clone_from(&new_name);
            }
        }
        for c in &mut self.constants {
            if c.eq_ignore_ascii_case(name) {
                c.clone_from(&new_name);
            }
        }
        Ok(())
    }

    /// Sets the constant flag of `name` (allowed on library attributes only: the
    /// flag belongs to the name across all levels).
    pub fn set_constant(
        &mut self,
        owner: &AttrOwner,
        name: &str,
        on: bool,
    ) -> Result<(), EcadError> {
        if self.get(owner, name).is_none() {
            return Err(caller(format!("there is no attribute {name}")));
        }
        self.constants.retain(|c| !c.eq_ignore_ascii_case(name));
        if on {
            self.constants.push(store_upper(name));
        }
        Ok(())
    }

    /// `resetToDefault()`: drops the own value of a technology, device or device
    /// set; fails on the library level, without an own value or without a broader
    /// value.
    pub fn reset_to_default(&mut self, owner: &AttrOwner, name: &str) -> Result<(), EcadError> {
        if matches!(owner, AttrOwner::Library) {
            return Err(caller("a library value has no default"));
        }
        if self.own(owner, name).is_none() {
            return Err(caller(format!("{name} has no own value here")));
        }
        if self.broader_value(owner, name).is_none() {
            return Err(caller(format!("no broader level supplies {name}")));
        }
        self.values
            .retain(|v| !(v.owner.same(owner) && v.name.eq_ignore_ascii_case(name)));
        Ok(())
    }

    /// `deleteMe` on a device or device-set attribute: like a reset; technology and
    /// library attributes cannot be deleted.
    pub fn delete(&mut self, owner: &AttrOwner, name: &str) -> Result<(), EcadError> {
        if matches!(owner, AttrOwner::Library | AttrOwner::Technology(..)) {
            return Err(caller("this attribute cannot be deleted"));
        }
        self.reset_to_default(owner, name)
    }

    /// The values a part placed with `technology` of `device` receives: name,
    /// value, constant.
    #[must_use]
    pub fn part_values(
        &self,
        set: DeviceSetId,
        device: DeviceId,
        technology: &str,
    ) -> Vec<(String, String, bool)> {
        self.list(&AttrOwner::Technology(set, device, technology.to_owned()))
            .into_iter()
            .map(|m| (m.name, m.value, m.constant))
            .collect()
    }

    pub(crate) fn forget_device_set(&mut self, set: DeviceSetId, devices: &[DeviceId]) {
        self.values.retain(|v| match &v.owner {
            AttrOwner::DeviceSet(s) => *s != set,
            AttrOwner::Device(_, d) | AttrOwner::Technology(_, d, _) => !devices.contains(d),
            AttrOwner::Library => true,
        });
    }

    pub(crate) fn forget_device(&mut self, device: DeviceId) {
        self.values.retain(|v| match &v.owner {
            AttrOwner::Device(_, d) | AttrOwner::Technology(_, d, _) => *d != device,
            _ => true,
        });
    }

    pub(crate) fn forget_technology(&mut self, device: DeviceId, tech: &str) {
        self.values.retain(|v| match &v.owner {
            AttrOwner::Technology(_, d, t) => !(*d == device && t.eq_ignore_ascii_case(tech)),
            _ => true,
        });
    }

    pub(crate) fn rename_technology(&mut self, device: DeviceId, old: &str, new: &str) {
        for v in &mut self.values {
            if let AttrOwner::Technology(_, d, t) = &mut v.owner
                && *d == device
                && t.eq_ignore_ascii_case(old)
            {
                new.clone_into(t);
            }
        }
    }
}

// --------------------------------------------------------------- documents --

/// The attributes of a board or schematic: plain name/value pairs, never constant,
/// with empty defaults.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DocumentAttributes {
    items: Vec<(String, String)>,
}

impl DocumentAttributes {
    /// `add(name, value)`: no case-insensitive clash with an existing name.
    pub fn add(&mut self, name: &str, value: &str) -> Result<(), EcadError> {
        let name = check_name(name)?;
        if is_category_name(&name) {
            return Err(caller("category attributes belong to device sets only"));
        }
        if self.get(&name).is_some() {
            return Err(caller(format!("{name} already exists")));
        }
        self.items.push((name, value.to_owned()));
        Ok(())
    }

    /// Name/value pairs.
    #[must_use]
    pub fn items(&self) -> &[(String, String)] {
        &self.items
    }

    /// The value of `name`.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&str> {
        self.items
            .iter()
            .find(|(n, _)| n.eq_ignore_ascii_case(name))
            .map(|(_, v)| v.as_str())
    }

    /// Sets a value.
    pub fn set_value(&mut self, name: &str, value: &str) -> Result<(), EcadError> {
        let item = self
            .items
            .iter_mut()
            .find(|(n, _)| n.eq_ignore_ascii_case(name))
            .ok_or_else(|| caller(format!("there is no attribute {name}")))?;
        value.clone_into(&mut item.1);
        Ok(())
    }

    /// Renames an attribute.
    pub fn rename(&mut self, name: &str, new_name: &str) -> Result<(), EcadError> {
        let new_name = check_name(new_name)?;
        if !new_name.eq_ignore_ascii_case(name) && self.get(&new_name).is_some() {
            return Err(caller(format!("{new_name} already exists")));
        }
        let item = self
            .items
            .iter_mut()
            .find(|(n, _)| n.eq_ignore_ascii_case(name))
            .ok_or_else(|| caller(format!("there is no attribute {name}")))?;
        item.0 = new_name;
        Ok(())
    }

    /// Deletes an attribute.
    pub fn delete(&mut self, name: &str) -> Result<(), EcadError> {
        let before = self.items.len();
        self.items.retain(|(n, _)| !n.eq_ignore_ascii_case(name));
        if self.items.len() == before {
            return Err(caller(format!("there is no attribute {name}")));
        }
        Ok(())
    }
}

// ------------------------------------------------------------------- parts --

/// One attribute of a part: device-provided (with the device's value as
/// default) or added.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PartAttribute {
    /// Name.
    pub name: String,
    /// The part's own value, if any.
    pub own: Option<String>,
    /// The device's value for the part's technology ("" for added attributes).
    pub default_value: String,
    /// Whether the device marks the name constant.
    pub constant: bool,
    /// Whether the name comes from the device.
    pub from_device: bool,
}

impl PartAttribute {
    /// The value in effect.
    #[must_use]
    pub fn value(&self) -> &str {
        self.own.as_deref().unwrap_or(&self.default_value)
    }
}

/// The attributes of a part.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PartAttributes {
    items: Vec<PartAttribute>,
}

impl PartAttributes {
    /// The attributes a part receives from its device.
    #[must_use]
    pub fn from_device(values: &[(String, String, bool)]) -> Self {
        Self {
            items: values
                .iter()
                .map(|(n, v, c)| PartAttribute {
                    name: n.clone(),
                    own: None,
                    default_value: v.clone(),
                    constant: *c,
                    from_device: true,
                })
                .collect(),
        }
    }

    /// All attributes.
    #[must_use]
    pub fn items(&self) -> &[PartAttribute] {
        &self.items
    }

    /// One attribute by name.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&PartAttribute> {
        self.items
            .iter()
            .find(|a| a.name.eq_ignore_ascii_case(name))
    }

    /// `add(name, value)`: no clash with any name, device-provided ones included.
    pub fn add(&mut self, name: &str, value: &str) -> Result<(), EcadError> {
        let name = check_name(name)?;
        if is_category_name(&name) {
            return Err(caller("category attributes belong to device sets only"));
        }
        if self.get(&name).is_some() {
            return Err(caller(format!("{name} already exists")));
        }
        self.items.push(PartAttribute {
            name,
            own: Some(value.to_owned()),
            default_value: String::new(),
            constant: false,
            from_device: false,
        });
        Ok(())
    }

    /// Sets a value: an own value even if constant; setting the default value
    /// removes the own value.
    pub fn set_value(&mut self, name: &str, value: &str) -> Result<(), EcadError> {
        let a = self
            .items
            .iter_mut()
            .find(|a| a.name.eq_ignore_ascii_case(name))
            .ok_or_else(|| caller(format!("there is no attribute {name}")))?;
        if a.from_device && value == a.default_value {
            a.own = None;
        } else {
            a.own = Some(value.to_owned());
        }
        Ok(())
    }

    /// Renames an added attribute; device-provided ones cannot be renamed.
    pub fn rename(&mut self, name: &str, new_name: &str) -> Result<(), EcadError> {
        let new_name = check_name(new_name)?;
        if !new_name.eq_ignore_ascii_case(name) && self.get(&new_name).is_some() {
            return Err(caller(format!("{new_name} already exists")));
        }
        let a = self
            .items
            .iter_mut()
            .find(|a| a.name.eq_ignore_ascii_case(name))
            .ok_or_else(|| caller(format!("there is no attribute {name}")))?;
        if a.from_device {
            return Err(caller("an attribute from the device cannot be renamed"));
        }
        a.name = new_name;
        Ok(())
    }

    /// Deletes an added attribute; device-provided ones cannot be deleted.
    pub fn delete(&mut self, name: &str) -> Result<(), EcadError> {
        let a = self
            .get(name)
            .ok_or_else(|| caller(format!("there is no attribute {name}")))?;
        if a.from_device {
            return Err(caller("an attribute from the device cannot be deleted"));
        }
        self.items.retain(|a| !a.name.eq_ignore_ascii_case(name));
        Ok(())
    }
}

/// A placed attribute of an element or instance (§15.2): its display mode and
/// its text.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacedAttribute {
    /// Name.
    pub name: String,
    /// Value.
    pub value: String,
    /// Display mode.
    pub display: AttributeDisplayModes,
    /// Constant flag (read-only).
    pub constant: bool,
    /// Default value (read-only).
    pub default_value: String,
    /// The text that shows it.
    pub text: Option<Text>,
}

impl PlacedAttribute {
    /// The string the text shows: nothing, the value, the name, or `name = value`.
    #[must_use]
    pub fn shown(&self) -> String {
        match self.display {
            AttributeDisplayModes::NoneAttributeDisplayMode => String::new(),
            AttributeDisplayModes::ValueAttributeDisplayMode => self.value.clone(),
            AttributeDisplayModes::NameAttributeDisplayMode => self.name.clone(),
            AttributeDisplayModes::BothAttributeDisplayMode => {
                format!("{} = {}", self.name, self.value)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ids() -> (DeviceSetId, DeviceId) {
        (DeviceSetId::fresh(), DeviceId::fresh())
    }

    #[test]
    fn values_inherit_and_levels_say_where_they_come_from() {
        let (s, d) = ids();
        let mut a = LibraryAttributes::default();
        a.add(&AttrOwner::Library, "mf", "ACME").unwrap();
        let tech = AttrOwner::Technology(s, d, "LS".into());
        let m = a.get(&tech, "MF").unwrap();
        assert_eq!(
            (m.value.as_str(), m.level),
            ("ACME", AttributeLevels::LibraryAttributeLevel)
        );
        // Empty values are refused when a broader level supplies one, except on a
        // technology.
        assert!(a.add(&AttrOwner::DeviceSet(s), "MF", "").is_err());
        a.add(&tech, "MF", "").unwrap();
        assert_eq!(a.get(&tech, "MF").unwrap().value, "");
        assert_eq!(a.get(&tech, "MF").unwrap().default_value, "ACME");
        // A new name on a technology gives the device an empty value, so sibling
        // technologies list it.
        a.add(&tech, "TOL", "5%").unwrap();
        let sibling = AttrOwner::Technology(s, d, "HC".into());
        let m = a.get(&sibling, "TOL").unwrap();
        assert_eq!(
            (m.value.as_str(), m.level),
            ("", AttributeLevels::DeviceAttributeLevel)
        );
        assert!(a.add(&tech, "TOL", "1%").is_err(), "own value exists");
        assert!(a.add(&AttrOwner::Device(s, d), "CATEGORY_L1", "x").is_err());
        assert!(a.add(&AttrOwner::DeviceSet(s), "category_l1", "x").is_ok());
        assert!(
            a.add(&AttrOwner::Library, "VALUE", "x").is_err(),
            "reserved"
        );
        assert!(a.add(&AttrOwner::Library, "-X", "x").is_err());
        assert_eq!(a.part_values(s, d, "LS").len(), 3);
    }

    #[test]
    fn reset_delete_rename_and_constant() {
        let (s, d) = ids();
        let mut a = LibraryAttributes::default();
        a.add(&AttrOwner::DeviceSet(s), "MF", "A").unwrap();
        a.add(&AttrOwner::Device(s, d), "MF", "B").unwrap();
        assert!(
            a.reset_to_default(&AttrOwner::DeviceSet(s), "MF").is_err(),
            "no broader value"
        );
        a.reset_to_default(&AttrOwner::Device(s, d), "MF").unwrap();
        assert_eq!(a.get(&AttrOwner::Device(s, d), "MF").unwrap().value, "A");
        assert!(
            a.delete(&AttrOwner::Technology(s, d, String::new()), "MF")
                .is_err()
        );
        a.set_constant(&AttrOwner::DeviceSet(s), "MF", true)
            .unwrap();
        assert!(a.get(&AttrOwner::Device(s, d), "MF").unwrap().constant);
        a.rename("mf", "maker").unwrap();
        assert!(a.get(&AttrOwner::DeviceSet(s), "MAKER").unwrap().constant);
        assert!(
            a.rename("MAKER", "CATEGORY_L2").is_ok(),
            "held by the device set only"
        );
    }

    #[test]
    fn part_and_document_attributes() {
        let mut p = PartAttributes::from_device(&[("MF".into(), "ACME".into(), true)]);
        assert!(p.add("mf", "x").is_err(), "device names count");
        p.set_value("MF", "OTHER").unwrap();
        assert_eq!(p.get("MF").unwrap().value(), "OTHER");
        p.set_value("MF", "ACME").unwrap();
        assert!(
            p.get("MF").unwrap().own.is_none(),
            "the default removes the own value"
        );
        assert!(p.delete("MF").is_err());
        p.add("note", "hi").unwrap();
        p.rename("NOTE", "REMARK").unwrap();
        p.delete("REMARK").unwrap();
        let mut d = DocumentAttributes::default();
        d.add("author", "me").unwrap();
        assert!(d.add("AUTHOR", "x").is_err());
        assert_eq!(d.get("Author"), Some("me"));
        let placed = PlacedAttribute {
            name: "MF".into(),
            value: "ACME".into(),
            display: AttributeDisplayModes::BothAttributeDisplayMode,
            constant: false,
            default_value: String::new(),
            text: None,
        };
        assert_eq!(placed.shown(), "MF = ACME");
    }
}

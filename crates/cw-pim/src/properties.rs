//! Product properties of a component (part number, description and so on) and default
//! part numbers.
//!
//! Each product property has a key and lives on the component under a (property set,
//! name) pair: the core properties in the component's core set (whose name is empty) under
//! their own names, every other property in the `PIM` set under its key. Some core values
//! are not stored at all: the part name is the component's name, the material its physical
//! material and the mass its computed mass. An unset part number reads as the component
//! name (without a trailing ` v<digits>` on the root component), so it follows renames.

use std::collections::BTreeMap;
use std::sync::{LazyLock, Mutex};

/// The property set holding every product property outside the core set.
pub const PIM_PROPERTY_SET: &str = "PIM";
/// The component core property set. Its name is empty.
pub const CORE_PROPERTY_SET: &str = "";

/// Core-set names whose writes are ignored: computed or reserved values.
pub const READ_ONLY_CORE_NAMES: [&str; 5] =
    ["MATERIAL", "Mass", "ITEM_ID", "QTY", "COMPONENT_PATHS"];

/// A product property.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ProductProperty {
    /// Part name.
    PartName,
    /// Part number.
    PartNumber,
    /// Description.
    Description,
    /// Material.
    Material,
    /// Mass.
    Mass,
    /// Title.
    Title,
    /// Project.
    Project,
    /// Status.
    Status,
    /// Stock number.
    StockNumber,
    /// Approved by.
    ApprovedBy,
    /// Approval date.
    ApprovedDate,
    /// Designer.
    Designer,
    /// Mechanical engineer.
    MechanicalEngineer,
    /// Manufacturing engineer.
    ManufacturingEngineer,
    /// Manufacturer.
    Manufacturer,
}

impl ProductProperty {
    /// Every product property.
    pub const ALL: [ProductProperty; 15] = [
        Self::PartName,
        Self::PartNumber,
        Self::Description,
        Self::Material,
        Self::Mass,
        Self::Title,
        Self::Project,
        Self::Status,
        Self::StockNumber,
        Self::ApprovedBy,
        Self::ApprovedDate,
        Self::Designer,
        Self::MechanicalEngineer,
        Self::ManufacturingEngineer,
        Self::Manufacturer,
    ];

    /// The property's key.
    pub fn key(self) -> &'static str {
        match self {
            Self::PartName => "partName",
            Self::PartNumber => "partNumber",
            Self::Description => "description",
            Self::Material => "material",
            Self::Mass => "mass",
            Self::Title => "title",
            Self::Project => "project",
            Self::Status => "status",
            Self::StockNumber => "stockNumber",
            Self::ApprovedBy => "approvedBy",
            Self::ApprovedDate => "approvedDate",
            Self::Designer => "designer",
            Self::MechanicalEngineer => "mechanicalEngineer",
            Self::ManufacturingEngineer => "manufacturingEngineer",
            Self::Manufacturer => "manufacturer",
        }
    }

    /// The property for a key.
    pub fn from_key(key: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.key() == key)
    }

    /// Whether reading the property through the product-property getter is allowed: every
    /// key but `mass` and `material`, which belong to the design properties.
    pub fn readable(self) -> bool {
        !matches!(self, Self::Mass | Self::Material)
    }

    /// The (set, name) the property is stored under.
    pub fn storage(self) -> (&'static str, &'static str) {
        match self {
            Self::PartName => (CORE_PROPERTY_SET, "Part Name"),
            Self::PartNumber => (CORE_PROPERTY_SET, "Part Number"),
            Self::Description => (CORE_PROPERTY_SET, "Description"),
            Self::Material => (CORE_PROPERTY_SET, "MATERIAL"),
            Self::Mass => (CORE_PROPERTY_SET, "Mass"),
            other => (PIM_PROPERTY_SET, other.key()),
        }
    }
}

/// The (set, name) a product-property key is written under: known keys as
/// [`ProductProperty::storage`], any other key in the `PIM` set under its own name.
pub fn storage_for_key(key: &str) -> (&str, &str) {
    match ProductProperty::from_key(key) {
        Some(p) => p.storage(),
        None => (PIM_PROPERTY_SET, key),
    }
}

/// Why a product-property call failed. The caller's output is left as it was.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PropertyError {
    /// The key cannot be read through the product-property getter (logged with the key).
    InvalidKey(String),
    /// The part name of the root component cannot be set.
    RootPartName,
}

/// What the product-property calls need from the component.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ComponentInfo {
    /// The component name.
    pub name: String,
    /// Whether it is the root component.
    pub is_root: bool,
    /// The physical material's name.
    pub physical_material: String,
    /// The computed mass, as text.
    pub mass: String,
}

/// The root-component name suffix removed from a part-number fallback: one whitespace
/// character, a lowercase `v` and ASCII digits at the very end.
static ROOT_SUFFIX: LazyLock<regex::Regex> =
    LazyLock::new(|| regex::Regex::new(r"\sv[0-9]+$").expect("valid pattern"));

/// The part number an unset part number reads as: the component name, with a trailing
/// ` v<digits>` removed on the root component.
pub fn fallback_part_number(component: &ComponentInfo) -> String {
    if component.is_root {
        ROOT_SUFFIX.replace_all(&component.name, "").into_owned()
    } else {
        component.name.clone()
    }
}

/// The stored product values of one component.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ComponentProperties {
    values: BTreeMap<(String, String), String>,
    generated_part_number: Option<String>,
}

impl ComponentProperties {
    /// An empty store.
    pub fn new() -> Self {
        Self::default()
    }

    /// A stored value.
    pub fn get(&self, set: &str, name: &str) -> Option<&str> {
        self.values
            .get(&(set.to_string(), name.to_string()))
            .map(String::as_str)
    }

    fn store(&mut self, set: &str, name: &str, value: &str) {
        self.values
            .insert((set.to_string(), name.to_string()), value.to_string());
    }

    /// Every stored (set, name, value), sorted.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &str, &str)> {
        self.values
            .iter()
            .map(|((s, n), v)| (s.as_str(), n.as_str(), v.as_str()))
    }

    /// Reads a core-set value: `Part Name` is the component name, `MATERIAL` the physical
    /// material, `Mass` the computed mass, an unset `Part Number` the
    /// [fallback](fallback_part_number); anything else is the stored value or empty.
    pub fn core_value(&self, component: &ComponentInfo, name: &str) -> String {
        match name {
            "Part Name" => component.name.clone(),
            "MATERIAL" => component.physical_material.clone(),
            "Mass" => component.mass.clone(),
            "Part Number" => self
                .get(CORE_PROPERTY_SET, name)
                .map_or_else(|| fallback_part_number(component), str::to_string),
            _ => self
                .get(CORE_PROPERTY_SET, name)
                .unwrap_or_default()
                .to_string(),
        }
    }

    /// Writes a core-set value. `Part Name` renames the component (ignored on the root)
    /// and stores nothing; the [read-only names](READ_ONLY_CORE_NAMES) are ignored; any
    /// other name is stored. Every case counts as success.
    pub fn set_core_value(&mut self, component: &mut ComponentInfo, name: &str, value: &str) {
        match name {
            "Part Name" => {
                if !component.is_root {
                    component.name = value.to_string();
                }
            }
            n if READ_ONLY_CORE_NAMES.contains(&n) => {}
            n => self.store(CORE_PROPERTY_SET, n, value),
        }
    }

    /// Reads a product property. Only [readable](ProductProperty::readable) keys are
    /// accepted; an absent value reads as empty.
    pub fn product_property(
        &self,
        component: &ComponentInfo,
        key: &str,
    ) -> Result<String, PropertyError> {
        let property = ProductProperty::from_key(key)
            .filter(|p| p.readable())
            .ok_or_else(|| PropertyError::InvalidKey(key.into()))?;
        let (set, name) = property.storage();
        if set == CORE_PROPERTY_SET {
            return Ok(self.core_value(component, name));
        }
        Ok(self.get(set, name).unwrap_or_default().to_string())
    }

    /// Writes a product property. Keys are not checked: core keys go to the core set (with
    /// its rules), any other key to the `PIM` set under its own name. `partName` on the root
    /// component fails; `partNumber` follows [`set_part_number`](Self::set_part_number); a
    /// value equal to the current one is not written again.
    pub fn set_product_property(
        &mut self,
        component: &mut ComponentInfo,
        key: &str,
        value: &str,
        gate_enabled: bool,
    ) -> Result<(), PropertyError> {
        if key == ProductProperty::PartName.key() && component.is_root {
            return Err(PropertyError::RootPartName);
        }
        if key == ProductProperty::PartNumber.key() {
            self.set_part_number(value, gate_enabled);
            return Ok(());
        }
        let (set, name) = storage_for_key(key);
        if set == CORE_PROPERTY_SET {
            if self.core_value(component, name) != value {
                self.set_core_value(component, name, value);
            }
        } else if self.get(set, name) != Some(value) {
            self.store(set, name, value);
        }
        Ok(())
    }

    /// The part number as read (stored value or fallback).
    pub fn part_number(&self, component: &ComponentInfo) -> String {
        self.core_value(component, "Part Number")
    }

    /// Writes the part number. With the default-part-number gate off the value is stored
    /// as given, an empty one included. With it on the value is trimmed (trailing, then
    /// leading whitespace); an empty result is ignored. An unchanged value is not written.
    pub fn set_part_number(&mut self, value: &str, gate_enabled: bool) {
        let value = if gate_enabled {
            let trimmed = value.trim_end().trim_start();
            if trimmed.is_empty() {
                return;
            }
            trimmed
        } else {
            value
        };
        if self.get(CORE_PROPERTY_SET, "Part Number") != Some(value) {
            self.store(CORE_PROPERTY_SET, "Part Number", value);
        }
    }

    /// Records the default part number generated for this component.
    pub fn record_generated_part_number(&mut self, value: &str) {
        self.generated_part_number = Some(value.to_string());
    }

    /// Whether `value` is the default part number recorded for this component.
    pub fn is_default_part_number(&self, value: &str) -> bool {
        self.generated_part_number.as_deref() == Some(value)
    }
}

// ---------------------------------------------------------------------------
// Default part numbers
// ---------------------------------------------------------------------------

/// Whether a new component gets a generated default part number. Two process-wide test
/// switches decide it locally: the disabling switch wins, then a testing context or the
/// enabling switch turns it on. Otherwise the original asks the cloud whether the user's
/// hub opted in; with no cloud that answer is no, so an ordinary local session generates
/// no default part numbers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DefaultPartNumberGate {
    /// The disabling test switch.
    pub disabled_for_test: bool,
    /// The enabling test switch.
    pub enabled_for_test: bool,
    /// Running inside a testing context.
    pub testing_context: bool,
}

impl DefaultPartNumberGate {
    /// Whether default part numbers are generated.
    pub fn enabled(&self) -> bool {
        !self.disabled_for_test && (self.testing_context || self.enabled_for_test)
    }
}

/// Local calendar time of a whole second.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LocalStamp {
    /// Year.
    pub year: i32,
    /// Month, 1–12.
    pub month: u32,
    /// Day, 1–31.
    pub day: u32,
    /// Hour, 0–23.
    pub hour: u32,
    /// Minute, 0–59.
    pub minute: u32,
    /// Second, 0–59.
    pub second: u32,
}

/// The clock a generator reads.
pub trait PartNumberClock {
    /// Milliseconds since the Unix epoch.
    fn now_millis(&self) -> i64;
    /// The local calendar time of a second since the Unix epoch.
    fn local(&self, seconds: i64) -> LocalStamp;
}

/// The system clock in the local time zone.
#[derive(Clone, Copy, Debug, Default)]
pub struct SystemClock;

impl PartNumberClock for SystemClock {
    fn now_millis(&self) -> i64 {
        chrono::Utc::now().timestamp_millis()
    }

    fn local(&self, seconds: i64) -> LocalStamp {
        use chrono::{Datelike, TimeZone, Timelike};
        let t = chrono::Local
            .timestamp_opt(seconds, 0)
            .earliest()
            .unwrap_or_else(|| chrono::Local.timestamp_opt(0, 0).unwrap());
        LocalStamp {
            year: t.year(),
            month: t.month(),
            day: t.day(),
            hour: t.hour(),
            minute: t.minute(),
            second: t.second(),
        }
    }
}

/// A default part-number generator. Each call takes the clock's milliseconds; when that is
/// not later than the last value issued (which starts at 0) the last value plus one is
/// used instead. The chosen value is recorded before formatting, and the result is the
/// local time `YYYY-MM-DD-hh-mm-ss-mmm` of that value, seconds and milliseconds split by
/// truncating division. Calls are serialized, so values are distinct within the process.
#[derive(Debug)]
pub struct DefaultPartNumberGenerator<C: PartNumberClock> {
    clock: C,
    last: Mutex<i64>,
}

impl<C: PartNumberClock> DefaultPartNumberGenerator<C> {
    /// A generator reading `clock`.
    pub const fn new(clock: C) -> Self {
        Self {
            clock,
            last: Mutex::new(0),
        }
    }

    /// The next default part number.
    pub fn generate(&self) -> String {
        let millis = {
            let mut last = self.last.lock().unwrap_or_else(|e| e.into_inner());
            let now = self.clock.now_millis();
            let chosen = if now <= *last { *last + 1 } else { now };
            *last = chosen;
            chosen
        };
        let s = self.clock.local(millis / 1000);
        format!(
            "{:04}-{:02}-{:02}-{:02}-{:02}-{:02}-{:03}",
            s.year,
            s.month,
            s.day,
            s.hour,
            s.minute,
            s.second,
            millis % 1000
        )
    }
}

static PROCESS_GENERATOR: DefaultPartNumberGenerator<SystemClock> =
    DefaultPartNumberGenerator::new(SystemClock);

/// The process-wide default part number from the system clock in local time.
pub fn generate_default_part_number() -> String {
    PROCESS_GENERATOR.generate()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicI64, Ordering};

    fn part(name: &str) -> ComponentInfo {
        ComponentInfo {
            name: name.into(),
            is_root: false,
            physical_material: "Steel".into(),
            mass: "2 kg".into(),
        }
    }

    #[test]
    fn keys_round_trip_and_reads_reject_design_properties() {
        for p in ProductProperty::ALL {
            assert_eq!(ProductProperty::from_key(p.key()), Some(p));
        }
        let props = ComponentProperties::new();
        let c = part("Bracket");
        for key in ["mass", "material", "PartNumber", "color"] {
            assert_eq!(
                props.product_property(&c, key),
                Err(PropertyError::InvalidKey(key.into()))
            );
        }
        assert_eq!(props.product_property(&c, "designer"), Ok(String::new()));
    }

    #[test]
    fn writes_are_not_validated_and_land_in_their_sets() {
        let mut props = ComponentProperties::new();
        let mut c = part("Bracket");
        props
            .set_product_property(&mut c, "stockNumber", "S9", false)
            .unwrap();
        props
            .set_product_property(&mut c, "color", "red", false)
            .unwrap();
        props
            .set_product_property(&mut c, "description", "steel bracket", false)
            .unwrap();
        props
            .set_product_property(&mut c, "material", "Gold", false)
            .unwrap();
        props
            .set_product_property(&mut c, "mass", "9 kg", false)
            .unwrap();
        assert_eq!(props.get("PIM", "stockNumber"), Some("S9"));
        assert_eq!(props.get("PIM", "color"), Some("red"));
        assert_eq!(props.get("", "Description"), Some("steel bracket"));
        assert_eq!(props.get("", "MATERIAL"), None);
        assert_eq!(props.get("", "Mass"), None);
        assert_eq!(props.core_value(&c, "MATERIAL"), "Steel");
        assert_eq!(props.core_value(&c, "Mass"), "2 kg");
        assert_eq!(props.iter().count(), 3);
    }

    #[test]
    fn part_name_renames_except_on_the_root() {
        let mut props = ComponentProperties::new();
        let mut c = part("Bracket");
        props
            .set_product_property(&mut c, "partName", "Arm", false)
            .unwrap();
        assert_eq!(c.name, "Arm");
        assert_eq!(props.product_property(&c, "partName"), Ok("Arm".into()));
        assert_eq!(props.iter().count(), 0);
        let mut root = ComponentInfo {
            is_root: true,
            ..part("Gearbox v3")
        };
        assert_eq!(
            props.set_product_property(&mut root, "partName", "X", false),
            Err(PropertyError::RootPartName)
        );
        props.set_core_value(&mut root, "Part Name", "X");
        assert_eq!(root.name, "Gearbox v3");
        for name in READ_ONLY_CORE_NAMES {
            props.set_core_value(&mut root, name, "1");
        }
        assert_eq!(props.iter().count(), 0);
    }

    #[test]
    fn unset_part_numbers_follow_the_name() {
        let props = ComponentProperties::new();
        let mut c = part("Bracket v2");
        assert_eq!(props.part_number(&c), "Bracket v2");
        c.is_root = true;
        assert_eq!(props.part_number(&c), "Bracket");
        c.name = "Gearbox\tv12".into();
        assert_eq!(props.part_number(&c), "Gearbox");
        for kept in ["Gearbox V3", "Gearbox v", "Gearboxv3", "Gearbox v3a"] {
            c.name = kept.into();
            assert_eq!(props.part_number(&c), kept);
        }
    }

    #[test]
    fn part_number_writes_follow_the_gate() {
        let mut props = ComponentProperties::new();
        let c = part("Bracket");
        props.set_part_number("  PN-7 ", true);
        assert_eq!(props.part_number(&c), "PN-7");
        props.set_part_number("   ", true);
        assert_eq!(props.part_number(&c), "PN-7");
        props.set_part_number(" A B ", false);
        assert_eq!(props.part_number(&c), " A B ");
        props.set_part_number("", false);
        assert_eq!(props.part_number(&c), "");
    }

    #[test]
    fn default_part_numbers_are_recognised_by_the_recorded_value() {
        let mut props = ComponentProperties::new();
        assert!(!props.is_default_part_number("2026-03-04-05-06-10-998"));
        props.record_generated_part_number("2026-03-04-05-06-10-998");
        assert!(props.is_default_part_number("2026-03-04-05-06-10-998"));
        assert!(!props.is_default_part_number("2026-03-04-05-06-10-999"));
    }

    #[test]
    fn gate_rules() {
        let g = |d, e, t| {
            DefaultPartNumberGate {
                disabled_for_test: d,
                enabled_for_test: e,
                testing_context: t,
            }
            .enabled()
        };
        assert!(!g(false, false, false));
        assert!(g(false, true, false));
        assert!(g(false, false, true));
        assert!(!g(true, true, true));
    }

    struct Scripted {
        times: Vec<i64>,
        next: AtomicI64,
    }

    impl PartNumberClock for Scripted {
        fn now_millis(&self) -> i64 {
            let i = self.next.fetch_add(1, Ordering::SeqCst) as usize;
            self.times[i.min(self.times.len() - 1)]
        }
        fn local(&self, seconds: i64) -> LocalStamp {
            LocalStamp {
                year: 2026,
                month: 3,
                day: 4,
                hour: 5,
                minute: 6,
                second: (seconds % 60) as u32,
            }
        }
    }

    #[test]
    fn same_millisecond_and_clock_rollback_advance_by_one() {
        let g = DefaultPartNumberGenerator::new(Scripted {
            times: vec![10_998, 10_998, 10_500, 20_000],
            next: AtomicI64::new(0),
        });
        assert_eq!(g.generate(), "2026-03-04-05-06-10-998");
        assert_eq!(g.generate(), "2026-03-04-05-06-10-999");
        assert_eq!(g.generate(), "2026-03-04-05-06-11-000");
        assert_eq!(g.generate(), "2026-03-04-05-06-20-000");
    }

    #[test]
    fn last_value_starts_at_zero() {
        let g = DefaultPartNumberGenerator::new(Scripted {
            times: vec![-5_000, 0],
            next: AtomicI64::new(0),
        });
        assert_eq!(g.generate(), "2026-03-04-05-06-00-001");
        assert_eq!(g.generate(), "2026-03-04-05-06-00-002");
    }

    #[test]
    fn concurrent_calls_give_distinct_values() {
        let g = Arc::new(DefaultPartNumberGenerator::new(Scripted {
            times: vec![5_000],
            next: AtomicI64::new(0),
        }));
        let handles: Vec<_> = (0..4)
            .map(|_| {
                let g = Arc::clone(&g);
                std::thread::spawn(move || (0..50).map(|_| g.generate()).collect::<Vec<_>>())
            })
            .collect();
        let mut all: Vec<String> = handles
            .into_iter()
            .flat_map(|h| h.join().unwrap())
            .collect();
        let n = all.len();
        all.sort();
        all.dedup();
        assert_eq!(all.len(), n);
    }

    #[test]
    fn system_generator_has_the_shape_and_never_repeats() {
        let shape = |t: &str| {
            let b = t.as_bytes();
            b.len() == 23
                && b.iter().enumerate().all(|(i, c)| {
                    if [4, 7, 10, 13, 16, 19].contains(&i) {
                        *c == b'-'
                    } else {
                        c.is_ascii_digit()
                    }
                })
        };
        let a = generate_default_part_number();
        let b = generate_default_part_number();
        assert!(shape(&a), "{a}");
        assert!(shape(&b), "{b}");
        assert_ne!(a, b);
    }
}

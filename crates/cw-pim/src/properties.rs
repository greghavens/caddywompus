//! Product properties of a component (part number, description and so on) and default
//! part numbers.
//!
//! Each product property has a key and is stored on the component under a (property set,
//! name) pair: the five core properties live in the component's core set under their own
//! names, every other property in the `PIM` set under its key. [`ComponentProperties`] is
//! that store; the design structure owns where it is persisted.

use std::collections::BTreeMap;
use std::sync::Mutex;

/// The property set holding every product property outside the core set.
pub const PIM_PROPERTY_SET: &str = "PIM";
/// The component core property set. Its name is empty.
pub const CORE_PROPERTY_SET: &str = "";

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
    /// Every product property, in key-table order.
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

    /// The property key.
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

    /// The property for a key; `None` for a key outside the table.
    pub fn from_key(key: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.key() == key)
    }

    /// The (property set, name) pair the property is stored under on a component.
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

/// Errors of the product property accessors.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum PropertyError {
    /// The key is not a product property key.
    UnknownKey(String),
}

/// The properties stored on one component, keyed by (property set, name).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ComponentProperties {
    values: BTreeMap<(String, String), String>,
}

impl ComponentProperties {
    /// An empty store.
    pub fn new() -> Self {
        Self::default()
    }

    /// A raw stored value.
    pub fn get(&self, set: &str, name: &str) -> Option<&str> {
        self.values
            .get(&(set.to_string(), name.to_string()))
            .map(String::as_str)
    }

    /// Stores a raw value.
    pub fn set(&mut self, set: &str, name: &str, value: &str) {
        self.values
            .insert((set.to_string(), name.to_string()), value.to_string());
    }

    /// Every stored (set, name, value), ordered by set then name.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &str, &str)> {
        self.values
            .iter()
            .map(|((s, n), v)| (s.as_str(), n.as_str(), v.as_str()))
    }

    /// A product property by key; an unknown key fails.
    pub fn product_property(&self, key: &str) -> Result<Option<&str>, PropertyError> {
        let property =
            ProductProperty::from_key(key).ok_or_else(|| PropertyError::UnknownKey(key.into()))?;
        let (set, name) = property.storage();
        Ok(self.get(set, name))
    }

    /// Sets a product property by key; an unknown key fails.
    pub fn set_product_property(&mut self, key: &str, value: &str) -> Result<(), PropertyError> {
        let property =
            ProductProperty::from_key(key).ok_or_else(|| PropertyError::UnknownKey(key.into()))?;
        let (set, name) = property.storage();
        self.set(set, name, value);
        Ok(())
    }

    /// The part number.
    pub fn part_number(&self) -> Option<&str> {
        let (set, name) = ProductProperty::PartNumber.storage();
        self.get(set, name)
    }

    /// Sets the part number; an empty value resets it to the component's name.
    pub fn set_part_number(&mut self, value: &str, component_name: &str) {
        let (set, name) = ProductProperty::PartNumber.storage();
        let stored = if value.is_empty() {
            component_name
        } else {
            value
        };
        self.set(set, name, stored);
    }

    /// The description.
    pub fn description(&self) -> Option<&str> {
        let (set, name) = ProductProperty::Description.storage();
        self.get(set, name)
    }

    /// Sets the description.
    pub fn set_description(&mut self, value: &str) {
        let (set, name) = ProductProperty::Description.storage();
        self.set(set, name, value);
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

/// Local calendar time of a millisecond instant.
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
    /// The local calendar time of a millisecond instant (seconds resolution).
    fn local(&self, millis: i64) -> LocalStamp;
}

/// The system clock in the local time zone.
#[derive(Clone, Copy, Debug, Default)]
pub struct SystemClock;

impl PartNumberClock for SystemClock {
    fn now_millis(&self) -> i64 {
        chrono::Utc::now().timestamp_millis()
    }

    fn local(&self, millis: i64) -> LocalStamp {
        use chrono::{Datelike, TimeZone, Timelike};
        let t = chrono::Local
            .timestamp_millis_opt(millis)
            .earliest()
            .unwrap_or_else(|| chrono::Local.timestamp_millis_opt(0).unwrap());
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
/// not later than the previous value (same millisecond or the clock went back) the previous
/// value plus one is used instead. The chosen value is recorded before formatting, and the
/// result is the local time `YYYY-MM-DD-hh-mm-ss-mmm` of that value. Calls are serialized,
/// so values are distinct within the process; nothing is promised across processes.
#[derive(Debug)]
pub struct DefaultPartNumberGenerator<C: PartNumberClock> {
    clock: C,
    previous: Mutex<Option<i64>>,
}

impl<C: PartNumberClock> DefaultPartNumberGenerator<C> {
    /// A generator reading `clock`.
    pub const fn new(clock: C) -> Self {
        Self {
            clock,
            previous: Mutex::new(None),
        }
    }

    /// The next default part number.
    pub fn generate(&self) -> String {
        let millis = {
            let mut previous = self.previous.lock().unwrap_or_else(|e| e.into_inner());
            let now = self.clock.now_millis();
            let chosen = match *previous {
                Some(p) if now <= p => p + 1,
                _ => now,
            };
            *previous = Some(chosen);
            chosen
        };
        let s = self.clock.local(millis);
        format!(
            "{:04}-{:02}-{:02}-{:02}-{:02}-{:02}-{:03}",
            s.year,
            s.month,
            s.day,
            s.hour,
            s.minute,
            s.second,
            millis.rem_euclid(1000)
        )
    }
}

static PROCESS_GENERATOR: DefaultPartNumberGenerator<SystemClock> =
    DefaultPartNumberGenerator::new(SystemClock);

/// The process-wide default part number from the system clock in local time.
pub fn generate_default_part_number() -> String {
    PROCESS_GENERATOR.generate()
}

/// Whether text has the default part-number shape `YYYY-MM-DD-hh-mm-ss-mmm`.
pub fn is_default_part_number(text: &str) -> bool {
    let b = text.as_bytes();
    b.len() == 23
        && b.iter().enumerate().all(|(i, c)| {
            if [4, 7, 10, 13, 16, 19].contains(&i) {
                *c == b'-'
            } else {
                c.is_ascii_digit()
            }
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use std::sync::atomic::{AtomicI64, Ordering};

    #[test]
    fn keys_round_trip_and_unknown_keys_fail() {
        for p in ProductProperty::ALL {
            assert_eq!(ProductProperty::from_key(p.key()), Some(p));
        }
        assert_eq!(ProductProperty::from_key("PartNumber"), None);
        let mut props = ComponentProperties::new();
        assert_eq!(
            props.set_product_property("color", "red"),
            Err(PropertyError::UnknownKey("color".into()))
        );
        assert_eq!(
            props.product_property("color"),
            Err(PropertyError::UnknownKey("color".into()))
        );
    }

    #[test]
    fn core_properties_use_the_core_set_others_the_pim_set() {
        let mut props = ComponentProperties::new();
        props.set_product_property("partNumber", "PN-1").unwrap();
        props.set_product_property("mass", "2 kg").unwrap();
        props.set_product_property("material", "Steel").unwrap();
        props.set_product_property("stockNumber", "S9").unwrap();
        assert_eq!(props.get("", "Part Number"), Some("PN-1"));
        assert_eq!(props.get("", "Mass"), Some("2 kg"));
        assert_eq!(props.get("", "MATERIAL"), Some("Steel"));
        assert_eq!(props.get("PIM", "stockNumber"), Some("S9"));
        assert_eq!(props.product_property("partNumber"), Ok(Some("PN-1")));
        assert_eq!(props.product_property("designer"), Ok(None));
        assert_eq!(props.iter().count(), 4);
    }

    #[test]
    fn empty_part_number_resets_to_the_component_name() {
        let mut props = ComponentProperties::new();
        props.set_part_number("PN-7", "Bracket");
        assert_eq!(props.part_number(), Some("PN-7"));
        props.set_part_number("", "Bracket");
        assert_eq!(props.part_number(), Some("Bracket"));
        props.set_description("steel bracket");
        assert_eq!(props.description(), Some("steel bracket"));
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
        fn local(&self, millis: i64) -> LocalStamp {
            LocalStamp {
                year: 2026,
                month: 3,
                day: 4,
                hour: 5,
                minute: 6,
                second: (millis / 1000 % 60) as u32,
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
        let a = generate_default_part_number();
        let b = generate_default_part_number();
        assert!(is_default_part_number(&a), "{a}");
        assert!(is_default_part_number(&b), "{b}");
        assert_ne!(a, b);
        assert!(!is_default_part_number("2026-3-04-05-06-10-998"));
        assert!(!is_default_part_number("2026-03-04-05-06-10-99x"));
    }
}

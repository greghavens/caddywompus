//! §17 Plastic rules: the [`PlasticRules`] collections (the design's and the local
//! library's), the [`PlasticRule`]s in them, their [`PlasticRuleValue`]s and the built-in
//! library of six rules.
//!
//! A plastic rule describes a moulded part: the plastic material, the nominal wall
//! thickness and the thickness range, the draft angle and its minimum, the nominal
//! fillet radius, the knife-edge threshold, the thickness variation, the reveal height
//! and the clearance. The values are kept as text (the expression, which may use
//! `Thickness`) with their evaluated number in cm (radians for the draft angle); the
//! minimum and maximum thickness and the minimum draft are plain numbers in cm and
//! radians whatever the rule's units.
//!
//! Behaviour (§17, measured): the value setters always fail with code 5 and change
//! nothing; `minimumThickness` must stay positive and below `maximumThickness`, and
//! `maximumThickness` above `minimumThickness` (code 3); a name must not be empty (code 3)
//! but need not be unique; `isDefault` reads false on a design rule and setting it there
//! fails (code 3); `itemByName` fails for a name no rule has (code 3); `item` out of range
//! reads `None` (code 3); `addByCopy` fails for an empty name (code 3) and copies every
//! value. A library rule reports a parent design too (the design the library was opened
//! from). The library default cannot be deleted, nor a design rule a component uses.
//!
//! The library lives in a [`PlasticRuleLibraryStore`]: every collection opened on one
//! store sees the same rules; a store opened on a profile file writes every change back.

use std::cell::RefCell;
use std::path::{Path, PathBuf};
use std::rc::{Rc, Weak};

use crate::error::SheetMetalError;
use crate::value::api;

const BAD_INDEX_MSG: &str = "the collection has no plastic rule at that index";
const NAME_NOT_FOUND_MSG: &str = "no plastic rule has that name";
const EMPTY_NAME_MSG: &str = "a plastic rule needs a name";
const NO_SOURCE_MSG: &str = "a copy needs a plastic rule to copy";
const MIN_NOT_POSITIVE_MSG: &str = "the minimum thickness must be above zero";
const MIN_NOT_BELOW_MAX_MSG: &str = "the minimum thickness must be below the maximum thickness";
const MAX_NOT_ABOVE_MIN_MSG: &str = "the maximum thickness must be above the minimum thickness";
const DESIGN_DEFAULT_MSG: &str = "only a library plastic rule can be made the default";
const DELETE_DEFAULT_MSG: &str = "the default plastic rule of the library cannot be deleted";
const DELETE_USED_MSG: &str = "a plastic rule a component uses cannot be deleted";
const VALUE_READ_ONLY_MSG: &str = "plastic rule values cannot be changed";
const NO_COLLECTION_MSG: &str = "the plastic rule is not in a collection";

/// A material a plastic rule names: its display name and its id in the material library.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MaterialRef {
    /// The material's display name.
    pub name: String,
    /// The material's id in the material library.
    pub id: String,
}

/// The rule values, in the order the rule lists them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlasticValueKind {
    /// The nominal wall thickness (`thickness`).
    Thickness,
    /// The allowed thickness variation (`thicknessVariation`).
    ThicknessVariation,
    /// The draft angle (`draftAngle`); its number is in radians.
    DraftAngle,
    /// The nominal fillet radius (`nominalRadius`).
    NominalRadius,
    /// The knife-edge threshold (`knifeEdgeThreshold`).
    KnifeEdgeThreshold,
    /// The reveal height (`revealHeight`).
    RevealHeight,
    /// The clearance (`clearance`).
    Clearance,
}

impl PlasticValueKind {
    const ALL: [Self; 7] = [
        Self::Thickness,
        Self::ThicknessVariation,
        Self::DraftAngle,
        Self::NominalRadius,
        Self::KnifeEdgeThreshold,
        Self::RevealHeight,
        Self::Clearance,
    ];

    const fn index(self) -> usize {
        self as usize
    }
}

#[derive(Clone, Debug)]
struct RuleData {
    name: String,
    guid: Option<String>,
    units: String,
    material: Option<MaterialRef>,
    minimum_thickness: f64,
    maximum_thickness: f64,
    minimum_draft_angle: f64,
    /// Each value's expression and its evaluated number (cm, or radians for the draft).
    values: [(String, f64); 7],
    users: Vec<Weak<()>>,
    deleted: bool,
}

impl RuleData {
    fn in_use(&self) -> bool {
        self.users.iter().any(|user| user.strong_count() > 0)
    }
}

/// Which collection a rule is in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlasticCollectionMode {
    /// `Design.designPlasticRules`.
    Design,
    /// `Design.libraryPlasticRules`.
    Library,
}

#[derive(Debug)]
struct Shared {
    mode: PlasticCollectionMode,
    rules: Vec<Rc<RefCell<RuleData>>>,
    /// The library default, by name.
    default_name: Option<String>,
    file: Option<(PathBuf, String)>,
}

impl Shared {
    fn persist(&mut self) -> Result<(), SheetMetalError> {
        let text = library_text(self);
        let Some((path, saved)) = &mut self.file else {
            return Ok(());
        };
        if *saved == text {
            return Ok(());
        }
        let partial = path.with_extension("partial");
        std::fs::write(&partial, &text)
            .and_then(|()| std::fs::rename(&partial, &*path))
            .map_err(|error| SheetMetalError::Storage(error.to_string()))?;
        *saved = text;
        Ok(())
    }
}

/// The first line of a plastic rule library profile file.
const LIBRARY_FILE_HEADER: &str = "caddywompus plastic rule library 1";

fn library_text(shared: &Shared) -> String {
    use std::fmt::Write as _;
    let mut text = format!("{LIBRARY_FILE_HEADER}\n");
    let _ = writeln!(
        text,
        "default {}",
        shared.default_name.as_deref().unwrap_or("")
    );
    for rule in &shared.rules {
        let rule = rule.borrow();
        let _ = writeln!(text, "rule\nname {}\nunits {}", rule.name, rule.units);
        if let Some(guid) = &rule.guid {
            let _ = writeln!(text, "guid {guid}");
        }
        if let Some(material) = &rule.material {
            let _ = writeln!(text, "material {}\t{}", material.id, material.name);
        }
        let _ = writeln!(
            text,
            "range {:?} {:?} {:?}",
            rule.minimum_thickness, rule.maximum_thickness, rule.minimum_draft_angle
        );
        for (index, (expression, value)) in rule.values.iter().enumerate() {
            let _ = writeln!(text, "value{index} {value:?}\t{expression}");
        }
        text.push_str("end\n");
    }
    text
}

type ParsedLibrary = (Vec<Rc<RefCell<RuleData>>>, Option<String>);

fn parse_library(text: &str) -> Option<ParsedLibrary> {
    let mut lines = text.lines();
    if lines.next()? != LIBRARY_FILE_HEADER {
        return None;
    }
    let default = lines.next()?.strip_prefix("default ")?;
    let default = (!default.is_empty()).then(|| default.to_owned());
    let mut rules = Vec::new();
    while let Some(line) = lines.next() {
        if line != "rule" {
            return None;
        }
        let mut data = RuleData {
            name: String::new(),
            guid: None,
            units: String::new(),
            material: None,
            minimum_thickness: 0.0,
            maximum_thickness: 0.0,
            minimum_draft_angle: 0.0,
            values: Default::default(),
            users: Vec::new(),
            deleted: false,
        };
        loop {
            let line = lines.next()?;
            if line == "end" {
                break;
            }
            let (key, value) = line.split_once(' ').unwrap_or((line, ""));
            match key {
                "name" => data.name = value.to_owned(),
                "units" => data.units = value.to_owned(),
                "guid" => data.guid = Some(value.to_owned()),
                "material" => {
                    let (id, name) = value.split_once('\t')?;
                    data.material = Some(MaterialRef {
                        name: name.to_owned(),
                        id: id.to_owned(),
                    });
                }
                "range" => {
                    let mut parts = value.split(' ');
                    data.minimum_thickness = parts.next()?.parse().ok()?;
                    data.maximum_thickness = parts.next()?.parse().ok()?;
                    data.minimum_draft_angle = parts.next()?.parse().ok()?;
                }
                _ => {
                    let index: usize = key.strip_prefix("value")?.parse().ok()?;
                    let (number, expression) = value.split_once('\t')?;
                    *data.values.get_mut(index)? = (expression.to_owned(), number.parse().ok()?);
                }
            }
        }
        if data.name.is_empty() || !matches!(data.units.as_str(), "mm" | "in") {
            return None;
        }
        rules.push(Rc::new(RefCell::new(data)));
    }
    Some((rules, default))
}

// ---------------------------------------------------------------------------
// The built-in library
// ---------------------------------------------------------------------------

/// One built-in rule: name, GUID, units, material (name, id), min and max thickness (cm),
/// then the seven values as (expression, number).
struct BuiltIn {
    name: &'static str,
    guid: &'static str,
    units: &'static str,
    material: (&'static str, &'static str),
    range: (f64, f64),
    values: [(&'static str, f64); 7],
}

/// The minimum draft angle of every built-in rule: half a degree, as stored.
const BUILT_IN_MINIMUM_DRAFT: f64 = 0.008_726_75;

const ABS: (&str, &str) = ("ABS Plastic", "PrismMaterial-022");
const NYLON: (&str, &str) = ("Nylon 6", "PrismMaterial-223");
const PP: (&str, &str) = ("Polypropylene", "PrismMaterial-276");

/// The metric values after the thickness (the same for the three metric rules but the
/// thickness-relative ones).
const fn metric(thickness: (&'static str, f64)) -> [(&'static str, f64); 7] {
    [
        thickness,
        ("0.2*Thickness", 0.2 * thickness.1),
        ("2.00 deg", 0.034_907),
        ("0.5*Thickness", 0.5 * thickness.1),
        ("1.00 mm", 0.1),
        ("0.50 mm", 0.05),
        ("0.10 mm", 0.01),
    ]
}

const INCH: [(&str, f64); 7] = [
    ("0.10 in", 0.254),
    ("0.2*Thickness", 0.0508),
    ("2.00 deg", 0.034_907),
    ("0.5*Thickness", 0.127),
    ("0.04 in", 0.1016),
    ("0.02 in", 0.0508),
    ("0.004 in", 0.01016),
];

const BUILT_INS: [BuiltIn; 6] = [
    BuiltIn {
        name: "ABS (1.5mm)",
        guid: "A6AAE476-7F06-4226-8B49-55629D8A04E6",
        units: "mm",
        material: ABS,
        range: (0.12, 0.35),
        values: metric(("1.50 mm", 0.15)),
    },
    BuiltIn {
        name: "Nylon (PA6) (2.5mm)",
        guid: "217963EF-BBDA-4968-B708-4DCBD17A2171",
        units: "mm",
        material: NYLON,
        range: (0.08, 0.3),
        values: metric(("2.50 mm", 0.25)),
    },
    BuiltIn {
        name: "Polypropylene (PP) (3 mm)",
        guid: "57D1A8B9-83B9-4BD4-AF8B-C0479F71694A",
        units: "mm",
        material: PP,
        range: (0.08, 0.38),
        values: metric(("3.00 mm", 0.3)),
    },
    BuiltIn {
        name: "ABS (0.1 in)",
        guid: "1BDAB504-F3D1-48AF-B1A8-412ADF0EF3F1",
        units: "in",
        material: ABS,
        range: (0.12, 0.35),
        values: INCH,
    },
    BuiltIn {
        name: "Nylon (PA6) (0.1 in)",
        guid: "60D16A86-966A-4D10-893B-C59459A8E30E",
        units: "in",
        material: NYLON,
        range: (0.08, 0.3),
        values: INCH,
    },
    BuiltIn {
        name: "Polypropylene (PP) (0.1 in)",
        guid: "60488C7C-3740-4098-8A3C-EBE4DC3E4D63",
        units: "in",
        material: PP,
        range: (0.08, 0.38),
        values: INCH,
    },
];

fn built_in_rules() -> Vec<Rc<RefCell<RuleData>>> {
    BUILT_INS
        .iter()
        .map(|b| {
            Rc::new(RefCell::new(RuleData {
                name: b.name.to_owned(),
                guid: Some(b.guid.to_owned()),
                units: b.units.to_owned(),
                material: Some(MaterialRef {
                    name: b.material.0.to_owned(),
                    id: b.material.1.to_owned(),
                }),
                minimum_thickness: b.range.0,
                maximum_thickness: b.range.1,
                minimum_draft_angle: BUILT_IN_MINIMUM_DRAFT,
                values: b.values.map(|(e, v)| (e.to_owned(), v)),
                users: Vec::new(),
                deleted: false,
            }))
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Collections
// ---------------------------------------------------------------------------

/// The user's local plastic rule library as stored: every collection opened on the same
/// store reads and edits the same rules. A new store holds the clean-profile state: the
/// six built-in rules with the first as the default.
#[derive(Clone, Debug)]
pub struct PlasticRuleLibraryStore {
    shared: Rc<RefCell<Shared>>,
}

impl Default for PlasticRuleLibraryStore {
    fn default() -> Self {
        Self::new()
    }
}

impl PlasticRuleLibraryStore {
    /// A store in the clean-profile state.
    #[must_use]
    pub fn new() -> Self {
        Self {
            shared: Rc::new(RefCell::new(Shared {
                mode: PlasticCollectionMode::Library,
                rules: built_in_rules(),
                default_name: Some(BUILT_INS[0].name.to_owned()),
                file: None,
            })),
        }
    }

    /// The library kept in the profile file at `path`, or the clean-profile state (written
    /// there) when there is no file yet. Every later change is written back.
    ///
    /// # Errors
    /// [`SheetMetalError::Storage`] when the file cannot be read or written, or does not
    /// hold a plastic rule library.
    pub fn open(path: &Path) -> Result<Self, SheetMetalError> {
        let store = Self::new();
        match std::fs::read_to_string(path) {
            Ok(text) => {
                let (rules, default) = parse_library(&text).ok_or_else(|| {
                    SheetMetalError::Storage(format!(
                        "{} does not hold a plastic rule library",
                        path.display()
                    ))
                })?;
                let mut shared = store.shared.borrow_mut();
                shared.rules = rules;
                shared.default_name = default;
                shared.file = Some((path.to_owned(), text));
            }
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {
                let mut shared = store.shared.borrow_mut();
                shared.file = Some((path.to_owned(), String::new()));
                shared.persist()?;
            }
            Err(error) => return Err(SheetMetalError::Storage(error.to_string())),
        }
        Ok(store)
    }
}

/// A plastic rule collection: `Design.designPlasticRules` or `Design.libraryPlasticRules`.
#[derive(Clone, Debug)]
pub struct PlasticRules {
    shared: Rc<RefCell<Shared>>,
    /// The design the collection was reached from (`parentDesign` of its rules).
    design_name: String,
}

impl PlasticRules {
    /// Reopen an embedded collection under the current document name.
    ///
    /// # Errors
    /// Damaged definitions or a profile preference in a design.
    pub fn restore_design(name: &str, text: &str) -> Result<Self, SheetMetalError> {
        let Some((rules, None)) = parse_library(text) else {
            return Err(SheetMetalError::Storage(
                "invalid plastic rule record".into(),
            ));
        };
        let set = Self::design(name);
        set.shared.borrow_mut().rules = rules;
        Ok(set)
    }
    /// Serialize just the document definitions. Live bindings are rebuilt from component ids.
    ///
    /// # Errors
    /// A library or a text field containing a record separator.
    pub fn design_record(&self) -> Result<String, SheetMetalError> {
        let book = self.shared.borrow();
        if book.mode != PlasticCollectionMode::Design
            || book.rules.iter().any(|item| {
                let rule = item.borrow();
                rule.name.contains(['\r', '\n'])
                    || rule.material.as_ref().is_some_and(|m| {
                        m.name.contains(['\r', '\n']) || m.id.contains(['\r', '\n', '\t'])
                    })
            })
        {
            return Err(SheetMetalError::Storage(
                "invalid plastic rule definition".into(),
            ));
        }
        Ok(library_text(&book))
    }
    /// Whether both handles belong to the same local store.
    #[must_use]
    pub fn same_collection(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.shared, &other.shared)
    }

    /// An empty design collection of the design named `design_name`.
    #[must_use]
    pub fn design(design_name: &str) -> Self {
        Self {
            shared: Rc::new(RefCell::new(Shared {
                mode: PlasticCollectionMode::Design,
                rules: Vec::new(),
                default_name: None,
                file: None,
            })),
            design_name: design_name.to_owned(),
        }
    }

    /// The library as seen from the design named `design_name`, opened on `store`.
    #[must_use]
    pub fn library(store: &PlasticRuleLibraryStore, design_name: &str) -> Self {
        Self {
            shared: Rc::clone(&store.shared),
            design_name: design_name.to_owned(),
        }
    }

    /// Which collection this is.
    #[must_use]
    pub fn mode(&self) -> PlasticCollectionMode {
        self.shared.borrow().mode
    }

    fn handle(&self, data: Rc<RefCell<RuleData>>) -> PlasticRule {
        PlasticRule {
            data,
            collection: Rc::downgrade(&self.shared),
            design_name: self.design_name.clone(),
        }
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.shared.borrow().rules.len()
    }

    /// `item`: the rule at `index`; out of range `None` with last error code 3.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<PlasticRule> {
        api(|| {
            let data = self
                .shared
                .borrow()
                .rules
                .get(index)
                .cloned()
                .ok_or(SheetMetalError::BadApi(BAD_INDEX_MSG))?;
            Ok(self.handle(data))
        })
        .ok()
    }

    /// `itemByName`: the first rule with exactly this name.
    ///
    /// # Errors
    /// Code 3 when no rule has the name.
    pub fn item_by_name(&self, name: &str) -> Result<PlasticRule, SheetMetalError> {
        api(|| {
            let data = self
                .shared
                .borrow()
                .rules
                .iter()
                .find(|rule| rule.borrow().name == name)
                .cloned()
                .ok_or(SheetMetalError::BadApi(NAME_NOT_FOUND_MSG))?;
            Ok(self.handle(data))
        })
    }

    /// `addByCopy(existingPlasticRule, name)`: a copy of a library or design rule, with
    /// every value, in this collection.
    ///
    /// # Errors
    /// Code 3 for a missing source or an empty name; the deleted-object error for a
    /// deleted source.
    pub fn add_by_copy(
        &self,
        source: Option<&PlasticRule>,
        name: &str,
    ) -> Result<PlasticRule, SheetMetalError> {
        api(|| {
            let source = source.ok_or(SheetMetalError::BadApi(NO_SOURCE_MSG))?;
            if name.is_empty() {
                return Err(SheetMetalError::BadApi(EMPTY_NAME_MSG));
            }
            if source.data.borrow().deleted {
                return Err(SheetMetalError::Deleted);
            }
            let mut copy = source.data.borrow().clone();
            copy.name = name.to_owned();
            copy.users.clear();
            if self.mode() == PlasticCollectionMode::Design {
                copy.guid = None;
            }
            let data = Rc::new(RefCell::new(copy));
            let mut shared = self.shared.borrow_mut();
            shared.rules.push(Rc::clone(&data));
            shared.persist()?;
            drop(shared);
            Ok(self.handle(data))
        })
    }
}

// ---------------------------------------------------------------------------
// Rules
// ---------------------------------------------------------------------------

/// `PlasticRule`: a handle onto a rule of a collection.
#[derive(Clone, Debug)]
pub struct PlasticRule {
    data: Rc<RefCell<RuleData>>,
    collection: Weak<RefCell<Shared>>,
    design_name: String,
}

impl PlasticRule {
    /// Compare by definition, independent of the displayed name.
    #[must_use]
    pub fn same_rule(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.data, &other.data)
    }
    /// Deleted handles cannot be reassigned.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        !self.data.borrow().deleted
    }

    /// The member boundary: a deleted rule fails first; after a member that succeeds, a
    /// library kept in a profile file is written back when it changed.
    fn api<R>(
        &self,
        member: impl FnOnce() -> Result<R, SheetMetalError>,
    ) -> Result<R, SheetMetalError> {
        api(|| {
            if self.data.borrow().deleted {
                return Err(SheetMetalError::Deleted);
            }
            let result = member()?;
            if let Some(shared) = self.collection.upgrade() {
                shared.borrow_mut().persist()?;
            }
            Ok(result)
        })
    }

    fn shared(&self) -> Result<Rc<RefCell<Shared>>, SheetMetalError> {
        self.collection
            .upgrade()
            .ok_or(SheetMetalError::InternalValidation(NO_COLLECTION_MSG))
    }

    /// `name`.
    #[must_use]
    pub fn name(&self) -> String {
        self.data.borrow().name.clone()
    }

    /// `name` setter: any non-empty name, also one another rule has.
    ///
    /// # Errors
    /// Code 3 for an empty name.
    pub fn set_name(&self, name: &str) -> Result<(), SheetMetalError> {
        self.api(|| {
            if name.is_empty() {
                return Err(SheetMetalError::BadApi(EMPTY_NAME_MSG));
            }
            let old = std::mem::replace(&mut self.data.borrow_mut().name, name.to_owned());
            // The library default follows its rule by name.
            if let Ok(shared) = self.shared() {
                let mut shared = shared.borrow_mut();
                if shared.default_name.as_deref() == Some(old.as_str()) {
                    shared.default_name = Some(name.to_owned());
                }
            }
            Ok(())
        })
    }

    /// `units`: `"mm"` or `"in"`, fixed when the rule was made.
    #[must_use]
    pub fn units(&self) -> String {
        self.data.borrow().units.clone()
    }

    /// `material`.
    #[must_use]
    pub fn material(&self) -> Option<MaterialRef> {
        self.data.borrow().material.clone()
    }

    /// `material` setter.
    ///
    /// # Errors
    /// The deleted-object error.
    pub fn set_material(&self, material: Option<MaterialRef>) -> Result<(), SheetMetalError> {
        self.api(|| {
            self.data.borrow_mut().material = material;
            Ok(())
        })
    }

    /// `minimumThickness` (cm).
    #[must_use]
    pub fn minimum_thickness(&self) -> f64 {
        self.data.borrow().minimum_thickness
    }

    /// `minimumThickness` setter: positive and below the maximum.
    ///
    /// # Errors
    /// Code 3 otherwise.
    pub fn set_minimum_thickness(&self, value: f64) -> Result<(), SheetMetalError> {
        self.api(|| {
            let mut data = self.data.borrow_mut();
            if value >= data.maximum_thickness {
                return Err(SheetMetalError::BadApi(MIN_NOT_BELOW_MAX_MSG));
            }
            if value <= 0.0 {
                return Err(SheetMetalError::BadApi(MIN_NOT_POSITIVE_MSG));
            }
            data.minimum_thickness = value;
            Ok(())
        })
    }

    /// `maximumThickness` (cm).
    #[must_use]
    pub fn maximum_thickness(&self) -> f64 {
        self.data.borrow().maximum_thickness
    }

    /// `maximumThickness` setter: above the minimum.
    ///
    /// # Errors
    /// Code 3 otherwise.
    pub fn set_maximum_thickness(&self, value: f64) -> Result<(), SheetMetalError> {
        self.api(|| {
            let mut data = self.data.borrow_mut();
            if value <= data.minimum_thickness {
                return Err(SheetMetalError::BadApi(MAX_NOT_ABOVE_MIN_MSG));
            }
            data.maximum_thickness = value;
            Ok(())
        })
    }

    /// `minimumDraftAngle` (radians).
    #[must_use]
    pub fn minimum_draft_angle(&self) -> f64 {
        self.data.borrow().minimum_draft_angle
    }

    /// `minimumDraftAngle` setter.
    ///
    /// # Errors
    /// The deleted-object error.
    pub fn set_minimum_draft_angle(&self, value: f64) -> Result<(), SheetMetalError> {
        self.api(|| {
            self.data.borrow_mut().minimum_draft_angle = value;
            Ok(())
        })
    }

    fn value(&self, kind: PlasticValueKind) -> PlasticRuleValue {
        PlasticRuleValue {
            rule: self.clone(),
            kind,
        }
    }

    /// `thickness`.
    #[must_use]
    pub fn thickness(&self) -> PlasticRuleValue {
        self.value(PlasticValueKind::Thickness)
    }

    /// `thicknessVariation`.
    #[must_use]
    pub fn thickness_variation(&self) -> PlasticRuleValue {
        self.value(PlasticValueKind::ThicknessVariation)
    }

    /// `draftAngle` (its number in radians).
    #[must_use]
    pub fn draft_angle(&self) -> PlasticRuleValue {
        self.value(PlasticValueKind::DraftAngle)
    }

    /// `nominalRadius`.
    #[must_use]
    pub fn nominal_radius(&self) -> PlasticRuleValue {
        self.value(PlasticValueKind::NominalRadius)
    }

    /// `knifeEdgeThreshold`.
    #[must_use]
    pub fn knife_edge_threshold(&self) -> PlasticRuleValue {
        self.value(PlasticValueKind::KnifeEdgeThreshold)
    }

    /// `revealHeight`.
    #[must_use]
    pub fn reveal_height(&self) -> PlasticRuleValue {
        self.value(PlasticValueKind::RevealHeight)
    }

    /// `clearance`.
    #[must_use]
    pub fn clearance(&self) -> PlasticRuleValue {
        self.value(PlasticValueKind::Clearance)
    }

    /// Every value, in listing order.
    #[must_use]
    pub fn values(&self) -> Vec<PlasticRuleValue> {
        PlasticValueKind::ALL.map(|kind| self.value(kind)).to_vec()
    }

    /// `parentDesign`: the design the collection was reached from, for library rules too.
    #[must_use]
    pub fn parent_design(&self) -> Option<String> {
        self.collection.upgrade().map(|_| self.design_name.clone())
    }

    /// Whether the rule is in the library.
    #[must_use]
    pub fn is_library(&self) -> bool {
        self.collection
            .upgrade()
            .is_some_and(|shared| shared.borrow().mode == PlasticCollectionMode::Library)
    }

    /// `isDefault`: true for the library default; false on a design rule.
    ///
    /// # Errors
    /// The deleted-object error.
    pub fn is_default(&self) -> Result<bool, SheetMetalError> {
        self.api(|| {
            let shared = self.shared()?;
            let shared = shared.borrow();
            Ok(shared.mode == PlasticCollectionMode::Library
                && shared.default_name.as_deref() == Some(self.data.borrow().name.as_str()))
        })
    }

    /// `isDefault` setter: library rules only; `true` makes this rule the default, `false`
    /// on the default leaves the library without one.
    ///
    /// # Errors
    /// Code 3 on a design rule.
    pub fn set_is_default(&self, value: bool) -> Result<(), SheetMetalError> {
        self.api(|| {
            let shared = self.shared()?;
            let mut shared = shared.borrow_mut();
            if shared.mode != PlasticCollectionMode::Library {
                return Err(SheetMetalError::BadApi(DESIGN_DEFAULT_MSG));
            }
            let name = self.data.borrow().name.clone();
            if value {
                shared.default_name = Some(name);
            } else if shared.default_name.as_deref() == Some(name.as_str()) {
                shared.default_name = None;
            }
            Ok(())
        })
    }

    /// `isUsed`: whether a component uses the rule (always false for a library rule).
    #[must_use]
    pub fn is_used(&self) -> bool {
        self.data.borrow().in_use()
    }

    /// `deleteMe`.
    ///
    /// # Errors
    /// Code 3 for the library default and for a design rule a component uses.
    pub fn delete_me(&self) -> Result<bool, SheetMetalError> {
        self.api(|| {
            let shared = self.shared()?;
            let name = self.data.borrow().name.clone();
            {
                let shared = shared.borrow();
                if shared.mode == PlasticCollectionMode::Library {
                    if shared.default_name.as_deref() == Some(name.as_str()) {
                        return Err(SheetMetalError::BadApi(DELETE_DEFAULT_MSG));
                    }
                } else if self.data.borrow().in_use() {
                    return Err(SheetMetalError::BadApi(DELETE_USED_MSG));
                }
            }
            shared
                .borrow_mut()
                .rules
                .retain(|rule| !Rc::ptr_eq(rule, &self.data));
            self.data.borrow_mut().deleted = true;
            Ok(true)
        })
    }

    /// The stored identity GUID; `None` for a design copy.
    #[must_use]
    pub fn guid(&self) -> Option<String> {
        self.data.borrow().guid.clone()
    }
}

/// A component's assignment of a plastic rule (`Component.activePlasticRule`): while the
/// binding holds a rule, the rule is in use.
#[derive(Debug, Default)]
pub struct PlasticRuleBinding {
    user: Rc<()>,
    rule: Option<PlasticRule>,
}

impl PlasticRuleBinding {
    /// The bound rule.
    #[must_use]
    pub const fn rule(&self) -> Option<&PlasticRule> {
        self.rule.as_ref()
    }

    /// Binds `rule` in place of the current one.
    pub fn set(&mut self, rule: Option<PlasticRule>) {
        if let Some(old) = self.rule.take() {
            old.data
                .borrow_mut()
                .users
                .retain(|user| !std::ptr::eq(user.as_ptr(), Rc::as_ptr(&self.user)));
        }
        if let Some(new) = &rule {
            new.data.borrow_mut().users.push(Rc::downgrade(&self.user));
        }
        self.rule = rule;
    }
}

impl Drop for PlasticRuleBinding {
    fn drop(&mut self) {
        self.set(None);
    }
}

/// `PlasticRuleValue`: one value of a rule.
#[derive(Clone, Debug)]
pub struct PlasticRuleValue {
    rule: PlasticRule,
    kind: PlasticValueKind,
}

impl PlasticRuleValue {
    /// Which value this is.
    #[must_use]
    pub const fn kind(&self) -> PlasticValueKind {
        self.kind
    }

    /// `expression`: the stored text.
    #[must_use]
    pub fn expression(&self) -> String {
        self.rule.data.borrow().values[self.kind.index()].0.clone()
    }

    /// `value`: the stored number in cm (radians for the draft angle).
    #[must_use]
    pub fn value(&self) -> f64 {
        self.rule.data.borrow().values[self.kind.index()].1
    }

    /// `expression` setter: always fails (code 5) and changes nothing.
    ///
    /// # Errors
    /// Always code 5.
    pub fn set_expression(&self, _expression: &str) -> Result<(), SheetMetalError> {
        api(|| Err(SheetMetalError::OperationFailed(VALUE_READ_ONLY_MSG)))
    }

    /// `value` setter: always fails (code 5) and changes nothing.
    ///
    /// # Errors
    /// Always code 5.
    pub fn set_value(&self, _value: f64) -> Result<(), SheetMetalError> {
        api(|| Err(SheetMetalError::OperationFailed(VALUE_READ_ONLY_MSG)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::{FeatureErrorCode, get_last_error};

    fn library() -> PlasticRules {
        PlasticRules::library(&PlasticRuleLibraryStore::new(), "Design")
    }

    #[test]
    fn the_built_in_library_holds_the_measured_rules() {
        let lib = library();
        assert_eq!(lib.count(), 6);
        let names: Vec<String> = (0..6).map(|i| lib.item(i).unwrap().name()).collect();
        assert_eq!(
            names,
            [
                "ABS (1.5mm)",
                "Nylon (PA6) (2.5mm)",
                "Polypropylene (PP) (3 mm)",
                "ABS (0.1 in)",
                "Nylon (PA6) (0.1 in)",
                "Polypropylene (PP) (0.1 in)"
            ]
        );
        let first = lib.item(0).unwrap();
        assert!(first.is_default().unwrap());
        assert!(!lib.item(1).unwrap().is_default().unwrap());
        assert_eq!(first.units(), "mm");
        assert_eq!(
            first.material(),
            Some(MaterialRef {
                name: "ABS Plastic".into(),
                id: "PrismMaterial-022".into()
            })
        );
        assert_eq!(first.minimum_thickness(), 0.12);
        assert_eq!(first.maximum_thickness(), 0.35);
        assert_eq!(first.minimum_draft_angle(), 0.008_726_75);
        let expressions: Vec<String> = first
            .values()
            .iter()
            .map(PlasticRuleValue::expression)
            .collect();
        assert_eq!(
            expressions,
            [
                "1.50 mm",
                "0.2*Thickness",
                "2.00 deg",
                "0.5*Thickness",
                "1.00 mm",
                "0.50 mm",
                "0.10 mm"
            ]
        );
        let numbers: Vec<f64> = first.values().iter().map(PlasticRuleValue::value).collect();
        assert_eq!(numbers, [0.15, 0.03, 0.034_907, 0.075, 0.1, 0.05, 0.01]);
        let inch = lib.item(5).unwrap();
        assert_eq!(inch.units(), "in");
        assert_eq!(inch.material().unwrap().id, "PrismMaterial-276");
        assert_eq!(inch.minimum_thickness(), 0.08);
        assert_eq!(inch.maximum_thickness(), 0.38);
        let numbers: Vec<f64> = inch.values().iter().map(PlasticRuleValue::value).collect();
        assert_eq!(
            numbers,
            [0.254, 0.0508, 0.034_907, 0.127, 0.1016, 0.0508, 0.01016]
        );
        assert_eq!(inch.clearance().expression(), "0.004 in");
        // A library rule reports the design it was reached from.
        assert_eq!(first.parent_design().as_deref(), Some("Design"));
        assert!(!first.is_used());
    }

    #[test]
    fn copies_lookups_and_setters_behave_as_measured() {
        let lib = library();
        let design = PlasticRules::design("Design");
        assert_eq!(design.count(), 0);
        assert!(design.item(0).is_none());
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        let copy = design.add_by_copy(lib.item(0).as_ref(), "Copy A").unwrap();
        let inch = design.add_by_copy(lib.item(3).as_ref(), "Copy B").unwrap();
        assert_eq!(design.count(), 2);
        assert_eq!(copy.thickness().expression(), "1.50 mm");
        assert_eq!(inch.thickness().value(), 0.254);
        assert!(!copy.is_default().unwrap());
        assert!(!copy.is_used());
        assert_eq!(copy.guid(), None);
        // Failures.
        let err = design.add_by_copy(lib.item(0).as_ref(), "").unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = design.add_by_copy(None, "X").unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = design.item_by_name("nope").unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(design.item_by_name("Copy B").unwrap().name(), "Copy B");
        let err = copy.set_minimum_thickness(0.5).unwrap_err();
        assert_eq!(err.message(), MIN_NOT_BELOW_MAX_MSG);
        let err = copy.set_maximum_thickness(0.01).unwrap_err();
        assert_eq!(err.message(), MAX_NOT_ABOVE_MIN_MSG);
        let err = copy.set_minimum_thickness(-1.0).unwrap_err();
        assert_eq!(err.message(), MIN_NOT_POSITIVE_MSG);
        assert_eq!(copy.minimum_thickness(), 0.12);
        let err = copy.thickness().set_expression("3 mm").unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::OperationFailed);
        assert_eq!(copy.thickness().expression(), "1.50 mm");
        // A duplicate name is accepted.
        copy.set_name("Copy B").unwrap();
        assert_eq!(copy.name(), "Copy B");
        let err = copy.set_name("").unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = copy.set_is_default(true).unwrap_err();
        assert_eq!(err.message(), DESIGN_DEFAULT_MSG);
        assert!(copy.delete_me().unwrap());
        assert_eq!(design.count(), 1);
        assert_eq!(copy.name(), "Copy B");
        assert_eq!(
            copy.set_name("again").unwrap_err().code(),
            FeatureErrorCode::UnderlyingObjectDeletedError
        );
    }

    #[test]
    fn a_used_rule_and_the_library_default_stay() {
        let lib = library();
        let err = lib.item(0).unwrap().delete_me().unwrap_err();
        assert_eq!(err.message(), DELETE_DEFAULT_MSG);
        lib.item(1).unwrap().set_is_default(true).unwrap();
        assert!(!lib.item(0).unwrap().is_default().unwrap());
        assert!(lib.item(0).unwrap().delete_me().unwrap());
        assert_eq!(lib.count(), 5);
        let design = PlasticRules::design("Design");
        let rule = design.add_by_copy(lib.item(0).as_ref(), "Mine").unwrap();
        let mut binding = PlasticRuleBinding::default();
        binding.set(Some(rule.clone()));
        assert!(rule.is_used());
        assert_eq!(rule.delete_me().unwrap_err().message(), DELETE_USED_MSG);
        drop(binding);
        assert!(!rule.is_used());
        assert!(rule.delete_me().unwrap());
    }

    #[test]
    fn a_library_profile_file_keeps_every_change() {
        let dir = std::env::temp_dir().join(format!("cw-plastic-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("plastic.rules");
        let _ = std::fs::remove_file(&path);
        {
            let store = PlasticRuleLibraryStore::open(&path).unwrap();
            let lib = PlasticRules::library(&store, "D");
            lib.item(2).unwrap().set_is_default(true).unwrap();
            lib.add_by_copy(lib.item(0).as_ref(), "Extra").unwrap();
            lib.item(1).unwrap().set_maximum_thickness(0.5).unwrap();
        }
        let store = PlasticRuleLibraryStore::open(&path).unwrap();
        let lib = PlasticRules::library(&store, "D");
        assert_eq!(lib.count(), 7);
        assert!(lib.item(2).unwrap().is_default().unwrap());
        assert_eq!(lib.item(6).unwrap().name(), "Extra");
        assert_eq!(lib.item(6).unwrap().thickness().expression(), "1.50 mm");
        assert_eq!(lib.item(1).unwrap().maximum_thickness(), 0.5);
        assert_eq!(lib.item(0).unwrap().material().unwrap().name, "ABS Plastic");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}

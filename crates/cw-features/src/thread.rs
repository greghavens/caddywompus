//! Thread data query and thread feature surface (M–Z §14).
//!
//! A thread feature attaches thread information to a cylindrical face or to a
//! tapped hole. The hole-owned thread is a hidden [`FeatureClass::Thread`]
//! feature (§14.3): it is created *without* a timeline node and its stored state
//! carries the owning hole. The thread data tables (§14.2) are the static
//! [`crate::hole_tables`] tree walked here: families → sizes → designations →
//! entries, with the designation ranges carrying the nesting.
//!
//! Units: every diameter and pitch the API reports is converted to centimetres
//! (the model unit) by multiplying by the family's unit factor — `in` × 2.54,
//! `mm` × 0.1, anything else × 1.0 (M–Z §14.2, case-insensitive match).
//!
//! A thread face is described by
//! [`ThreadFace`]: the three facts the add-time checks need
//! ([`ThreadFace::is_cylindrical`], [`ThreadFace::outside_sense`],
//! [`ThreadFace::axial_length_cm`]).

use crate::component::Component;
use crate::error::FeatureError;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::hole_tables::{
    THREAD_DESIGNS, THREAD_ENTRIES, THREAD_FAMILIES, THREAD_FAMILY_SIZES, THREAD_SIZES,
};

const ANGLE_FACTOR: f64 = 0.017453292519943295;

/// The display name of the library the built-in thread tables belong to (the
/// empty hub-library id).
pub const SHARED_THREAD_LIBRARY_NAME: &str = "Shared Library";

/// The centimetre factor of a table family's unit (M–Z §14.2).
const fn unit_factor(unit: &str) -> f64 {
    if unit.eq_ignore_ascii_case("in") {
        2.54
    } else if unit.eq_ignore_ascii_case("mm") {
        0.1
    } else {
        1.0
    }
}

// ---------------------------------------------------------------------------
// ThreadFace: the face facts the thread checks read
// ---------------------------------------------------------------------------

/// A cylindrical face fact for thread attachment (§14.1 `ThreadInfoInput`).
///
/// The facts the add-time thread checks read from a face.
#[derive(Clone, Debug)]
pub struct ThreadFace {
    cylindrical: bool,
    outside_sense: bool,
    axial_length_cm: f64,
}

impl ThreadFace {
    /// A face fact triple.
    #[must_use]
    pub const fn new(cylindrical: bool, outside_sense: bool, axial_length_cm: f64) -> Self {
        Self {
            cylindrical,
            outside_sense,
            axial_length_cm,
        }
    }

    /// Whether the face is cylindrical (a non-cylindrical face fails the add,
    /// M–Z §14.1 add checks).
    #[must_use]
    pub const fn is_cylindrical(&self) -> bool {
        self.cylindrical
    }

    /// Whether the face points outward. An internal thread wants inside-sense
    /// faces, an external thread outside-sense; the mismatch fails the add
    /// (M–Z §14.1 add checks).
    #[must_use]
    pub const fn outside_sense(&self) -> bool {
        self.outside_sense
    }

    /// The axial length of the face in centimetres; a non-positive length fails
    /// the add.
    #[must_use]
    pub const fn axial_length_cm(&self) -> f64 {
        self.axial_length_cm
    }
}

// ---------------------------------------------------------------------------
// Table lookup helpers
// ---------------------------------------------------------------------------

/// The resolved location of one table entry.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Resolved {
    family: usize,
    size: usize,
    designation: usize,
    entry: usize,
}

impl Resolved {
    fn family(&self) -> &'static crate::hole_tables::ThreadFamilyData {
        &THREAD_FAMILIES[self.family]
    }

    fn designation(&self) -> &'static crate::hole_tables::ThreadDesignationData {
        &THREAD_DESIGNS[self.designation]
    }

    fn entry(&self) -> &'static crate::hole_tables::ThreadEntryData {
        &THREAD_ENTRIES[self.entry]
    }

    /// The centimetre factor of the family unit.
    fn factor(&self) -> f64 {
        unit_factor(self.family().unit)
    }
}

/// Finds a family in the mode-filtered set (`is_tapered` selects tapered vs
/// straight families, matching the table order of both modes). Exact name
/// first, then the first case-insensitive match (the shape of
/// `clearance.rs::resolve_standard`).
fn resolve_family(name: &str, is_tapered: bool) -> Option<usize> {
    let mut ci: Option<usize> = None;
    for (index, family) in THREAD_FAMILIES.iter().enumerate() {
        if family.tapered != is_tapered {
            continue;
        }
        if family.name == name {
            return Some(index);
        }
        if ci.is_none() && family.name.eq_ignore_ascii_case(name) {
            ci = Some(index);
        }
    }
    ci
}

/// The size indices of a family (table order).
fn sizes_of_family(family: usize) -> impl Iterator<Item = usize> {
    THREAD_FAMILY_SIZES[family].clone()
}

/// The size indices of a family in ascending UTF-16 code-unit order of the size
/// string: the order a designation lookup walks the sizes in.
fn sizes_in_lookup_order(family: usize) -> Vec<usize> {
    let mut sizes: Vec<usize> = sizes_of_family(family).collect();
    sizes.sort_by(|a, b| {
        THREAD_SIZES[*a]
            .0
            .encode_utf16()
            .cmp(THREAD_SIZES[*b].0.encode_utf16())
    });
    sizes
}

/// The size and designation of a family's live designation `name`: the sizes are
/// walked in lookup order and the first exact, case-sensitive match wins.
/// Obsolete designations are never loaded, so they never match.
fn find_designation(family: usize, name: &str) -> Option<(usize, usize)> {
    sizes_in_lookup_order(family)
        .into_iter()
        .find_map(|si| resolve_designation(si, name).map(|di| (si, di)))
}

/// Finds a size within a family (exact first, then case-insensitive).
fn resolve_size(family: usize, name: &str) -> Option<usize> {
    let mut ci = None;
    for si in sizes_of_family(family) {
        let (sname, _) = THREAD_SIZES[si];
        if sname == name {
            return Some(si);
        }
        if ci.is_none() && sname.eq_ignore_ascii_case(name) {
            ci = Some(si);
        }
    }
    ci
}

/// The designation indices of a size (table order).
fn designations_of_size(size: usize) -> impl Iterator<Item = usize> {
    THREAD_SIZES[size].1.clone()
}

/// Finds a live designation within a size: exact and case-sensitive; obsolete
/// designations are skipped.
fn resolve_designation(size: usize, name: &str) -> Option<usize> {
    designations_of_size(size).find(|&di| {
        let d = &THREAD_DESIGNS[di];
        !d.obsolete && d.designation == name
    })
}

/// The entry indices of a designation (table order).
fn entries_of_designation(designation: usize) -> impl Iterator<Item = usize> {
    let d = &THREAD_DESIGNS[designation];
    d.entries.clone()
}

/// The gender of an entry: 1 internal, 2 external.
fn entry_gender(entry: usize) -> u8 {
    THREAD_ENTRIES[entry].gender
}

/// The gender bit the API compares against: internal threads carry gender 1,
/// external threads gender 2 (§14.2 gender-bit equality).
fn gender_bit(is_internal: bool) -> u8 {
    if is_internal { 1 } else { 2 }
}

/// The entry of a designation for a gender. A straight thread's class must match
/// a class of that gender exactly (case-sensitive); there is no fallback. A
/// tapered thread ignores the class and takes the gender's entry.
fn resolve_entry(
    designation: usize,
    is_internal: bool,
    class: &str,
    is_tapered: bool,
) -> Option<usize> {
    let bit = gender_bit(is_internal);
    entries_of_designation(designation)
        .filter(|&ei| entry_gender(ei) == bit)
        .find(|&ei| is_tapered || THREAD_ENTRIES[ei].class == class)
}

/// The `strToDoubleEx` size value (§14.2): split on spaces, each token a
/// number, a quotient `a/b` or a nested fraction `a/b/c` (`a/(b/c)`); a
/// malformed token contributes 0; division does not check for zero, so a zero
/// divisor yields infinity. The tokens are summed.
fn str_to_double_ex(text: &str) -> f64 {
    fn token_value(token: &str) -> f64 {
        let parts: Vec<&str> = token.split('/').collect();
        match parts.len() {
            1 => parts[0].parse::<f64>().unwrap_or(0.0),
            2 => {
                let a = parts[0].parse::<f64>().unwrap_or(0.0);
                let b = parts[1].parse::<f64>().unwrap_or(0.0);
                a / b
            }
            _ => {
                let a = parts[0].parse::<f64>().unwrap_or(0.0);
                let b = parts[1].parse::<f64>().unwrap_or(0.0);
                let c = parts[2].parse::<f64>().unwrap_or(0.0);
                a / (b / c)
            }
        }
    }

    let mut sum = 0.0;
    for token in text.split(' ') {
        if token.is_empty() {
            continue;
        }
        sum += token_value(token);
    }
    sum
}

/// A sorted size pair: the raw string plus its `strToDoubleEx` value.
struct SizedName {
    index: usize,
    value: f64,
}

// ---------------------------------------------------------------------------
// ThreadState
// ---------------------------------------------------------------------------

/// The stored state of a thread feature (§14.3). The hole-owned thread stores
/// the owning hole; a standalone thread stores `None`.
#[derive(Clone, Debug)]
pub struct ThreadState {
    /// The faces the thread is attached to (the input faces).
    pub faces: Vec<ThreadFace>,
    /// The resolved thread information.
    pub thread_info: ThreadInfo,
    /// The custom designation string of the family (family custom-name basis).
    pub family_custom_designation: String,
    /// Whether the thread is modelled (`isModeled`).
    pub is_modeled: bool,
    /// Whether the thread spans the full length (`isFullLength`).
    pub is_full_length: bool,
    /// The thread location (HighEnd or LowEnd).
    pub thread_location: ThreadLocations,
    /// The explicit thread length (unset for the default full length).
    pub thread_length: Option<crate::extent::ValueInput>,
    /// The explicit thread offset (unset for the default full length).
    pub thread_offset: Option<crate::extent::ValueInput>,
    /// Whether the thread is right-handed.
    pub is_right_handed: bool,
    /// The hole feature this thread belongs to (hole-owned threads only).
    pub hole: Option<FeatureId>,
}

impl ThreadState {
    pub(crate) fn new(thread_info: ThreadInfo) -> Self {
        Self {
            faces: Vec::new(),
            thread_info,
            family_custom_designation: String::new(),
            is_modeled: false,
            is_full_length: true,
            thread_location: ThreadLocations::HighEndThreadLocation,
            thread_length: None,
            thread_offset: None,
            is_right_handed: true,
            hole: None,
        }
    }
}

// ---------------------------------------------------------------------------
// ThreadInfo
// ---------------------------------------------------------------------------

/// Thread information: the resolved family / size / designation / entry
/// indices plus the RW key strings (§14.1). An info with no owner is
/// standalone; an info taken from a feature owns that feature, so changing it
/// changes the feature (§14.1 write-through).
#[derive(Clone, Debug)]
pub struct ThreadInfo {
    pub(crate) resolved: Option<Resolved>,
    /// The RW key strings as set; `None` until created or resolved.
    pub(crate) thread_type: Option<String>,
    pub(crate) thread_designation: Option<String>,
    pub(crate) thread_class: Option<String>,
    pub(crate) is_internal: bool,
    pub(crate) is_right_handed: bool,
    /// The taper readback of an info attached to a thread feature: `true` only
    /// when the owning thread belongs to a hole whose tap type is
    /// `TaperTapped`. `None` for a standalone info, which reports the tapered
    /// flag of the family it was created in.
    pub(crate) attached_taper: Option<bool>,
    /// The feature whose info this is (owner); `None` for standalone infos.
    owner: Option<FeatureId>,
}

impl ThreadInfo {
    /// Creates thread information (§14.1 `create`). The family name matches
    /// case-insensitively; the sizes are walked in code-unit order of the size
    /// string and the first size whose live designations contain the designation
    /// exactly (case-sensitive) wins. A straight thread's class must match a class
    /// of the gender exactly; a tapered thread ignores the class. An unknown family,
    /// designation or class fails with code 3 (an empty string included).
    pub fn create(
        is_tapered: bool,
        is_internal: bool,
        thread_type: &str,
        thread_designation: &str,
        thread_class: &str,
        is_right_handed: bool,
    ) -> Result<Self, FeatureError> {
        let mut info = Self {
            resolved: None,
            thread_type: None,
            thread_designation: None,
            thread_class: None,
            is_internal,
            is_right_handed,
            attached_taper: None,
            owner: None,
        };
        info.lookup(
            is_tapered,
            is_internal,
            thread_type,
            thread_designation,
            thread_class,
        )?;
        Ok(info)
    }

    /// Runs the table lookup into this info. An unknown family or designation
    /// changes nothing; a designation whose class does not match has already
    /// written the keys, the gender and the designation (so the pitch follows it)
    /// while the diameters keep the previous entry's values.
    fn lookup(
        &mut self,
        is_tapered: bool,
        is_internal: bool,
        thread_type: &str,
        thread_designation: &str,
        thread_class: &str,
    ) -> Result<(), FeatureError> {
        let family = resolve_family(thread_type, is_tapered).ok_or_else(|| {
            FeatureError::RequestFailedRuntime(format!("thread family not found: {thread_type}"))
        })?;
        let (size, designation) =
            find_designation(family, thread_designation).ok_or_else(|| {
                FeatureError::RequestFailedRuntime(format!(
                    "thread designation not found: {thread_designation}"
                ))
            })?;
        self.thread_type = Some(thread_type.to_string());
        self.thread_designation = Some(thread_designation.to_string());
        self.thread_class = Some(thread_class.to_string());
        self.is_internal = is_internal;
        let found = resolve_entry(designation, is_internal, thread_class, is_tapered);
        let class_missing = || {
            FeatureError::RequestFailedRuntime(format!("thread class not found: {thread_class}"))
        };
        let entry = found
            .or(self.resolved.map(|r| r.entry))
            .ok_or_else(class_missing)?;
        self.resolved = Some(Resolved {
            family,
            size,
            designation,
            entry,
        });
        if found.is_none() {
            return Err(class_missing());
        }
        if is_tapered {
            self.thread_class = Some(THREAD_ENTRIES[entry].class.to_string());
        }
        Ok(())
    }

    /// The resolved family name (`threadType`).
    #[must_use]
    pub fn thread_type(&self) -> &str {
        self.thread_type.as_deref().unwrap_or("")
    }

    /// The resolved size string (`threadSize`).
    #[must_use]
    pub fn thread_size(&self) -> &str {
        self.resolved.map(|r| THREAD_SIZES[r.size].0).unwrap_or("")
    }

    /// The resolved designation string (`threadDesignation`).
    #[must_use]
    pub fn thread_designation(&self) -> &str {
        match self.resolved {
            Some(r) => THREAD_DESIGNS[r.designation].designation,
            None => self.thread_designation.as_deref().unwrap_or(""),
        }
    }

    /// The resolved class string (`threadClass`).
    #[must_use]
    pub fn thread_class(&self) -> &str {
        match self.resolved {
            Some(r) => THREAD_ENTRIES[r.entry].class,
            None => self.thread_class.as_deref().unwrap_or(""),
        }
    }

    /// Whether the thread is internal.
    #[must_use]
    pub const fn is_internal(&self) -> bool {
        self.is_internal
    }

    /// Sets the internal/external flag.
    pub fn set_is_internal(&mut self, value: bool) {
        self.is_internal = value;
    }

    /// Whether the thread is right-handed (default true).
    #[must_use]
    pub const fn is_right_handed(&self) -> bool {
        self.is_right_handed
    }

    /// Sets the right-handed flag.
    pub fn set_is_right_handed(&mut self, value: bool) {
        self.is_right_handed = value;
    }

    /// Sets the family-name key (`threadType`). The RW setter stores the key
    /// string; re-resolving the derived data against the new keys is
    /// [`redefine`](Self::redefine) (the re-resolution rule is CF-33).
    pub fn set_thread_type(&mut self, value: &str) {
        self.thread_type = Some(value.to_string());
    }

    /// Sets the designation key (`threadDesignation`). See
    /// [`set_thread_type`](Self::set_thread_type) for the re-resolution rule.
    pub fn set_thread_designation(&mut self, value: &str) {
        self.thread_designation = Some(value.to_string());
    }

    /// Sets the class key (`threadClass`). See
    /// [`set_thread_type`](Self::set_thread_type) for the re-resolution rule.
    pub fn set_thread_class(&mut self, value: &str) {
        self.thread_class = Some(value.to_string());
    }

    /// The family angle in degrees (`threadAngle`). Tapered families carry 0.0.
    #[must_use]
    pub fn thread_angle(&self) -> f64 {
        match self.resolved {
            Some(r) => r.family().angle_deg,
            None => 0.0,
        }
    }

    /// The pitch in centimetres (`threadPitch`): the designation pitch times
    /// the unit factor, or `2.54 / TPI` for inch threads.
    #[must_use]
    pub fn thread_pitch(&self) -> f64 {
        match self.resolved {
            None => 0.0,
            Some(r) => {
                let d = r.designation();
                match (d.pitch, d.tpi) {
                    (Some(pitch), _) => pitch * r.factor(),
                    (None, Some(tpi)) if tpi != 0.0 => 2.54 / tpi,
                    _ => 0.0,
                }
            }
        }
    }

    /// The major diameter in centimetres.
    #[must_use]
    pub fn major_diameter(&self) -> f64 {
        match self.resolved {
            Some(r) => r.entry().major_dia * r.factor(),
            None => 0.0,
        }
    }

    /// The pitch diameter in centimetres.
    #[must_use]
    pub fn pitch_diameter(&self) -> f64 {
        match self.resolved {
            Some(r) => r.entry().pitch_dia * r.factor(),
            None => 0.0,
        }
    }

    /// The minor diameter in centimetres.
    #[must_use]
    pub fn minor_diameter(&self) -> f64 {
        match self.resolved {
            Some(r) => r.entry().minor_dia * r.factor(),
            None => 0.0,
        }
    }

    /// Whether the thread is tapered. A standalone info reports the tapered
    /// flag it was created with. An info attached to a thread feature derives
    /// the answer from the thread's owner instead: a thread that belongs to no
    /// hole reads `false` whatever its family, and a hole's thread reads `true`
    /// only when the hole's tap type is `TaperTapped`.
    #[must_use]
    pub fn is_tapered(&self) -> bool {
        if let Some(attached) = self.attached_taper {
            return attached;
        }
        self.family_is_tapered()
    }

    /// The tapered flag of the resolved family (`false` when unresolved).
    pub(crate) fn family_is_tapered(&self) -> bool {
        self.resolved.is_some_and(|r| r.family().tapered)
    }

    /// Marks the info as attached to `thread` and derives its taper readback
    /// from the thread's owner (see [`ThreadInfo::is_tapered`]).
    pub(crate) fn attach(&mut self, comp: &Component, thread: FeatureId) {
        self.set_owner(thread);
        let hole_tapered = comp
            .thread_state(thread)
            .and_then(|state| state.hole)
            .and_then(|hole| comp.hole_state(hole))
            .is_some_and(|hole| hole.tap_type == crate::hole::HoleTapType::TaperTapped);
        self.attached_taper = Some(hole_tapered);
    }

    /// The taper angle in radians (`taperAngle`); 0.0 for straight threads.
    #[must_use]
    pub fn taper_angle(&self) -> f64 {
        match self.resolved {
            Some(r) if r.family().tapered => r.entry().taper_angle.unwrap_or(0.0) * ANGLE_FACTOR,
            _ => 0.0,
        }
    }

    /// The tap-drill diameter of a tapered thread in centimetres; code 2 when
    /// the stored value is negative (the table carries none today).
    pub fn taper_tap_drill_diameter(&self) -> Result<f64, FeatureError> {
        match self.resolved {
            Some(r) if r.family().tapered => match r.entry().tap_drill {
                Some(v) if v < 0.0 => Err(FeatureError::InternalValidation(
                    "negative taper tap drill diameter",
                )),
                Some(v) => Ok(v * r.factor()),
                None => Ok(0.0),
            },
            _ => Ok(0.0),
        }
    }

    /// The wrench-make-up internal diameter of a tapered thread in
    /// centimetres; code 2 when the stored value is negative.
    pub fn taper_wrench_makeup_internal_diameter(&self) -> Result<f64, FeatureError> {
        match self.resolved {
            Some(r) if r.family().tapered => match r.entry().wm_internal_dia {
                Some(v) if v < 0.0 => Err(FeatureError::InternalValidation(
                    "negative wrench make-up internal diameter",
                )),
                Some(v) => Ok(v * r.factor()),
                None => Ok(0.0),
            },
            _ => Ok(0.0),
        }
    }

    /// The useful thread length of a tapered thread in centimetres.
    #[must_use]
    pub fn taper_useful_thread_length(&self) -> f64 {
        match self.resolved {
            Some(r) if r.family().tapered => r.entry().utl.unwrap_or(0.0) * r.factor(),
            _ => 0.0,
        }
    }

    /// The thread height of a tapered thread in centimetres.
    #[must_use]
    pub fn taper_thread_height(&self) -> f64 {
        match self.resolved {
            Some(r) if r.family().tapered => r.entry().thread_height.unwrap_or(0.0) * r.factor(),
            _ => 0.0,
        }
    }

    /// The hub-library flag; the hub library is not modelled (always false).
    #[must_use]
    pub const fn is_hub_library_thread(&self) -> bool {
        false
    }

    /// The hub-library id; always the empty string (not modelled).
    #[must_use]
    pub fn hub_library_id(&self) -> String {
        String::new()
    }

    /// The feature this info is attached to, if any.
    #[must_use]
    pub const fn owner(&self) -> Option<FeatureId> {
        self.owner
    }

    /// Attaches the info to a feature (write-through).
    pub(crate) fn set_owner(&mut self, owner: FeatureId) {
        self.owner = Some(owner);
    }

    /// Re-resolves the info against the tables with a full new key set
    /// (§14.1 `redefine`, the `create` argument set).
    ///
    /// A standalone info runs the `create` lookup on itself, then sets the
    /// handedness, and returns `Ok(true)`. An unknown family or designation
    /// fails with code 3 and changes nothing; a designation whose class does not
    /// match fails with code 3 after the keys, the gender and the designation
    /// (so the pitch) have been overwritten, while the diameters keep their old
    /// values.
    ///
    /// A feature-owned info first runs the roll-back gate on the owning
    /// feature — the hole, for a hole-owned thread. It then redefines a copy of
    /// the feature's info: a lookup failure is code 3 and leaves the feature
    /// untouched. On success the feature takes the copy in one undoable edit
    /// labelled "Redefine thread".
    #[allow(clippy::too_many_arguments)]
    pub fn redefine(
        &mut self,
        component: &mut Component,
        is_tapered: bool,
        is_internal: bool,
        thread_type: &str,
        thread_designation: &str,
        thread_class: &str,
        is_right_handed: bool,
    ) -> Result<bool, FeatureError> {
        let Some(owner) = self.owner else {
            self.lookup(
                is_tapered,
                is_internal,
                thread_type,
                thread_designation,
                thread_class,
            )?;
            self.is_right_handed = is_right_handed;
            return Ok(true);
        };
        let gate = component
            .thread_state(owner)
            .and_then(|state| state.hole)
            .unwrap_or(owner);
        ThreadFeature::check_editable(component, gate)?;
        let mut copy = component
            .thread_state(owner)
            .map_or_else(|| self.clone(), |state| state.thread_info.clone());
        copy.lookup(
            is_tapered,
            is_internal,
            thread_type,
            thread_designation,
            thread_class,
        )?;
        copy.is_right_handed = is_right_handed;
        copy.attached_taper = None;
        copy.set_owner(owner);
        if let Some(state) = component.thread_state_mut(owner) {
            state.thread_info = copy.clone();
            state.is_right_handed = is_right_handed;
        }
        component.record_undo_label("Redefine thread");
        ThreadFeature::mark_recompute(component, owner);
        copy.attach(component, owner);
        *self = copy;
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// ThreadDataQuery
// ---------------------------------------------------------------------------

/// The thread data query (§14.2): listing, recommendation and hub-library
/// members over the static tables. `create(is_tapered)` picks the mode the
/// listing methods filter by.
#[derive(Clone, Debug)]
pub struct ThreadDataQuery {
    is_tapered: bool,
}

impl ThreadDataQuery {
    /// Creates the query (§14.2 `create`): `is_tapered` selects the tapered or
    /// straight family set.
    #[must_use]
    pub const fn create(is_tapered: bool) -> Self {
        Self { is_tapered }
    }

    /// Whether the query is in tapered mode (§14.2 `isTapered`).
    #[must_use]
    pub const fn is_tapered(&self) -> bool {
        self.is_tapered
    }

    /// The default inch thread type (§14.2 `defaultInchThreadType`): always
    /// "ANSI Unified Screw Threads", regardless of the query mode — the
    /// tapered reader default is never called by the API.
    #[must_use]
    pub fn default_inch_thread_type(&self) -> String {
        "ANSI Unified Screw Threads".to_string()
    }

    /// The default metric thread type (§14.2 `defaultMetricThreadType`):
    /// always "ISO Metric profile", regardless of the query mode.
    #[must_use]
    pub fn default_metric_thread_type(&self) -> String {
        "ISO Metric profile".to_string()
    }

    /// The public thread types (§14.2 `publicThreadTypes`): the built-in
    /// public library only, so this is all thread types of the mode.
    #[must_use]
    pub fn public_thread_types(&self) -> Vec<String> {
        self.all_thread_types()
    }

    fn families_of_mode(&self) -> Vec<usize> {
        THREAD_FAMILIES
            .iter()
            .enumerate()
            .filter(|(_, f)| f.tapered == self.is_tapered)
            .map(|(i, _)| i)
            .collect()
    }

    /// All thread type names in the mode, in table order (§14.2
    /// `allThreadTypes`; the custom-name basis of `threadTypeCustomName`).
    #[must_use]
    pub fn all_thread_types(&self) -> Vec<String> {
        self.families_of_mode()
            .iter()
            .map(|&i| THREAD_FAMILIES[i].name.to_string())
            .collect()
    }

    /// The custom name of a thread type; empty when the family is unknown.
    #[must_use]
    pub fn thread_type_custom_name(&self, thread_type: &str) -> String {
        resolve_family(thread_type, self.is_tapered)
            .map(|i| THREAD_FAMILIES[i].custom_name.to_string())
            .unwrap_or_default()
    }

    /// The unit string of a thread type; empty when the family is unknown.
    #[must_use]
    pub fn thread_type_unit(&self, thread_type: &str) -> String {
        resolve_family(thread_type, self.is_tapered)
            .map(|i| THREAD_FAMILIES[i].unit.to_string())
            .unwrap_or_default()
    }

    /// All sizes of a family (§14.2 `allSizes`): the non-zero `strToDoubleEx`
    /// values first, ascending, stable; the zero/non-numeric sizes last in
    /// storage order. An unknown family fails with code 3.
    pub fn all_sizes(&self, thread_type: &str) -> Result<Vec<String>, FeatureError> {
        let family = resolve_family(thread_type, self.is_tapered).ok_or_else(|| {
            FeatureError::RequestFailedRuntime(format!("thread family not found: {thread_type}"))
        })?;
        let mut sized: Vec<SizedName> = sizes_of_family(family)
            .map(|si| SizedName {
                index: si,
                value: str_to_double_ex(THREAD_SIZES[si].0),
            })
            .collect();
        // Non-zero values first, ascending; stable for ties.
        sized.sort_by(|a, b| {
            let az = a.value != 0.0 && a.value.is_finite();
            let bz = b.value != 0.0 && b.value.is_finite();
            match (az, bz) {
                (true, false) => core::cmp::Ordering::Less,
                (false, true) => core::cmp::Ordering::Greater,
                (true, true) => a
                    .value
                    .partial_cmp(&b.value)
                    .unwrap_or(core::cmp::Ordering::Equal),
                (false, false) => core::cmp::Ordering::Equal,
            }
        });
        Ok(sized
            .iter()
            .map(|s| THREAD_SIZES[s.index].0.to_string())
            .collect())
    }

    /// All designations of a family + size (§14.2 `allDesignations`): obsolete
    /// designations are skipped. An unknown family or size yields the empty
    /// list (a null query fails with code 3 upstream in `create`).
    #[must_use]
    pub fn all_designations(&self, thread_type: &str, thread_size: &str) -> Vec<String> {
        let Some(family) = resolve_family(thread_type, self.is_tapered) else {
            return Vec::new();
        };
        let Some(size) = resolve_size(family, thread_size) else {
            return Vec::new();
        };
        designations_of_size(size)
            .filter(|&di| !THREAD_DESIGNS[di].obsolete)
            .map(|di| THREAD_DESIGNS[di].designation.to_string())
            .collect()
    }

    /// All classes of a family + designation (§14.2 `allClasses`, signature
    /// `(isInternal, threadType, threadDesignation)` — there is no size
    /// argument; the owning size is resolved by walking the family's sizes for
    /// the designation). Tapered families and unknown family/designation fail
    /// with code 3; obsolete designations are included here.
    pub fn all_classes(
        &self,
        is_internal: bool,
        thread_type: &str,
        thread_designation: &str,
    ) -> Result<Vec<String>, FeatureError> {
        if self.is_tapered {
            return Err(FeatureError::RequestFailed(
                "allClasses does not apply to tapered threads",
            ));
        }
        let family = resolve_family(thread_type, self.is_tapered).ok_or_else(|| {
            FeatureError::RequestFailedRuntime(format!("thread family not found: {thread_type}"))
        })?;
        let (_, designation) = find_designation(family, thread_designation).ok_or_else(|| {
            FeatureError::RequestFailedRuntime(format!(
                "thread designation not found: {thread_designation}"
            ))
        })?;
        let bit = gender_bit(is_internal);
        Ok(entries_of_designation(designation)
            .filter(|&ei| entry_gender(ei) == bit)
            .map(|ei| THREAD_ENTRIES[ei].class.to_string())
            .collect())
    }

    /// A recommended thread for a model diameter in centimetres (§14.2
    /// `recommendThreadData`). Scoring runs in storage order: skip obsolete
    /// designations, keep the gender bit, field = major diameter (straight) or
    /// tap-drill (tapered, 0.0 when absent), score = |value × unit factor −
    /// diameter|; the best score wins, ties replace (last wins). A zero or
    /// negative diameter, a null type or an unknown family fails with code 3;
    /// a success with an empty designation or class fails with code 2.
    ///
    /// Divergence (CF-30): the fixture-backed model echoes the designation
    /// into the class for tapered threads — all six tapered families succeeded
    /// at diameter 1 with designation == class — while the spec text says a
    /// tapered entry's empty class fails with code 2. The pin records the
    /// fixture behaviour.
    pub fn recommend_thread_data(
        &self,
        diameter: f64,
        is_internal: bool,
        thread_type: &str,
    ) -> Result<(String, String), FeatureError> {
        self.recommend_by(diameter, is_internal, thread_type, false)
            .map(|(_, designation, class)| (designation, class))
    }

    /// The reader's recommendation scored on the minor diameter in place of the major one
    /// (the reader's field flag set, as manufacturing asks for a tap size): the size,
    /// designation and class of the straight thread whose minor diameter in centimetres is
    /// closest to `diameter`, the last of equal scores winning.
    pub fn recommend_thread_by_minor_diameter(
        &self,
        diameter: f64,
        is_internal: bool,
        thread_type: &str,
    ) -> Result<(String, String, String), FeatureError> {
        self.recommend_by(diameter, is_internal, thread_type, true)
    }

    /// The minor diameter in centimetres of a straight thread's designation and class for a
    /// gender (`ThreadDataReader::getThreadData`'s minor field), none when the family,
    /// designation or class is unknown.
    #[must_use]
    pub fn minor_diameter_of(
        &self,
        thread_type: &str,
        designation: &str,
        class: &str,
        is_internal: bool,
    ) -> Option<f64> {
        let family = resolve_family(thread_type, false)?;
        let (_, di) = find_designation(family, designation)?;
        let ei = resolve_entry(di, is_internal, class, false)?;
        Some(THREAD_ENTRIES[ei].minor_dia * unit_factor(THREAD_FAMILIES[family].unit))
    }

    fn recommend_by(
        &self,
        diameter: f64,
        is_internal: bool,
        thread_type: &str,
        use_minor: bool,
    ) -> Result<(String, String, String), FeatureError> {
        if diameter <= 0.0 {
            return Err(FeatureError::InvalidArgument("diameter"));
        }
        if thread_type.is_empty() {
            return Err(FeatureError::NullArgument("threadType"));
        }
        let family = resolve_family(thread_type, self.is_tapered).ok_or_else(|| {
            FeatureError::RequestFailedRuntime(format!("thread family not found: {thread_type}"))
        })?;
        let bit = gender_bit(is_internal);
        let factor = unit_factor(THREAD_FAMILIES[family].unit);
        let mut best_score = 1.0e10;
        let mut best: Option<(String, String, String)> = None;

        for si in sizes_of_family(family) {
            for di in designations_of_size(si) {
                let d = &THREAD_DESIGNS[di];
                if d.obsolete {
                    continue;
                }
                for ei in d.entries.clone() {
                    let e = &THREAD_ENTRIES[ei];
                    if e.gender != bit {
                        continue;
                    }
                    let val = if self.is_tapered {
                        e.tap_drill.unwrap_or(0.0)
                    } else if use_minor {
                        e.minor_dia
                    } else {
                        e.major_dia
                    };
                    let score = (val * factor - diameter).abs();
                    if score <= best_score {
                        best_score = score;
                        let designation = d.designation.to_string();
                        let class = if self.is_tapered {
                            // Fixture-backed: tapered recommend echoes the
                            // designation into the class (CF-30).
                            designation.clone()
                        } else {
                            e.class.to_string()
                        };
                        best = Some((THREAD_SIZES[si].0.to_string(), designation, class));
                    }
                }
            }
        }

        match best {
            Some((size, designation, class)) => {
                // Straight threads need a non-empty designation and class
                // (M–Z §14.2: "A success with an empty designation or class
                // raises code 2"). Tapered threads echo the designation into
                // the class (CF-30), so the class is non-empty with it.
                if !self.is_tapered && (designation.is_empty() || class.is_empty()) {
                    Err(FeatureError::InternalValidation(
                        "recommendation has an empty designation or class",
                    ))
                } else {
                    Ok((size, designation, class))
                }
            }
            None => Err(FeatureError::RequestFailedRuntime(format!(
                "no thread recommendation for diameter {diameter}"
            ))),
        }
    }

    /// The hub-library ids; the library is not modelled (always the empty id).
    #[must_use]
    pub fn available_hub_library_ids(&self) -> Vec<String> {
        vec![String::new()]
    }

    /// The display name of a hub-library id. The thread tables carry no
    /// library name, so they all live under the empty id, whose display name
    /// is the fixed, non-localised [`SHARED_THREAD_LIBRARY_NAME`] in both
    /// modes. The lookup is exact: any other id fails with code 3.
    pub fn get_hub_library_display_name(&self, id: &str) -> Result<String, FeatureError> {
        if id.is_empty() {
            Ok(SHARED_THREAD_LIBRARY_NAME.to_string())
        } else {
            Err(FeatureError::RequestFailedRuntime(format!(
                "hub library not found: {id}"
            )))
        }
    }

    /// The thread types of a hub-library id; the empty id yields all types, an
    /// unknown id yields the empty list.
    #[must_use]
    pub fn get_hub_library_thread_types(&self, id: &str) -> Vec<String> {
        if id.is_empty() {
            self.all_thread_types()
        } else {
            Vec::new()
        }
    }
}

// ---------------------------------------------------------------------------
// ThreadLocations
// ---------------------------------------------------------------------------

/// The thread location on a face (§14.3 `threadLocation`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ThreadLocations {
    /// The thread starts at the high end (the default).
    #[default]
    HighEndThreadLocation = 0,
    /// The thread starts at the low end.
    LowEndThreadLocation = 1,
}

impl ThreadLocations {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

// ---------------------------------------------------------------------------
// ThreadFeatures collection
// ---------------------------------------------------------------------------

/// The thread feature collection of a component (§14.3).
#[derive(Clone, Copy, Debug)]
pub struct ThreadFeatures<'a> {
    comp: &'a Component,
}

impl<'a> ThreadFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The thread ids in creation order.
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class == FeatureClass::Thread)
            .map(|f| f.id)
            .collect()
    }

    /// The number of thread features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// The thread feature at an index; `BadIndex` (3) when out of range.
    pub fn item(&self, index: usize) -> Result<ThreadFeature<'a>, FeatureError> {
        self.live_ids()
            .get(index)
            .map(|&id| ThreadFeature::new(self.comp, id))
            .ok_or(FeatureError::BadIndex)
    }

    /// The thread feature by name; `None` when no thread carries the name.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<ThreadFeature<'a>> {
        self.live_ids()
            .into_iter()
            .find(|&id| self.comp.name(id).is_some_and(|n| n == name))
            .map(|id| ThreadFeature::new(self.comp, id))
    }

    /// Adds a thread feature from an input (M–Z §14.1/§14.3). The failed calls
    /// are recorded into the last-error sink before they are returned.
    pub fn add(
        comp: &mut crate::component::Component,
        input: &ThreadFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        crate::thread_add::add_thread(comp, input)
    }
}

// ---------------------------------------------------------------------------
// ThreadFeature
// ---------------------------------------------------------------------------

/// A thread feature (§14.3). The hole-owned thread has no timeline node, so
/// every setter that runs the rollback gate fails for it; its input faces are
/// read-only and its location is always LowEnd.
#[derive(Clone, Copy, Debug)]
pub struct ThreadFeature<'a> {
    comp: &'a Component,
    id: FeatureId,
}

impl<'a> ThreadFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, id: FeatureId) -> Self {
        Self { comp, id }
    }

    /// The underlying feature record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.id)
    }

    /// The stored state.
    #[must_use]
    pub fn state(&self) -> Option<&'a ThreadState> {
        self.comp.thread_state(self.id)
    }

    /// The rollback gate (M–Z §24.4). Hole-owned threads have no timeline
    /// node, so this always fails for them.
    fn check_editable(
        comp: &mut crate::component::Component,
        id: FeatureId,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(id).check()?;
        Ok(())
    }

    /// Marks the feature's extents pending recompute (finding 3).
    fn mark_recompute(comp: &mut crate::component::Component, id: FeatureId) {
        if let Some(f) = comp.feature_mut(id) {
            f.recompute_pending = true;
        }
    }

    fn owns_hole(comp: &crate::component::Component, id: FeatureId) -> bool {
        comp.thread_state(id).is_some_and(|s| s.hole.is_some())
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.id
    }

    /// The name.
    #[must_use]
    pub fn name(&self) -> String {
        self.comp
            .name(self.id)
            .map(str::to_string)
            .unwrap_or_default()
    }

    /// Whether the thread is tapered (§14.3): the attached info's readback, so
    /// `true` only for the thread of a `TaperTapped` hole.
    #[must_use]
    pub fn is_tapered(&self) -> bool {
        self.thread_info().is_tapered()
    }

    /// Renames the feature (gate first).
    pub fn set_name(
        comp: &mut crate::component::Component,
        id: FeatureId,
        name: &str,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        comp.rename(id, name)
    }

    /// The thread info (§14.3). The info of a hole-owned thread is guaranteed
    /// to exist, so it is returned total (an unresolved info reports zeros).
    #[must_use]
    pub fn thread_info(&self) -> ThreadInfo {
        match self.comp.thread_state(self.id) {
            Some(s) => {
                let mut info = s.thread_info.clone();
                info.attach(self.comp, self.id);
                info
            }
            None => {
                // No stored state: a clean zero-value unresolved info (the
                // draft's hardcoded ISO lookup is wrong — an unresolved info
                // reports empty keys and zeros, never a fabricated thread).
                let mut info = ThreadInfo {
                    resolved: None,
                    thread_type: None,
                    thread_designation: None,
                    thread_class: None,
                    is_internal: true,
                    is_right_handed: true,
                    attached_taper: None,
                    owner: None,
                };
                info.attach(self.comp, self.id);
                info
            }
        }
    }

    /// Sets the thread info (RW, write-through via the state).
    pub fn set_thread_info(
        comp: &mut crate::component::Component,
        id: FeatureId,
        info: &ThreadInfo,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if let Some(state) = comp.thread_state_mut(id) {
            state.thread_info = info.clone();
            state.thread_info.set_owner(id);
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// The input faces. Hole-owned threads have none (always `None`).
    #[must_use]
    pub fn input_faces(&self) -> Option<Vec<ThreadFace>> {
        if Self::owns_hole(self.comp, self.id) {
            None
        } else {
            self.state().map(|s| s.faces.clone())
        }
    }

    /// Sets the input faces (gate first). Hole-owned threads reject the set.
    pub fn set_input_faces(
        comp: &mut crate::component::Component,
        id: FeatureId,
        faces: &[ThreadFace],
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if Self::owns_hole(comp, id) {
            return Err(FeatureError::InternalValidation(
                "hole-owned thread has no input faces",
            ));
        }
        if let Some(state) = comp.thread_state_mut(id) {
            state.faces = faces.to_vec();
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// Whether the thread is modelled.
    #[must_use]
    pub fn is_modeled(&self) -> bool {
        self.state().is_some_and(|s| s.is_modeled)
    }

    /// Sets the modeled flag (gate first).
    pub fn set_is_modeled(
        comp: &mut crate::component::Component,
        id: FeatureId,
        value: bool,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if let Some(state) = comp.thread_state_mut(id) {
            state.is_modeled = value;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// Whether the thread spans the full length.
    #[must_use]
    pub fn is_full_length(&self) -> bool {
        self.state().is_some_and(|s| s.is_full_length)
    }

    /// Sets the full-length flag (gate first). Only `true` is accepted (§14.3:
    /// `isFullLength` "can only be set to **true**"); partial threads are made
    /// through `setThreadOffsetLength`.
    pub fn set_is_full_length(
        comp: &mut crate::component::Component,
        id: FeatureId,
        value: bool,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if !value {
            return Err(FeatureError::NullArgument("isFullLength"));
        }
        if let Some(state) = comp.thread_state_mut(id) {
            state.is_full_length = value;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// The thread location. Hole-owned threads are always LowEnd.
    #[must_use]
    pub fn thread_location(&self) -> ThreadLocations {
        if Self::owns_hole(self.comp, self.id) {
            ThreadLocations::LowEndThreadLocation
        } else {
            self.state().map(|s| s.thread_location).unwrap_or_default()
        }
    }

    /// Sets the thread location (gate first). Hole-owned threads reject the
    /// set (always LowEnd).
    pub fn set_thread_location(
        comp: &mut crate::component::Component,
        id: FeatureId,
        location: ThreadLocations,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if Self::owns_hole(comp, id) {
            return Err(FeatureError::InternalValidation(
                "hole-owned thread location is fixed at LowEnd",
            ));
        }
        if let Some(state) = comp.thread_state_mut(id) {
            state.thread_location = location;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// Whether the thread is right-handed (default true).
    #[must_use]
    pub fn is_right_handed(&self) -> bool {
        self.state().is_some_and(|s| s.is_right_handed)
    }

    /// Sets the right-handed flag (gate first).
    pub fn set_is_right_handed(
        comp: &mut crate::component::Component,
        id: FeatureId,
        value: bool,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if let Some(state) = comp.thread_state_mut(id) {
            state.is_right_handed = value;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// The thread-length parameter, found by role lookup (§14.3). Returns
    /// `None` when the thread is not parametric or carries no such parameter;
    /// the getter itself never fails.
    #[must_use]
    pub fn thread_length_parameter(&self) -> Option<crate::parameter::ParamId> {
        self.feature().and_then(|f| {
            f.parameters()
                .iter()
                .find(|pid| {
                    self.comp
                        .param(**pid)
                        .is_some_and(|p| p.role() == "ThreadLength")
                })
                .copied()
        })
    }

    /// The thread-offset parameter, found by role lookup (§14.3).
    #[must_use]
    pub fn thread_offset_parameter(&self) -> Option<crate::parameter::ParamId> {
        self.feature().and_then(|f| {
            f.parameters()
                .iter()
                .find(|pid| {
                    self.comp
                        .param(**pid)
                        .is_some_and(|p| p.role() == "ThreadOffset")
                })
                .copied()
        })
    }

    /// Sets the offset, length and location in one call (§14.3
    /// `setThreadOffsetLength(threadOffset, threadLength, threadLocation)`).
    /// The call switches the thread off the full-length mode. Returns `true`
    /// when the values were applied.
    pub fn set_thread_offset_length(
        comp: &mut crate::component::Component,
        id: FeatureId,
        thread_offset: &crate::extent::ValueInput,
        thread_length: &crate::extent::ValueInput,
        location: ThreadLocations,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if Self::owns_hole(comp, id) {
            return Err(FeatureError::InternalValidation(
                "hole-owned thread length is fixed",
            ));
        }
        if let Some(state) = comp.thread_state_mut(id) {
            state.thread_offset = Some(thread_offset.clone());
            state.thread_length = Some(thread_length.clone());
            state.is_full_length = false;
            state.thread_location = location;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// The owning hole feature id (hole-owned threads only).
    #[must_use]
    pub fn hole(&self) -> Option<FeatureId> {
        self.state().and_then(|s| s.hole)
    }
}

// ---------------------------------------------------------------------------
// ThreadFeatureInput
// ---------------------------------------------------------------------------

/// The input of [`ThreadFeatures::add`] (§14.3). The defaults: not modeled,
/// full length, HighEnd location, no offset/length, right-handed. The fields
/// are private; the accessors mirror the §14.3 property table.
#[derive(Clone, Debug)]
pub struct ThreadFeatureInput {
    /// The faces the thread attaches to.
    faces: Vec<ThreadFace>,
    /// The thread information.
    thread_info: Option<ThreadInfo>,
    /// The modeled flag (default false).
    is_modeled: bool,
    /// The full-length flag (default true).
    is_full_length: bool,
    /// The thread location (default HighEnd).
    thread_location: ThreadLocations,
    /// The explicit thread length (unset by default).
    thread_length: Option<crate::extent::ValueInput>,
    /// The explicit thread offset (unset by default).
    thread_offset: Option<crate::extent::ValueInput>,
    /// The target base feature (unused for now).
    #[allow(dead_code)]
    target_base_feature: Option<FeatureId>,
}

impl ThreadFeatureInput {
    /// A fresh input (§14.3 `createInput(faces, threadInfo)`): faces set, info
    /// required, defaults as above. The constructor checks no face: an empty
    /// list is stored as given, and the face geometry (cylindrical, inside or
    /// outside sense against the thread gender, axial length) is checked when
    /// the feature is added. `createInput` sets ONLY faces and threadInfo.
    pub fn new(faces: Vec<ThreadFace>, thread_info: ThreadInfo) -> Result<Self, FeatureError> {
        Ok(Self {
            faces,
            thread_info: Some(thread_info),
            is_modeled: false,
            is_full_length: true,
            thread_location: ThreadLocations::HighEndThreadLocation,
            thread_length: None,
            thread_offset: None,
            target_base_feature: None,
        })
    }

    /// The first input face (§14.3 `inputCylindricalFace` get).
    #[must_use]
    pub fn input_cylindrical_face(&self) -> Option<&ThreadFace> {
        self.faces.first()
    }

    /// Replaces the input faces with that single face (the set half of
    /// `inputCylindricalFace`).
    pub fn set_input_cylindrical_face(&mut self, face: &ThreadFace) {
        self.faces.clear();
        self.faces.push(face.clone());
    }

    /// All input faces (§14.3 `inputCylindricalFaces`).
    #[must_use]
    pub fn input_cylindrical_faces(&self) -> &[ThreadFace] {
        &self.faces
    }

    /// The thread info.
    #[must_use]
    pub const fn thread_info(&self) -> Option<&ThreadInfo> {
        self.thread_info.as_ref()
    }

    /// Sets the thread info.
    pub fn set_thread_info(&mut self, info: ThreadInfo) {
        self.thread_info = Some(info);
    }

    /// Whether the input is modeled.
    #[must_use]
    pub const fn is_modeled(&self) -> bool {
        self.is_modeled
    }

    /// Sets the modeled flag.
    pub fn set_is_modeled(&mut self, value: bool) {
        self.is_modeled = value;
    }

    /// Whether the input is full length.
    #[must_use]
    pub const fn is_full_length(&self) -> bool {
        self.is_full_length
    }

    /// Sets the full-length flag.
    pub fn set_is_full_length(&mut self, value: bool) {
        self.is_full_length = value;
    }

    /// The thread location.
    #[must_use]
    pub const fn thread_location(&self) -> ThreadLocations {
        self.thread_location
    }

    /// Sets the thread location.
    pub fn set_thread_location(&mut self, location: ThreadLocations) {
        self.thread_location = location;
    }

    /// The explicit thread length (§14.3 `threadLength`). Reading it while
    /// unset raises code 2 and returns null.
    pub fn thread_length(&self) -> Result<crate::extent::ValueInput, FeatureError> {
        self.thread_length
            .clone()
            .ok_or(FeatureError::InternalValidation("threadLength is not set"))
    }

    /// Sets the explicit thread length. The setter rejects null with code 3;
    /// the model's `ValueInput` has no null variant, so the
    /// null rejection is a seam (null cannot be passed).
    pub fn set_thread_length(&mut self, value: crate::extent::ValueInput) {
        self.thread_length = Some(value);
    }

    /// The explicit thread offset (§14.3 `threadOffset`). Reading it while
    /// unset raises code 2.
    pub fn thread_offset(&self) -> Result<crate::extent::ValueInput, FeatureError> {
        self.thread_offset
            .clone()
            .ok_or(FeatureError::InternalValidation("threadOffset is not set"))
    }

    /// Sets the explicit thread offset. The setter rejects null with code 3;
    /// null cannot be represented (seam).
    pub fn set_thread_offset(&mut self, value: crate::extent::ValueInput) {
        self.thread_offset = Some(value);
    }
}

// ---------------------------------------------------------------------------
// Free functions
// ---------------------------------------------------------------------------

/// The hidden thread of a tapped hole (§14.3): the Thread feature whose stored
/// state names `hole_id` as its owner. `None` when the hole owns no thread.
///
/// This is the seam `compute_hole` uses to read the thread's minor diameter.
#[must_use]
pub fn tapped_thread(comp: &Component, hole_id: FeatureId) -> Option<ThreadFeature<'_>> {
    comp.iter_creation_order()
        .find(|f| {
            f.class == FeatureClass::Thread
                && comp
                    .thread_state(f.id)
                    .is_some_and(|s| s.hole == Some(hole_id))
        })
        .map(|f| ThreadFeature::new(comp, f.id))
}

/// The tapped thread info of a hole (§14.3).
///
/// # Errors
///
/// `InternalValidation` (2) when the hole owns no thread.
pub fn tapped_thread_info(
    comp: &Component,
    hole_id: FeatureId,
) -> Result<ThreadInfo, FeatureError> {
    tapped_thread(comp, hole_id)
        .map(|tf| tf.thread_info())
        .ok_or(FeatureError::InternalValidation("hole owns no thread"))
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn str_to_double_ex_parses_sizes() {
        assert_eq!(str_to_double_ex("6.0"), 6.0);
        assert_eq!(str_to_double_ex("1 1/2"), 1.5);
        assert_eq!(str_to_double_ex("1 1/4"), 1.25);
        assert_eq!(str_to_double_ex("13/16"), 0.8125);
        assert_eq!(str_to_double_ex("1 9/16"), 1.5625);
        assert_eq!(str_to_double_ex("garbage"), 0.0);
    }

    #[test]
    fn create_resolves_iso_metric() {
        // M10x1.5 is a designation under size "10.0"; the internal 6H entry
        // carries major 10.198 mm → 1.0198 cm, minor 8.526 mm → 0.8526 cm.
        let m10 = ThreadInfo::create(false, true, "ISO Metric profile", "M10x1.5", "6H", true)
            .expect("resolves");
        assert!(!m10.is_tapered());
        assert_eq!(m10.thread_class(), "6H");
        assert_eq!(m10.thread_type(), "ISO Metric profile");
        assert!((m10.major_diameter() - 1.0198).abs() < 1e-9);
        assert!((m10.minor_diameter() - 0.8526).abs() < 1e-9);
        // A straight thread's class must match exactly: an empty class fails.
        assert!(ThreadInfo::create(false, true, "ISO Metric profile", "M6x1", "", true).is_err());
        // A size name is not a designation.
        assert!(ThreadInfo::create(false, true, "ISO Metric profile", "10.0", "6H", true).is_err());
    }

    #[test]
    fn create_resolves_tapered_designations() {
        // Tapered designations resolve through the family's designation tables:
        // "1/4 - 18 NPT" under size "1/4" of the NPT family, "Rc 1/4" of BSP
        // Taper Internal. Tapered entries carry no major diameter — the tap
        // drill is the cut size (0.422 in → 1.07188 cm; 10.5 mm → 1.05 cm).
        let npt = ThreadInfo::create(true, true, "NPT", "1/4 - 18 NPT", "", true)
            .expect("NPT designation resolves");
        assert!(npt.is_tapered());
        assert_eq!(npt.thread_type(), "NPT");
        assert!((npt.taper_tap_drill_diameter().unwrap() - 0.422 * 2.54).abs() < 1e-9);
        let rc = ThreadInfo::create(true, true, "BSP Taper Internal", "Rc 1/4", "", true)
            .expect("BSP designation resolves");
        assert!(rc.is_tapered());
        assert_eq!(rc.thread_type(), "BSP Taper Internal");
        assert!((rc.taper_tap_drill_diameter().unwrap() - 1.05).abs() < 1e-9);
    }

    #[test]
    fn create_fails_code3_on_unknown_keys() {
        assert!(ThreadInfo::create(false, true, "No Such Family", "6.0", "6H", true).is_err());
        assert!(ThreadInfo::create(false, true, "", "6.0", "6H", true).is_err());
        assert!(ThreadInfo::create(false, true, "ISO Metric profile", "", "6H", true).is_err());
    }

    #[test]
    fn query_lists_straight_families_in_table_order() {
        let q = ThreadDataQuery::create(false);
        let types = q.all_thread_types();
        assert_eq!(
            types.first().map(String::as_str),
            Some("ACME Screw Threads")
        );
        assert!(types.contains(&"ISO Metric profile".to_string()));
        assert!(!types.contains(&"NPT".to_string()));
    }

    #[test]
    fn query_lists_tapered_families_in_table_order() {
        let q = ThreadDataQuery::create(true);
        let types = q.all_thread_types();
        assert_eq!(
            types.first().map(String::as_str),
            Some("BSP Taper Internal")
        );
        assert!(types.contains(&"NPT".to_string()));
    }

    #[test]
    fn query_sizes_sort_nonzero_first() {
        let q = ThreadDataQuery::create(false);
        let sizes = q.all_sizes("ISO Metric profile").expect("family exists");
        assert!(!sizes.is_empty());
        let first: f64 = str_to_double_ex(&sizes[0]);
        assert!(first > 0.0);
    }

    #[test]
    fn recommend_finds_iso_m10() {
        let q = ThreadDataQuery::create(false);
        // Fixture: ISO internal @1.04 cm recommends M10x1.5 class 6H.
        let (designation, class) = q
            .recommend_thread_data(1.04, true, "ISO Metric profile")
            .expect("recommendation");
        assert_eq!(designation, "M10x1.5");
        assert_eq!(class, "6H");
    }

    #[test]
    fn minor_diameter_recommendation_uses_the_minor_field() {
        let q = ThreadDataQuery::create(false);
        // M10x1.5 6H internal: minor 0.8526 cm against major 1.0198 cm.
        let minor = q
            .minor_diameter_of("ISO Metric profile", "M10x1.5", "6H", true)
            .expect("minor");
        assert!((minor - 0.8526).abs() < 1e-9);
        let (size, designation, _) = q
            .recommend_thread_by_minor_diameter(0.85, true, "ISO Metric profile")
            .expect("recommendation");
        assert_eq!(designation, "M10x1.5");
        assert_eq!(size, "10.0");
        assert!(
            q.minor_diameter_of("No such family", "M10x1.5", "6H", true)
                .is_none()
        );
    }

    #[test]
    fn recommend_rejects_zero_diameter() {
        let q = ThreadDataQuery::create(false);
        assert!(
            q.recommend_thread_data(0.0, true, "ISO Metric profile")
                .is_err()
        );
        assert!(
            q.recommend_thread_data(-1.0, true, "ISO Metric profile")
                .is_err()
        );
    }

    #[test]
    fn thread_locations_values() {
        assert_eq!(ThreadLocations::HighEndThreadLocation.api_value(), 0);
        assert_eq!(ThreadLocations::LowEndThreadLocation.api_value(), 1);
        assert_eq!(
            ThreadLocations::default(),
            ThreadLocations::HighEndThreadLocation
        );
    }

    #[test]
    fn thread_face_carries_facts() {
        let face = ThreadFace::new(true, false, 2.0);
        assert!(face.is_cylindrical());
        assert!(!face.outside_sense());
        assert_eq!(face.axial_length_cm(), 2.0);
    }

    #[test]
    fn unit_factors() {
        assert_eq!(unit_factor("in"), 2.54);
        assert_eq!(unit_factor("mm"), 0.1);
        assert_eq!(unit_factor("MM"), 0.1);
        assert_eq!(unit_factor("other"), 1.0);
    }

    #[test]
    fn input_new_checks_no_faces() {
        let info =
            ThreadInfo::create(false, true, "ISO Metric profile", "M6x1", "6H", true).unwrap();
        // An empty face list is stored as given.
        assert!(ThreadFeatureInput::new(Vec::new(), info.clone()).is_ok());
        // The constructor checks no face geometry: a flat face and a mixed
        // hole/cylinder collection are both accepted here and refused at add.
        let flat = ThreadFace::new(false, false, 2.0);
        assert!(ThreadFeatureInput::new(vec![flat], info.clone()).is_ok());
        let inside = ThreadFace::new(true, false, 2.0);
        let outside = ThreadFace::new(true, true, 2.0);
        assert!(ThreadFeatureInput::new(vec![inside.clone(), outside], info.clone()).is_ok());
        // The unset length/offset getters raise code 2 until a setter runs.
        let mut input =
            ThreadFeatureInput::new(vec![inside.clone(), inside], info).expect("uniform");
        assert!(input.thread_length().is_err());
        assert!(input.thread_offset().is_err());
        input.set_thread_length(crate::extent::ValueInput::Real(1.0));
        assert!(input.thread_length().is_ok());
    }

    #[test]
    fn modeled_tapered_add_fails_with_code_3() {
        // §22.1, run 20261221T152827Z: switching the creation input to modeled
        // on the NPT bore caused the tool-body creation to fail with code 3.
        let info = ThreadInfo::create(true, true, "NPT", "1/4 - 18 NPT", "", true).unwrap();
        let mut input = ThreadFeatureInput::new(vec![ThreadFace::new(true, false, 2.0)], info)
            .expect("uniform");
        input.set_is_modeled(true);
        let mut comp = Component::new();
        let err = ThreadFeatures::add(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        // The failed add allocates nothing.
        assert_eq!(ThreadFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn cosmetic_tapered_add_reads_back_straight() {
        // §22.1, run 20261221T145731Z: a cosmetic thread on the NPT bore
        // succeeded with health 0 but its attached info reported
        // isTapered=false: a thread that belongs to no hole reads straight.
        let info = ThreadInfo::create(true, true, "NPT", "1/4 - 18 NPT", "", true).unwrap();
        let input = ThreadFeatureInput::new(vec![ThreadFace::new(true, false, 2.0)], info)
            .expect("uniform");
        let mut comp = Component::new();
        let id = ThreadFeatures::add(&mut comp, &input).expect("cosmetic add");
        let thread = ThreadFeature::new(&comp, id);
        // Both readbacks report straight; the resolution still happened (the
        // family is the tapered NPT one).
        assert!(!thread.is_tapered());
        assert!(!thread.thread_info().is_tapered());
        assert_eq!(thread.thread_info().thread_type(), "NPT");
    }
}

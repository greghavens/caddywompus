//! Thread signatures of cylinder segments (`ThreadSignature`): whether the face is threaded
//! and, when the thread is defined, its category, designation, class, size and hand.
//!
//! The designations a signature may take are the ones of its category that fit its size, and
//! the classes are the ones of its designation, both from the shared
//! [`thread_data_library`](super::thread_data::thread_data_library). They are worked out
//! again whenever the category, size or designation changes.

use std::sync::Arc;

use super::segment::TemplateError;
use super::thread_data::{ThreadData, ThreadDataLibrary, thread_data_library};
use crate::additive::fea::format_f;
use crate::xml::Element;

/// The category of a signature read without one.
pub const DEFAULT_CATEGORY: &str = "ANSI Unified Screw Threads";

/// The hand of a thread (`ThreadDirection`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum ThreadDirection {
    #[default]
    Right = 0,
    Left = 1,
}

impl ThreadDirection {
    /// `threadDirectionToWString`.
    #[must_use]
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Right => "Right",
            Self::Left => "Left",
        }
    }

    /// `wstringToThreadDirection`; anything else is refused for `threadDirection`.
    pub fn from_name(s: &str) -> Result<Self, TemplateError> {
        match s {
            "Left" => Ok(Self::Left),
            "Right" => Ok(Self::Right),
            _ => Err(TemplateError::UnrecognizedEnumValue {
                attribute: "threadDirection".into(),
                value: s.into(),
            }),
        }
    }
}

/// A thread signature. Lengths in millimetres.
#[derive(Debug, Clone, PartialEq)]
pub struct ThreadSignature {
    pub is_threaded: bool,
    pub is_thread_defined: bool,
    pub size: f64,
    pub category: String,
    pub designation: String,
    pub thread_class: String,
    pub direction: ThreadDirection,
    /// The designations of the category that fit the size.
    pub available_designations: Vec<String>,
    /// The classes of the designation.
    pub available_classes: Vec<String>,
}

fn library() -> Arc<ThreadDataLibrary> {
    thread_data_library()
}

impl Default for ThreadSignature {
    /// An unthreaded signature in the first category of the library.
    fn default() -> Self {
        let mut s = Self::blank();
        s.set_category_index(0);
        s
    }
}

impl ThreadSignature {
    fn blank() -> Self {
        Self {
            is_threaded: false,
            is_thread_defined: false,
            size: 0.0,
            category: String::new(),
            designation: String::new(),
            thread_class: String::new(),
            direction: ThreadDirection::Right,
            available_designations: Vec::new(),
            available_classes: Vec::new(),
        }
    }

    /// A signature of a library thread (`ThreadSignature(MfgThreadData*, direction)`); with no
    /// thread it is unthreaded and empty.
    #[must_use]
    pub fn from_thread(data: Option<&ThreadData>, direction: ThreadDirection) -> Self {
        let mut s = Self::blank();
        s.direction = direction;
        s.is_threaded = data.is_some();
        s.is_thread_defined = data.is_some();
        let Some(d) = data else {
            return s;
        };
        s.size = d.major_diameter;
        s.category = library().category_of_designation(&d.designation);
        s.update_available_designations();
        if s.available_designations.contains(&d.designation) {
            s.designation = d.designation.clone();
        }
        s.update_available_classes();
        if s.available_classes.contains(&d.thread_class) {
            s.thread_class = d.thread_class.clone();
        }
        s
    }

    /// Reads a thread element. The signature is threaded; it is defined when it has a
    /// `threadSize`. A class that the designation does not have becomes its first class.
    pub fn from_xml(e: &Element) -> Result<Self, TemplateError> {
        let mut s = Self::blank();
        s.is_threaded = true;
        s.category = e
            .get("threadCategory")
            .unwrap_or(DEFAULT_CATEGORY)
            .to_string();
        if let Some(d) = e.get("threadDesignation") {
            s.designation = d.to_string();
        }
        if let Some(size) = e.get("threadSize") {
            s.is_thread_defined = true;
            s.size = super::dimension::stod(size)?;
        }
        if let Some(d) = e.get("threadDirection") {
            s.direction = ThreadDirection::from_name(d)?;
        }
        if let Some(c) = e.get("threadClass") {
            s.thread_class = c.to_string();
        }
        s.update_available_designations();
        s.update_available_classes();
        s.fall_back_to_first_class();
        Ok(s)
    }

    /// Writes the element `name`; the class only when it is set and `write_class` holds.
    #[must_use]
    pub fn to_xml(&self, name: &str, write_class: bool) -> Element {
        let mut e = Element::new(name)
            .attr("threadCategory", self.category.clone())
            .attr("threadDirection", self.direction.as_str());
        if self.is_thread_defined {
            e = e
                .attr("threadDesignation", self.designation.clone())
                .attr("threadSize", format_f(self.size));
            if !self.thread_class.is_empty() && write_class {
                e = e.attr("threadClass", self.thread_class.clone());
            }
        }
        e
    }

    fn fall_back_to_first_class(&mut self) {
        if !self.available_classes.contains(&self.thread_class) {
            self.thread_class = self.available_classes.first().cloned().unwrap_or_default();
        }
    }

    /// `updateAvailableDesignations`: the designations of the category matching the size.
    fn update_available_designations(&mut self) {
        self.available_designations.clear();
        let lib = library();
        if let Some(set) = lib.sets.get(&self.category) {
            self.available_designations = set
                .matching(self.size, 0.0)
                .iter()
                .map(|t| t.designation.clone())
                .collect();
        }
    }

    /// `updateAvailableThreadClasses`: the classes of the designation.
    fn update_available_classes(&mut self) {
        self.available_classes.clear();
        let lib = library();
        if let Some(set) = lib.sets.get(&self.category) {
            self.available_classes = set.classes_for(&self.designation);
        }
    }

    /// `updateThreadClass`.
    fn update_thread_class(&mut self) {
        self.update_available_classes();
        self.fall_back_to_first_class();
    }

    /// `setIsThreaded`.
    pub fn set_is_threaded(&mut self, threaded: bool) {
        self.is_threaded = threaded;
        if threaded {
            self.update_available_designations();
        } else {
            self.available_designations.clear();
            self.available_classes.clear();
        }
    }

    /// `setThreadSize`.
    pub fn set_size(&mut self, size: f64) {
        self.size = size;
        self.update_available_designations();
    }

    /// `setCategoryName`: a category the library holds, or everything cleared.
    pub fn set_category_name(&mut self, name: &str) -> bool {
        if library().sets.contains_key(name) {
            self.category = name.to_string();
            self.update_available_designations();
            return true;
        }
        self.category.clear();
        self.designation.clear();
        self.thread_class.clear();
        self.available_designations.clear();
        self.available_classes.clear();
        false
    }

    /// `setCategoryIndex`: the category at `index` among the library's, or cleared.
    pub fn set_category_index(&mut self, index: i32) -> bool {
        let names = library().all_category_names();
        match usize::try_from(index).ok().and_then(|i| names.get(i)) {
            Some(n) => {
                self.category = n.clone();
                self.update_available_designations();
                true
            }
            None => {
                self.category.clear();
                self.available_designations.clear();
                self.available_classes.clear();
                false
            }
        }
    }

    /// `getCategoryIndex`: -1 for no category or one the library does not hold.
    #[must_use]
    pub fn category_index(&self) -> i32 {
        if self.category.is_empty() {
            return -1;
        }
        library()
            .all_category_names()
            .iter()
            .position(|n| *n == self.category)
            .map_or(-1, |i| i as i32)
    }

    fn clear_designation(&mut self) {
        self.designation.clear();
        self.thread_class.clear();
        self.available_classes.clear();
    }

    /// `setThreadDesignation`: an available designation, or the designation cleared.
    pub fn set_designation(&mut self, designation: &str) -> bool {
        if self.available_designations.iter().any(|d| d == designation) {
            self.designation = designation.to_string();
            self.update_thread_class();
            return true;
        }
        self.clear_designation();
        false
    }

    /// `setThreadDesignationIndex`.
    pub fn set_designation_index(&mut self, index: i32) -> bool {
        match usize::try_from(index)
            .ok()
            .and_then(|i| self.available_designations.get(i))
        {
            Some(d) => {
                self.designation = d.clone();
                self.update_thread_class();
                true
            }
            None => {
                self.clear_designation();
                false
            }
        }
    }

    /// `getThreadDesignationIndex`: -1 without a valid designation.
    #[must_use]
    pub fn designation_index(&self) -> i32 {
        if !self.has_valid_designation() {
            return -1;
        }
        self.available_designations
            .iter()
            .position(|d| *d == self.designation)
            .map_or(-1, |i| i as i32)
    }

    /// `setThreadClass`. The original checks the current class (not the new one) against the
    /// available classes: when the current class is not available the class is cleared.
    pub fn set_class(&mut self, thread_class: &str) -> bool {
        if !self.available_classes.contains(&self.thread_class) {
            self.thread_class.clear();
            return false;
        }
        self.thread_class = thread_class.to_string();
        true
    }

    /// `setThreadClassIndex`.
    pub fn set_class_index(&mut self, index: i32) -> bool {
        match usize::try_from(index)
            .ok()
            .and_then(|i| self.available_classes.get(i))
        {
            Some(c) => {
                self.thread_class = c.clone();
                true
            }
            None => {
                self.thread_class.clear();
                false
            }
        }
    }

    /// `getThreadClassIndex`: -1 when the class is not available.
    #[must_use]
    pub fn class_index(&self) -> i32 {
        self.available_classes
            .iter()
            .position(|c| *c == self.thread_class)
            .map_or(-1, |i| i as i32)
    }

    /// `hasAvailableDesignations`.
    #[must_use]
    pub fn has_available_designations(&self) -> bool {
        !self.available_designations.is_empty()
    }

    /// `hasValidDesignation`: a defined thread whose designation fits its category and size.
    #[must_use]
    pub fn has_valid_designation(&self) -> bool {
        self.is_threaded
            && self.is_thread_defined
            && !self.designation.is_empty()
            && self.available_designations.contains(&self.designation)
    }

    /// `getThreadData`: the library thread of the category, designation and class.
    #[must_use]
    pub fn thread_data(&self) -> Option<ThreadData> {
        library()
            .thread_data(&self.category, &self.designation, &self.thread_class)
            .cloned()
    }

    /// `getMajorDiameter`; 0 without a valid designation.
    #[must_use]
    pub fn major_diameter(&self) -> f64 {
        self.valid_data().map_or(0.0, |d| d.major_diameter)
    }

    /// `getMinorDiameter`; 0 without a valid designation.
    #[must_use]
    pub fn minor_diameter(&self) -> f64 {
        self.valid_data().map_or(0.0, |d| d.minor_diameter())
    }

    /// `getThreadPitch`; 0 without a valid designation.
    #[must_use]
    pub fn pitch(&self) -> f64 {
        self.valid_data().map_or(0.0, |d| d.pitch)
    }

    fn valid_data(&self) -> Option<ThreadData> {
        if self.has_valid_designation() {
            self.thread_data()
        } else {
            None
        }
    }

    /// `isValid`: not a defined thread, or one with a valid designation.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        !self.is_threaded || !self.is_thread_defined || self.has_valid_designation()
    }

    /// `isEqual`: both unthreaded, or both threaded with the same category, designation,
    /// class and hand and sizes strictly within `tol`.
    #[must_use]
    pub fn is_equal(&self, other: &Self, tol: f64) -> bool {
        if !self.is_threaded && !other.is_threaded {
            return true;
        }
        if self.is_threaded != other.is_threaded || self.category != other.category {
            return false;
        }
        let d = self.size - other.size;
        -tol < d
            && d < tol
            && self.designation == other.designation
            && self.direction == other.direction
            && self.thread_class == other.thread_class
    }

    /// `matches`: whether the document thread `other` fits this template thread. An
    /// unthreaded template only takes unthreaded faces; when both threads are defined their
    /// designations (and with `check_class` their classes) must agree.
    #[must_use]
    pub fn matches(&self, other: &Self, check_class: bool) -> bool {
        if !self.is_threaded {
            return !other.is_threaded;
        }
        let same = self.is_threaded == other.is_threaded
            && self.category == other.category
            && self.direction == other.direction;
        if !self.is_thread_defined || !other.is_thread_defined {
            return same;
        }
        let same = same && self.designation == other.designation;
        if !check_class {
            return same;
        }
        same && self.thread_class == other.thread_class
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matching_ignores_undefined_threads_and_optional_classes() {
        let mut a = ThreadSignature::blank();
        a.is_threaded = true;
        a.category = "Metric".into();
        let mut b = a.clone();
        assert!(a.matches(&b, true));
        a.is_thread_defined = true;
        b.is_thread_defined = true;
        a.designation = "M6x1".into();
        b.designation = "M6x1".into();
        a.thread_class = "6H".into();
        b.thread_class = "5H".into();
        assert!(a.matches(&b, false));
        assert!(!a.matches(&b, true));
        let plain = ThreadSignature::blank();
        assert!(plain.matches(&plain.clone(), true));
        assert!(!plain.matches(&a, true));
        assert!(!a.is_equal(&b, 1e-5));
    }

    #[test]
    fn xml_keeps_the_thread_without_a_library() {
        let e = Element::new("thread")
            .attr("threadDesignation", "M6x1")
            .attr("threadSize", "6")
            .attr("threadDirection", "Left");
        let s = ThreadSignature::from_xml(&e).unwrap();
        assert_eq!(s.category, DEFAULT_CATEGORY);
        assert!(s.is_threaded && s.is_thread_defined);
        assert_eq!(s.direction, ThreadDirection::Left);
        let w = s.to_xml("thread", true);
        assert_eq!(w.get("threadSize"), Some("6.000000"));
        assert_eq!(w.get("threadClass"), None);
        assert!(ThreadDirection::from_name("up").is_err());
    }
}

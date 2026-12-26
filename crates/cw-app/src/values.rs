//! Transient value and container objects (core-app-ui.md §5.5, §5.11).
//!
//! * [`Color`]: four 0..=255 components; a component outside that range (negative values
//!   included) is refused with code 3 and nothing changes; `set_color` checks red, green,
//!   blue and opacity in that order.
//! * [`NamedValues`]: a name → [`ValueInput`] map keyed by the exact name (case-sensitive).
//!   An empty name is refused with 3, adding an existing name replaces its value, and the
//!   index order is the iteration order of the reference's hash map (FNV-1a hashing into a
//!   power-of-two bucket table that starts at 8 buckets, grows by 8x up to 512 buckets and
//!   then to the next power of two, with a maximum load factor of 1; a new key goes to the
//!   end of the list when its bucket is empty and in front of its bucket otherwise; a
//!   rehash keeps each bucket's first element in place and moves later elements of the
//!   same bucket in front of it).
//! * [`ValueInput`]: a real, string, object or boolean; reading another kind fails with
//!   code 100 (`ValueNotOfTypeError`), and the real getter's failure value is −1.
//! * [`ObjectCollection`]: an ordered list with duplicates; read-only lists refuse edits.
//! * [`Url`]: the protocol / path / leaf split and the validity rule of §5.11.

use std::any::Any;
use std::fmt;
use std::rc::Rc;

use crate::error::{AppError, AppResult, ErrorCode, api};

// ===================================================================================== Color

/// An RGBA colour with 0..=255 components (opacity 0 is transparent, 255 opaque).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Color {
    red: u8,
    green: u8,
    blue: u8,
    opacity: u8,
}

fn component(value: i32, what: &str) -> AppResult<u8> {
    u8::try_from(value).map_err(|_| AppError::bad_call(format!("{what} must be in 0..255")))
}

impl Color {
    /// A colour from four components.
    ///
    /// # Errors
    /// Code 3 when a component is outside 0..=255.
    pub fn create(red: i32, green: i32, blue: i32, opacity: i32) -> AppResult<Self> {
        api(|| {
            Ok(Self {
                red: component(red, "red")?,
                green: component(green, "green")?,
                blue: component(blue, "blue")?,
                opacity: component(opacity, "opacity")?,
            })
        })
    }

    /// The red component.
    #[must_use]
    pub const fn red(&self) -> u8 {
        self.red
    }

    /// The green component.
    #[must_use]
    pub const fn green(&self) -> u8 {
        self.green
    }

    /// The blue component.
    #[must_use]
    pub const fn blue(&self) -> u8 {
        self.blue
    }

    /// The opacity.
    #[must_use]
    pub const fn opacity(&self) -> u8 {
        self.opacity
    }

    /// Sets the red component.
    ///
    /// # Errors
    /// Code 3 outside 0..=255.
    pub fn set_red(&mut self, value: i32) -> AppResult<bool> {
        api(|| {
            self.red = component(value, "red")?;
            Ok(true)
        })
    }

    /// Sets the green component.
    ///
    /// # Errors
    /// Code 3 outside 0..=255.
    pub fn set_green(&mut self, value: i32) -> AppResult<bool> {
        api(|| {
            self.green = component(value, "green")?;
            Ok(true)
        })
    }

    /// Sets the blue component.
    ///
    /// # Errors
    /// Code 3 outside 0..=255.
    pub fn set_blue(&mut self, value: i32) -> AppResult<bool> {
        api(|| {
            self.blue = component(value, "blue")?;
            Ok(true)
        })
    }

    /// Sets the opacity.
    ///
    /// # Errors
    /// Code 3 outside 0..=255.
    pub fn set_opacity(&mut self, value: i32) -> AppResult<bool> {
        api(|| {
            self.opacity = component(value, "opacity")?;
            Ok(true)
        })
    }

    /// The four components `(red, green, blue, opacity)`.
    #[must_use]
    pub const fn get_color(&self) -> (u8, u8, u8, u8) {
        (self.red, self.green, self.blue, self.opacity)
    }

    /// Sets all four components; nothing changes unless all four are valid.
    ///
    /// # Errors
    /// Code 3 for the first component (red, green, blue, opacity) outside 0..=255.
    pub fn set_color(&mut self, red: i32, green: i32, blue: i32, opacity: i32) -> AppResult<bool> {
        api(|| {
            let c = (
                component(red, "red")?,
                component(green, "green")?,
                component(blue, "blue")?,
                component(opacity, "opacity")?,
            );
            (self.red, self.green, self.blue, self.opacity) = c;
            Ok(true)
        })
    }
}

// ================================================================================ ValueInput

/// The kind of a [`ValueInput`] (`ValueTypes`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ValueType {
    /// `StringValueType` (0).
    String = 0,
    /// `RealValueType` (1).
    Real = 1,
    /// `ObjectValueType` (2).
    Object = 2,
    /// `BooleanValueType` (3).
    Boolean = 3,
}

/// A value handed to a consumer: a real in internal units, an expression string evaluated
/// later by the consumer, an object, or a boolean.
#[derive(Clone)]
pub enum ValueInput {
    /// A real in the internal units of whatever it feeds.
    Real(f64),
    /// An expression the consumer evaluates; not validated at creation.
    String(String),
    /// An object reference.
    Object(Rc<dyn Any>),
    /// A boolean.
    Boolean(bool),
}

impl fmt::Debug for ValueInput {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Real(v) => f.debug_tuple("Real").field(v).finish(),
            Self::String(s) => f.debug_tuple("String").field(s).finish(),
            Self::Object(_) => f.write_str("Object(..)"),
            Self::Boolean(b) => f.debug_tuple("Boolean").field(b).finish(),
        }
    }
}

impl PartialEq for ValueInput {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Real(a), Self::Real(b)) => a == b,
            (Self::String(a), Self::String(b)) => a == b,
            (Self::Object(a), Self::Object(b)) => Rc::ptr_eq(a, b),
            (Self::Boolean(a), Self::Boolean(b)) => a == b,
            _ => false,
        }
    }
}

fn not_of_type(what: &str) -> AppError {
    AppError::new(
        ErrorCode::ValueNotOfType,
        format!("the value is not {what}"),
    )
}

impl ValueInput {
    /// `createByReal`.
    #[must_use]
    pub const fn by_real(value: f64) -> Self {
        Self::Real(value)
    }

    /// `createByString`: any text, the empty string included.
    #[must_use]
    pub fn by_string(text: impl Into<String>) -> Self {
        Self::String(text.into())
    }

    /// `createByBoolean`.
    #[must_use]
    pub const fn by_boolean(value: bool) -> Self {
        Self::Boolean(value)
    }

    /// `createByObject`.
    #[must_use]
    pub fn by_object(object: Rc<dyn Any>) -> Self {
        Self::Object(object)
    }

    /// The kind.
    #[must_use]
    pub const fn value_type(&self) -> ValueType {
        match self {
            Self::Real(_) => ValueType::Real,
            Self::String(_) => ValueType::String,
            Self::Object(_) => ValueType::Object,
            Self::Boolean(_) => ValueType::Boolean,
        }
    }

    /// The real value.
    ///
    /// # Errors
    /// Code 100 for another kind (the failure value is −1).
    pub fn real_value(&self) -> AppResult<f64> {
        api(|| match self {
            Self::Real(v) => Ok(*v),
            _ => Err(not_of_type("a real")),
        })
    }

    /// The expression text.
    ///
    /// # Errors
    /// Code 100 for another kind.
    pub fn string_value(&self) -> AppResult<String> {
        api(|| match self {
            Self::String(s) => Ok(s.clone()),
            _ => Err(not_of_type("a string")),
        })
    }

    /// The boolean value.
    ///
    /// # Errors
    /// Code 100 for another kind.
    pub fn boolean_value(&self) -> AppResult<bool> {
        api(|| match self {
            Self::Boolean(b) => Ok(*b),
            _ => Err(not_of_type("a boolean")),
        })
    }

    /// The object reference.
    ///
    /// # Errors
    /// Code 100 for another kind.
    pub fn object_reference(&self) -> AppResult<Rc<dyn Any>> {
        api(|| match self {
            Self::Object(o) => Ok(Rc::clone(o)),
            _ => Err(not_of_type("an object")),
        })
    }
}

// =============================================================================== NamedValues

/// The 64-bit FNV-1a hash of the name bytes.
#[must_use]
pub fn fnv1a(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in bytes {
        h ^= u64::from(*b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

/// A name → value map whose index order follows the reference's hash-map iteration order.
#[derive(Clone, Debug, PartialEq)]
pub struct NamedValues {
    /// The entries in list (iteration) order.
    list: Vec<(String, ValueInput)>,
    /// The bucket count (a power of two).
    buckets: usize,
}

impl Default for NamedValues {
    fn default() -> Self {
        Self::create()
    }
}

impl NamedValues {
    /// An empty map.
    #[must_use]
    pub const fn create() -> Self {
        Self {
            list: Vec::new(),
            buckets: 8,
        }
    }

    /// The number of entries.
    #[must_use]
    pub const fn count(&self) -> usize {
        self.list.len()
    }

    fn bucket(&self, name: &str) -> usize {
        // The mask keeps the low bits; the bucket count is a power of two.
        (fnv1a(name.as_bytes()) as usize) & (self.buckets - 1)
    }

    /// The bucket count after growing for `size` entries.
    fn grown_buckets(&self, size: usize) -> usize {
        let required = size.max(8).next_power_of_two();
        if self.buckets >= required {
            self.buckets
        } else if self.buckets < 512 {
            self.buckets * 8
        } else {
            required
        }
    }

    /// Rebuilds the list order for a new bucket count.
    fn rehash(&mut self, buckets: usize) {
        self.buckets = buckets;
        let old = std::mem::take(&mut self.list);
        // First element (by current list position) of each bucket, as an index into `list`.
        let mut lo: Vec<Option<usize>> = vec![None; buckets];
        for entry in old {
            let b = self.bucket(&entry.0);
            match lo[b] {
                None => {
                    lo[b] = Some(self.list.len());
                    self.list.push(entry);
                }
                Some(at) => {
                    self.list.insert(at, entry);
                    // Everything at or after `at` moved one place.
                    for l in lo.iter_mut().flatten() {
                        if *l >= at {
                            *l += 1;
                        }
                    }
                    lo[b] = Some(at);
                }
            }
        }
    }

    /// Adds a value, or replaces the value of an existing name.
    ///
    /// # Errors
    /// Code 3 for an empty name.
    pub fn add(&mut self, name: &str, value: ValueInput) -> AppResult<bool> {
        api(|| {
            if name.is_empty() {
                return Err(AppError::bad_call("the name is empty"));
            }
            if let Some(slot) = self.list.iter_mut().find(|(n, _)| n == name) {
                slot.1 = value;
                return Ok(true);
            }
            let size = self.list.len() + 1;
            if size > self.buckets {
                let grown = self.grown_buckets(size);
                self.rehash(grown);
            }
            let b = self.bucket(name);
            let first = self.list.iter().position(|(n, _)| self.bucket(n) == b);
            let entry = (name.to_owned(), value);
            match first {
                None => self.list.push(entry),
                Some(at) => self.list.insert(at, entry),
            }
            Ok(true)
        })
    }

    /// The entry at `index` in iteration order.
    ///
    /// # Errors
    /// Code 3 for a negative index or one at or beyond the count.
    pub fn get_by_index(&self, index: i32) -> AppResult<(String, ValueInput)> {
        api(|| {
            usize::try_from(index)
                .ok()
                .and_then(|i| self.list.get(i))
                .cloned()
                .ok_or_else(|| AppError::bad_call("the index is out of range"))
        })
    }

    /// The value of a name; `None` when the name is not present.
    ///
    /// # Errors
    /// Code 3 for an empty name.
    pub fn get_value_by_name(&self, name: &str) -> AppResult<Option<ValueInput>> {
        api(|| {
            if name.is_empty() {
                return Err(AppError::bad_call("the name is empty"));
            }
            Ok(self
                .list
                .iter()
                .find(|(n, _)| n == name)
                .map(|(_, v)| v.clone()))
        })
    }

    /// The names in iteration order.
    #[must_use]
    pub fn names(&self) -> Vec<&str> {
        self.list.iter().map(|(n, _)| n.as_str()).collect()
    }
}

// ============================================================================ ObjectCollection

/// An ordered list that allows duplicates. Lists handed out by the user interface may be
/// read-only; their edits fail with code 3.
#[derive(Clone, Debug, PartialEq)]
pub struct ObjectCollection<T> {
    items: Vec<T>,
    read_only: bool,
}

impl<T: PartialEq + Clone> Default for ObjectCollection<T> {
    fn default() -> Self {
        Self::create()
    }
}

impl<T: PartialEq + Clone> ObjectCollection<T> {
    /// An empty, editable collection.
    #[must_use]
    pub const fn create() -> Self {
        Self {
            items: Vec::new(),
            read_only: false,
        }
    }

    /// An editable collection holding `items` in order.
    #[must_use]
    pub const fn create_with_array(items: Vec<T>) -> Self {
        Self {
            items,
            read_only: false,
        }
    }

    /// A read-only collection holding `items` in order.
    #[must_use]
    pub const fn read_only(items: Vec<T>) -> Self {
        Self {
            items,
            read_only: true,
        }
    }

    /// Whether edits are refused.
    #[must_use]
    pub const fn is_read_only(&self) -> bool {
        self.read_only
    }

    fn edit_check(&self) -> AppResult<()> {
        if self.read_only {
            Err(AppError::bad_call("the collection is read-only"))
        } else {
            Ok(())
        }
    }

    /// The number of items.
    #[must_use]
    pub const fn count(&self) -> usize {
        self.items.len()
    }

    /// The item at `index`; `None` out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&T> {
        self.items.get(index)
    }

    /// Appends an item (duplicates allowed).
    ///
    /// # Errors
    /// Code 3 on a read-only list.
    pub fn add(&mut self, item: T) -> AppResult<bool> {
        api(|| {
            self.edit_check()?;
            self.items.push(item);
            Ok(true)
        })
    }

    /// Removes the first occurrence of an item; false when it is not present.
    ///
    /// # Errors
    /// Code 3 on a read-only list.
    pub fn remove_by_item(&mut self, item: &T) -> AppResult<bool> {
        api(|| {
            self.edit_check()?;
            Ok(match self.items.iter().position(|i| i == item) {
                Some(at) => {
                    self.items.remove(at);
                    true
                }
                None => false,
            })
        })
    }

    /// Removes the item at `index`.
    ///
    /// # Errors
    /// Code 3 on a read-only list or for an index out of range.
    pub fn remove_by_index(&mut self, index: usize) -> AppResult<bool> {
        api(|| {
            self.edit_check()?;
            if index >= self.items.len() {
                return Err(AppError::bad_call("the index is out of range"));
            }
            self.items.remove(index);
            Ok(true)
        })
    }

    /// The index of the first occurrence at or after `start`, or −1.
    #[must_use]
    pub fn find(&self, item: &T, start: usize) -> i64 {
        self.items
            .iter()
            .enumerate()
            .skip(start)
            .find(|(_, i)| *i == item)
            .and_then(|(k, _)| i64::try_from(k).ok())
            .unwrap_or(-1)
    }

    /// Whether the item is present.
    #[must_use]
    pub fn contains(&self, item: &T) -> bool {
        self.items.contains(item)
    }

    /// Removes every item.
    ///
    /// # Errors
    /// Code 3 on a read-only list.
    pub fn clear(&mut self) -> AppResult<bool> {
        api(|| {
            self.edit_check()?;
            self.items.clear();
            Ok(true)
        })
    }

    /// A snapshot of the items.
    #[must_use]
    pub fn as_array(&self) -> Vec<T> {
        self.items.clone()
    }
}

// ======================================================================================= URL

/// A URL split into protocol and path (§5.11). Nothing is looked up.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Url {
    /// The scheme with its trailing colon, or empty.
    protocol: String,
    /// Everything after the first `://` (authority, query and fragment included), or the
    /// whole text when there is no scheme delimiter.
    path: String,
}

impl Url {
    /// Splits `text` at the first scheme delimiter.
    #[must_use]
    pub fn create(text: &str) -> Self {
        match text.find("://") {
            Some(at) => Self {
                protocol: format!("{}:", &text[..at]),
                path: text[at + 3..].to_owned(),
            },
            None => Self {
                protocol: String::new(),
                path: text.to_owned(),
            },
        }
    }

    /// The scheme with its trailing colon (`http:`), or empty.
    #[must_use]
    pub fn protocol(&self) -> &str {
        &self.protocol
    }

    /// Everything after the first `://`.
    #[must_use]
    pub fn path_name(&self) -> &str {
        &self.path
    }

    /// The text after the last slash (empty after a trailing slash).
    #[must_use]
    pub fn leaf_name(&self) -> &str {
        self.path.rsplit('/').next().unwrap_or("")
    }

    fn with_path(&self, path: String) -> Self {
        Self {
            protocol: self.protocol.clone(),
            path,
        }
    }

    /// The URL before the last slash of its path.
    #[must_use]
    pub fn parent(&self) -> Self {
        let cut = self.path.rfind('/').unwrap_or(0);
        self.with_path(self.path[..cut].to_owned())
    }

    /// A new URL with `path` appended after exactly one slash; `self` is unchanged.
    #[must_use]
    pub fn join(&self, path: &str) -> Self {
        let head = self.path.trim_end_matches('/');
        let tail = path.trim_start_matches('/');
        self.with_path(format!("{head}/{tail}"))
    }

    /// Whether the text is one or more ASCII letters, `://`, any extra slashes, then zero
    /// or more non-empty slash-separated segments with at most one trailing slash.
    #[must_use]
    pub fn is_url_valid(&self) -> bool {
        let Some(scheme) = self.protocol.strip_suffix(':') else {
            return false;
        };
        if scheme.is_empty() || !scheme.bytes().all(|b| b.is_ascii_alphabetic()) {
            return false;
        }
        let rest = self.path.trim_start_matches('/');
        let body = rest.strip_suffix('/').unwrap_or(rest);
        body.is_empty() || body.split('/').all(|s| !s.is_empty())
    }
}

impl fmt::Display for Url {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.protocol.is_empty() {
            f.write_str(&self.path)
        } else {
            write!(f, "{}//{}", self.protocol, self.path)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::last_error;

    #[test]
    fn color_ranges_and_order() {
        let mut c = Color::create(1, 2, 3, 255).unwrap();
        assert_eq!(c.get_color(), (1, 2, 3, 255));
        assert!(Color::create(256, 0, 0, 0).is_err());
        assert_eq!(last_error().0, 3);
        assert!(c.set_red(-1).is_err());
        assert!(c.set_opacity(300).is_err());
        assert_eq!(c.red(), 1);
        // set_color changes nothing unless all four pass.
        assert!(c.set_color(10, 20, 999, 40).is_err());
        assert_eq!(c.get_color(), (1, 2, 3, 255));
        assert!(c.set_color(10, 20, 30, 0).unwrap());
        assert_eq!(c.get_color(), (10, 20, 30, 0));
        assert!(c.set_green(255).unwrap());
        assert_eq!(c.green(), 255);
    }

    #[test]
    fn value_input_kinds() {
        let r = ValueInput::by_real(2.0);
        assert_eq!(r.value_type(), ValueType::Real);
        assert_eq!(r.real_value().unwrap(), 2.0);
        assert!(r.string_value().is_err());
        assert_eq!(last_error().0, 100);
        let s = ValueInput::by_string("");
        assert_eq!(s.string_value().unwrap(), "");
        assert!(s.real_value().is_err());
        let b = ValueInput::by_boolean(true);
        assert!(b.boolean_value().unwrap());
        assert!(b.object_reference().is_err());
        let o = ValueInput::by_object(Rc::new(5_u32));
        assert_eq!(o.value_type(), ValueType::Object);
        let obj = o.object_reference().unwrap();
        assert_eq!(obj.downcast_ref::<u32>(), Some(&5));
        assert_eq!(o.clone(), o);
    }

    #[test]
    fn named_values_iteration_order_matches_the_recorded_run() {
        let mut nv = NamedValues::create();
        for name in [
            "d", "b", "aa", "c", "z", "x", "alpha", "beta", "q", "Y", "d",
        ] {
            nv.add(name, ValueInput::by_string(name)).unwrap();
        }
        assert_eq!(nv.count(), 10);
        assert_eq!(
            nv.names(),
            ["alpha", "d", "z", "b", "beta", "x", "aa", "c", "q", "Y"]
        );
        // The duplicate replaced the value in place.
        assert_eq!(
            nv.get_value_by_name("d").unwrap(),
            Some(ValueInput::by_string("d"))
        );
        assert!(nv.add("", ValueInput::by_real(1.0)).is_err());
        assert!(nv.get_by_index(-1).is_err());
        assert!(nv.get_by_index(10).is_err());
        assert_eq!(nv.get_by_index(0).unwrap().0, "alpha");
        assert!(nv.get_value_by_name("").is_err());
        assert_eq!(nv.get_value_by_name("D").unwrap(), None);
    }

    #[test]
    fn object_collection_rules() {
        let mut c = ObjectCollection::create();
        c.add(1).unwrap();
        c.add(1).unwrap();
        c.add(2).unwrap();
        assert_eq!(c.count(), 3);
        assert!(c.remove_by_item(&1).unwrap());
        assert_eq!(c.as_array(), [1, 2]);
        assert_eq!(c.find(&2, 0), 1);
        assert_eq!(c.find(&2, 2), -1);
        assert_eq!(c.find(&9, 0), -1);
        assert!(c.contains(&1));
        assert!(c.remove_by_index(5).is_err());
        assert!(c.remove_by_index(0).unwrap());
        assert!(c.clear().unwrap());
        assert_eq!(c.count(), 0);
        let mut ro = ObjectCollection::read_only(vec![1, 2]);
        assert!(ro.add(3).is_err());
        assert!(ro.remove_by_item(&1).is_err());
        assert!(ro.remove_by_index(0).is_err());
        assert!(ro.clear().is_err());
        assert_eq!(ro.item(1), Some(&2));
        assert_eq!(ro.item(2), None);
    }

    #[test]
    fn url_split_and_validity() {
        let u = Url::create("http://foo/bar/baz?q#b");
        assert_eq!(u.protocol(), "http:");
        assert_eq!(u.path_name(), "foo/bar/baz?q#b");
        assert_eq!(u.leaf_name(), "baz?q#b");
        assert!(u.is_url_valid());
        let f = Url::create("file:///A/a b.txt");
        assert_eq!(f.path_name(), "/A/a b.txt");
        assert!(f.is_url_valid());
        let rel = Url::create("a/b");
        assert_eq!(rel.protocol(), "");
        assert_eq!(rel.path_name(), "a/b");
        assert!(!rel.is_url_valid());
        assert_eq!(
            Url::create("http://foo").join("bar").to_string(),
            "http://foo/bar"
        );
        assert_eq!(
            Url::create("http://foo/").join("/bar").to_string(),
            "http://foo/bar"
        );
        assert_eq!(
            Url::create("http://foo/bar").parent().to_string(),
            "http://foo"
        );
        assert_eq!(Url::create("http://foo/").leaf_name(), "");
        assert!(Url::create("http://foo/").is_url_valid());
        assert!(!Url::create("http://foo//bar").is_url_valid());
        assert!(!Url::create("ht1p://foo").is_url_valid());
        assert!(Url::create("http:////foo").is_url_valid());
        assert!(!Url::create("://foo").is_url_valid());
    }
}

//! The object and handle model every language binding shares.
//!
//! * **One type registry.** Every API class registers its `classType` string
//!   (`cw::<namespace>::<Class>`) and its base class. The registry is a single table owned
//!   by the core module: the core namespace must be registered before any other namespace,
//!   and every namespace shares the table, so an object of any namespace casts to a core base.
//! * **Wrapping.** A native object reaches a binding as a handle carrying its runtime
//!   `objectType`. The wrapper takes the most-derived registered class for that type, so a
//!   member declared to return a base class already yields the derived wrapper. A null
//!   handle becomes `None`.
//! * **Casting** (`X.cast(obj)`) returns the object when it is an instance of `X`, otherwise
//!   `None`. It never converts and never raises.
//! * **Equality is asymmetric.** `a.__eq__(b)` is false when `a` is not an instance of
//!   `type(b)`; otherwise the underlying objects decide. `__ne__` is true in the mismatch
//!   case, otherwise the native inequality.
//! * **Strict arguments.** A `bool` parameter accepts only an exact `bool`; an integer is a
//!   `TypeError`. A wrong argument count is a `TypeError` naming the member and both counts.
//! * **Fixed shape.** API classes have no constructor (`AttributeError`), instances refuse
//!   unknown attributes (`AttributeError`), and `__repr__` is the fixed class text.
//! * **Collections.** Classes with `count` and `item(i)` index like sequences: a negative
//!   index has the length added, then anything outside `[0, len)` is an `IndexError` naming
//!   the normalised index. Arrays returned by members are `<T>Vector` sequences, not lists.
//! * **Errors.** After a native call a non-zero last error raises `RuntimeError` with the
//!   text `<code> : <description>` and the call's own result is discarded.

use std::collections::BTreeMap;
use std::fmt;

/// The API namespaces, in the order their modules load (core first).
pub const NAMESPACES: [&str; 7] = [
    "core", "fusion", "cam", "drawing", "electron", "sim", "volume",
];

/// An exception a binding raises into the program.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BindingError {
    /// `RuntimeError`: a failed API call, text `<code> : <description>`.
    Runtime(String),
    /// `TypeError`: a wrong argument type or count.
    Type(String),
    /// `IndexError`: a collection index outside the range.
    Index(String),
    /// `AttributeError`: a constructor call or an unknown attribute assignment.
    Attribute(String),
    /// `ImportError`: a module the call needed could not be imported.
    Import(String),
}

impl BindingError {
    /// The Python exception class name.
    #[must_use]
    pub const fn python_class(&self) -> &'static str {
        match self {
            Self::Runtime(_) => "RuntimeError",
            Self::Type(_) => "TypeError",
            Self::Index(_) => "IndexError",
            Self::Attribute(_) => "AttributeError",
            Self::Import(_) => "ImportError",
        }
    }

    /// The exception text.
    #[must_use]
    pub fn message(&self) -> &str {
        match self {
            Self::Runtime(text)
            | Self::Type(text)
            | Self::Index(text)
            | Self::Attribute(text)
            | Self::Import(text) => text,
        }
    }
}

impl fmt::Display for BindingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {}", self.python_class(), self.message())
    }
}

impl std::error::Error for BindingError {}

/// The result of a binding call.
pub type BindingResult<T> = Result<T, BindingError>;

/// One registered class.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ClassInfo {
    /// The `classType` string, `cw::<namespace>::<Class>`.
    pub class_type: String,
    /// The base class's `classType`, `None` for the root `cw::core::Base`.
    pub base: Option<String>,
    /// The settable property names (assigning any other attribute is refused).
    pub properties: Vec<String>,
}

impl ClassInfo {
    /// The namespace (`core`, `fusion`, ...).
    #[must_use]
    pub fn namespace(&self) -> &str {
        split_class_type(&self.class_type).map_or("", |(namespace, _)| namespace)
    }

    /// The class name.
    #[must_use]
    pub fn name(&self) -> &str {
        split_class_type(&self.class_type).map_or("", |(_, name)| name)
    }

    /// The dotted Python name, `cw.<namespace>.<Class>`.
    #[must_use]
    pub fn python_name(&self) -> String {
        format!("cw.{}.{}", self.namespace(), self.name())
    }

    /// The fixed `__repr__` of every instance: `<class 'cw.<namespace>.<Class>'>`.
    #[must_use]
    pub fn repr(&self) -> String {
        format!("<class '{}'>", self.python_name())
    }
}

/// Splits `cw::<namespace>::<Class>` into its two parts.
#[must_use]
pub fn split_class_type(class_type: &str) -> Option<(&str, &str)> {
    let rest = class_type.strip_prefix("cw::")?;
    let (namespace, name) = rest.split_once("::")?;
    (!namespace.is_empty() && !name.is_empty() && !name.contains("::")).then_some((namespace, name))
}

/// The `classType` of the root class.
pub const BASE_CLASS: &str = "cw::core::Base";

/// The shared type registry.
#[derive(Clone, Debug, Default)]
pub struct TypeRegistry {
    namespaces: Vec<String>,
    classes: BTreeMap<String, ClassInfo>,
}

impl TypeRegistry {
    /// An empty registry (no namespace loaded).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Loads a namespace module. The core module must load first: any other namespace
    /// before it is refused, as is an unknown namespace. Loading the core module registers
    /// the root class.
    pub fn load_namespace(&mut self, namespace: &str) -> BindingResult<()> {
        if !NAMESPACES.contains(&namespace) {
            return Err(BindingError::Import(format!(
                "there is no API namespace named '{namespace}'"
            )));
        }
        if namespace != "core" && !self.is_loaded("core") {
            return Err(BindingError::Import(format!(
                "the '{namespace}' module needs the core module, which is not loaded"
            )));
        }
        if !self.is_loaded(namespace) {
            self.namespaces.push(namespace.to_owned());
            if namespace == "core" {
                self.classes.insert(
                    BASE_CLASS.to_owned(),
                    ClassInfo {
                        class_type: BASE_CLASS.to_owned(),
                        base: None,
                        properties: Vec::new(),
                    },
                );
            }
        }
        Ok(())
    }

    /// Whether a namespace module is loaded.
    #[must_use]
    pub fn is_loaded(&self, namespace: &str) -> bool {
        self.namespaces.iter().any(|loaded| loaded == namespace)
    }

    /// Registers a class with its base class and settable properties. The class's namespace
    /// must be loaded and its base registered already; registering the same class again
    /// replaces it.
    pub fn register(
        &mut self,
        class_type: &str,
        base: &str,
        properties: &[&str],
    ) -> BindingResult<()> {
        let (namespace, _) = split_class_type(class_type).ok_or_else(|| {
            BindingError::Type(format!("'{class_type}' is not an API class type"))
        })?;
        if !self.is_loaded(namespace) {
            return Err(BindingError::Import(format!(
                "the '{namespace}' module is not loaded"
            )));
        }
        if !self.classes.contains_key(base) {
            return Err(BindingError::Type(format!(
                "the base class '{base}' of '{class_type}' is not registered"
            )));
        }
        self.classes.insert(
            class_type.to_owned(),
            ClassInfo {
                class_type: class_type.to_owned(),
                base: Some(base.to_owned()),
                properties: properties.iter().map(|&name| name.to_owned()).collect(),
            },
        );
        Ok(())
    }

    /// A registered class.
    #[must_use]
    pub fn class(&self, class_type: &str) -> Option<&ClassInfo> {
        self.classes.get(class_type)
    }

    /// The number of registered classes.
    #[must_use]
    pub fn len(&self) -> usize {
        self.classes.len()
    }

    /// Whether nothing is registered.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.classes.is_empty()
    }

    /// The registered classes of one namespace, in `classType` order.
    pub fn classes_in<'a>(&'a self, namespace: &'a str) -> impl Iterator<Item = &'a ClassInfo> {
        self.classes
            .values()
            .filter(move |class| class.namespace() == namespace)
    }

    /// Whether `class_type` is `ancestor` or derives from it.
    #[must_use]
    pub fn is_subclass(&self, class_type: &str, ancestor: &str) -> bool {
        let mut current = Some(class_type);
        while let Some(name) = current {
            if name == ancestor {
                return true;
            }
            current = self
                .classes
                .get(name)
                .and_then(|class| class.base.as_deref());
        }
        false
    }

    /// The wrapper class for a runtime `objectType`: the type itself when registered,
    /// otherwise `declared` (the class the member is declared to return).
    #[must_use]
    pub fn wrapper_class<'a>(&'a self, object_type: &'a str, declared: &'a str) -> &'a str {
        if self.classes.contains_key(object_type) {
            object_type
        } else {
            declared
        }
    }

    /// Wraps a native handle: `None` for null, otherwise a wrapper of the most-derived
    /// registered class.
    #[must_use]
    pub fn wrap(&self, handle: Option<&Handle>, declared: &str) -> Option<Wrapper> {
        let handle = handle?;
        Some(Wrapper {
            handle: handle.clone(),
            class_type: self.wrapper_class(&handle.object_type, declared).to_owned(),
        })
    }

    /// `X.cast(obj)`: the object itself when it is an instance of `X`, otherwise `None`.
    #[must_use]
    pub fn cast(&self, target: &str, object: Option<&Wrapper>) -> Option<Wrapper> {
        object
            .filter(|wrapper| self.is_subclass(&wrapper.class_type, target))
            .cloned()
    }

    /// `lhs.__eq__(rhs)`: false when `lhs` is not an instance of `type(rhs)`, otherwise the
    /// identity of the underlying objects.
    #[must_use]
    pub fn eq(&self, lhs: &Wrapper, rhs: &Wrapper) -> bool {
        self.is_subclass(&lhs.class_type, &rhs.class_type) && lhs.handle.id == rhs.handle.id
    }

    /// `lhs.__ne__(rhs)`: true when `lhs` is not an instance of `type(rhs)`, otherwise the
    /// non-identity of the underlying objects.
    #[must_use]
    pub fn ne(&self, lhs: &Wrapper, rhs: &Wrapper) -> bool {
        !self.is_subclass(&lhs.class_type, &rhs.class_type) || lhs.handle.id != rhs.handle.id
    }

    /// The `==` operator: when `rhs`'s class strictly derives from `lhs`'s, Python tries the
    /// reflected `rhs.__eq__(lhs)` first, and since a wrapper's `__eq__` always answers with a
    /// bool (never "not implemented") that answer stands; otherwise `lhs.__eq__(rhs)` decides.
    #[must_use]
    pub fn eq_operator(&self, lhs: &Wrapper, rhs: &Wrapper) -> bool {
        if lhs.class_type != rhs.class_type && self.is_subclass(&rhs.class_type, &lhs.class_type) {
            self.eq(rhs, lhs)
        } else {
            self.eq(lhs, rhs)
        }
    }

    /// A Python constructor call of an API class: always refused.
    pub fn construct(&self, class_type: &str) -> BindingResult<Wrapper> {
        let name = self
            .class(class_type)
            .map_or_else(|| class_type.to_owned(), ClassInfo::python_name);
        Err(BindingError::Attribute(format!(
            "{name} cannot be created directly; obtain it from the API"
        )))
    }

    /// Assigning an attribute on an instance: only the class's own or inherited settable
    /// properties are accepted.
    pub fn set_attribute(&self, wrapper: &Wrapper, attribute: &str) -> BindingResult<()> {
        let mut current = Some(wrapper.class_type.as_str());
        while let Some(name) = current {
            let Some(class) = self.classes.get(name) else {
                break;
            };
            if class
                .properties
                .iter()
                .any(|property| property == attribute)
            {
                return Ok(());
            }
            current = class.base.as_deref();
        }
        Err(BindingError::Attribute(format!(
            "instances of {} accept no new attribute '{attribute}'",
            self.class(&wrapper.class_type)
                .map_or_else(|| wrapper.class_type.clone(), ClassInfo::python_name)
        )))
    }
}

/// A native object handle: the object's identity and its runtime `objectType`.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Handle {
    /// The identity of the native object.
    pub id: u64,
    /// The runtime `objectType` (`cw::<namespace>::<Class>`).
    pub object_type: String,
}

impl Handle {
    /// A handle.
    #[must_use]
    pub fn new(id: u64, object_type: impl Into<String>) -> Self {
        Self {
            id,
            object_type: object_type.into(),
        }
    }
}

/// A binding-side wrapper of a native object.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Wrapper {
    /// The wrapped object.
    pub handle: Handle,
    /// The wrapper's class.
    pub class_type: String,
}

/// A value crossing the binding boundary.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// `None`.
    None,
    /// An exact `bool`.
    Bool(bool),
    /// An `int`.
    Int(i64),
    /// A `float`.
    Float(f64),
    /// A `str`.
    Str(String),
    /// An API object.
    Object(Wrapper),
}

impl Value {
    /// The Python type name, for argument messages.
    #[must_use]
    pub const fn type_name(&self) -> &'static str {
        match self {
            Self::None => "NoneType",
            Self::Bool(_) => "bool",
            Self::Int(_) => "int",
            Self::Float(_) => "float",
            Self::Str(_) => "str",
            Self::Object(_) => "object",
        }
    }

    /// `value == None`: only `None` compares equal to `None`.
    #[must_use]
    pub const fn equals_none(&self) -> bool {
        matches!(self, Self::None)
    }
}

/// Converts a `bool` parameter: only an exact `bool` is accepted. `position` is 1-based.
pub fn expect_bool(value: &Value, member: &str, position: usize) -> BindingResult<bool> {
    match value {
        Value::Bool(flag) => Ok(*flag),
        other => Err(BindingError::Type(format!(
            "argument {position} of {member} must be a bool, not {}",
            other.type_name()
        ))),
    }
}

/// Checks a call's argument count against the accepted range.
pub fn expect_arg_count(
    member: &str,
    minimum: usize,
    maximum: usize,
    received: usize,
) -> BindingResult<()> {
    if (minimum..=maximum).contains(&received) {
        Ok(())
    } else {
        let expected = if minimum == maximum {
            minimum.to_string()
        } else {
            format!("{minimum} to {maximum}")
        };
        Err(BindingError::Type(format!(
            "{member} takes {expected} arguments but {received} were given"
        )))
    }
}

/// `__getitem__` of a counted collection: a negative index has `len` added, then the index
/// must lie in `[0, len)`. The error names the index after normalisation.
pub fn normalize_index(index: i64, len: usize) -> BindingResult<usize> {
    let len_signed = i64::try_from(len).unwrap_or(i64::MAX);
    let normalized = if index < 0 {
        index.saturating_add(len_signed)
    } else {
        index
    };
    if (0..len_signed).contains(&normalized) {
        Ok(usize::try_from(normalized).unwrap_or(usize::MAX))
    } else {
        Err(BindingError::Index(format!(
            "index {normalized} is outside the collection"
        )))
    }
}

/// `__iter__` of a counted collection: yields `item(0)`, `item(1)`, ... re-reading the count
/// before every step, so items added or removed during iteration are seen.
pub fn iterate<T>(
    mut count: impl FnMut() -> usize,
    mut item: impl FnMut(usize) -> T,
) -> impl Iterator<Item = T> {
    let mut index = 0;
    std::iter::from_fn(move || {
        if index < count() {
            let value = item(index);
            index += 1;
            Some(value)
        } else {
            None
        }
    })
}

/// A `<T>Vector` an API member returns: sequence-like (length, indexing, iteration) but not
/// a list; callers that need a list convert it.
#[derive(Clone, Debug, PartialEq)]
pub struct Vector<T> {
    element_class: String,
    items: Vec<T>,
}

impl<T: Clone> Vector<T> {
    /// A vector of `element_class` elements (`String`, `Double`, `Script`, ...).
    #[must_use]
    pub fn new(element_class: impl Into<String>, items: Vec<T>) -> Self {
        Self {
            element_class: element_class.into(),
            items,
        }
    }

    /// The Python class name, `<element>Vector`.
    #[must_use]
    pub fn class_name(&self) -> String {
        format!("{}Vector", self.element_class)
    }

    /// `len(vector)`.
    #[must_use]
    pub fn len(&self) -> usize {
        self.items.len()
    }

    /// Whether the vector is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    /// `vector[index]`, with the collection index rule.
    pub fn get(&self, index: i64) -> BindingResult<T> {
        normalize_index(index, self.items.len()).map(|index| self.items[index].clone())
    }

    /// `list(vector)`.
    #[must_use]
    pub fn to_list(&self) -> Vec<T> {
        self.items.clone()
    }
}

/// Finishes a wrapped native call: a non-zero last error turns into `RuntimeError` and the
/// call's result is dropped.
pub fn finish_call<T>(result: T) -> BindingResult<T> {
    match crate::error::check_last_error() {
        Some(text) => Err(BindingError::Runtime(text)),
        None => Ok(result),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn registry() -> TypeRegistry {
        let mut registry = TypeRegistry::new();
        registry.load_namespace("core").unwrap();
        registry.load_namespace("fusion").unwrap();
        registry
            .register("cw::core::ObjectCollection", BASE_CLASS, &[])
            .unwrap();
        registry
            .register("cw::fusion::BRepFace", BASE_CLASS, &["isVisible"])
            .unwrap();
        registry
    }

    #[test]
    fn core_loads_first_and_namespaces_are_known() {
        let mut registry = TypeRegistry::new();
        assert!(matches!(
            registry.load_namespace("cam"),
            Err(BindingError::Import(_))
        ));
        assert!(matches!(
            registry.load_namespace("nope"),
            Err(BindingError::Import(_))
        ));
        registry.load_namespace("core").unwrap();
        registry.load_namespace("cam").unwrap();
        registry.load_namespace("cam").unwrap();
        assert!(registry.is_loaded("cam"));
        assert!(matches!(
            registry.register("cw::sim::Study", BASE_CLASS, &[]),
            Err(BindingError::Import(_))
        ));
        assert!(matches!(
            registry.register("cw::cam::Setup", "cw::cam::Missing", &[]),
            Err(BindingError::Type(_))
        ));
        assert!(matches!(
            registry.register("Setup", BASE_CLASS, &[]),
            Err(BindingError::Type(_))
        ));
    }

    #[test]
    fn wrapping_picks_the_most_derived_class_and_null_is_none() {
        let registry = registry();
        let face = Handle::new(7, "cw::fusion::BRepFace");
        let wrapped = registry.wrap(Some(&face), BASE_CLASS).unwrap();
        assert_eq!(wrapped.class_type, "cw::fusion::BRepFace");
        let unknown = Handle::new(8, "cw::fusion::NotRegistered");
        assert_eq!(
            registry
                .wrap(Some(&unknown), BASE_CLASS)
                .unwrap()
                .class_type,
            BASE_CLASS
        );
        assert_eq!(registry.wrap(None, BASE_CLASS), None);
        let class = registry.class("cw::core::ObjectCollection").unwrap();
        assert_eq!(class.repr(), "<class 'cw.core.ObjectCollection'>");
        assert_eq!(class.namespace(), "core");
        assert_eq!(class.name(), "ObjectCollection");
    }

    #[test]
    fn cast_returns_the_object_or_none() {
        let registry = registry();
        let face = registry
            .wrap(Some(&Handle::new(1, "cw::fusion::BRepFace")), BASE_CLASS)
            .unwrap();
        assert_eq!(registry.cast(BASE_CLASS, Some(&face)), Some(face.clone()));
        assert_eq!(
            registry.cast("cw::core::ObjectCollection", Some(&face)),
            None
        );
        assert_eq!(registry.cast(BASE_CLASS, None), None);
    }

    #[test]
    fn equality_is_asymmetric() {
        let registry = registry();
        let handle = Handle::new(5, "cw::fusion::BRepFace");
        let face = Wrapper {
            handle: handle.clone(),
            class_type: "cw::fusion::BRepFace".to_owned(),
        };
        let base = Wrapper {
            handle,
            class_type: BASE_CLASS.to_owned(),
        };
        assert!(registry.eq(&face, &base));
        assert!(!registry.eq(&base, &face));
        assert!(!registry.ne(&face, &base));
        assert!(registry.ne(&base, &face));
        // The operator tries the subclass operand's reflected method first.
        assert!(registry.eq_operator(&base, &face));
        assert!(registry.eq_operator(&face, &base));
        let other = Wrapper {
            handle: Handle::new(6, "cw::fusion::BRepFace"),
            class_type: "cw::fusion::BRepFace".to_owned(),
        };
        assert!(!registry.eq(&face, &other));
        assert!(registry.ne(&face, &other));
        assert!(registry.eq(&face, &face.clone()));
    }

    #[test]
    fn instances_are_fixed_and_classes_have_no_constructor() {
        let registry = registry();
        let face = registry
            .wrap(Some(&Handle::new(1, "cw::fusion::BRepFace")), BASE_CLASS)
            .unwrap();
        assert_eq!(registry.set_attribute(&face, "isVisible"), Ok(()));
        let refused = registry.set_attribute(&face, "myTag").unwrap_err();
        assert_eq!(refused.python_class(), "AttributeError");
        assert!(refused.message().contains("myTag"));
        assert!(matches!(
            registry.construct("cw::fusion::BRepFace"),
            Err(BindingError::Attribute(_))
        ));
    }

    #[test]
    fn bool_arguments_are_strict() {
        assert_eq!(expect_bool(&Value::Bool(false), "m", 1), Ok(false));
        for bad in [
            Value::Int(0),
            Value::Int(1),
            Value::None,
            Value::Str("True".into()),
        ] {
            let error = expect_bool(&bad, "set_flag", 1).unwrap_err();
            assert_eq!(error.python_class(), "TypeError");
            assert!(error.message().contains("set_flag"));
        }
        assert_eq!(expect_arg_count("run", 0, 1, 1), Ok(()));
        let error = expect_arg_count("run", 0, 1, 3).unwrap_err();
        assert!(error.message().contains("run") && error.message().contains('3'));
    }

    #[test]
    fn negative_indices_normalise_and_report_the_normalised_index() {
        assert_eq!(normalize_index(-1, 3), Ok(2));
        assert_eq!(normalize_index(0, 3), Ok(0));
        let error = normalize_index(-5, 3).unwrap_err();
        assert_eq!(error.python_class(), "IndexError");
        assert!(error.message().contains("-2"));
        assert!(normalize_index(3, 3).unwrap_err().message().contains('3'));
        assert!(normalize_index(0, 0).is_err());
    }

    #[test]
    fn iteration_rereads_the_count() {
        let mut items = vec![1, 2, 3];
        let seen: Vec<i32> = {
            let items_ref = std::cell::RefCell::new(&mut items);
            iterate(
                || items_ref.borrow().len(),
                |index| {
                    let mut list = items_ref.borrow_mut();
                    let value = list[index];
                    if index == 0 {
                        list.pop();
                    }
                    value
                },
            )
            .collect()
        };
        assert_eq!(seen, [1, 2]);
    }

    #[test]
    fn vectors_are_sequences_not_lists() {
        let vector = Vector::new("String", vec!["a".to_owned(), "b".to_owned()]);
        assert_eq!(vector.class_name(), "StringVector");
        assert_eq!(vector.len(), 2);
        assert_eq!(vector.get(-1), Ok("b".to_owned()));
        assert!(vector.get(2).is_err());
        assert_eq!(vector.to_list(), ["a", "b"]);
    }

    #[test]
    fn finish_call_raises_runtime_error_from_the_last_error() {
        use crate::error::{AddinError, api};
        let _failed: crate::AddinResult<()> = api(|| Err(AddinError::bad_call("bad index 4")));
        assert_eq!(
            finish_call(5),
            Err(BindingError::Runtime("3 : bad index 4".to_owned()))
        );
        api(|| Ok(())).unwrap();
        assert_eq!(finish_call(5), Ok(5));
    }
}

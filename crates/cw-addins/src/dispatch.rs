//! The language-neutral object layer every language binding drives.
//!
//! The API is described once, as a table of classes ([`ClassDef`]) whose members are plain
//! Rust functions over [`ApiValue`]s. A language binding (the Python package, the
//! TypeScript namespaces) builds its classes from this table and routes every property read,
//! property write and method call through [`Schema::get`], [`Schema::set`] and
//! [`Schema::call`]. That keeps the binding conventions of [`crate::binding`] in one place:
//!
//! * **Arguments are checked before the member runs.** The count must lie between the
//!   number of required parameters and the number of parameters; each argument must match
//!   its parameter's [`ParamType`]. A `bool` parameter takes only an exact boolean, an
//!   integer parameter only an integer (a boolean is refused there too), a floating-point
//!   parameter an integer or a float, an object parameter an object that is an instance of
//!   the declared class (or nothing, when the parameter accepts `None`).
//! * **Every call ends with the last-error check.** When the member leaves a non-zero last
//!   error, the call raises `RuntimeError("<code> : <description>")` and its own result is
//!   discarded, whatever the member returned.
//! * **Objects keep their identity.** An object is a reference-counted handle to the
//!   product object; two handles of the same product object compare equal
//!   ([`ApiObject::same_object`]).
//! * **Event handlers are the program's objects.** An event's `add` receives a
//!   [`HandlerRef`] that the program owns; the event keeps only a weak reference, so a
//!   handler the program drops stops receiving notifications.

use std::any::Any;
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::fmt;
use std::rc::Rc;

use cw_features::error::CallScope;

use crate::binding::{BindingError, BindingResult, split_class_type};
use crate::error::check_last_error;
use crate::events::EventHandler;

/// A product object exposed to programs.
pub trait ApiObject: Any {
    /// The runtime class type, `cw::<namespace>::<Class>` (the `objectType` property).
    fn object_type(&self) -> String;

    /// Whether the object still refers to a live product object (`isValid`).
    fn is_valid(&self) -> bool {
        true
    }

    /// Whether `other` refers to the same product object. The default compares addresses.
    fn same_object(&self, other: &dyn ApiObject) -> bool {
        std::ptr::addr_eq(
            std::ptr::from_ref::<dyn Any>(self.as_any()),
            std::ptr::from_ref::<dyn Any>(other.as_any()),
        )
    }

    /// The object as `Any`, for the member functions to downcast.
    fn as_any(&self) -> &dyn Any;
}

/// A counted reference to an API object.
#[derive(Clone)]
pub struct ObjRef(Rc<dyn ApiObject>);

impl ObjRef {
    /// Wraps an object.
    #[must_use]
    pub fn new(object: impl ApiObject) -> Self {
        Self(Rc::new(object))
    }

    /// Wraps an already shared object.
    #[must_use]
    pub fn from_rc(object: Rc<dyn ApiObject>) -> Self {
        Self(object)
    }

    /// The object.
    #[must_use]
    pub fn object(&self) -> &dyn ApiObject {
        &*self.0
    }

    /// The runtime class type.
    #[must_use]
    pub fn object_type(&self) -> String {
        self.0.object_type()
    }

    /// The object downcast to its implementation type.
    #[must_use]
    pub fn downcast<T: 'static>(&self) -> Option<&T> {
        self.0.as_any().downcast_ref::<T>()
    }

    /// Whether both refer to the same product object.
    #[must_use]
    pub fn same(&self, other: &Self) -> bool {
        self.0.same_object(other.object())
    }
}

impl PartialEq for ObjRef {
    fn eq(&self, other: &Self) -> bool {
        self.same(other)
    }
}

impl fmt::Debug for ObjRef {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("ObjRef").field(&self.object_type()).finish()
    }
}

/// The program side of an event handler: what an event calls on delivery.
pub struct Director {
    notify: Box<dyn Fn(ApiValue)>,
}

impl Director {
    /// A director that passes each delivery's arguments to `notify`.
    #[must_use]
    pub fn new(notify: impl Fn(ApiValue) + 'static) -> Self {
        Self {
            notify: Box::new(notify),
        }
    }

    /// Delivers one notification.
    pub fn notify(&self, args: ApiValue) {
        (self.notify)(args);
    }
}

impl fmt::Debug for Director {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("Director")
    }
}

/// Event arguments that can be handed to a program.
pub trait ToArgs {
    /// The arguments as an API value.
    fn to_args(&self) -> ApiValue;
}

impl<A: ToArgs> EventHandler<A> for Director {
    fn notify(&self, args: &A) {
        Director::notify(self, args.to_args());
    }
}

/// A handler object the program owns; events keep only weak references to it.
pub type HandlerRef = Rc<Director>;

/// A value crossing the binding boundary.
#[derive(Clone, Debug, PartialEq)]
pub enum ApiValue {
    /// `None` / `null`.
    None,
    /// A boolean.
    Bool(bool),
    /// An integer.
    Int(i64),
    /// A floating-point number.
    Float(f64),
    /// A string.
    Str(String),
    /// An API object.
    Object(ObjRef),
    /// A list given by the program (a Python list or tuple, a JavaScript array).
    List(Vec<ApiValue>),
    /// An array returned by a member: a `<T>Vector` sequence, not a list.
    Vector(VectorValue),
    /// An event handler object.
    Handler(HandlerHandle),
    /// A value of a type the API does not take (named by its type), kept so that the
    /// argument check can refuse it.
    Foreign(String),
}

/// An array a member returns.
#[derive(Clone, Debug, PartialEq)]
pub struct VectorValue {
    /// The element class name (`Base`, `Script`, `String`, `Double`, ...): the sequence
    /// class is this name followed by `Vector`.
    pub element: String,
    /// The elements.
    pub items: Vec<ApiValue>,
}

/// A handler crossing the boundary (compared by identity).
#[derive(Clone)]
pub struct HandlerHandle(pub HandlerRef);

impl PartialEq for HandlerHandle {
    fn eq(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.0, &other.0)
    }
}

impl fmt::Debug for HandlerHandle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("HandlerHandle")
    }
}

impl ApiValue {
    /// The value's type name as the binding reports it in argument errors.
    #[must_use]
    pub const fn type_name(&self) -> &'static str {
        match self {
            Self::None => "NoneType",
            Self::Bool(_) => "bool",
            Self::Int(_) => "int",
            Self::Float(_) => "float",
            Self::Str(_) => "str",
            Self::Object(_) => "object",
            Self::List(_) => "list",
            Self::Vector(_) => "vector",
            Self::Handler(_) => "handler",
            Self::Foreign(_) => "object",
        }
    }

    /// Wraps an object, or `None`.
    #[must_use]
    pub fn object(object: Option<ObjRef>) -> Self {
        object.map_or(Self::None, Self::Object)
    }

    /// A vector of objects.
    #[must_use]
    pub fn object_vector(element: &str, items: impl IntoIterator<Item = ObjRef>) -> Self {
        Self::Vector(VectorValue {
            element: element.to_owned(),
            items: items.into_iter().map(Self::Object).collect(),
        })
    }

    /// A vector of strings (`StringVector`).
    #[must_use]
    pub fn string_vector(items: impl IntoIterator<Item = String>) -> Self {
        Self::Vector(VectorValue {
            element: "String".to_owned(),
            items: items.into_iter().map(Self::Str).collect(),
        })
    }

    /// The boolean (checked by the parameter type before a member runs).
    #[must_use]
    pub const fn as_bool(&self) -> bool {
        matches!(self, Self::Bool(true))
    }

    /// The integer (checked by the parameter type before a member runs).
    #[must_use]
    pub const fn as_int(&self) -> i64 {
        match self {
            Self::Int(value) => *value,
            _ => 0,
        }
    }

    /// The number, integers widened (checked by the parameter type before a member runs).
    #[must_use]
    #[allow(clippy::cast_precision_loss)]
    pub const fn as_float(&self) -> f64 {
        match self {
            Self::Int(value) => *value as f64,
            Self::Float(value) => *value,
            _ => 0.0,
        }
    }

    /// The string (checked by the parameter type before a member runs).
    #[must_use]
    pub fn as_str(&self) -> &str {
        match self {
            Self::Str(value) => value,
            _ => "",
        }
    }

    /// The object, if any.
    #[must_use]
    pub fn as_object(&self) -> Option<&ObjRef> {
        match self {
            Self::Object(object) => Some(object),
            _ => None,
        }
    }
}

/// What a parameter accepts.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ParamType {
    /// Exactly a boolean.
    Bool,
    /// An integer (not a boolean).
    Int,
    /// An integer or a floating-point number (not a boolean).
    Float,
    /// A string.
    Str,
    /// An instance of the class (its class type); `nullable` also accepts `None`.
    Object {
        /// The declared class type.
        class_type: &'static str,
        /// Whether `None` is accepted.
        nullable: bool,
    },
    /// A list or tuple whose elements are instances of the class type.
    ObjectList(&'static str),
    /// A list or tuple of strings.
    StrList,
    /// An event handler whose class is the named handler class.
    Handler(&'static str),
    /// Anything.
    Any,
}

impl ParamType {
    /// The annotation text a binding shows for the parameter.
    #[must_use]
    pub fn annotation(&self) -> String {
        match self {
            Self::Bool => "bool".to_owned(),
            Self::Int => "int".to_owned(),
            Self::Float => "float".to_owned(),
            Self::Str => "str".to_owned(),
            Self::Object { class_type, .. } | Self::Handler(class_type) => {
                split_class_type(class_type).map_or((*class_type).to_owned(), |(_, n)| n.into())
            }
            Self::ObjectList(class_type) => format!(
                "list[{}]",
                split_class_type(class_type).map_or(*class_type, |(_, n)| n)
            ),
            Self::StrList => "list[str]".to_owned(),
            Self::Any => "object".to_owned(),
        }
    }
}

/// One parameter.
#[derive(Clone, Debug, PartialEq)]
pub struct Param {
    /// The parameter name.
    pub name: &'static str,
    /// What it accepts.
    pub ty: ParamType,
    /// The default, for an optional parameter.
    pub default: Option<ApiValue>,
}

impl Param {
    /// A required parameter.
    #[must_use]
    pub const fn new(name: &'static str, ty: ParamType) -> Self {
        Self {
            name,
            ty,
            default: None,
        }
    }

    /// An optional parameter.
    #[must_use]
    pub const fn optional(name: &'static str, ty: ParamType, default: ApiValue) -> Self {
        Self {
            name,
            ty,
            default: Some(default),
        }
    }
}

/// Reads a property.
pub type Getter = fn(&ObjRef) -> BindingResult<ApiValue>;
/// Writes a property.
pub type Setter = fn(&ObjRef, ApiValue) -> BindingResult<()>;
/// Calls a method on an object.
pub type MethodFn = fn(&ObjRef, &[ApiValue]) -> BindingResult<ApiValue>;
/// Calls a static method.
pub type StaticFn = fn(&[ApiValue]) -> BindingResult<ApiValue>;

/// What a member is.
#[derive(Clone)]
pub enum MemberKind {
    /// A property: read-only when there is no setter.
    Property {
        /// The value type's annotation.
        ty: &'static str,
        /// The reader.
        get: Getter,
        /// The writer, with the setter's parameter type.
        set: Option<(ParamType, Setter)>,
    },
    /// An instance method.
    Method {
        /// The parameters.
        params: Vec<Param>,
        /// The return type's annotation.
        returns: &'static str,
        /// The implementation.
        call: MethodFn,
    },
    /// A static method.
    Static {
        /// The parameters.
        params: Vec<Param>,
        /// The return type's annotation.
        returns: &'static str,
        /// The implementation.
        call: StaticFn,
    },
}

impl fmt::Debug for MemberKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Property { ty, set, .. } => f
                .debug_struct("Property")
                .field("ty", ty)
                .field("settable", &set.is_some())
                .finish(),
            Self::Method {
                params, returns, ..
            } => f
                .debug_struct("Method")
                .field("params", params)
                .field("returns", returns)
                .finish(),
            Self::Static {
                params, returns, ..
            } => f
                .debug_struct("Static")
                .field("params", params)
                .field("returns", returns)
                .finish(),
        }
    }
}

/// One member of a class.
#[derive(Clone, Debug)]
pub struct MemberDef {
    /// The member name.
    pub name: &'static str,
    /// What it is.
    pub kind: MemberKind,
    /// The member reads the last error the previous call left (`getLastError`): it runs
    /// without clearing it and without the final check.
    pub reads_last_error: bool,
}

/// What kind of class a definition is.
#[derive(Clone, Debug, PartialEq)]
pub enum ClassKind {
    /// An API object class: no constructor, fixed attributes.
    Object,
    /// An enumeration: named integer constants on the class.
    Enum(Vec<(&'static str, i64)>),
    /// An event-handler class programs subclass; `notify(args)` receives the named
    /// arguments class.
    Handler {
        /// The arguments class type.
        args: &'static str,
    },
}

/// One class of the API.
#[derive(Clone, Debug)]
pub struct ClassDef {
    /// The class type, `cw::<namespace>::<Class>`.
    pub class_type: &'static str,
    /// The base class type; `None` for the root and for enumerations and handlers.
    pub base: Option<&'static str>,
    /// The kind.
    pub kind: ClassKind,
    /// The members the class itself declares.
    pub members: Vec<MemberDef>,
}

impl ClassDef {
    /// The namespace.
    #[must_use]
    pub fn namespace(&self) -> &'static str {
        split_class_type(self.class_type).map_or("", |(namespace, _)| namespace)
    }

    /// The class name.
    #[must_use]
    pub fn name(&self) -> &'static str {
        split_class_type(self.class_type).map_or("", |(_, name)| name)
    }

    /// The member the class itself declares under `name`.
    #[must_use]
    pub fn own_member(&self, name: &str) -> Option<&MemberDef> {
        self.members.iter().find(|member| member.name == name)
    }

    /// Whether the class is a collection (it has `count` and `item` somewhere in its
    /// hierarchy is checked by [`Schema::is_collection`]).
    #[must_use]
    pub fn declares(&self, name: &str) -> bool {
        self.own_member(name).is_some()
    }
}

/// The class table.
#[derive(Clone, Debug, Default)]
pub struct Schema {
    classes: BTreeMap<&'static str, ClassDef>,
    order: Vec<&'static str>,
}

impl Schema {
    /// An empty table.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a class; a class with the same type is replaced.
    pub fn add(&mut self, class: ClassDef) {
        if !self.classes.contains_key(class.class_type) {
            self.order.push(class.class_type);
        }
        self.classes.insert(class.class_type, class);
    }

    /// The class of a type.
    #[must_use]
    pub fn class(&self, class_type: &str) -> Option<&ClassDef> {
        self.classes.get(class_type)
    }

    /// Every class in the order it was added (bases before derived classes when the
    /// tables are written that way).
    pub fn classes(&self) -> impl Iterator<Item = &ClassDef> {
        self.order.iter().filter_map(|name| self.classes.get(name))
    }

    /// The classes of one namespace, in order.
    pub fn namespace<'a>(&'a self, namespace: &'a str) -> impl Iterator<Item = &'a ClassDef> {
        self.classes()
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
            current = self.classes.get(name).and_then(|class| class.base);
        }
        false
    }

    /// The most-derived registered class for an object's runtime type: the runtime type
    /// itself when registered, otherwise its nearest registered ancestor is unknown, so the
    /// declared class.
    #[must_use]
    pub fn wrapper_class<'a>(&'a self, object_type: &'a str, declared: &'a str) -> &'a str {
        if self.classes.contains_key(object_type) {
            object_type
        } else {
            declared
        }
    }

    /// Finds a member along the class hierarchy.
    #[must_use]
    pub fn member(&self, class_type: &str, name: &str) -> Option<&MemberDef> {
        let mut current = Some(class_type);
        while let Some(class_name) = current {
            let class = self.classes.get(class_name)?;
            if let Some(member) = class.own_member(name) {
                return Some(member);
            }
            current = class.base;
        }
        None
    }

    /// Whether instances of the class index like sequences (`count` and `item`).
    #[must_use]
    pub fn is_collection(&self, class_type: &str) -> bool {
        matches!(
            self.member(class_type, "count"),
            Some(MemberDef {
                kind: MemberKind::Property { .. },
                ..
            })
        ) && matches!(
            self.member(class_type, "item"),
            Some(MemberDef {
                kind: MemberKind::Method { .. },
                ..
            })
        )
    }

    /// Reads a property of an object.
    pub fn get(&self, object: &ObjRef, name: &str) -> BindingResult<ApiValue> {
        let class_type = object.object_type();
        match self.member(&class_type, name).map(|member| &member.kind) {
            Some(MemberKind::Property { get, .. }) => finish(scoped(|| get(object))),
            _ => Err(no_attribute(&class_type, name)),
        }
    }

    /// Writes a property of an object.
    pub fn set(&self, object: &ObjRef, name: &str, value: ApiValue) -> BindingResult<()> {
        let class_type = object.object_type();
        match self.member(&class_type, name).map(|member| &member.kind) {
            Some(MemberKind::Property {
                set: Some((ty, set)),
                ..
            }) => {
                let setter = format!("{}_set_{name}", class_name(&class_type));
                check_argument(self, ty, &value, &setter, 1)?;
                finish(scoped(|| set(object, value)))
            }
            Some(MemberKind::Property { set: None, .. }) => Err(BindingError::Attribute(format!(
                "property '{name}' of {} is read-only",
                class_name(&class_type)
            ))),
            _ => Err(no_attribute(&class_type, name)),
        }
    }

    /// Calls a method of an object.
    pub fn call(&self, object: &ObjRef, name: &str, args: &[ApiValue]) -> BindingResult<ApiValue> {
        let class_type = object.object_type();
        match self.member(&class_type, name) {
            Some(MemberDef {
                kind: MemberKind::Method { params, call, .. },
                reads_last_error,
                ..
            }) => {
                let member = format!("{}_{name}", class_name(&class_type));
                let args = self.bind_arguments(&member, params, args)?;
                if *reads_last_error {
                    call(object, &args)
                } else {
                    finish(scoped(|| call(object, &args)))
                }
            }
            _ => Err(no_attribute(&class_type, name)),
        }
    }

    /// Calls a static method of a class.
    pub fn call_static(
        &self,
        class_type: &str,
        name: &str,
        args: &[ApiValue],
    ) -> BindingResult<ApiValue> {
        match self.member(class_type, name).map(|member| &member.kind) {
            Some(MemberKind::Static { params, call, .. }) => {
                let member = format!("{}_{name}", class_name(class_type));
                let args = self.bind_arguments(&member, params, args)?;
                finish(scoped(|| call(&args)))
            }
            _ => Err(no_attribute(class_type, name)),
        }
    }

    /// Checks the count and the type of every argument and fills in the defaults.
    pub fn bind_arguments(
        &self,
        member: &str,
        params: &[Param],
        args: &[ApiValue],
    ) -> BindingResult<Vec<ApiValue>> {
        let required = params.iter().take_while(|p| p.default.is_none()).count();
        if args.len() < required || args.len() > params.len() {
            let expected = if required == params.len() {
                required.to_string()
            } else {
                format!("{required} to {}", params.len())
            };
            return Err(BindingError::Type(format!(
                "{member} takes {expected} arguments but {} were given",
                args.len()
            )));
        }
        let mut bound = Vec::with_capacity(params.len());
        for (index, param) in params.iter().enumerate() {
            match args.get(index) {
                Some(value) => {
                    check_argument(self, &param.ty, value, member, index + 1)?;
                    bound.push(value.clone());
                }
                None => bound.push(param.default.clone().unwrap_or(ApiValue::None)),
            }
        }
        Ok(bound)
    }
}

fn class_name(class_type: &str) -> &str {
    split_class_type(class_type).map_or(class_type, |(_, name)| name)
}

fn no_attribute(class_type: &str, name: &str) -> BindingError {
    BindingError::Attribute(format!(
        "'{}' object has no attribute '{name}'",
        class_name(class_type)
    ))
}

fn type_error(member: &str, position: usize, expected: &str, value: &ApiValue) -> BindingError {
    BindingError::Type(format!(
        "argument {position} of {member} must be {expected}, not {}",
        value.type_name()
    ))
}

fn check_argument(
    schema: &Schema,
    ty: &ParamType,
    value: &ApiValue,
    member: &str,
    position: usize,
) -> BindingResult<()> {
    let accepted = match ty {
        ParamType::Bool => matches!(value, ApiValue::Bool(_)),
        ParamType::Int => matches!(value, ApiValue::Int(_)),
        ParamType::Float => matches!(value, ApiValue::Int(_) | ApiValue::Float(_)),
        ParamType::Str => matches!(value, ApiValue::Str(_)),
        ParamType::Object {
            class_type,
            nullable,
        } => match value {
            ApiValue::None => *nullable,
            ApiValue::Object(object) => schema.is_subclass(&object.object_type(), class_type),
            _ => false,
        },
        ParamType::ObjectList(class_type) => match value {
            ApiValue::List(items) => items.iter().all(|item| {
                item.as_object()
                    .is_some_and(|object| schema.is_subclass(&object.object_type(), class_type))
            }),
            _ => false,
        },
        ParamType::StrList => match value {
            ApiValue::List(items) => items.iter().all(|item| matches!(item, ApiValue::Str(_))),
            _ => false,
        },
        ParamType::Handler(_) => matches!(value, ApiValue::Handler(_)),
        ParamType::Any => true,
    };
    if accepted {
        Ok(())
    } else {
        Err(type_error(member, position, &ty.annotation(), value))
    }
}

/// Runs a member as one outermost API call: the last error is cleared before it runs.
fn scoped<T>(member: impl FnOnce() -> BindingResult<T>) -> BindingResult<T> {
    let _scope = CallScope::enter();
    member()
}

/// The check every wrapped call ends with: a non-zero last error raises `RuntimeError`
/// with the `<code> : <description>` text and discards the call's result.
pub fn finish<T>(result: BindingResult<T>) -> BindingResult<T> {
    let result = result?;
    match check_last_error() {
        Some(text) => Err(BindingError::Runtime(text)),
        None => Ok(result),
    }
}

thread_local! {
    static SCHEMA: RefCell<Option<Rc<Schema>>> = const { RefCell::new(None) };
}

/// Installs the class table bindings on this thread use.
pub fn install_schema(schema: Schema) -> Rc<Schema> {
    let schema = Rc::new(schema);
    SCHEMA.with(|slot| *slot.borrow_mut() = Some(Rc::clone(&schema)));
    schema
}

/// The installed class table, if any.
#[must_use]
pub fn schema() -> Option<Rc<Schema>> {
    SCHEMA.with(|slot| slot.borrow().clone())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::{AddinError, api};

    struct Thing {
        value: RefCell<i64>,
    }

    impl ApiObject for Thing {
        fn object_type(&self) -> String {
            "cw::core::Thing".to_owned()
        }

        fn as_any(&self) -> &dyn Any {
            self
        }
    }

    fn thing(object: &ObjRef) -> &Thing {
        object.downcast::<Thing>().expect("a thing")
    }

    fn schema() -> Schema {
        let mut schema = Schema::new();
        schema.add(ClassDef {
            class_type: "cw::core::Base",
            base: None,
            kind: ClassKind::Object,
            members: vec![],
        });
        schema.add(ClassDef {
            class_type: "cw::core::Thing",
            base: Some("cw::core::Base"),
            kind: ClassKind::Object,
            members: vec![
                MemberDef {
                    name: "value",
                    reads_last_error: false,
                    kind: MemberKind::Property {
                        ty: "int",
                        get: |object| Ok(ApiValue::Int(*thing(object).value.borrow())),
                        set: Some((ParamType::Int, |object, value| {
                            *thing(object).value.borrow_mut() = value.as_int();
                            Ok(())
                        })),
                    },
                },
                MemberDef {
                    name: "toggle",
                    reads_last_error: false,
                    kind: MemberKind::Method {
                        params: vec![
                            Param::new("flag", ParamType::Bool),
                            Param::optional("scale", ParamType::Float, ApiValue::Float(1.0)),
                        ],
                        returns: "bool",
                        call: |_, args| {
                            Ok(ApiValue::Bool(
                                args[0].as_bool() && args[1].as_float() > 0.0,
                            ))
                        },
                    },
                },
                MemberDef {
                    name: "fail",
                    reads_last_error: false,
                    kind: MemberKind::Method {
                        params: vec![],
                        returns: "bool",
                        call: |_, _| {
                            let _ = api(|| -> crate::AddinResult<()> {
                                Err(AddinError::bad_call("no good"))
                            });
                            Ok(ApiValue::Bool(true))
                        },
                    },
                },
            ],
        });
        schema
    }

    #[test]
    fn arguments_are_checked_strictly_and_defaults_fill_in() {
        let schema = schema();
        let object = ObjRef::new(Thing {
            value: RefCell::new(1),
        });
        assert_eq!(
            schema.call(&object, "toggle", &[ApiValue::Bool(true)]),
            Ok(ApiValue::Bool(true))
        );
        let refused = schema
            .call(&object, "toggle", &[ApiValue::Int(1)])
            .unwrap_err();
        assert_eq!(refused.python_class(), "TypeError");
        let count = schema.call(&object, "toggle", &[]).unwrap_err();
        assert_eq!(
            count.message(),
            "Thing_toggle takes 1 to 2 arguments but 0 were given"
        );
        assert!(schema.set(&object, "value", ApiValue::Bool(true)).is_err());
        schema.set(&object, "value", ApiValue::Int(7)).unwrap();
        assert_eq!(schema.get(&object, "value"), Ok(ApiValue::Int(7)));
        assert_eq!(
            schema.get(&object, "missing").unwrap_err().python_class(),
            "AttributeError"
        );
    }

    #[test]
    fn a_last_error_turns_the_result_into_a_runtime_error() {
        let schema = schema();
        let object = ObjRef::new(Thing {
            value: RefCell::new(1),
        });
        let error = schema.call(&object, "fail", &[]).unwrap_err();
        assert_eq!(error, BindingError::Runtime("3 : no good".to_owned()));
    }

    #[test]
    fn identity_is_by_object() {
        let a = ObjRef::new(Thing {
            value: RefCell::new(1),
        });
        let b = a.clone();
        let c = ObjRef::new(Thing {
            value: RefCell::new(1),
        });
        assert_eq!(a, b);
        assert_ne!(a, c);
    }
}

//! A profile handle retains its local store. A design handle carries only
//! the root key and a journal serial. Each operation reopens the definitions
//! against that root, including after an undo, with native rule users bound.
//! Both rule families implement the same object and collection interfaces.
macro_rules! rule_handles {
    ($set:ty,$read:ident,$edit:ident,$copy:ident,$ty:literal,$param:literal) => {
        fn missing() -> cw_design::DesignError {
            cw_design::DesignError::bad_call("feature rule is no longer valid")
        }
        fn failed(e: Error) -> BindingError {
            BindingError::Runtime(crate::error::runtime_error_text(
                e.code() as i32,
                &e.message(),
            ))
        }
        fn wrapped(o: impl ApiObject) -> ApiValue {
            ApiValue::Object(ObjRef::new(o))
        }

        #[derive(Debug, Clone)]
        enum Book {
            Document(ComponentKey),
            Profile(Rules),
        }
        impl ApiObject for Book {
            fn object_type(&self) -> String {
                RULES.into()
            }
            fn as_any(&self) -> &dyn Any {
                self
            }
            fn same_object(&self, other: &dyn ApiObject) -> bool {
                match (self, other.as_any().downcast_ref::<Self>()) {
                    (Self::Document(a), Some(Self::Document(b))) => a == b,
                    (Self::Profile(a), Some(Self::Profile(b))) => a.same_collection(b),
                    _ => false,
                }
            }
            fn is_valid(&self) -> bool {
                match self {
                    Self::Profile(_) => true,
                    Self::Document(c) => access(Some(*c), |_| Ok(())).is_ok(),
                }
            }
        }
        impl Book {
            fn read<R>(&self, f: impl FnOnce(&Rules, Option<&$set>) -> R) -> BindingResult<R> {
                match self {
                    Self::Profile(library) => Ok(f(library, None)),
                    Self::Document(root) => access(Some(*root), |d| {
                        let set = d.$read()?;
                        Ok(f(set.collection(), Some(&set)))
                    }),
                }
            }

            fn lookup(&self, index: Option<usize>, name: Option<&str>) -> BindingResult<ApiValue> {
                self.read(|book, set| {
                    let rule = match (index, name) {
                        (Some(i), _) => book.item(i),
                        (_, Some(n)) => find(book, n)?,
                        _ => None,
                    };
                    let Some(rule) = rule else {
                        return Ok(ApiValue::None);
                    };
                    match (self, set) {
                        (Self::Document(root), Some(s)) => {
                            let id = index
                                .and_then(|i| s.serial(i))
                                .or_else(|| s.find(&rule.name()).map(|(id, _)| id));
                            Ok(id
                                .map_or(ApiValue::None, |id| wrapped(Definition::Local(*root, id))))
                        }
                        (Self::Profile(lib), _) => {
                            Ok(wrapped(Definition::Preset(lib.clone(), rule)))
                        }
                        _ => Err(invalid()),
                    }
                })?
            }
        }
        #[derive(Debug, Clone)]
        enum Definition {
            Local(ComponentKey, u64),
            Preset(Rules, Rule),
        }
        impl ApiObject for Definition {
            fn object_type(&self) -> String {
                RULE.into()
            }
            fn as_any(&self) -> &dyn Any {
                self
            }
            fn same_object(&self, other: &dyn ApiObject) -> bool {
                match (self, other.as_any().downcast_ref::<Self>()) {
                    (Self::Local(a, x), Some(Self::Local(b, y))) => a == b && x == y,
                    (Self::Preset(left, a), Some(Self::Preset(right, b))) => {
                        left.same_collection(right) && a.same_rule(b)
                    }
                    _ => false,
                }
            }
            fn is_valid(&self) -> bool {
                match self {
                    Self::Preset(_, r) => r.is_valid(),
                    Self::Local(root, key) => {
                        access(Some(*root), |d| Ok(d.$read()?.get(*key).is_some())).unwrap_or(false)
                    }
                }
            }
        }
        impl Definition {
            fn read<R>(&self, f: impl FnOnce(&Rule) -> R) -> BindingResult<R> {
                match self {
                    Self::Preset(_, rule) if rule.is_valid() => Ok(f(rule)),
                    Self::Preset(..) => Err(invalid()),
                    Self::Local(root, key) => access(Some(*root), |d| {
                        let set = d.$read()?;
                        let rule = set.get(*key).ok_or_else(missing)?;
                        Ok(f(&rule))
                    }),
                }
            }
            fn write(&self, f: impl FnOnce(&Rule) -> Result<(), Error>) -> BindingResult<()> {
                match self {
                    Self::Preset(_, rule) => f(rule).map_err(failed),
                    Self::Local(root, key) => access(Some(*root), |d| d.$edit(*key, f)),
                }
            }
        }

        #[derive(Debug, Clone)]
        struct Dimension(Definition, fn(&Rule) -> Length);
        impl ApiObject for Dimension {
            fn object_type(&self) -> String {
                DIM.into()
            }
            fn as_any(&self) -> &dyn Any {
                self
            }
            fn is_valid(&self) -> bool {
                self.0.is_valid()
            }
            fn same_object(&self, other: &dyn ApiObject) -> bool {
                other.as_any().downcast_ref::<Self>().is_some_and(|v| {
                    self.0.same_object(&v.0)
                        && self
                            .0
                            .read(|r| (self.1)(r).kind() == (v.1)(r).kind())
                            .unwrap_or(false)
                })
            }
        }

        fn def(o: &ObjRef) -> BindingResult<&Definition> {
            downcast::<Definition>(o, "feature rule")
        }
        fn book(o: &ObjRef) -> BindingResult<&Book> {
            downcast::<Book>(o, "feature rules")
        }
        fn dim(o: &ObjRef) -> BindingResult<&Dimension> {
            downcast::<Dimension>(o, "rule dimension")
        }
        fn length(o: &ObjRef, kind: fn(&Rule) -> Length) -> BindingResult<ApiValue> {
            Ok(wrapped(Dimension(def(o)?.clone(), kind)))
        }

        fn copy(o: &ObjRef, args: &[ApiValue]) -> BindingResult<ApiValue> {
            let source = def(args[0].as_object().ok_or_else(invalid)?)?.read(Clone::clone)?;
            let name = args[1].as_str();
            match book(o)? {
                Book::Profile(rules) => Ok(wrapped(Definition::Preset(
                    rules.clone(),
                    duplicate(rules, &source, name).map_err(failed)?,
                ))),
                Book::Document(root) => access(Some(*root), |d| {
                    let id = d.$copy(&source, name)?;
                    Ok(wrapped(Definition::Local(*root, id)))
                }),
            }
        }

        fn collection_class() -> ClassDef {
            class(
                RULES,
                Some(BASE),
                vec![
                    prop("count", "int", |o| {
                        book(o)?.read(|c, _| {
                            ApiValue::Int(i64::try_from(c.count()).unwrap_or(i64::MAX))
                        })
                    }),
                    method(
                        "item",
                        vec![Param::new("index", ParamType::Int)],
                        $ty,
                        |o, a| book(o)?.lookup(usize::try_from(a[0].as_int()).ok(), None),
                    ),
                    method(
                        "itemByName",
                        vec![Param::new("name", ParamType::Str)],
                        $ty,
                        |o, a| book(o)?.lookup(None, Some(a[0].as_str())),
                    ),
                    method(
                        "addByCopy",
                        vec![
                            Param::new($param, object(RULE)),
                            Param::new("name", ParamType::Str),
                        ],
                        $ty,
                        copy,
                    ),
                ],
            )
        }
    };
}

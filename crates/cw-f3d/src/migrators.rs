//! Per-type migration rules: values a type's migration sets when an object stored at an older
//! version is loaded, applied after [`crate::migrate::migrate_part`] has carried the stored
//! members over and given the others their constructor defaults.
//!
//! Each rule names a type, the stored versions it applies to and what it does to the members at
//! the current version, by field ([`crate::members::Member::slot`]). Migrations that depend on
//! the stored values are functions ([`FUNCTIONS`]), run after the rules.

use crate::error::{F3dError, Result};
use crate::members::{Member, Value, schema};
use crate::migrate::{Field, Initial};
use crate::registry::registered_version;

/// What a rule does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Set a member to a value.
    Set(Field, Initial),
    /// Set a member (the second) to the stored value of another (the first), which may be a
    /// member the registered version no longer has.
    Copy(Field, Field),
}

/// One migration rule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rule {
    /// The type id.
    pub id: &'static str,
    /// The stored versions the rule applies to: `from..to`.
    pub versions: (u32, u32),
    /// What it does.
    pub action: Action,
}

pub use crate::migrators_generated::GENERATED;

/// The rules written by hand (those run after the whole asset has loaded), sorted by type id
/// (byte-wise). The record-local rules of each type's own migration are in [`GENERATED`].
pub static RULES: &[Rule] = &[
    // a revolve stored before its axis could be projected projects it
    Rule {
        id: "E3849A15-2FC6-42A0-AF3A-2F1D7273B406",
        versions: (0, 2),
        action: Action::Set(Field::Slot(12), Initial::Bool(1)),
    },
];

/// Apply the rules of type `type_id` for an object stored at version `from` to `values`, its
/// members at the registered version; `stored` are the members as stored.
///
/// # Errors
///
/// [`F3dError::Invalid`] when a rule names a member the type does not have, or copies between
/// members whose encodings differ.
pub fn apply(type_id: &str, from: u32, stored: &[Value], values: &mut [Value]) -> Result<()> {
    let Some(s) = schema(type_id.as_bytes()) else {
        return Ok(());
    };
    let to = registered_version(type_id.as_bytes()).unwrap_or(from);
    let layout = s.layout(to).unwrap_or(&[]);
    let mut members = Members {
        from,
        type_id,
        old: s.layout(from).unwrap_or(&[]),
        stored,
        new: layout,
        values,
    };
    for r in rules_of(GENERATED, type_id).chain(rules_of(RULES, type_id)) {
        if from < r.versions.0 || from >= r.versions.1 {
            continue;
        }
        match r.action {
            Action::Set(f, i) => {
                let k = members.position(f)?;
                members.values[k] = crate::migrate::value_of(i, &members.new[k].encoding)?;
            }
            Action::Copy(src, dst) => {
                let j = position(members.old, src)
                    .ok_or_else(|| members.invalid(format!("no stored member {src:?}")))?;
                let k = members.position(dst)?;
                if members.old[j].encoding != members.new[k].encoding {
                    return Err(
                        members.invalid(format!("{src:?} and {dst:?} have different encodings"))
                    );
                }
                members.values[k] = members.stored[j].clone();
            }
        }
    }
    if let Ok(i) = FUNCTIONS.binary_search_by(|(id, _)| id.as_bytes().cmp(type_id.as_bytes())) {
        (FUNCTIONS[i].1)(&mut members)?;
    }
    Ok(())
}

/// A type's migration that depends on the stored values.
pub type Migration = fn(&mut Members<'_>) -> Result<()>;

/// The members of one object being migrated: as stored, and at the registered version.
#[derive(Debug)]
pub struct Members<'a> {
    /// The stored version.
    pub from: u32,
    type_id: &'a str,
    old: &'a [Member],
    stored: &'a [Value],
    new: &'a [Member],
    values: &'a mut [Value],
}

impl Members<'_> {
    fn invalid(&self, what: String) -> F3dError {
        F3dError::invalid("migration", None, format!("{}: {what}", self.type_id))
    }

    fn position(&self, f: Field) -> Result<usize> {
        position(self.new, f).ok_or_else(|| self.invalid(format!("no member {f:?}")))
    }

    /// The stored value of member `f`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when the stored version has no such member.
    pub fn stored(&self, f: Field) -> Result<&Value> {
        position(self.old, f)
            .map(|j| &self.stored[j])
            .ok_or_else(|| self.invalid(format!("no stored member {f:?}")))
    }

    /// The value of member `f` at the registered version, as migrated so far.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when the registered version has no such member.
    pub fn get(&self, f: Field) -> Result<&Value> {
        Ok(&self.values[self.position(f)?])
    }

    /// Whether boolean member `f` is set, as migrated so far.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when there is no such member or it is not a boolean.
    pub fn flag(&self, f: Field) -> Result<bool> {
        match self.get(f)? {
            Value::Bool(b) => Ok(*b != 0),
            v => Err(self.invalid(format!("{f:?} is {v:?}, not a boolean"))),
        }
    }

    /// Set member `f` of the registered version.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when the registered version has no such member.
    pub fn set(&mut self, f: Field, v: Value) -> Result<()> {
        let k = self.position(f)?;
        self.values[k] = v;
        Ok(())
    }

    /// Set boolean member `f` of the registered version.
    ///
    /// # Errors
    ///
    /// As [`Members::set`].
    pub fn set_flag(&mut self, f: Field, on: bool) -> Result<()> {
        self.set(f, Value::Bool(u8::from(on)))
    }
}

/// The migrations written as code, sorted by type id (byte-wise).
pub static FUNCTIONS: &[(&str, Migration)] =
    &[("30CFC86A-0E7D-4A66-A6DF-EADABB096D3A", hole_thread_note)];

/// A hole and thread note stored before its "through" flags had their own presence flags: a
/// through hole with a depth becomes explicitly through, and a threaded-through thread with a
/// thread depth becomes explicitly threaded through, without a thread depth.
fn hole_thread_note(m: &mut Members<'_>) -> Result<()> {
    const IS_THREADED_THROUGH: Field = Field::Slot(9);
    const IS_THROUGH: Field = Field::Slot(10);
    const HAS_DEPTH: Field = Field::Slot(21);
    const HAS_THREAD_DEPTH: Field = Field::Slot(25);
    const HAS_THROUGH: Field = Field::Slot(26);
    const HAS_THREADED_THROUGH: Field = Field::Slot(27);
    if m.from == 1 && m.flag(HAS_DEPTH)? && m.flag(IS_THROUGH)? {
        m.set_flag(IS_THROUGH, true)?;
        m.set_flag(HAS_THROUGH, true)?;
    }
    if (1..=2).contains(&m.from) && m.flag(HAS_THREAD_DEPTH)? && m.flag(IS_THREADED_THROUGH)? {
        m.set_flag(IS_THREADED_THROUGH, true)?;
        m.set_flag(HAS_THREADED_THROUGH, true)?;
        m.set_flag(HAS_THREAD_DEPTH, false)?;
    }
    Ok(())
}

fn rules_of<'a>(table: &'a [Rule], type_id: &'a str) -> impl Iterator<Item = &'a Rule> {
    let first = table.partition_point(|r| r.id.as_bytes() < type_id.as_bytes());
    table[first..].iter().take_while(move |r| r.id == type_id)
}

fn position(layout: &[Member], f: Field) -> Option<usize> {
    layout.iter().position(|m| match f {
        Field::Slot(n) => m.slot == n,
        Field::Name(n) => m.slot == crate::members::NAMED && m.name == n,
        Field::Base => false,
    })
}

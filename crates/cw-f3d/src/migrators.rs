//! Per-type migration rules: values a type's migration sets when an object stored at an older
//! version is loaded, applied after [`crate::migrate::migrate_part`] has carried the stored
//! members over and given the others their constructor defaults.
//!
//! Each rule names a type, the stored versions it applies to and what it does to the members at
//! the current version, by field ([`crate::members::Member::slot`]).

use crate::error::{F3dError, Result};
use crate::members::{Member, Value, schema};
use crate::migrate::{Field, Initial};
use crate::registry::registered_version;

/// What a rule does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    /// Set a member to a value.
    Set(Field, Initial),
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
/// members at the registered version.
///
/// # Errors
///
/// [`F3dError::Invalid`] when a rule names a member the type does not have.
pub fn apply(type_id: &str, from: u32, values: &mut [Value]) -> Result<()> {
    let Some(s) = schema(type_id.as_bytes()) else {
        return Ok(());
    };
    let to = registered_version(type_id.as_bytes()).unwrap_or(from);
    let layout = s.layout(to).unwrap_or(&[]);
    for r in rules_of(RULES, type_id).chain(rules_of(GENERATED, type_id)) {
        if from < r.versions.0 || from >= r.versions.1 {
            continue;
        }
        match r.action {
            Action::Set(f, i) => {
                let k = position(layout, f).ok_or_else(|| {
                    F3dError::invalid("migration", None, format!("{type_id} has no member {f:?}"))
                })?;
                values[k] = crate::migrate::value_of(i, &layout[k].encoding)?;
            }
        }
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

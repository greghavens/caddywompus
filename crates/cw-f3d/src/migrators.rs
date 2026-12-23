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

/// The rules, sorted by type id (byte-wise).
pub static RULES: &[Rule] = &[
    // visual analyses stored at an older version have not yet created the analyses that
    // version did not have: their creation indexes are 0
    Rule {
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        versions: (0, 1),
        action: Action::Set(Field::Slot(2), Initial::U32(0)),
    },
    Rule {
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        versions: (0, 1),
        action: Action::Set(Field::Slot(3), Initial::U32(0)),
    },
    Rule {
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        versions: (0, 2),
        action: Action::Set(Field::Slot(4), Initial::U32(0)),
    },
    Rule {
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        versions: (0, 3),
        action: Action::Set(Field::Slot(5), Initial::U32(0)),
    },
    Rule {
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        versions: (0, 5),
        action: Action::Set(Field::Slot(6), Initial::U32(0)),
    },
    Rule {
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        versions: (0, 7),
        action: Action::Set(Field::Slot(7), Initial::U32(0)),
    },
    Rule {
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        versions: (0, 7),
        action: Action::Set(Field::Slot(8), Initial::U32(0)),
    },
    Rule {
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        versions: (0, 8),
        action: Action::Set(Field::Slot(9), Initial::U32(0)),
    },
    Rule {
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        versions: (8, 9),
        action: Action::Set(Field::Slot(10), Initial::U32(0)),
    },
    Rule {
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        versions: (9, 10),
        action: Action::Set(Field::Slot(11), Initial::U32(0)),
    },
    // a drawing's model source stored before parts lists had a type has the default type
    Rule {
        id: "3EAD2723-67C3-4C8E-9B9E-1208F04C4C44",
        versions: (0, 7),
        action: Action::Set(Field::Slot(12), Initial::I32(0)),
    },
    // a sketch stored before version 7 gains flag 2
    Rule {
        id: "44A64366-4BD3-4B24-881A-F94C206E8F2D",
        versions: (0, 7),
        action: Action::Set(Field::Slot(10), Initial::U32(2)),
    },
    // an early board synchronisation setting has no board XML version
    Rule {
        id: "4FD89145-2C3C-48E6-BF55-00CE281BBBD8",
        versions: (0, 2),
        action: Action::Set(Field::Slot(3), Initial::U32(0)),
    },
    // text stored before character spacing had a factor has a factor of 1
    Rule {
        id: "559FC9CE-EF4A-47D6-B91D-7780E11E2C77",
        versions: (0, 1),
        action: Action::Set(Field::Slot(1), Initial::F64(0x3ff0_0000_0000_0000)),
    },
    // a body's display node stored before facets had a version has the first facet version
    Rule {
        id: "580DF767-EF05-44C8-A720-69E103EA9F39",
        versions: (0, 1),
        action: Action::Set(Field::Slot(2), Initial::I32(0x0022_0754)),
    },
    // an angular dimension stored before its initial quadrant was kept starts in its quadrant
    Rule {
        id: "76E0BCA2-2B9B-46D4-8A3B-C618C262EB8F",
        versions: (0, 1),
        action: Action::Copy(Field::Slot(1), Field::Slot(9)),
    },
    // a revolve stored before its axis could be projected projects it
    Rule {
        id: "E3849A15-2FC6-42A0-AF3A-2F1D7273B406",
        versions: (0, 2),
        action: Action::Set(Field::Slot(12), Initial::Bool(1)),
    },
    // a moulding study's material stored before version 3 is not the default material
    Rule {
        id: "E89F72F5-A9B4-4574-A5D4-53C1BFFFB9E8",
        versions: (0, 3),
        action: Action::Set(Field::Slot(9), Initial::Bool(0)),
    },
    // a component stored before assembly tracking was created before it
    Rule {
        id: "EAF14CD0-75FD-4770-9C01-ABF1A66C2BCA",
        versions: (0, 8),
        action: Action::Set(Field::Slot(11), Initial::Bool(1)),
    },
    // a sketch projection stored before version 4 adds no centre line
    Rule {
        id: "F1451EC8-11A4-4952-84ED-5AB7C13E2E83",
        versions: (0, 4),
        action: Action::Set(Field::Slot(9), Initial::Bool(0)),
    },
    // a sketch offset stored at versions 1 to 3 does not match topology
    Rule {
        id: "d2c6c8c8-34bc-523b-8455-df66128fa4e5",
        versions: (1, 4),
        action: Action::Set(Field::Slot(9), Initial::Bool(0)),
    },
    // text stored before it had a weight has weight 10
    Rule {
        id: "f0b1afa3-3baf-42d0-b2f3-94b95662f2a9",
        versions: (0, 1),
        action: Action::Set(Field::Slot(17), Initial::I32(10)),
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
    for r in rules_of(RULES, type_id) {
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
pub static FUNCTIONS: &[(&str, Migration)] = &[
    ("30CFC86A-0E7D-4A66-A6DF-EADABB096D3A", hole_thread_note),
    (
        "43ED63CB-3F62-4D22-B8D9-58068ABFC06E",
        joint_degree_of_freedom,
    ),
    (crate::member_sets::BASE_OCCURRENCE_PATH, occurrence_path),
];

/// A joint's degree of freedom stored before it had a home position is homed at 0: an angular
/// one (type below 6) whose minimum or rest lies below a full negative turn is turned once.
fn joint_degree_of_freedom(m: &mut Members<'_>) -> Result<()> {
    const MAXIMUM: Field = Field::Slot(5);
    const MINIMUM: Field = Field::Slot(6);
    const REST: Field = Field::Slot(7);
    const TYPE: Field = Field::Slot(8);
    const HOME: Field = Field::Slot(9);
    const TURN: f64 = std::f64::consts::TAU;
    if m.from != 0 {
        return Ok(());
    }
    m.set(HOME, Value::F64(0f64.to_bits()))?;
    let angular = matches!(m.get(TYPE)?, Value::U32(t) if *t < 6);
    let number = |m: &Members<'_>, f: Field| match m.get(f)? {
        Value::F64(b) => Ok(f64::from_bits(*b)),
        v => Err(m.invalid(format!("{f:?} is {v:?}, not an f64"))),
    };
    if angular && (number(m, MINIMUM)? < -TURN || number(m, REST)? < -TURN) {
        for f in [MINIMUM, MAXIMUM, REST] {
            let x = number(m, f)? + TURN;
            m.set(f, Value::F64(x.to_bits()))?;
        }
    }
    Ok(())
}

/// An occurrence path's creation state and passive path: created (1) when stored before
/// version 3; at version 3 fully moved to assembly tracking (3) when it said so, created
/// otherwise; and at versions 3 and 4 the passive path holds the stored instance indices.
fn occurrence_path(m: &mut Members<'_>) -> Result<()> {
    const STATE: Field = Field::Name("creation_state");
    const PATH: Field = Field::Name("passive_path");
    match m.from {
        0..=2 => m.set(STATE, Value::U8(1))?,
        3 => {
            let moved =
                matches!(m.stored(Field::Name("fully_migrated"))?, Value::Bool(b) if *b != 0);
            m.set(STATE, Value::U8(if moved { 3 } else { 1 }))?;
        }
        _ => {}
    }
    if (3..=4).contains(&m.from) {
        let ids = m.stored(Field::Name("instance_indices"))?.clone();
        m.set(
            PATH,
            Value::Object(crate::members::Object {
                type_id: crate::member_sets::PASSIVE_PATH,
                version: 0,
                members: vec![("instance_ids", ids)],
                base: None,
            }),
        )?;
    }
    Ok(())
}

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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::migrate::{migrate_part, zero};

    /// The members of `type_id` stored at version `v`: zero, except `set`.
    fn stored(type_id: &str, v: u32, set: &[(Field, Value)]) -> Vec<Value> {
        let layout = schema(type_id.as_bytes()).unwrap().layout(v).unwrap();
        let mut values: Vec<Value> = layout.iter().map(|m| zero(&m.encoding).unwrap()).collect();
        for (f, x) in set {
            // a member stored more than once is read each time; the last wins
            let mut any = false;
            for (k, m) in layout.iter().enumerate() {
                if position(std::slice::from_ref(m), *f).is_some() {
                    values[k] = x.clone();
                    any = true;
                }
            }
            assert!(any, "{type_id} v{v} has no member {f:?}");
        }
        values
    }

    /// Migrate and read members back by field.
    fn migrated(type_id: &str, v: u32, set: &[(Field, Value)]) -> impl Fn(Field) -> Value + use<> {
        let values = stored(type_id, v, set);
        let m = migrate_part(type_id, v, &values, &|_| None).unwrap();
        let layout = schema(type_id.as_bytes())
            .unwrap()
            .layout(m.version)
            .unwrap();
        move |f| m.values[position(layout, f).unwrap()].clone()
    }

    #[test]
    fn rules_are_sorted_and_name_members_that_exist() {
        assert!(
            RULES
                .windows(2)
                .all(|w| w[0].id.as_bytes() <= w[1].id.as_bytes())
        );
        assert!(
            FUNCTIONS
                .windows(2)
                .all(|w| w[0].0.as_bytes() < w[1].0.as_bytes())
        );
        for r in RULES {
            let s = schema(r.id.as_bytes()).unwrap();
            let to = registered_version(r.id.as_bytes()).unwrap();
            assert!(
                r.versions.0 < r.versions.1 && r.versions.1 <= to,
                "{}",
                r.id
            );
            let now = s.layout(to).unwrap();
            match r.action {
                Action::Set(f, i) => {
                    let k = position(now, f).unwrap();
                    crate::migrate::value_of(i, &now[k].encoding).unwrap();
                }
                Action::Copy(src, dst) => {
                    for v in r.versions.0..r.versions.1 {
                        assert!(position(s.layout(v).unwrap(), src).is_some(), "{}", r.id);
                    }
                    assert!(position(now, dst).is_some());
                }
            }
        }
    }

    #[test]
    fn a_component_stored_before_assembly_tracking_says_so() {
        let get = migrated("EAF14CD0-75FD-4770-9C01-ABF1A66C2BCA", 7, &[]);
        assert_eq!(get(Field::Slot(11)), Value::Bool(1));
    }

    #[test]
    fn an_angular_dimension_starts_in_its_stored_quadrant() {
        let id = "76E0BCA2-2B9B-46D4-8A3B-C618C262EB8F";
        let get = migrated(id, 0, &[(Field::Slot(1), Value::U32(3))]);
        assert_eq!(get(Field::Slot(9)), Value::U32(3));
        let get = migrated(id, 1, &[(Field::Slot(1), Value::U32(3))]);
        assert_eq!(get(Field::Slot(9)), Value::U32(0));
    }

    #[test]
    fn hole_thread_notes_gain_explicit_through_flags() {
        let id = "30CFC86A-0E7D-4A66-A6DF-EADABB096D3A";
        let (threaded, through) = (Field::Slot(9), Field::Slot(10));
        let (has_depth, has_thread_depth) = (Field::Slot(21), Field::Slot(25));
        let (has_through, has_threaded) = (Field::Slot(26), Field::Slot(27));
        let on = Value::Bool(1);
        let get = migrated(
            id,
            1,
            &[
                (has_depth, on.clone()),
                (through, on.clone()),
                (has_thread_depth, on.clone()),
                (threaded, on.clone()),
            ],
        );
        assert_eq!(get(has_through), on);
        assert_eq!(get(has_threaded), on);
        assert_eq!(get(has_thread_depth), Value::Bool(0));
        // without a depth the hole is left as it was
        let get = migrated(id, 1, &[(through, on.clone())]);
        assert_eq!(get(has_through), Value::Bool(0));
        // at version 2 only the thread is looked at
        let get = migrated(id, 2, &[(has_depth, on.clone()), (through, on.clone())]);
        assert_eq!(get(has_through), Value::Bool(0));
    }

    #[test]
    fn an_angular_joint_below_a_negative_turn_is_turned_once() {
        let id = "43ED63CB-3F62-4D22-B8D9-58068ABFC06E";
        let f = |x: f64| Value::F64(x.to_bits());
        let turn = std::f64::consts::TAU;
        let (maximum, minimum, rest, kind, home) = (
            Field::Slot(5),
            Field::Slot(6),
            Field::Slot(7),
            Field::Slot(8),
            Field::Slot(9),
        );
        let set = [
            (minimum, f(-7.0)),
            (maximum, f(1.0)),
            (rest, f(0.5)),
            (kind, Value::U32(1)),
        ];
        let get = migrated(id, 0, &set);
        assert_eq!(get(home), f(0.0));
        assert_eq!(get(minimum), f(-7.0 + turn));
        assert_eq!(get(maximum), f(1.0 + turn));
        assert_eq!(get(rest), f(0.5 + turn));
        // a sliding joint (type 6 and up) is left alone
        let mut slide = set.clone();
        slide[3] = (kind, Value::U32(6));
        let get = migrated(id, 0, &slide);
        assert_eq!(get(minimum), f(-7.0));
    }

    #[test]
    fn occurrence_paths_take_their_state_and_path_from_what_was_stored() {
        let id = crate::member_sets::BASE_OCCURRENCE_PATH;
        let state = Field::Name("creation_state");
        let ids = Value::Seq(vec![Value::U32(4), Value::U32(9)]);
        let get = migrated(id, 2, &[]);
        assert_eq!(get(state), Value::U8(1));
        let get = migrated(
            id,
            3,
            &[
                (Field::Name("fully_migrated"), Value::Bool(1)),
                (Field::Name("instance_indices"), ids.clone()),
            ],
        );
        assert_eq!(get(state), Value::U8(3));
        let Value::Object(path) = get(Field::Name("passive_path")) else {
            panic!("no passive path");
        };
        assert_eq!(path.members, vec![("instance_ids", ids)]);
    }
}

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

/// The nil id, as a narrow string.
const NIL_ID: Initial = Initial::Narrow(b"00000000-0000-0000-0000-000000000000");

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
    // a rectangular pattern stored before its extent had a type measures distance
    Rule {
        id: "5045D5B7-C296-46B3-AE71-3F4FCF673505",
        versions: (0, 1),
        action: Action::Set(Field::Slot(6), Initial::Bool(1)),
    },
    // an occurrence stored before version 3 lists the references it stored in the list
    // version 3 replaced them with
    Rule {
        id: "549FBB80-B890-473E-A5C0-415D3D9BF4E6",
        versions: (0, 3),
        action: Action::Copy(Field::Slot(0), Field::Slot(6)),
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
    // a path pattern stored at version 1 measures distance
    Rule {
        id: "5C08CAD5-D9B9-4D2E-A04D-4976A646E12F",
        versions: (1, 2),
        action: Action::Set(Field::Slot(8), Initial::Bool(1)),
    },
    // an angular dimension stored before its initial quadrant was kept starts in its quadrant
    Rule {
        id: "76E0BCA2-2B9B-46D4-8A3B-C618C262EB8F",
        versions: (0, 1),
        action: Action::Copy(Field::Slot(1), Field::Slot(9)),
    },
    // a sheet metal rule stored before it had its three library ids has the nil id in each
    Rule {
        id: "7F771E57-6399-481E-BF51-D27B05D12788",
        versions: (0, 4),
        action: Action::Set(Field::Slot(19), NIL_ID),
    },
    Rule {
        id: "7F771E57-6399-481E-BF51-D27B05D12788",
        versions: (0, 4),
        action: Action::Set(Field::Slot(20), NIL_ID),
    },
    Rule {
        id: "7F771E57-6399-481E-BF51-D27B05D12788",
        versions: (0, 4),
        action: Action::Set(Field::Slot(21), NIL_ID),
    },
    // and stored before it had two more, the nil id in those
    Rule {
        id: "7F771E57-6399-481E-BF51-D27B05D12788",
        versions: (0, 6),
        action: Action::Set(Field::Slot(23), NIL_ID),
    },
    Rule {
        id: "7F771E57-6399-481E-BF51-D27B05D12788",
        versions: (0, 6),
        action: Action::Set(Field::Slot(24), NIL_ID),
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
    // a computed action stored before it kept its first birthday was first born on its birthday
    Rule {
        id: "E8BDB9D4-2E39-405C-B05E-E2206AD3F125",
        versions: (0, 3),
        action: Action::Copy(Field::Slot(0), Field::Slot(4)),
    },
    // a component stored before assembly tracking was created before it
    Rule {
        id: "EAF14CD0-75FD-4770-9C01-ABF1A66C2BCA",
        versions: (0, 8),
        action: Action::Set(Field::Slot(11), Initial::Bool(1)),
    },
    // a placement stored before it had offsets has none, no turn about Z and no flip
    Rule {
        id: "EBE2F056-3CB7-4CA6-9BA9-3F3A8701EE36",
        versions: (0, 1),
        action: Action::Set(Field::Slot(9), Initial::F64(0)),
    },
    Rule {
        id: "EBE2F056-3CB7-4CA6-9BA9-3F3A8701EE36",
        versions: (0, 1),
        action: Action::Set(Field::Slot(10), Initial::Bool(0)),
    },
    Rule {
        id: "EBE2F056-3CB7-4CA6-9BA9-3F3A8701EE36",
        versions: (0, 1),
        action: Action::Set(Field::Slot(11), Initial::F64(0)),
    },
    Rule {
        id: "EBE2F056-3CB7-4CA6-9BA9-3F3A8701EE36",
        versions: (0, 1),
        action: Action::Set(Field::Slot(12), Initial::F64(0)),
    },
    // a placement stored before version 3 infers its X and Z axes
    Rule {
        id: "EBE2F056-3CB7-4CA6-9BA9-3F3A8701EE36",
        versions: (0, 3),
        action: Action::Set(Field::Slot(13), Initial::Bool(1)),
    },
    Rule {
        id: "EBE2F056-3CB7-4CA6-9BA9-3F3A8701EE36",
        versions: (0, 3),
        action: Action::Set(Field::Slot(14), Initial::Bool(1)),
    },
    // a sketch projection stored before version 4 adds no centre line
    Rule {
        id: "F1451EC8-11A4-4952-84ED-5AB7C13E2E83",
        versions: (0, 4),
        action: Action::Set(Field::Slot(9), Initial::Bool(0)),
    },
    // a point stored before points had a type has type 0
    Rule {
        id: "FB4BD8F6-6C64-4DAC-A048-57D8E78BB02F",
        versions: (0, 1),
        action: Action::Set(Field::Slot(1), Initial::U32(0)),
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
pub fn apply(
    type_id: &str,
    from: u32,
    stored: &[Value],
    values: &mut [Value],
    versions: &dyn Fn(&str) -> Option<u32>,
) -> Result<()> {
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
        versions,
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
                members.values[k] = crate::migrate::nested(&members.stored[j], members.versions)?;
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
pub struct Members<'a> {
    /// The stored version.
    pub from: u32,
    type_id: &'a str,
    old: &'a [Member],
    stored: &'a [Value],
    new: &'a [Member],
    values: &'a mut [Value],
    versions: &'a dyn Fn(&str) -> Option<u32>,
}

impl std::fmt::Debug for Members<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Members")
            .field("from", &self.from)
            .field("type_id", &self.type_id)
            .field("stored", &self.stored)
            .field("values", &self.values)
            .finish_non_exhaustive()
    }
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

    /// The stored value of member `f`, with the values of value types inside it migrated to
    /// their registered versions, as a load reads it.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when the stored version has no such member, or a value inside it
    /// cannot be migrated.
    pub fn stored_migrated(&self, f: Field) -> Result<Value> {
        crate::migrate::nested(self.stored(f)?, self.versions)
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
    ("170E1C54-A23B-4197-8BFE-FAB42D06D2F8", split_face_body),
    ("1C037A07-4A15-43F6-ABFC-BBF61B9038D4", hole_feature),
    ("26B67EF0-ACDA-4DCD-A34C-F7E2BEBE1B76", two_bend_corner),
    ("30CFC86A-0E7D-4A66-A6DF-EADABB096D3A", hole_thread_note),
    ("3EF91258-FE47-45A5-957D-1295C3679496", pattern_data),
    (
        "43ED63CB-3F62-4D22-B8D9-58068ABFC06E",
        joint_degree_of_freedom,
    ),
    (crate::member_sets::BASE_OCCURRENCE_PATH, occurrence_path),
    ("549FBB80-B890-473E-A5C0-415D3D9BF4E6", occurrence),
    ("5988EB6C-011B-4012-B500-089A713F57BF", body_uuid_output),
    (
        "61E7AE7D-E41F-40C6-BDDE-673C774F8024",
        entity_change_detector,
    ),
    ("65ACF720-54DD-436B-AA59-871779759BA4", snapshot),
    ("9FF71F46-205F-484B-A2B5-A245D0D8FE33", curve_3d),
    ("D26351F0-5940-4D23-AA20-2C35475A6D9E", captured_body),
];

/// The kinds of change, by the bit each held in a stored mask (which is also its bit in the kinds
/// of a change), in the order of their bits.
const CHANGE_TYPES: &[(u32, &str)] = &[
    (0x1, "Geometry"),
    (0x2, "Transform"),
    (0x4, "PhysicalMaterial"),
    (0x8, "Appearance"),
    (0x10, "Properties"),
    (0x20, "StructureChange"),
    (0x40, "ComponentRevisionGUID"),
    (0x80, "TargetOfOverrideChange"),
    (0x100, "DesignEnvironmentChange"),
    (0x200, "PreviewTransform"),
    (0x1_0000, "DoNotChangeRevisionGUID"),
];

/// The mask of every kind of change.
const ALL_CHANGES: u32 = 0xffff;

/// The ids of the kinds of change in stored mask `mask`: `All` for the mask of all of them,
/// otherwise each kind whose bit is set, in the order of their bits (bits of no kind are
/// dropped), and `None` when no kind is.
fn change_type_ids(mask: u32) -> Vec<Value> {
    let id = |t: &str| {
        Value::Narrow(crate::codec::NarrowString::from_bytes(
            t.as_bytes().to_vec(),
        ))
    };
    if mask == ALL_CHANGES {
        return vec![id("All")];
    }
    let ids: Vec<Value> = CHANGE_TYPES
        .iter()
        .filter(|(bit, _)| mask & bit != 0)
        .map(|(_, t)| id(t))
        .collect();
    if ids.is_empty() {
        vec![id("None")]
    } else {
        ids
    }
}

/// A snapshot stored at version 0 kept the kinds of change it records as a mask; from version 1
/// it keeps their ids ([`change_type_ids`]).
fn snapshot(m: &mut Members<'_>) -> Result<()> {
    if m.from == 0 {
        let mask = change_mask(m, m.stored(Field::Slot(0))?)?;
        m.set(Field::Slot(2), Value::Seq(change_type_ids(mask)))?;
    }
    Ok(())
}

/// The stored mask of the kinds of change, as an unsigned number.
fn change_mask(m: &Members<'_>, v: &Value) -> Result<u32> {
    match v {
        // the mask is read as the unsigned number it holds
        #[allow(clippy::cast_sign_loss)]
        Value::I32(x) => Ok(*x as u32),
        v => Err(m.invalid(format!("{v:?} is not a mask of kinds of change"))),
    }
}

/// An entity change detector stored at version 0 kept, for each pair of tracked entities, the
/// kinds of change as a mask; from version 1 it keeps their ids ([`change_type_ids`]), each
/// entry in its stored order with its flag.
fn entity_change_detector(m: &mut Members<'_>) -> Result<()> {
    if m.from != 0 {
        return Ok(());
    }
    let Value::Seq(stored) = m.stored(Field::Slot(1))? else {
        return Err(m.invalid("Slot(1) is not a list".to_owned()));
    };
    let mut entries = Vec::with_capacity(stored.len());
    for e in stored {
        let Value::Pair(entities, change) = e else {
            return Err(m.invalid(format!("{e:?} is not a tracked entry")));
        };
        let Value::Pair(mask, flag) = &**change else {
            return Err(m.invalid(format!("{change:?} is not a mask and flag")));
        };
        let ids = Value::Seq(change_type_ids(change_mask(m, mask)?));
        entries.push(Value::Pair(
            entities.clone(),
            Box::new(Value::Pair(Box::new(ids), flag.clone())),
        ));
    }
    m.set(Field::Slot(2), Value::Seq(entries))
}

/// A hole stored at versions 2 to 6 keeps the single entity it went to, when it had one, as
/// the only entry of the list of entities version 7 replaced it with.
fn hole_feature(m: &mut Members<'_>) -> Result<()> {
    if (2..=6).contains(&m.from) {
        let to = m.stored(Field::Slot(22))?;
        if matches!(to, Value::Strong(crate::prefix::Reference::Object { .. })) {
            let to = to.clone();
            m.set(Field::Slot(33), Value::Seq(vec![to]))?;
        }
    }
    Ok(())
}

/// An occurrence stored at version 1 keeps each transform it stored for a reference, marked as
/// set, in the map version 2 replaced the stored one with.
fn occurrence(m: &mut Members<'_>) -> Result<()> {
    if m.from == 1 {
        let Value::Seq(entries) = m.stored_migrated(Field::Slot(4))? else {
            return Err(m.invalid("the stored transforms are not a list".into()));
        };
        let mut set = Vec::with_capacity(entries.len());
        for e in entries {
            let Value::Pair(key, transform) = e else {
                return Err(m.invalid("a stored transform is not a pair".into()));
            };
            set.push(Value::Pair(
                key,
                Box::new(Value::Pair(transform, Box::new(Value::Bool(1)))),
            ));
        }
        m.set(Field::Slot(5), Value::Seq(set))?;
    }
    Ok(())
}

/// A 3-D curve stored at versions 1 to 7 keeps the flag it stored first, which version 8
/// replaced by a number, as 1 when it was set and 0 otherwise.
fn curve_3d(m: &mut Members<'_>) -> Result<()> {
    if (1..=7).contains(&m.from) {
        let set = matches!(m.stored(Field::Slot(2))?, Value::Bool(b) if *b != 0);
        m.set(Field::Slot(8), Value::U32(u32::from(set)))?;
    }
    Ok(())
}

/// The text a body id stored as a binary UUID is kept as from version 1: 36 lowercase
/// characters, dashed (a malformed id reads as the all-zero UUID).
fn uuid_text(m: &Members<'_>, stored: Field) -> Result<Value> {
    match m.stored(stored)? {
        Value::Uuid(t) => Ok(Value::Wide(
            crate::meta::uuid_or_nil(&t.to_string_lossy()).into(),
        )),
        v => Err(m.invalid(format!("{stored:?} is {v:?}, not a UUID"))),
    }
}

/// A split face's body id stored as a UUID (version 0) is kept as its text.
fn split_face_body(m: &mut Members<'_>) -> Result<()> {
    if m.from == 0 {
        let t = uuid_text(m, Field::Slot(0))?;
        m.set(Field::Slot(2), t)?;
    }
    Ok(())
}

/// A captured body's id stored as a UUID (version 0) is kept as its text.
fn captured_body(m: &mut Members<'_>) -> Result<()> {
    if m.from == 0 {
        let t = uuid_text(m, Field::Slot(0))?;
        m.set(Field::Slot(5), t)?;
    }
    Ok(())
}

/// A two-bend corner override stored at version 0 numbered its radius placements 6 higher.
fn two_bend_corner(m: &mut Members<'_>) -> Result<()> {
    if m.from == 0 {
        let Value::U32(p) = *m.stored(Field::Slot(1))? else {
            return Err(m.invalid("the stored placement is not a u32".into()));
        };
        m.set(Field::Slot(3), Value::U32(p.wrapping_sub(6)))?;
    }
    Ok(())
}

/// Pattern data stored before version 5 computes with option 2; its compute type is the
/// stored one from version 2 (0 before), and before version 1 its extent is a distance.
fn pattern_data(m: &mut Members<'_>) -> Result<()> {
    const EXTENT_IS_DISTANCE: Field = Field::Slot(6);
    const STORED_COMPUTE_TYPE: Field = Field::Slot(7);
    const COMPUTE_OPTION: Field = Field::Slot(10);
    const COMPUTE_TYPE: Field = Field::Slot(11);
    if m.from >= 5 {
        return Ok(());
    }
    if m.from == 0 {
        m.set_flag(EXTENT_IS_DISTANCE, true)?;
    }
    let compute_type = if m.from < 2 {
        Value::U32(0)
    } else {
        m.stored(STORED_COMPUTE_TYPE)?.clone()
    };
    m.set(COMPUTE_TYPE, compute_type)?;
    m.set(COMPUTE_OPTION, Value::U32(2))
}

/// A body id progenitor stored before version 2 gets a fresh random output body id.
fn body_uuid_output(m: &mut Members<'_>) -> Result<()> {
    if m.from < 2 {
        m.set(Field::Slot(2), Value::Wide(random_uuid().into()))?;
    }
    Ok(())
}

/// A random (version 4) UUID, 36 lowercase characters, dashed.
pub(crate) fn random_uuid() -> String {
    use std::hash::{BuildHasher, Hasher};
    // each `RandomState` is seeded from the system's random source
    let draw = || {
        let mut h = std::collections::hash_map::RandomState::new().build_hasher();
        h.write_u128(
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map_or(0, |d| d.as_nanos()),
        );
        h.finish()
    };
    let mut b = [0u8; 16];
    b[..8].copy_from_slice(&draw().to_le_bytes());
    b[8..].copy_from_slice(&draw().to_le_bytes());
    b[6] = (b[6] & 0x0f) | 0x40;
    b[8] = (b[8] & 0x3f) | 0x80;
    let h: String = b.iter().map(|x| format!("{x:02x}")).collect();
    format!(
        "{}-{}-{}-{}-{}",
        &h[0..8],
        &h[8..12],
        &h[12..16],
        &h[16..20],
        &h[20..32]
    )
}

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

pub(crate) fn position(layout: &[Member], f: Field) -> Option<usize> {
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
    fn body_ids_stored_as_uuids_become_their_text() {
        let id = "170E1C54-A23B-4197-8BFE-FAB42D06D2F8";
        let u = Value::Uuid("{0A1B2C3D-4E5F-6071-8293-A4B5C6D7E8F9}".into());
        let get = migrated(id, 0, &[(Field::Slot(0), u.clone())]);
        let text = Value::Wide("0a1b2c3d-4e5f-6071-8293-a4b5c6d7e8f9".into());
        assert_eq!(get(Field::Slot(2)), text);
        let get = migrated(
            "D26351F0-5940-4D23-AA20-2C35475A6D9E",
            0,
            &[(Field::Slot(0), u)],
        );
        assert_eq!(get(Field::Slot(5)), text);
        let get = migrated(id, 0, &[(Field::Slot(0), Value::Uuid("not-a-uuid".into()))]);
        let nil = Value::Wide(crate::meta::NIL_GUID.into());
        assert_eq!(get(Field::Slot(2)), nil);
    }

    #[test]
    fn a_two_bend_corner_placement_is_renumbered() {
        let id = "26B67EF0-ACDA-4DCD-A34C-F7E2BEBE1B76";
        let get = migrated(id, 0, &[(Field::Slot(1), Value::U32(9))]);
        assert_eq!(get(Field::Slot(3)), Value::U32(3));
    }

    #[test]
    fn pattern_data_gains_its_compute_option_and_type() {
        let id = "3EF91258-FE47-45A5-957D-1295C3679496";
        let get = migrated(id, 0, &[]);
        assert_eq!(get(Field::Slot(6)), Value::Bool(1));
        assert_eq!(get(Field::Slot(10)), Value::U32(2));
        assert_eq!(get(Field::Slot(11)), Value::U32(0));
        let get = migrated(id, 3, &[(Field::Slot(7), Value::U32(1))]);
        assert_eq!(get(Field::Slot(6)), Value::Bool(0));
        assert_eq!(get(Field::Slot(10)), Value::U32(2));
        assert_eq!(get(Field::Slot(11)), Value::U32(1));
        let get = migrated(id, 5, &[(Field::Slot(10), Value::U32(1))]);
        assert_eq!(get(Field::Slot(10)), Value::U32(1));
    }

    #[test]
    fn a_body_id_progenitor_gets_a_random_output_id() {
        let id = "5988EB6C-011B-4012-B500-089A713F57BF";
        let (a, b) = (migrated(id, 1, &[]), migrated(id, 1, &[]));
        let (Value::Wide(x), Value::Wide(y)) = (a(Field::Slot(2)), b(Field::Slot(2))) else {
            panic!("not text");
        };
        let x = x.to_string_lossy();
        assert_eq!(crate::meta::canonical_uuid(&x).as_deref(), Some(x.as_str()));
        assert_eq!(&x[14..15], "4");
        assert_ne!(x, y.to_string_lossy());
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

    #[test]
    fn a_stored_change_mask_becomes_the_ids_of_its_kinds_in_bit_order() {
        let ids = |mask| {
            change_type_ids(mask)
                .into_iter()
                .map(|v| match v {
                    Value::Narrow(t) => String::from_utf8(t.as_bytes().to_vec()).unwrap(),
                    v => panic!("{v:?}"),
                })
                .collect::<Vec<_>>()
        };
        assert_eq!(ids(0x1), ["Geometry"]);
        assert_eq!(ids(0xffff), ["All"]);
        assert_eq!(ids(0x0), ["None"]);
        assert_eq!(ids(0x400), ["None"]);
        assert_eq!(ids(0x14), ["PhysicalMaterial", "Properties"]);
        assert_eq!(ids(0x1_0001), ["Geometry", "DoNotChangeRevisionGUID"]);
    }

    #[test]
    fn an_old_occurrence_keeps_its_references_and_marks_its_transforms_set() {
        let id = "549FBB80-B890-473E-A5C0-415D3D9BF4E6";
        let at = |n| crate::prefix::Reference::Object {
            id: n,
            type_id: None,
            place: crate::prefix::Place::SameSegment,
        };
        let identity = Value::Object(crate::members::Object {
            type_id: crate::member_sets::MATRIX_3D,
            version: 1,
            members: vec![("matrix", Value::Flagged(1, None))],
            base: None,
        });
        let refs = Value::Seq(vec![Value::Strong(at(5))]);
        let get = migrated(
            id,
            1,
            &[
                (Field::Slot(0), refs.clone()),
                (
                    Field::Slot(4),
                    Value::Seq(vec![Value::Pair(
                        Box::new(Value::Passive(at(6))),
                        Box::new(identity.clone()),
                    )]),
                ),
            ],
        );
        assert_eq!(get(Field::Slot(6)), refs);
        assert_eq!(
            get(Field::Slot(5)),
            Value::Seq(vec![Value::Pair(
                Box::new(Value::Passive(at(6))),
                Box::new(Value::Pair(Box::new(identity), Box::new(Value::Bool(1)))),
            )])
        );
        let get = migrated(id, 2, &[(Field::Slot(0), refs.clone())]);
        assert_eq!(get(Field::Slot(6)), refs);
        assert_eq!(get(Field::Slot(5)), Value::Seq(Vec::new()));
    }

    #[test]
    fn an_old_hole_lists_the_entity_it_went_to() {
        let id = "1C037A07-4A15-43F6-ABFC-BBF61B9038D4";
        let to = Value::Strong(crate::prefix::Reference::Object {
            id: 9,
            type_id: None,
            place: crate::prefix::Place::SameSegment,
        });
        let get = migrated(id, 5, &[(Field::Slot(22), to.clone())]);
        assert_eq!(get(Field::Slot(33)), Value::Seq(vec![to]));
        let get = migrated(id, 5, &[]);
        assert_eq!(get(Field::Slot(33)), Value::Seq(Vec::new()));
    }
}

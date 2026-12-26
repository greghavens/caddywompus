//! How a stream is restored: which records are read and what happens on a problem.
//!
//! The kernel's restore takes two choices that change what a stream reads as:
//!
//! * **History**: with history, the records of the history section are read field by field
//!   and the entity records after it are restored too; without it, everything from the
//!   section's begin marker to the end marker is read past record by record and nothing of it
//!   is restored.
//! * **Problems**: data the kernel can report and carry on from (a negative or oversized
//!   length, a non-finite number, an undefined enumeration value, a record of an unknown type,
//!   a bulletin board owned by another delta state) either stops the restore or is reported
//!   while the restore goes on with the value as read. Errors in the token structure (a token
//!   of the wrong type, data that ends early, an entity index out of range) stop it either
//!   way.
//!
//! Fusion restores the body parts of its archives without history and the history parts with
//! it, both carrying on past problems ([`Restore::FUSION_BODY`], [`Restore::FUSION_HISTORY`]),
//! and standalone body files without history, stopping on problems ([`Restore::FUSION_FILE`]).
//! It restores a file again and again from where the last restore ended, until one fails
//! ([`crate::SabFile::parse_all`]).

/// What a restore does with a problem it can carry on from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Problems {
    /// The restore stops with the problem's error (the kernel's default).
    #[default]
    Stop,
    /// The problem is reported and the restore goes on with the value as read; a record of an
    /// unknown type is read past and its index refers to nothing.
    Continue,
}

impl Problems {
    /// Whether the restore goes on past a problem.
    pub const fn carry_on(self) -> bool {
        matches!(self, Self::Continue)
    }
}

/// The choices a restore is made with.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Restore {
    /// Whether the history section is read (see the module documentation).
    pub history: bool,
    /// What happens on a problem.
    pub problems: Problems,
}

impl Restore {
    /// Fusion's restore of a body part (`.smb`): without history, carrying on past problems.
    pub const FUSION_BODY: Self = Self {
        history: false,
        problems: Problems::Continue,
    };

    /// Fusion's restore of a history part (`.smbh`): with history, carrying on past problems.
    pub const FUSION_HISTORY: Self = Self {
        history: true,
        problems: Problems::Continue,
    };

    /// Fusion's restore of a standalone body file (`.sab`): without history, stopping on
    /// problems.
    pub const FUSION_FILE: Self = Self {
        history: false,
        problems: Problems::Stop,
    };
}

/// The type names the last segment of a record's name text (its base type, see
/// [`crate::TypeName::segments`]) may take: a record whose last segment is none of these is of
/// an unknown type. The segments before it name derived types, matched right to left; the
/// kernel restores a record from the first segment it does not know as the deepest type it
/// matched, and every segment left of it is ignored.
pub const ROOT_TYPES: [&str; 35] = [
    "APATTERN",
    "LAW",
    "annotation",
    "asmheader",
    "attrib",
    "body",
    "cell",
    "cface",
    "coedge",
    "cshell",
    "curve",
    "edge",
    "eelist",
    "entity_ptr",
    "error_entity",
    "eye_refinement",
    "face",
    "group",
    "loop",
    "lump",
    "pcurve",
    "point",
    "refinement",
    "rh_entity",
    "shell",
    "subshell",
    "supercell",
    "surface",
    "text_ent",
    "transform",
    "tsl",
    "vertex",
    "vertex_template",
    "wcs",
    "wire",
];

/// Whether `base`, the last segment of a record's name text, names a type the kernel restores.
pub fn is_root_type(base: &[u8]) -> bool {
    ROOT_TYPES
        .binary_search_by(|t| t.as_bytes().cmp(base))
        .is_ok()
}

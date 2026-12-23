//! The member sets this crate knows, by type id and version (see [`crate::members`]).
//!
//! Member names are this crate's own; the order is the wire order.

use crate::members::{Encoding as E, Member, TypeSchema, VersionLayout};

const fn m(name: &'static str, encoding: E) -> Member {
    Member { name, encoding }
}

const fn v(version: u32, members: &'static [Member]) -> VersionLayout {
    VersionLayout { version, members }
}

/// A colour: red, green, blue and alpha.
pub const COLOR: &str = "E9F2168E-EB4D-4547-9B47-449B294FA81C";
/// A visual material (an appearance).
pub const VISUAL_MATERIAL: &str = "EA46307F-1FD6-4B11-9C97-353B74F5E413";
/// A 3-D vector.
pub const VECTOR_3D: &str = "B728301A-AB43-43A5-A612-8A1F6D5014E4";
/// The auxiliary data of a progenitor, stored under the map entry `progenitor_aux_data`.
pub const PROGENITOR_AUX_DATA: &str = "BE7E2847-FBC4-4898-A6E7-632A559A7F89";
/// A reference to a scene node; it has no bytes in a stream.
pub const SCENE_NODE_REFERENCE: &str = "1090A731-3EA4-4217-AA68-686F277C4C4F";
/// A simulation material's identity.
pub const SIM_MATERIAL_ID: &str = "45AB67C3-0A86-4718-B0EB-2580D2369FAD";
/// The overrides of one simulation material.
pub const SIM_MATERIAL_OVERRIDE: &str = "DC1DCDCF-6B9F-420E-89D0-8C1220CEA63F";
/// The material overrides of a simulation, by material.
pub const SIM_MATERIAL_OVERRIDES: &str = "6EC20243-A22D-46FA-BFAF-71412B02DE11";
/// The reference temperature of one body in a thermal-stress study.
pub const REFERENCE_TEMPERATURE: &str = "AD537EEA-9E28-45B6-94F4-6DE89F8D0570";
/// The reference temperatures of a thermal-stress study.
pub const REFERENCE_TEMPERATURES: &str = "709127D6-3B60-459E-819F-C86CB2DD9132";
/// An occurrence path; its bytes are its base type's.
pub const OCCURRENCE_PATH: &str = "CDACB430-543C-40b2-A275-2070D34FCD66";
/// The base type of an occurrence path.
pub const BASE_OCCURRENCE_PATH: &str = "4C835764-5BAB-4421-B5D2-06015BEF6EB2";
/// A path of instance ids in the assembly-context tree.
pub const PASSIVE_PATH: &str = "C7F1A2B3-4D5E-6F70-8190-A1B2C3D4E5F6";
/// A calendar date.
pub const DATE: &str = "5F1AB52B-DDF8-4D42-AC7B-4737C62254B7";

const RGBA: &[Member] = &[
    m("red", E::F32),
    m("green", E::F32),
    m("blue", E::F32),
    m("alpha", E::F32),
];

const BASE_OCCURRENCE_PATH_0: &[Member] = &[
    m("component_instances", E::Seq(&E::Passive)),
    m("source_component", E::Passive),
];

/// Every known schema.
pub static SCHEMAS: &[TypeSchema] = &[
    TypeSchema {
        id: COLOR,
        base: None,
        versions: &[v(0, RGBA)],
    },
    TypeSchema {
        id: VISUAL_MATERIAL,
        base: None,
        versions: &[
            v(
                0,
                &[
                    m("custom_color", E::Value(COLOR)),
                    m("use_custom_color", E::Bool),
                    m("name", E::Wide),
                    m("material_id", E::Wide),
                    m("rotation", E::F32),
                    m("scale", E::F32),
                ],
            ),
            v(
                1,
                &[
                    m("custom_color", E::Value(COLOR)),
                    m("asset_manager", E::Strong),
                    m("use_custom_color", E::Bool),
                    m("asset_reference", E::Wide),
                    m("library_id", E::Wide),
                    m("name", E::Wide),
                    m("material_id", E::Wide),
                    m("rotation", E::F32),
                    m("scale", E::F32),
                ],
            ),
        ],
    },
    TypeSchema {
        id: VECTOR_3D,
        base: None,
        versions: &[v(
            0,
            &[m("x", E::F64), m("y", E::F64), m("z", E::F64)],
        )],
    },
    TypeSchema {
        id: PROGENITOR_AUX_DATA,
        base: None,
        versions: &[v(0, &[m("tag", E::U32)])],
    },
    TypeSchema {
        id: SCENE_NODE_REFERENCE,
        base: None,
        versions: &[v(0, &[])],
    },
    TypeSchema {
        id: SIM_MATERIAL_ID,
        base: None,
        versions: &[v(
            0,
            &[
                m("library_id", E::Wide),
                m("material_id", E::Wide),
                m("revision_id", E::Wide),
                m("revision", E::I32),
                m("version", E::I32),
            ],
        )],
    },
    TypeSchema {
        id: SIM_MATERIAL_OVERRIDE,
        base: None,
        versions: &[v(
            0,
            &[
                m("material", E::Value(SIM_MATERIAL_ID)),
                m("safety_factor", E::U32),
            ],
        )],
    },
    TypeSchema {
        id: SIM_MATERIAL_OVERRIDES,
        base: None,
        versions: &[v(
            0,
            &[m(
                "overrides",
                E::Pairs(&E::Value(SIM_MATERIAL_ID), &E::Value(SIM_MATERIAL_OVERRIDE)),
            )],
        )],
    },
    TypeSchema {
        id: REFERENCE_TEMPERATURE,
        base: None,
        versions: &[v(
            0,
            &[
                m("occurrence", E::Value(OCCURRENCE_PATH)),
                m("body", E::Passive),
                m("temperature", E::F64),
            ],
        )],
    },
    TypeSchema {
        id: REFERENCE_TEMPERATURES,
        base: None,
        versions: &[v(
            0,
            &[m("temperatures", E::Seq(&E::Value(REFERENCE_TEMPERATURE)))],
        )],
    },
    TypeSchema {
        id: OCCURRENCE_PATH,
        base: Some(BASE_OCCURRENCE_PATH),
        versions: &[v(0, &[]), v(1, &[])],
    },
    TypeSchema {
        id: BASE_OCCURRENCE_PATH,
        base: None,
        versions: &[
            v(0, BASE_OCCURRENCE_PATH_0),
            v(1, BASE_OCCURRENCE_PATH_0),
            v(2, BASE_OCCURRENCE_PATH_0),
            v(
                3,
                &[
                    m("component_instances", E::Seq(&E::Passive)),
                    m("fully_migrated", E::Bool),
                    m("instance_indices", E::Seq(&E::U32)),
                    m("source_context_component", E::Passive),
                    m("source_component", E::Passive),
                ],
            ),
            v(
                4,
                &[
                    m("component_instances", E::Seq(&E::Passive)),
                    m("creation_state", E::U8),
                    m("instance_indices", E::Seq(&E::U32)),
                    m("source_context_component", E::Passive),
                    m("source_component", E::Passive),
                ],
            ),
            v(
                5,
                &[
                    m("component_instances", E::Seq(&E::Passive)),
                    m("creation_state", E::U8),
                    m("passive_path", E::Value(PASSIVE_PATH)),
                    m("source_context_component", E::Passive),
                    m("source_component", E::Passive),
                ],
            ),
        ],
    },
    TypeSchema {
        id: PASSIVE_PATH,
        base: None,
        versions: &[v(0, &[m("instance_ids", E::Seq(&E::U32))])],
    },
    TypeSchema {
        id: DATE,
        base: None,
        versions: &[
            v(
                0,
                &[m("first", E::U32), m("second", E::U32), m("third", E::U32)],
            ),
            v(1, &[m("packed", E::U32)]),
        ],
    },
];

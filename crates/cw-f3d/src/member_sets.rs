//! The member sets this crate knows, by type id and version (see [`crate::members`]).
//!
//! Member names are this crate's own; the order is the wire order.

use crate::members::geometry as g;
use crate::members::{Encoding as E, Member, TypeSchema, VersionLayout, NAMED};

const fn m(name: &'static str, encoding: E) -> Member {
    Member {
        name,
        slot: NAMED,
        encoding,
    }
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

/// A bounded plane.
pub const BOUNDED_PLANE: &str = "41E0A992-93D8-42E3-8DD5-E6331E93449D";
/// A 2-D circular arc.
pub const CIRCULAR_ARC_2D: &str = "DA2F321B-05A4-4B17-8784-DC60D1120305";
/// A 3-D circular arc.
pub const CIRCULAR_ARC_3D: &str = "AFA00E8E-2FE6-4C9E-A494-4131BE3BF8A4";
/// A list of 3-D curves, each with its kind.
pub const CURVES_3D: &str = "2F0A00F3-7621-46CB-81FB-6F9582AE22DB";
/// A 2-D elliptical arc.
pub const ELLIPTICAL_ARC_2D: &str = "BAF259EA-282D-4248-825F-19A9109A5739";
/// A 3-D elliptical arc.
pub const ELLIPTICAL_ARC_3D: &str = "AD96048D-3F96-4C03-A8AA-D7639F672447";
/// An unbounded 3-D line.
pub const LINE_3D: &str = "5852F708-9AA6-47F7-BD5A-2A5A6B56B327";
/// A 3-D line segment.
pub const LINE_SEGMENT_3D: &str = "0F97B226-5384-46FD-8A4D-FE418E735F8E";
/// A 2-D transform; from version 1 led by a flag that is set for the identity, which then has no entries.
pub const MATRIX_2D: &str = "DCA70779-B008-42A6-A85F-9C5E70D2AFA5";
/// A 3-D transform; from version 1 led by a flag that is set for the identity, which then has no entries.
pub const MATRIX_3D: &str = "FCFA11CB-9D87-41D6-9FD8-92E23427386D";
/// A 2-D NURBS curve.
pub const NURBS_CURVE_2D: &str = "84ECEFC9-39E6-46DC-AEF6-1CB7795E83E1";
/// A 3-D NURBS curve.
pub const NURBS_CURVE_3D: &str = "CA4D1989-5940-421E-9472-6EC13C9655A9";
/// An unbounded plane.
pub const PLANE: &str = "45BC3A57-B585-4245-A04C-130090F875CA";
/// A 2-D point.
pub const POINT_2D: &str = "C9898782-7161-4519-8F36-6F7C317AEA29";
/// A 3-D point.
pub const POINT_3D: &str = "8EB02C29-F2C0-477A-8FAF-1B764DCFA9E8";
/// A 3-D polyline.
pub const POLYLINE_3D: &str = "12CB28AE-C804-468D-AB79-27F530E76351";
/// A 2-D vector.
pub const VECTOR_2D: &str = "654CD68C-DA9A-4900-8491-112456F288DF";
/// A 3-D circular arc that may be absent: a flag, then the arc when it is set.
pub const OPTIONAL_CIRCULAR_ARC_3D: &str = "8A34EAE1-ED3E-4602-B4AB-3708EFCBE8D1";
/// Four integer border widths.
pub const BORDER_4: &str = "13EA553C-6270-453F-A4E0-71BD9BC54B82";
/// Two single-precision values.
pub const FLOAT_2: &str = "7B35B8F9-E7F2-45A7-AA71-17347577B6DD";
/// Three single-precision values.
pub const FLOAT_3: &str = "09FB0ABD-73ED-4AA7-8FC8-1AD5B5D166E7";
/// A 2-D integer point.
pub const POINT_2I: &str = "DAD4E9CC-C4E9-490D-AC17-B8AAD6D4DDF3";
/// A 2-D single-precision point.
pub const POINT_2F: &str = "A36A836F-22F8-4487-94F3-30973DA9304C";
/// A 3-D single-precision point.
pub const POINT_3F: &str = "A7A64738-6F24-4657-857D-5952E5916444";
/// An integer rectangle.
pub const RECT_2I: &str = "D9822DC7-1E50-4DE4-8498-BE31157778CA";
/// An integer size.
pub const SIZE_2I: &str = "BEF412CF-9658-41F5-9234-9D0C8026950E";
/// A 2-D single-precision vector.
pub const VECTOR_2F: &str = "2257B4CD-B1BE-4D78-943F-24254CE4DDC0";
/// A 3-D single-precision vector.
pub const VECTOR_3F: &str = "91D19240-EBAA-4D56-97DA-7C5786D783DF";

/// The root entity type: every object's subjects and name/value map
/// ([`crate::prefix::RecordPrefix`]) are its part, so it has no members of its own.
pub const ENTITY: &str = "98542EB9-A4F2-4137-A808-DBB5B3CD6159";

/// A topology-tracking recipe ([`crate::recipe`]).
pub const RECIPE: &str = "B28C1CCE-7FBD-43D2-8313-02BEC60F73FD";
/// The tags of a sketch profile's edges ([`crate::recipe`]).
pub const PROFILE_EDGE_TAGS: &str = "18E2DB67-19B9-4415-8DEF-419F57B79C05";
/// A T-spline pipe: the pipe library's own data, as one narrow string.
pub const PIPE: &str = "E326F7D3-9C34-4E73-96E3-D5A3DC34A176";
/// A placeholder value type that writes nothing.
pub const PLACEHOLDER: &str = "43E4E4DC-3F1A-40A4-B541-BCF046D78C68";
/// The id of a sketch entity's tag.
pub const SKETCH_TAG_ID: &str = "27C8E88E-B766-40FA-98C8-79FEF7919642";

const I32X2: &[Member] = &[m("x", E::I32), m("y", E::I32)];
const I32X4: &[Member] = &[
    m("first", E::I32),
    m("second", E::I32),
    m("third", E::I32),
    m("fourth", E::I32),
];
const F32X2: &[Member] = &[m("x", E::F32), m("y", E::F32)];
const F32X3: &[Member] = &[m("x", E::F32), m("y", E::F32), m("z", E::F32)];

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
        versions: &[v(0, &[m("x", E::F64), m("y", E::F64), m("z", E::F64)])],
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
    TypeSchema {
        id: BOUNDED_PLANE,
        base: None,
        versions: &[v(0, &[m("plane", g::PLANE)])],
    },
    TypeSchema {
        id: CIRCULAR_ARC_2D,
        base: None,
        versions: &[v(0, &[m("arc", g::CIRCULAR_ARC_2D)])],
    },
    TypeSchema {
        id: CIRCULAR_ARC_3D,
        base: None,
        versions: &[v(0, &[m("arc", g::CIRCULAR_ARC_3D)])],
    },
    TypeSchema {
        id: CURVES_3D,
        base: None,
        versions: &[v(0, &[m("curves", E::Seq(&E::Entity3d))])],
    },
    TypeSchema {
        id: ELLIPTICAL_ARC_2D,
        base: None,
        versions: &[v(0, &[m("arc", g::ELLIPTICAL_ARC_2D)])],
    },
    TypeSchema {
        id: ELLIPTICAL_ARC_3D,
        base: None,
        versions: &[v(0, &[m("arc", g::ELLIPTICAL_ARC_3D)])],
    },
    TypeSchema {
        id: LINE_3D,
        base: None,
        versions: &[v(0, &[m("line", g::LINE_3D)])],
    },
    TypeSchema {
        id: LINE_SEGMENT_3D,
        base: None,
        versions: &[v(0, &[m("segment", g::LINE_SEGMENT_3D)])],
    },
    TypeSchema {
        id: MATRIX_2D,
        base: None,
        versions: &[
            v(0, &[m("matrix", g::MATRIX_2D)]),
            v(1, &[m("matrix", E::IfClear(&g::MATRIX_2D))]),
        ],
    },
    TypeSchema {
        id: MATRIX_3D,
        base: None,
        versions: &[
            v(0, &[m("matrix", g::MATRIX_3D)]),
            v(1, &[m("matrix", E::IfClear(&g::MATRIX_3D))]),
        ],
    },
    TypeSchema {
        id: NURBS_CURVE_2D,
        base: None,
        versions: &[v(0, &[m("curve", g::NURBS_CURVE_2D)])],
    },
    TypeSchema {
        id: NURBS_CURVE_3D,
        base: None,
        versions: &[v(0, &[m("curve", g::NURBS_CURVE_3D)])],
    },
    TypeSchema {
        id: PLANE,
        base: None,
        versions: &[v(0, &[m("plane", g::PLANE)])],
    },
    TypeSchema {
        id: POINT_2D,
        base: None,
        versions: &[v(0, &[m("point", g::XY)])],
    },
    TypeSchema {
        id: POINT_3D,
        base: None,
        versions: &[v(0, &[m("point", g::XYZ)])],
    },
    TypeSchema {
        id: POLYLINE_3D,
        base: None,
        versions: &[v(0, &[m("polyline", g::POLYLINE_3D)])],
    },
    TypeSchema {
        id: VECTOR_2D,
        base: None,
        versions: &[v(0, &[m("vector", g::XY)])],
    },
    TypeSchema {
        id: OPTIONAL_CIRCULAR_ARC_3D,
        base: None,
        versions: &[v(0, &[m("arc", E::IfSet(&g::CIRCULAR_ARC_3D))])],
    },
    TypeSchema {
        id: BORDER_4,
        base: None,
        versions: &[v(0, I32X4)],
    },
    TypeSchema {
        id: FLOAT_2,
        base: None,
        versions: &[v(0, F32X2)],
    },
    TypeSchema {
        id: FLOAT_3,
        base: None,
        versions: &[v(0, F32X3)],
    },
    TypeSchema {
        id: POINT_2I,
        base: None,
        versions: &[v(0, I32X2)],
    },
    TypeSchema {
        id: POINT_2F,
        base: None,
        versions: &[v(0, F32X2)],
    },
    TypeSchema {
        id: POINT_3F,
        base: None,
        versions: &[v(0, F32X3)],
    },
    TypeSchema {
        id: RECT_2I,
        base: None,
        versions: &[v(0, I32X4)],
    },
    TypeSchema {
        id: SIZE_2I,
        base: None,
        versions: &[v(0, I32X2)],
    },
    TypeSchema {
        id: VECTOR_2F,
        base: None,
        versions: &[v(0, F32X2)],
    },
    TypeSchema {
        id: VECTOR_3F,
        base: None,
        versions: &[v(0, F32X3)],
    },
    TypeSchema {
        id: ENTITY,
        base: None,
        versions: &[v(0, &[])],
    },
    TypeSchema {
        id: RECIPE,
        base: None,
        versions: &[
            v(0, &[m("recipe", E::Recipe(Some(0)))]),
            v(1, &[m("recipe", E::Recipe(Some(2)))]),
            v(2, &[m("recipe", E::Recipe(None))]),
        ],
    },
    TypeSchema {
        id: PROFILE_EDGE_TAGS,
        base: None,
        versions: &[v(0, &[m("tags", E::ProfileEdgeTags)])],
    },
    TypeSchema {
        id: SKETCH_TAG_ID,
        base: None,
        versions: &[
            v(
                0,
                &[
                    m("kind", E::U32),
                    m("first", E::U64),
                    m("index", E::U32),
                    m("second", E::U64),
                    m("sub_index", E::U32),
                    m("flags", E::I32),
                ],
            ),
            v(
                1,
                &[
                    m("kind", E::I32),
                    m("first", E::U64),
                    m("second", E::U64),
                    m("has_index", E::U32),
                    m("index", E::U32),
                    m("sub_index", E::U32),
                ],
            ),
            v(
                2,
                &[
                    m("kind", E::I32),
                    m("first", E::U64),
                    m("second", E::U64),
                    m("has_index", E::U32),
                    m("index", E::U32),
                    m("sub_index", E::U32),
                    m("third", E::U64),
                ],
            ),
        ],
    },
    TypeSchema {
        id: PIPE,
        base: None,
        versions: &[
            v(0, &[m("pipe_data", E::Narrow)]),
            v(1, &[m("pipe_data", E::Narrow)]),
        ],
    },
    TypeSchema {
        id: PLACEHOLDER,
        base: None,
        versions: &[v(0, &[])],
    },
];

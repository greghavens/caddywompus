//! The record-local migration rules of each type's own migration, by type id (sorted
//! byte-wise). Generated.

use crate::migrate::{Field, Initial as I};
use crate::migrators::{Action, Rule};

/// The rules.
pub static GENERATED: &[Rule] = &[
    // SimFluidDynamicsGeneralSettings: fluidMaterial
    Rule {
        id: "16DDA9E2-B189-41EA-8D2C-CCB1D1918056",
        versions: (0, 1),
        action: Action::Set(Field::Slot(3), I::Wide("Air")),
    },
    // FusionDocModelSource: partslistType
    Rule {
        id: "3EAD2723-67C3-4C8E-9B9E-1208F04C4C44",
        versions: (0, 7),
        action: Action::Set(Field::Slot(12), I::I32(0)),
    },
    // SimAssetPresentation: vwargmnt
    Rule {
        id: "40D62C43-2F6E-4592-8F7A-589A117F2ACF",
        versions: (0, 1),
        action: Action::Set(Field::Slot(0), I::U32(1)),
    },
    // JointDOF: home
    Rule {
        id: "43ED63CB-3F62-4D22-B8D9-58068ABFC06E",
        versions: (0, 1),
        action: Action::Set(Field::Slot(9), I::F64(0)),
    },
    // MSketch: flag
    Rule {
        id: "44A64366-4BD3-4B24-881A-F94C206E8F2D",
        versions: (0, 7),
        action: Action::Set(Field::Slot(10), I::U32(2)),
    },
    // BaseOccurrencePath: creationState
    Rule {
        id: "4C835764-5BAB-4421-B5D2-06015BEF6EB2",
        versions: (0, 3),
        action: Action::Set(Field::Name("creation_state"), I::U8(1)),
    },
    // PCBSyncSetting: eBXmlVersion
    Rule {
        id: "4FD89145-2C3C-48E6-BF55-00CE281BBBD8",
        versions: (0, 2),
        action: Action::Set(Field::Slot(3), I::U32(0)),
    },
    // TextExInfo: charSpacingFactor
    Rule {
        id: "559FC9CE-EF4A-47D6-B91D-7780E11E2C77",
        versions: (0, 1),
        action: Action::Set(Field::Slot(1), I::F64(4607182418800017408)),
    },
    // BodyNode: facetVersion
    Rule {
        id: "580DF767-EF05-44C8-A720-69E103EA9F39",
        versions: (0, 1),
        action: Action::Set(Field::Slot(2), I::I32(2230100)),
    },
    // SimDomain: canBeAnimated
    Rule {
        id: "5E8AB85B-79EB-4060-AA81-4C9B3F9A59DF",
        versions: (0, 1),
        action: Action::Set(Field::Slot(10), I::Bool(1)),
    },
    // AngularDimensionInfo: initAngleQuadrant from angleQuadrant
    Rule {
        id: "76E0BCA2-2B9B-46D4-8A3B-C618C262EB8F",
        versions: (0, 1),
        action: Action::Copy(Field::Slot(1), Field::Slot(9)),
    },
    // Body: facetVersion
    Rule {
        id: "D3937028-C20C-4E65-B010-94AD418A5C20",
        versions: (0, 3),
        action: Action::Set(Field::Slot(24), I::I32(2230100)),
    },
    // Body: facetVersion
    Rule {
        id: "D3937028-C20C-4E65-B010-94AD418A5C20",
        versions: (13, 15),
        action: Action::Set(Field::Slot(24), I::I32(2230100)),
    },
    // PMISettings: defaultTolerance
    Rule {
        id: "D572415C-6C2C-460B-8C84-265C52D89EDF",
        versions: (2, 5),
        action: Action::Set(Field::Slot(5), I::F64(4576918229304087675)),
    },
    // PMITolerances: hasToleranceType
    Rule {
        id: "E2D2ABCE-EAFA-4418-AE73-24AFEF755606",
        versions: (0, 2),
        action: Action::Set(Field::Slot(7), I::Bool(1)),
    },
    // StudyMaterial: defaultMaterial
    Rule {
        id: "E89F72F5-A9B4-4574-A5D4-53C1BFFFB9E8",
        versions: (0, 3),
        action: Action::Set(Field::Slot(9), I::Bool(0)),
    },
    // ComponentBase: createdPreACT
    Rule {
        id: "EAF14CD0-75FD-4770-9C01-ABF1A66C2BCA",
        versions: (0, 8),
        action: Action::Set(Field::Slot(11), I::Bool(1)),
    },
    // OffsetAssociation: bMatchTopology
    Rule {
        id: "d2c6c8c8-34bc-523b-8455-df66128fa4e5",
        versions: (1, 4),
        action: Action::Set(Field::Slot(9), I::Bool(0)),
    },
    // Text: weight
    Rule {
        id: "f0b1afa3-3baf-42d0-b2f3-94b95662f2a9",
        versions: (0, 1),
        action: Action::Set(Field::Slot(17), I::I32(10)),
    },
];

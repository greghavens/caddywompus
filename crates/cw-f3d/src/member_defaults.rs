//! The constructor defaults of members that are not their encoding's zero value, by type id
//! (sorted byte-wise). Generated.

use crate::migrate::{Field as F, Initial as I, TypeDefaults};

/// The defaults, one entry per type that has any.
pub static DEFAULTS: &[TypeDefaults] = &[
    TypeDefaults {
        id: "01CAE6B2-DF44-4569-A7E8-70486A17F4BD",
        fields: &[(F::Slot(8), I::U32(2)), (F::Slot(9), I::U32(1))],
    },
    TypeDefaults {
        id: "02304437-1C59-4DA3-A765-FB93DE96E776",
        fields: &[(
            F::Slot(0),
            I::Object(&[(
                F::Name("point"),
                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
            )]),
        )],
    },
    TypeDefaults {
        id: "046D6232-EDAB-414D-9CB0-A2E3F115AE1C",
        fields: &[(F::Slot(6), I::Bool(1))],
    },
    TypeDefaults {
        id: "04E449CD-C1CC-4849-849B-EC72AC36D677",
        fields: &[
            (F::Slot(0), I::F64(4503599627370496)),
            (F::Slot(1), I::F64(4503599627370496)),
            (F::Slot(2), I::U32(2)),
        ],
    },
    TypeDefaults {
        id: "057AD6EF-B468-4CCB-B62B-DC2770D47B3E",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(12), I::Wide("")),
                (F::Slot(13), I::Wide("")),
                (F::Slot(2), I::Wide("")),
                (F::Slot(10), I::Wide("")),
            ]),
        )],
    },
    TypeDefaults {
        id: "070BA35C-A022-4B2C-B44E-DC5CCA3D26AA",
        fields: &[(F::Slot(2), I::U32(8))],
    },
    TypeDefaults {
        id: "0A6C6A4F-997A-49C3-A327-229FD4318E74",
        fields: &[(F::Slot(2), I::U32(1))],
    },
    TypeDefaults {
        id: "0C14F44F-C8F8-4DBB-A1B7-1E69E3E8A669",
        fields: &[(F::Slot(8), I::I32(64)), (F::Slot(9), I::I32(64))],
    },
    TypeDefaults {
        id: "0D9CECE3-B155-4796-8422-2F1F29C072AC",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "0DE5B1AE-D2AC-4E38-A7E4-E38209E56793",
        fields: &[(F::Slot(0), I::U32(1))],
    },
    TypeDefaults {
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        fields: &[
            (F::Slot(8), I::U32(1)),
            (F::Slot(6), I::U32(1)),
            (F::Slot(4), I::U32(1)),
            (F::Slot(2), I::U32(1)),
            (F::Slot(11), I::U32(1)),
            (F::Slot(10), I::U32(1)),
            (F::Slot(9), I::U32(1)),
            (F::Slot(7), I::U32(1)),
            (F::Slot(5), I::U32(1)),
            (F::Slot(3), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "14DD80AD-43B6-4026-82BE-05DD0ADD808C",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(18442240474082181119), I::F64(18442240474082181119)]),
                )]),
            ),
            (
                F::Slot(1),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(9218868437227405311), I::F64(9218868437227405311)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "1615D0A5-60C5-4576-85F2-769E23676458",
        fields: &[
            (
                F::Slot(1),
                I::Object(&[
                    (F::Name("x"), I::F64(138538465168640)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (F::Slot(3), I::Object(&[(F::Slot(1), I::U32(0))])),
        ],
    },
    TypeDefaults {
        id: "162D3DA8-6A30-4BFE-BC78-698FA32D28DC",
        fields: &[
            (F::Slot(0), I::Object(&[(F::Slot(2), I::Bool(0))])),
            (F::Slot(2), I::Object(&[(F::Slot(5), I::U8(3))])),
            (F::Slot(3), I::Object(&[(F::Slot(2), I::Bool(0))])),
        ],
    },
    TypeDefaults {
        id: "195bd3c1-a681-4039-a758-8d7b53b727c3",
        fields: &[(F::Slot(4), I::F32(1075838976))],
    },
    TypeDefaults {
        id: "1C037A07-4A15-43F6-ABFC-BBF61B9038D4",
        fields: &[(F::Slot(16), I::Bool(1)), (F::Slot(17), I::Bool(1))],
    },
    TypeDefaults {
        id: "1CF7B9E3-5DB6-4F9D-A131-6DE7535BFF52",
        fields: &[(F::Slot(9), I::Bool(1))],
    },
    TypeDefaults {
        id: "1E5F6CE7-7544-4DE1-8C7B-6BACF6DC8E40",
        fields: &[(F::Slot(7), I::Bool(1))],
    },
    TypeDefaults {
        id: "1eb4dc19-42bc-477b-960e-427089308f47",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "2329EEA0-6C6D-45A0-87CE-D04685E7249D",
        fields: &[(F::Slot(0), I::Bool(1)), (F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "2343b7ab-a2e0-4c66-8b74-99a05e4c670b",
        fields: &[(
            F::Slot(2),
            I::Object(&[
                (F::Name("x"), I::F64(0)),
                (F::Name("y"), I::F64(0)),
                (F::Name("z"), I::F64(0)),
            ]),
        )],
    },
    TypeDefaults {
        id: "23FD63FB-4EBE-4c85-A42B-5D9809AA3499",
        fields: &[
            (F::Slot(27), I::U32(1)),
            (
                F::Slot(31),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "25162947-5D03-48D6-B040-FA3E9F78CE4C",
        fields: &[
            (F::Slot(1), I::F64(13830554455654793216)),
            (F::Slot(2), I::F64(13830554455654793216)),
        ],
    },
    TypeDefaults {
        id: "262a47e4-6544-4ec3-873a-41b02097822e",
        fields: &[(F::Slot(3), I::F32(1157234688))],
    },
    TypeDefaults {
        id: "2819EA7F-1FFE-48A5-99BD-B575975A237D",
        fields: &[
            (F::Slot(0), I::I32(-1)),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Slot(0), I::I32(-1)),
                    (F::Slot(1), I::F64(0)),
                    (F::Slot(2), I::F64(0)),
                    (F::Slot(3), I::F64(0)),
                ]),
            ),
            (
                F::Slot(2),
                I::Object(&[
                    (F::Slot(0), I::I32(-1)),
                    (F::Slot(1), I::F64(0)),
                    (F::Slot(2), I::F64(0)),
                    (F::Slot(3), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "2856EDF9-E8C6-41A6-9CD3-1DB359C32EE8",
        fields: &[
            (F::Slot(13), I::U32(2)),
            (F::Slot(14), I::U32(2)),
            (F::Slot(15), I::U32(2)),
        ],
    },
    TypeDefaults {
        id: "2BFDF62B-EE3F-4779-A4BB-DF11F935691D",
        fields: &[(F::Slot(5), I::Bool(1))],
    },
    TypeDefaults {
        id: "2C96069D-832B-4CB5-9361-D668FF9299BC",
        fields: &[(F::Slot(5), I::Bool(1))],
    },
    TypeDefaults {
        id: "2E3AC990-483D-4A55-8662-C064B976A957",
        fields: &[(
            F::Slot(7),
            I::Object(&[
                (F::Slot(0), I::Object(&[(F::Slot(2), I::Bool(0))])),
                (F::Slot(1), I::Bool(0)),
                (F::Slot(2), I::Object(&[(F::Slot(5), I::U8(3))])),
                (F::Slot(3), I::Object(&[(F::Slot(2), I::Bool(0))])),
            ]),
        )],
    },
    TypeDefaults {
        id: "31BBCC4B-A7F8-4076-BDEB-310A8184293C",
        fields: &[(
            F::Slot(3),
            I::Object(&[
                (
                    F::Slot(0),
                    I::Object(&[
                        (F::Name("red"), I::F32(0)),
                        (F::Name("green"), I::F32(0)),
                        (F::Name("blue"), I::F32(0)),
                        (F::Name("alpha"), I::F32(1065353216)),
                    ]),
                ),
                (F::Slot(1), I::Bool(0)),
                (F::Slot(7), I::Wide("")),
                (F::Slot(8), I::Wide("")),
                (F::Slot(2), I::Wide("")),
                (F::Slot(3), I::Wide("")),
                (F::Slot(4), I::F32(0)),
                (F::Slot(5), I::F32(1065353216)),
            ]),
        )],
    },
    TypeDefaults {
        id: "329F65FC-35D4-4B0A-B5B2-484DAE28BFEA",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(1),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "32A86BFA-9490-4691-B4FF-355299824555",
        fields: &[(F::Slot(1), I::Uuid("00000000-7e00-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "33F72249-4935-47EB-8282-B2C3D93546CE",
        fields: &[(F::Slot(0), I::U8(1))],
    },
    TypeDefaults {
        id: "3519CA2E-C35B-4A3B-A890-6CA811C34881",
        fields: &[
            (F::Slot(0), I::F64(13830554455654793216)),
            (F::Slot(3), I::F64(13830554455654793216)),
        ],
    },
    TypeDefaults {
        id: "353AB0D9-1F7B-4AC9-BF8E-C215622E5D33",
        fields: &[(F::Slot(2), I::Narrow(b"SimBonded"))],
    },
    TypeDefaults {
        id: "35819113-D2F7-4D6D-9339-EA1CB02CAB77",
        fields: &[(F::Slot(3), I::F64(4613937818241073152))],
    },
    TypeDefaults {
        id: "369DDC0A-731F-4096-83AA-F8E9E2E129EC",
        fields: &[
            (F::Slot(28), I::I32(3000)),
            (F::Slot(24), I::Bool(1)),
            (F::Slot(25), I::Bool(1)),
            (F::Slot(26), I::Bool(1)),
            (F::Slot(27), I::Bool(1)),
            (F::Slot(19), I::U32(2)),
        ],
    },
    TypeDefaults {
        id: "37AD519C-AFB3-4CE2-9E6D-E3269FC6CDB9",
        fields: &[(F::Slot(3), I::U32(4294967295))],
    },
    TypeDefaults {
        id: "3A8E00DC-E342-4C03-8521-846BD9F7513E",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "3BB84081-FD5A-42BA-A77C-18B7991CCF94",
        fields: &[
            (
                F::Slot(1),
                I::Object(&[
                    (F::Name("red"), I::F32(0)),
                    (F::Name("green"), I::F32(0)),
                    (F::Name("blue"), I::F32(0)),
                    (F::Name("alpha"), I::F32(1065353216)),
                ]),
            ),
            (F::Slot(2), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "3C0EA770-FF12-45A6-8E4F-50D53649FC2B",
        fields: &[
            (F::Slot(0), I::Wide("deg")),
            (
                F::Slot(15),
                I::Object(&[
                    (F::Slot(0), I::Wide("0.1 mm")),
                    (F::Slot(1), I::F64(4576918229304087675)),
                ]),
            ),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Slot(0), I::Wide("")),
                    (F::Slot(1), I::F64(4591870180066957722)),
                ]),
            ),
            (F::Slot(2), I::Wide("mm")),
            (F::Slot(5), I::F64(4599976659396224614)),
            (F::Slot(6), I::F64(4576184250651217341)),
            (F::Slot(7), I::F64(4593311331947716280)),
            (
                F::Slot(17),
                I::Object(&[
                    (F::Slot(0), I::Wide("0.5 mm")),
                    (F::Slot(1), I::F64(4587366580439587226)),
                ]),
            ),
            (
                F::Slot(8),
                I::Object(&[
                    (F::Slot(0), I::Wide("2.0 deg")),
                    (F::Slot(1), I::F64(4585191449905958333)),
                ]),
            ),
            (
                F::Slot(10),
                I::Object(&[
                    (F::Slot(0), I::Wide("2.0 mm")),
                    (F::Slot(1), I::F64(4596373779694328218)),
                ]),
            ),
            (
                F::Slot(12),
                I::Object(&[
                    (F::Slot(0), I::Wide("")),
                    (F::Slot(1), I::F64(4591870180066957722)),
                ]),
            ),
            (
                F::Slot(13),
                I::Object(&[
                    (F::Slot(0), I::Wide("")),
                    (F::Slot(1), I::F64(4591870180066957722)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "3EAD2723-67C3-4C8E-9B9E-1208F04C4C44",
        fields: &[
            (F::Slot(9), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (
                F::Slot(5),
                I::Object(&[(F::Slot(2), I::Wide("")), (F::Slot(1), I::Bool(0))]),
            ),
        ],
    },
    TypeDefaults {
        id: "3EF91258-FE47-45A5-957D-1295C3679496",
        fields: &[
            (F::Slot(10), I::U32(2)),
            (F::Slot(11), I::U32(2)),
            (F::Slot(12), I::I32(-1)),
        ],
    },
    TypeDefaults {
        id: "404586ED-03DA-4A31-B21D-C0CEA575B59D",
        fields: &[
            (F::Slot(0), I::F64(4611686018427387904)),
            (F::Slot(2), I::F64(4621819117588971520)),
            (F::Slot(3), I::F64(4621819117588971520)),
            (
                F::Slot(4),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(4607182418800017408)]),
                )]),
            ),
            (F::Slot(5), I::U32(1)),
            (
                F::Slot(6),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(7),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(4607182418800017408)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "40800FB9-C2BE-494E-A047-7D76E82B9F6C",
        fields: &[(F::Slot(7), I::Bool(1))],
    },
    TypeDefaults {
        id: "4132DC8E-6056-4FE7-AE03-D980638531FF",
        fields: &[(F::Slot(3), I::Narrow(b"SimBonded"))],
    },
    TypeDefaults {
        id: "42054630-20A0-40E1-B969-CFE9E742F5C9",
        fields: &[(
            F::Slot(19),
            I::Object(&[
                (F::Slot(0), I::F64(13830554455654793216)),
                (F::Slot(1), I::F64(13830554455654793216)),
                (F::Slot(2), I::F64(13830554455654793216)),
                (F::Slot(3), I::F64(13830554455654793216)),
            ]),
        )],
    },
    TypeDefaults {
        id: "44A64366-4BD3-4B24-881A-F94C206E8F2D",
        fields: &[
            (F::Slot(6), I::U64(18446744073709551615)),
            (F::Slot(19), I::Bool(1)),
            (F::Slot(20), I::Bool(1)),
            (F::Slot(17), I::Bool(1)),
            (F::Slot(12), I::Bool(1)),
            (F::Slot(16), I::Bool(1)),
        ],
    },
    TypeDefaults {
        id: "44A7B4F3-4946-458E-BF65-FFB63663ED38",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(3),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(6),
                I::Object(&[
                    (F::Name("red"), I::F32(0)),
                    (F::Name("green"), I::F32(0)),
                    (F::Name("blue"), I::F32(0)),
                    (F::Name("alpha"), I::F32(1065353216)),
                ]),
            ),
            (
                F::Slot(7),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "4A557CE2-375C-4F69-AA76-2403109F1493",
        fields: &[(F::Slot(8), I::I32(-1))],
    },
    TypeDefaults {
        id: "4ABFFBB1-67E8-4356-9BA1-3BF4C4AFD497",
        fields: &[(F::Slot(1), I::U64(32))],
    },
    TypeDefaults {
        id: "4B19EB1D-4F03-47AD-B9BF-20369FAB8411",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(1),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "4B632FF3-761B-40F6-B208-C12071C760B7",
        fields: &[(F::Slot(2), I::Narrow(b"SimBonded"))],
    },
    TypeDefaults {
        id: "4C835764-5BAB-4421-B5D2-06015BEF6EB2",
        fields: &[(F::Slot(5), I::U8(3))],
    },
    TypeDefaults {
        id: "4E2EA301-63BF-4E83-AE7B-A097F147FFA6",
        fields: &[(F::Slot(4), I::Bool(1)), (F::Slot(3), I::Bool(1))],
    },
    TypeDefaults {
        id: "4F28CC12-280B-4A5A-BCF0-049E9FAB8335",
        fields: &[
            (
                F::Slot(3),
                I::Object(&[
                    (F::Name("x"), I::F64(138538465165568)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(4),
                I::Object(&[
                    (F::Name("x"), I::F64(138538465165440)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(5),
                I::Object(&[
                    (F::Name("x"), I::F64(138538465166848)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "4F855569-8684-4806-8FA2-D439D62B3C51",
        fields: &[(F::Slot(1), I::F64(4591870180066957722))],
    },
    TypeDefaults {
        id: "4FD89145-2C3C-48E6-BF55-00CE281BBBD8",
        fields: &[(F::Slot(3), I::U32(1))],
    },
    TypeDefaults {
        id: "508CD3DA-48EF-47B5-93FC-3958BD60F195",
        fields: &[(F::Slot(5), I::U32(4294967295))],
    },
    TypeDefaults {
        id: "5275CBA4-3D7D-40DC-A651-1DFF3FC8AFBF",
        fields: &[(F::Slot(1), I::Bool(1)), (F::Slot(3), I::Bool(1))],
    },
    TypeDefaults {
        id: "53BD5673-DE18-4B9D-88E9-B96E523A21C2",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Bool(0)),
                ]),
            ),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Bool(1)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "548B7CBE-2184-4DB5-8B56-24418E5005DF",
        fields: &[(F::Slot(7), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "559FC9CE-EF4A-47D6-B91D-7780E11E2C77",
        fields: &[
            (F::Slot(0), I::Bool(1)),
            (F::Slot(1), I::F64(4607182418800017408)),
            (
                F::Slot(2),
                I::Object(&[
                    (F::Name("red"), I::F32(0)),
                    (F::Name("green"), I::F32(0)),
                    (F::Name("blue"), I::F32(0)),
                    (F::Name("alpha"), I::F32(1065353216)),
                ]),
            ),
            (F::Slot(3), I::Wide("Arial")),
            (F::Slot(5), I::F64(4607182418800017408)),
            (F::Slot(13), I::I32(1)),
        ],
    },
    TypeDefaults {
        id: "596C8B98-D176-4E40-B294-6404BAD566BC",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "59F7D2DB-99A2-47A6-96F7-E4CCDEDF7FC3",
        fields: &[(
            F::Slot(3),
            I::Object(&[
                (F::Slot(12), I::Wide("")),
                (F::Slot(13), I::Wide("")),
                (F::Slot(2), I::Wide("")),
                (F::Slot(10), I::Wide("")),
            ]),
        )],
    },
    TypeDefaults {
        id: "5A17222C-CC0A-46A6-A9D6-08134C55BB44",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "5A484388-9F39-4745-80CE-FACDA0029438",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[
                        I::F64(18442240474082181119),
                        I::F64(18442240474082181119),
                        I::F64(18442240474082181119),
                    ]),
                )]),
            ),
            (
                F::Slot(1),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[
                        I::F64(9218868437227405311),
                        I::F64(9218868437227405311),
                        I::F64(9218868437227405311),
                    ]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "5C08CAD5-D9B9-4D2E-A04D-4976A646E12F",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(10),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "5CEB8F6B-FA3C-486D-B8E2-893AF081E964",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(1), I::Object(&[(F::Slot(5), I::U8(3))])),
            (
                F::Slot(2),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "5D15E992-1E93-4D79-A553-10D2624148AE",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "5E0EFC66-813E-43D8-9897-BEF3045EC933",
        fields: &[
            (
                F::Slot(10),
                I::Object(&[
                    (F::Name("red"), I::F32(1065353216)),
                    (F::Name("green"), I::F32(1065353216)),
                    (F::Name("blue"), I::F32(1065353216)),
                    (F::Name("alpha"), I::F32(1065353216)),
                ]),
            ),
            (
                F::Slot(8),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(11), I::Bool(1)),
            (F::Slot(9), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "5F40832C-61AA-4A05-95B1-EFA0BA483138",
        fields: &[(F::Slot(3), I::Bool(1))],
    },
    TypeDefaults {
        id: "5FEEE879-2CA9-46D7-87C2-4D6228F5157D",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Bool(0)),
                ]),
            ),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Bool(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "62B85DC3-27B5-47BA-9F13-B2527B72EE49",
        fields: &[(F::Slot(3), I::I32(-1))],
    },
    TypeDefaults {
        id: "68A8DFDF-D683-4D84-9320-E4E5D0ADB11E",
        fields: &[(F::Slot(7), I::Bool(1)), (F::Slot(10), I::U32(1))],
    },
    TypeDefaults {
        id: "69EE2FA7-BCC7-449E-9CA9-976CEFDFED44",
        fields: &[(
            F::Slot(5),
            I::Object(&[
                (F::Slot(0), I::F64(13830554455654793216)),
                (F::Slot(1), I::F64(13830554455654793216)),
                (F::Slot(2), I::F64(13830554455654793216)),
            ]),
        )],
    },
    TypeDefaults {
        id: "6BC8446E-E585-4701-8685-87DEC5EE1D1D",
        fields: &[(
            F::Slot(1),
            I::Object(&[(
                F::Name("point"),
                I::Record(&[I::F64(138538465166976), I::F64(0), I::F64(0)]),
            )]),
        )],
    },
    TypeDefaults {
        id: "6DF166E7-443B-4C9F-A71C-D651DA452C7C",
        fields: &[(F::Slot(10), I::Bool(1))],
    },
    TypeDefaults {
        id: "6FA5E7BB-CB51-45B3-BB26-A604E5BF7851",
        fields: &[(F::Slot(3), I::U32(1))],
    },
    TypeDefaults {
        id: "70DE7AE2-52B3-4531-85C7-970D9ED094DF",
        fields: &[(F::Slot(1), I::U32(2))],
    },
    TypeDefaults {
        id: "735FD678-4ADD-4F4B-A8B1-88CAA010394E",
        fields: &[
            (
                F::Slot(3),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(4),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(0),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(6),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(2),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "73615646-8752-4EE6-AD02-0B90804B7CD7",
        fields: &[(F::Slot(2), I::Bool(1)), (F::Slot(3), I::Bool(1))],
    },
    TypeDefaults {
        id: "75A978CA-446B-4E5E-93B5-168851677535",
        fields: &[(F::Slot(1), I::Uuid("00000000-0000-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "76E0BCA2-2B9B-46D4-8A3B-C618C262EB8F",
        fields: &[
            (
                F::Slot(3),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(4),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(5),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(6),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(7),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "78C284D2-D605-4572-89B2-22F182BA350C",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Bool(0)),
                ]),
            ),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Bool(1)),
                ]),
            ),
            (
                F::Slot(2),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Bool(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "7A424A2A-352D-4091-B1F7-247794F5F001",
        fields: &[(F::Slot(1), I::Uuid("00000000-0000-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "7ACE3A9E-A339-4754-B283-3AD3BDDD5314",
        fields: &[
            (F::Slot(0), I::F64(13830554455654793216)),
            (F::Slot(1), I::F64(13830554455654793216)),
            (F::Slot(2), I::F64(13830554455654793216)),
        ],
    },
    TypeDefaults {
        id: "7AFA0A65-B53C-472C-ACA4-5C7C0A65001C",
        fields: &[
            (F::Slot(19), I::Bool(1)),
            (F::Slot(30), I::U32(1)),
            (F::Slot(33), I::U32(2)),
        ],
    },
    TypeDefaults {
        id: "7B6C3C2D-4096-4E6D-B225-699E8C2D9355",
        fields: &[
            (
                F::Slot(12),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (F::Slot(21), I::Bool(1)),
            (
                F::Slot(10),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
        ],
    },
    TypeDefaults {
        id: "7BDAC56E-61CF-4F72-9F86-D69622754136",
        fields: &[
            (F::Slot(2), I::I32(-1)),
            (F::Slot(3), I::Uuid("00000000-0000-0000-0000-000000000000")),
        ],
    },
    TypeDefaults {
        id: "7C5886AE-A774-4848-A89C-C3A578A9763A",
        fields: &[(F::Slot(1), I::I32(-1))],
    },
    TypeDefaults {
        id: "7F771E57-6399-481E-BF51-D27B05D12788",
        fields: &[
            (F::Slot(0), I::U32(3)),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Slot(0), I::Wide("")),
                    (F::Slot(1), I::F64(4591870180066957722)),
                ]),
            ),
            (
                F::Slot(3),
                I::Object(&[
                    (F::Slot(0), I::Wide("1 mm")),
                    (F::Slot(1), I::F64(4591870180066957722)),
                ]),
            ),
            (
                F::Slot(4),
                I::Object(&[
                    (F::Slot(0), I::Wide("")),
                    (F::Slot(1), I::F64(4591870180066957722)),
                ]),
            ),
            (
                F::Slot(5),
                I::Object(&[
                    (F::Slot(0), I::Wide("")),
                    (F::Slot(1), I::F64(4591870180066957722)),
                ]),
            ),
            (
                F::Slot(7),
                I::Object(&[
                    (F::Slot(0), I::Wide("")),
                    (F::Slot(1), I::F64(4591870180066957722)),
                ]),
            ),
            (F::Slot(9), I::U32(3)),
            (
                F::Slot(10),
                I::Object(&[
                    (F::Slot(0), I::Wide("")),
                    (F::Slot(1), I::F64(4591870180066957722)),
                ]),
            ),
            (
                F::Slot(17),
                I::Object(&[
                    (F::Slot(0), I::Wide("1 mm")),
                    (F::Slot(1), I::F64(4591870180066957722)),
                ]),
            ),
            (
                F::Slot(15),
                I::Object(&[
                    (F::Slot(0), I::Wide("1 mm")),
                    (F::Slot(1), I::F64(4591870180066957722)),
                ]),
            ),
            (F::Slot(16), I::Wide("mm")),
        ],
    },
    TypeDefaults {
        id: "7FF54887-77A2-4698-8C2A-95CB4EDEFC2D",
        fields: &[
            (F::Slot(14), I::F64(4607182418800017408)),
            (F::Slot(17), I::F64(4627730092099895296)),
        ],
    },
    TypeDefaults {
        id: "82423792-0D50-46D9-A0AC-B9686497B157",
        fields: &[(F::Slot(2), I::U32(4294967295))],
    },
    TypeDefaults {
        id: "824F8CA4-91A4-4968-9B88-AEE23418A0C3",
        fields: &[(F::Slot(2), I::U32(4294967295))],
    },
    TypeDefaults {
        id: "828DDA62-2750-447D-8728-06C9B7C2B117",
        fields: &[(F::Slot(1), I::Bool(1)), (F::Slot(4), I::Bool(1))],
    },
    TypeDefaults {
        id: "84E6245F-1CDC-4FB8-8048-163A85FAD3F0",
        fields: &[
            (F::Slot(9), I::U32(5)),
            (F::Slot(10), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
            (F::Slot(21), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "86133A9B-B604-4283-B9BA-C5D365F72763",
        fields: &[(F::Slot(6), I::Bool(1))],
    },
    TypeDefaults {
        id: "868BDF27-609A-4077-BBF5-4CE514BCE316",
        fields: &[
            (
                F::Slot(3),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(4),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "872045B4-F653-4691-9752-ABC7684834BF",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "878C70A7-15B8-4B0B-B1B7-C2A7A23CC45C",
        fields: &[(F::Slot(0), I::Bool(1)), (F::Slot(1), I::F32(1065353216))],
    },
    TypeDefaults {
        id: "89BF85E4-8555-4C13-80CB-AD5909FC8C49",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "8A983D5E-AF2A-4146-B253-030E5B61735A",
        fields: &[(F::Slot(2), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "8EF00D65-F18D-4179-A644-FE0CA39943D6",
        fields: &[
            (F::Slot(1), I::Bool(1)),
            (F::Slot(2), I::Bool(1)),
            (F::Slot(0), I::F32(1065353216)),
        ],
    },
    TypeDefaults {
        id: "8F05428E-590E-4DE6-9CEF-B34EDA0D27B9",
        fields: &[(F::Slot(5), I::Bool(1))],
    },
    TypeDefaults {
        id: "91119397-0173-4EC3-AA2E-9054519317FF",
        fields: &[
            (F::Slot(2), I::U32(1)),
            (
                F::Slot(4),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(6),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(11),
                I::Object(&[(F::Name("vector"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
            (F::Slot(12), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "96CBEA21-17E0-4BCB-BA77-04EA87B47934",
        fields: &[
            (
                F::Slot(3),
                I::Object(&[
                    (F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000")),
                    (F::Slot(3), I::Wide("")),
                    (F::Slot(4), I::U32(1)),
                    (F::Slot(2), I::U32(0)),
                ]),
            ),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000")),
                    (F::Slot(3), I::Wide("")),
                    (F::Slot(4), I::U32(1)),
                    (F::Slot(2), I::U32(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "972ACA2B-CC1A-4F6F-AEB3-36DA5ACF7A63",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(1),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(16),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(2),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(3),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(18),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(6),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(7),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(9),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(10),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(13),
                I::Object(&[
                    (F::Name("x"), I::F64(138538465169408)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "98F3955C-FE39-404A-8724-36D0C15A456C",
        fields: &[
            (F::Slot(0), I::F64(13830554455654793216)),
            (F::Slot(1), I::F64(13830554455654793216)),
            (F::Slot(2), I::F64(13830554455654793216)),
            (F::Slot(3), I::F64(13830554455654793216)),
        ],
    },
    TypeDefaults {
        id: "995AFB43-91E7-4C10-9EC6-0DF191C17D51",
        fields: &[(
            F::Slot(8),
            I::Object(&[
                (F::Name("red"), I::F32(0)),
                (F::Name("green"), I::F32(0)),
                (F::Name("blue"), I::F32(0)),
                (F::Name("alpha"), I::F32(1065353216)),
            ]),
        )],
    },
    TypeDefaults {
        id: "9A9B75AF-D286-4548-9301-28910E24EA20",
        fields: &[
            (F::Slot(10), I::I32(1)),
            (
                F::Slot(12),
                I::Object(&[
                    (F::Slot(0), I::F32(0)),
                    (F::Slot(1), I::F32(0)),
                    (F::Slot(2), I::F32(0)),
                ]),
            ),
            (F::Slot(11), I::F32(1065353216)),
        ],
    },
    TypeDefaults {
        id: "9EE3EF85-29A4-492C-AC86-1F10E75472E2",
        fields: &[(F::Slot(10), I::Bool(1))],
    },
    TypeDefaults {
        id: "9F29B5E8-1621-4685-994A-A525C67C4A55",
        fields: &[(
            F::Slot(13),
            I::Object(&[
                (
                    F::Slot(0),
                    I::Object(&[
                        (F::Slot(0), I::Bool(0)),
                        (F::Slot(1), I::Bool(0)),
                        (F::Slot(2), I::Bool(0)),
                    ]),
                ),
                (
                    F::Slot(1),
                    I::Object(&[
                        (F::Slot(0), I::Bool(0)),
                        (F::Slot(1), I::Bool(0)),
                        (F::Slot(2), I::Bool(1)),
                    ]),
                ),
            ]),
        )],
    },
    TypeDefaults {
        id: "A0A15D26-1F3B-4120-A3F1-9CDDA189AB74",
        fields: &[(F::Slot(6), I::Bool(1))],
    },
    TypeDefaults {
        id: "A39ADF27-F2E4-40C5-8417-F95C72E772FA",
        fields: &[(F::Slot(3), I::Narrow(b"SimBonded"))],
    },
    TypeDefaults {
        id: "A8338A26-5436-433C-8BAC-C3CF024AD595",
        fields: &[(F::Slot(5), I::Bool(1))],
    },
    TypeDefaults {
        id: "A8635B5F-1E2C-45FD-8BA9-0173B0FEB75E",
        fields: &[(F::Slot(5), I::Bool(1))],
    },
    TypeDefaults {
        id: "A8D4060F-FDFA-4149-B877-5D651339221E",
        fields: &[(F::Slot(18), I::F32(1065353216))],
    },
    TypeDefaults {
        id: "A95DF847-7544-45A4-A48A-E6AC5FABE00B",
        fields: &[
            (F::Slot(5), I::U32(4294967295)),
            (
                F::Slot(3),
                I::Object(&[
                    (
                        F::Slot(0),
                        I::Object(&[
                            (F::Name("red"), I::F32(0)),
                            (F::Name("green"), I::F32(0)),
                            (F::Name("blue"), I::F32(0)),
                            (F::Name("alpha"), I::F32(1065353216)),
                        ]),
                    ),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(7), I::Wide("")),
                    (F::Slot(8), I::Wide("")),
                    (F::Slot(2), I::Wide("")),
                    (F::Slot(3), I::Wide("")),
                    (F::Slot(4), I::F32(0)),
                    (F::Slot(5), I::F32(1065353216)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "AC2E902B-865C-47FE-A0A1-09DD2F69CAD2",
        fields: &[
            (F::Slot(4), I::F64(4607182418800017408)),
            (F::Slot(6), I::F64(4607182418800017408)),
        ],
    },
    TypeDefaults {
        id: "AF463386-BF0F-4C7B-B543-A64719CED97E",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "B0104A3B-5BCA-46D3-BE57-731033E61342",
        fields: &[(
            F::Slot(11),
            I::Object(&[(F::Slot(0), I::U32(0)), (F::Slot(1), I::U32(0))]),
        )],
    },
    TypeDefaults {
        id: "B0EEF272-DF39-419E-905C-38FDB5032817",
        fields: &[(F::Slot(23), I::Bool(1))],
    },
    TypeDefaults {
        id: "B1E5B971-C007-48C9-8FF5-F4CCD91F87A4",
        fields: &[(F::Slot(6), I::Bool(1))],
    },
    TypeDefaults {
        id: "B2BEE56B-6815-497F-B154-5FD9183808A2",
        fields: &[(F::Slot(15), I::Bool(1)), (F::Slot(12), I::Bool(1))],
    },
    TypeDefaults {
        id: "B2D184F7-6B45-4327-9A4D-163646EE3377",
        fields: &[
            (F::Slot(1), I::F64(13830554455654793216)),
            (
                F::Slot(2),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(3), I::F64(13830554455654793216)),
            (
                F::Slot(4),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(5),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (F::Slot(8), I::F64(13830554455654793216)),
        ],
    },
    TypeDefaults {
        id: "B3E4AB56-412B-45EA-85E5-79BE88865B41",
        fields: &[(F::Slot(1), I::Bool(1)), (F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "B6678572-C095-4DD1-9348-614677DD0B4A",
        fields: &[
            (F::Slot(22), I::Bool(1)),
            (F::Slot(23), I::Bool(1)),
            (F::Slot(14), I::Bool(1)),
            (F::Slot(24), I::Bool(1)),
            (F::Slot(20), I::I32(-1)),
            (F::Slot(21), I::I32(-1)),
        ],
    },
    TypeDefaults {
        id: "B722B5E6-C119-4518-94DB-4BEEFCBAA7CA",
        fields: &[(
            F::Slot(1),
            I::Object(&[
                (F::Name("x"), I::F64(0)),
                (F::Name("y"), I::F64(0)),
                (F::Name("z"), I::F64(0)),
            ]),
        )],
    },
    TypeDefaults {
        id: "B8D4CB1E-FE55-4FA6-9E15-8573CE2C9CCB",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(12), I::Wide("")),
                (F::Slot(13), I::Wide("")),
                (F::Slot(2), I::Wide("")),
                (F::Slot(10), I::Wide("")),
            ]),
        )],
    },
    TypeDefaults {
        id: "BE1FB171-D98A-4A4D-99C2-3738627CF79C",
        fields: &[(
            F::Slot(9),
            I::Object(&[(
                F::Name("point"),
                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
            )]),
        )],
    },
    TypeDefaults {
        id: "BE2A4E1B-F6C3-4F93-9F57-633E2D0A1559",
        fields: &[(
            F::Slot(17),
            I::Object(&[
                (F::Name("x"), I::F64(0)),
                (F::Name("y"), I::F64(0)),
                (F::Name("z"), I::F64(0)),
            ]),
        )],
    },
    TypeDefaults {
        id: "BE693D4C-741E-4794-A93E-5BFED71E9E13",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "C1C9DE1C-AB4C-4AE3-B1AE-97AC7A2BEE89",
        fields: &[(F::Slot(0), I::I32(-1))],
    },
    TypeDefaults {
        id: "C2A95B22-CFC9-4EF5-9D50-1A1CE67D540A",
        fields: &[
            (F::Slot(0), I::Bool(1)),
            (
                F::Slot(4),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(5),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(7),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(10),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "C2C193F2-E833-4842-8C93-A5B903F3A345",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[
                    (F::Name("red"), I::F32(0)),
                    (F::Name("green"), I::F32(0)),
                    (F::Name("blue"), I::F32(0)),
                    (F::Name("alpha"), I::F32(1065353216)),
                ]),
            ),
            (
                F::Slot(3),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "C3435357-4D56-4D94-8763-588F265C091F",
        fields: &[(F::Slot(11), I::I32(-1)), (F::Slot(43), I::Bool(1))],
    },
    TypeDefaults {
        id: "C46D3EEB-40E1-43FA-83DC-9CB204335417",
        fields: &[
            (F::Slot(0), I::U64(18446744073709551615)),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000")),
                    (F::Slot(3), I::Wide("")),
                    (F::Slot(4), I::U32(1)),
                    (F::Slot(2), I::U32(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "C61FEA47-D392-4A84-88F5-227ED60E73B7",
        fields: &[
            (F::Slot(0), I::Bool(1)),
            (
                F::Slot(10),
                I::Object(&[
                    (F::Slot(0), I::Narrow(b"")),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Narrow(b"")),
                    (F::Slot(6), I::Narrow(b"")),
                    (F::Slot(5), I::Wide("")),
                ]),
            ),
            (F::Slot(7), I::Bool(1)),
            (
                F::Slot(12),
                I::Object(&[
                    (F::Slot(0), I::Narrow(b"")),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Narrow(b"")),
                    (F::Slot(6), I::Narrow(b"")),
                    (F::Slot(5), I::Wide("")),
                ]),
            ),
            (F::Slot(8), I::Bool(1)),
        ],
    },
    TypeDefaults {
        id: "CBB71039-2BCB-4831-B645-738F8CF48E03",
        fields: &[(F::Slot(2), I::Uuid("00000000-0000-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "CD57BC48-50EC-47DC-975A-FB6DEA72F4DA",
        fields: &[(F::Slot(6), I::Bool(1)), (F::Slot(7), I::Bool(1))],
    },
    TypeDefaults {
        id: "CD6661B2-52F1-427E-A3C5-3654B5B2952E",
        fields: &[
            (F::Slot(3), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
            (
                F::Slot(4),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(6), I::U32(2)),
        ],
    },
    TypeDefaults {
        id: "D1B70467-D463-4B9B-BC82-5D2D62553669",
        fields: &[(
            F::Slot(6),
            I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
        )],
    },
    TypeDefaults {
        id: "D3937028-C20C-4E65-B010-94AD418A5C20",
        fields: &[
            (F::Slot(27), I::Bool(1)),
            (F::Slot(16), I::Bool(1)),
            (
                F::Slot(14),
                I::Object(&[
                    (F::Slot(0), I::F64(13830554455654793216)),
                    (F::Slot(1), I::F64(13830554455654793216)),
                    (F::Slot(2), I::F64(13830554455654793216)),
                    (F::Slot(3), I::F64(13830554455654793216)),
                ]),
            ),
            (F::Slot(21), I::F32(1065353216)),
            (F::Slot(23), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "D4CBC599-0FFB-4d32-BF14-A7F0AFA25013",
        fields: &[(F::Slot(14), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "D572415C-6C2C-460B-8C84-265C52D89EDF",
        fields: &[
            (F::Slot(6), I::Bool(1)),
            (F::Slot(7), I::I32(3)),
            (F::Slot(5), I::F64(4576918229304087675)),
            (F::Slot(9), I::F64(4632233691727265792)),
            (F::Slot(10), I::U32(1)),
            (F::Slot(4), I::Bool(1)),
        ],
    },
    TypeDefaults {
        id: "D670AF91-8608-49FD-862E-78E1741BE7E3",
        fields: &[
            (F::Slot(11), I::Bool(1)),
            (F::Slot(18), I::U32(2)),
            (F::Slot(26), I::Bool(1)),
        ],
    },
    TypeDefaults {
        id: "D7BC02D0-BCF2-4721-9729-0D93C46F3238",
        fields: &[(F::Slot(8), I::U32(1)), (F::Slot(9), I::U32(1))],
    },
    TypeDefaults {
        id: "D82E012F-6DDD-4AED-BDE1-C0F7F9100B9B",
        fields: &[(F::Slot(0), I::U64(18446744073709551615))],
    },
    TypeDefaults {
        id: "D869265F-F339-4751-A066-91D30F81FF08",
        fields: &[(F::Slot(3), I::Bool(1)), (F::Slot(4), I::Bool(1))],
    },
    TypeDefaults {
        id: "DC1DCDCF-6B9F-420E-89D0-8C1220CEA63F",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::Wide("")),
                (F::Slot(1), I::Wide("")),
                (F::Slot(2), I::Wide("")),
                (F::Slot(3), I::I32(0)),
                (F::Slot(4), I::I32(0)),
            ]),
        )],
    },
    TypeDefaults {
        id: "DCA267ED-D615-4934-B64F-AD805E8003E2",
        fields: &[
            (
                F::Slot(3),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(4),
                I::Object(&[
                    (F::Name("x"), I::F64(138538465170688)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "DD405BC2-D673-44F0-8833-5CB2A1C186C7",
        fields: &[
            (F::Slot(14), I::U32(1)),
            (F::Slot(17), I::U32(1)),
            (F::Slot(24), I::U32(2)),
        ],
    },
    TypeDefaults {
        id: "DDCE483B-49E7-4AA6-8011-7C571DA80B3B",
        fields: &[
            (
                F::Slot(7),
                I::Object(&[
                    (F::Slot(0), I::U32(0)),
                    (F::Slot(1), I::U32(0)),
                    (F::Slot(3), I::F64(0)),
                    (F::Slot(4), I::F64(4607182418800017408)),
                    (F::Slot(5), I::F64(0)),
                    (F::Slot(6), I::F64(4607182418800017408)),
                ]),
            ),
            (
                F::Slot(8),
                I::Object(&[
                    (F::Slot(0), I::U32(0)),
                    (F::Slot(1), I::U32(0)),
                    (F::Slot(3), I::F64(0)),
                    (F::Slot(4), I::F64(4607182418800017408)),
                    (F::Slot(5), I::F64(0)),
                    (F::Slot(6), I::F64(4607182418800017408)),
                ]),
            ),
            (F::Slot(9), I::F64(4607182418800017408)),
            (F::Slot(10), I::F64(4607182418800017408)),
            (
                F::Slot(11),
                I::Object(&[
                    (F::Slot(0), I::U32(0)),
                    (F::Slot(1), I::U32(0)),
                    (F::Slot(3), I::F64(0)),
                    (F::Slot(4), I::F64(4607182418800017408)),
                    (F::Slot(5), I::F64(0)),
                    (F::Slot(6), I::F64(4607182418800017408)),
                ]),
            ),
            (
                F::Slot(13),
                I::Object(&[
                    (F::Slot(0), I::U32(0)),
                    (F::Slot(1), I::U32(0)),
                    (F::Slot(3), I::F64(0)),
                    (F::Slot(4), I::F64(4607182418800017408)),
                    (F::Slot(5), I::F64(0)),
                    (F::Slot(6), I::F64(4607182418800017408)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "E03784ED-5E19-4E14-B9F2-3B07017018CD",
        fields: &[
            (F::Slot(9), I::Bool(1)),
            (F::Slot(7), I::F32(1065353216)),
            (F::Slot(10), I::U64(300)),
        ],
    },
    TypeDefaults {
        id: "E1874AFF-8E49-4120-8165-DDEA69DB523B",
        fields: &[(
            F::Slot(9),
            I::Object(&[
                (F::Name("red"), I::F32(0)),
                (F::Name("green"), I::F32(0)),
                (F::Name("blue"), I::F32(0)),
                (F::Name("alpha"), I::F32(1065353216)),
            ]),
        )],
    },
    TypeDefaults {
        id: "E1B645E1-E84F-4785-A2B0-414759D8768F",
        fields: &[(F::Slot(7), I::I32(779776))],
    },
    TypeDefaults {
        id: "E2670B5A-C8DE-4ABA-94AA-11DA5127A65E",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(1),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "E2D2ABCE-EAFA-4418-AE73-24AFEF755606",
        fields: &[
            (
                F::Slot(9),
                I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
            ),
            (
                F::Slot(4),
                I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
            ),
        ],
    },
    TypeDefaults {
        id: "E3849A15-2FC6-42A0-AF3A-2F1D7273B406",
        fields: &[(F::Slot(9), I::U32(1))],
    },
    TypeDefaults {
        id: "E4970F1B-7F46-43A4-AC98-4C5F20295309",
        fields: &[(F::Slot(7), I::U32(1))],
    },
    TypeDefaults {
        id: "E75C74EA-DD4C-47E1-8EFB-4AA4F8A7D51A",
        fields: &[
            (F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (F::Slot(4), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "E9F2168E-EB4D-4547-9B47-449B294FA81C",
        fields: &[
            (F::Slot(0), I::F32(1065353216)),
            (F::Name("alpha"), I::F32(1065353216)),
        ],
    },
    TypeDefaults {
        id: "EA0E146E-3126-42F0-9280-0DE74AB17D78",
        fields: &[(F::Slot(11), I::I32(-1))],
    },
    TypeDefaults {
        id: "EA46307F-1FD6-4B11-9C97-353B74F5E413",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[
                    (F::Name("red"), I::F32(0)),
                    (F::Name("green"), I::F32(0)),
                    (F::Name("blue"), I::F32(0)),
                    (F::Name("alpha"), I::F32(1065353216)),
                ]),
            ),
            (F::Slot(5), I::F32(1065353216)),
        ],
    },
    TypeDefaults {
        id: "EA90DA22-556C-4C61-89BB-20C2681B7A9D",
        fields: &[(F::Slot(13), I::F32(1065353216))],
    },
    TypeDefaults {
        id: "EAF14CD0-75FD-4770-9C01-ABF1A66C2BCA",
        fields: &[(
            F::Slot(9),
            I::Object(&[
                (F::Name("red"), I::F32(3212836864)),
                (F::Name("green"), I::F32(3212836864)),
                (F::Name("blue"), I::F32(3212836864)),
                (F::Name("alpha"), I::F32(3212836864)),
            ]),
        )],
    },
    TypeDefaults {
        id: "EBE2F056-3CB7-4CA6-9BA9-3F3A8701EE36",
        fields: &[(
            F::Slot(17),
            I::Object(&[(
                F::Name("point"),
                I::Record(&[I::F64(138538465165824), I::F64(0)]),
            )]),
        )],
    },
    TypeDefaults {
        id: "ECE74E76-963C-4BF4-A70D-01F62AB233A8",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "EDFFD64E-2C03-4F11-A82F-BF3B733ED1BA",
        fields: &[(
            F::Slot(1),
            I::Object(&[(
                F::Name("point"),
                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
            )]),
        )],
    },
    TypeDefaults {
        id: "EE3C4345-0BA6-4874-A558-64272B8099FB",
        fields: &[(F::Slot(3), I::Bool(1)), (F::Slot(1), I::F32(1045220557))],
    },
    TypeDefaults {
        id: "F1451EC8-11A4-4952-84ED-5AB7C13E2E83",
        fields: &[
            (F::Slot(9), I::Bool(1)),
            (F::Slot(4), I::Bool(1)),
            (F::Slot(6), I::Bool(1)),
            (F::Slot(7), I::F64(4562254508917369340)),
        ],
    },
    TypeDefaults {
        id: "F24E01F9-953C-4842-A5AE-1C79217A7BE7",
        fields: &[(F::Slot(4), I::I32(1))],
    },
    TypeDefaults {
        id: "F2A7590D-6654-4674-B393-A2AEF4FEC48A",
        fields: &[
            (
                F::Slot(3),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
            (
                F::Slot(4),
                I::Object(&[
                    (F::Slot(0), I::F64(13830554455654793216)),
                    (F::Slot(1), I::F64(13830554455654793216)),
                    (F::Slot(2), I::F64(13830554455654793216)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "F4163A07-9E71-4C46-BD92-ACE5B5B40BED",
        fields: &[
            (F::Slot(13), I::U32(1)),
            (F::Slot(10), I::U32(1)),
            (F::Slot(1), I::Bool(1)),
            (F::Slot(2), I::U32(1)),
            (
                F::Slot(9),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
            (F::Slot(15), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "F753827C-8FFC-4557-9235-3F19E66D14AC",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "F757D611-217B-4B72-9C41-B617BDCE43DA",
        fields: &[(F::Slot(5), I::I32(1))],
    },
    TypeDefaults {
        id: "F7A3B2C1-8D4E-4F5A-9B6C-1E2D3F4A5B6C",
        fields: &[(F::Slot(0), I::Object(&[(F::Slot(5), I::U8(3))]))],
    },
    TypeDefaults {
        id: "F812D0D9-4DF7-481E-B26E-B8C052399820",
        fields: &[
            (F::Slot(7), I::F32(1077936128)),
            (F::Slot(8), I::F32(1086324736)),
        ],
    },
    TypeDefaults {
        id: "F982E0D8-49F5-4298-A88F-2A1E7A86CA65",
        fields: &[(F::Slot(7), I::Narrow(b"SimBonded"))],
    },
    TypeDefaults {
        id: "FA1F0081-C9A1-4E14-8F25-D12DD868ED90",
        fields: &[
            (F::Slot(7), I::I32(-1)),
            (F::Slot(14), I::Bool(1)),
            (F::Slot(6), I::Bool(1)),
            (F::Slot(13), I::F32(1065353216)),
        ],
    },
    TypeDefaults {
        id: "FA49B259-B758-4270-B57C-7E527B2E8DAC",
        fields: &[(
            F::Slot(5),
            I::Object(&[
                (F::Slot(0), I::Narrow(b"")),
                (F::Slot(1), I::Bool(0)),
                (F::Slot(2), I::Narrow(b"")),
                (F::Slot(6), I::Narrow(b"")),
                (F::Slot(5), I::Wide("")),
            ]),
        )],
    },
    TypeDefaults {
        id: "FCB17D75-8538-4E8E-BDBE-CB4FE2120DB7",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "FCBB1707-4450-46B3-9E65-0F61682EA8CA",
        fields: &[
            (F::Slot(8), I::Bool(1)),
            (F::Slot(19), I::U32(3)),
            (F::Slot(20), I::U32(3)),
        ],
    },
    TypeDefaults {
        id: "FCFA11CB-9D87-41D6-9FD8-92E23427386D",
        fields: &[(F::Name("matrix"), I::Flag(1))],
    },
    TypeDefaults {
        id: "d2c6c8c8-34bc-523b-8455-df66128fa4e5",
        fields: &[(F::Slot(9), I::Bool(1))],
    },
    TypeDefaults {
        id: "d9554b4f-2333-42c2-9495-2148d96f7437",
        fields: &[
            (
                F::Slot(1),
                I::Object(&[
                    (F::Name("red"), I::F32(1060320051)),
                    (F::Name("green"), I::F32(1060320051)),
                    (F::Name("blue"), I::F32(1060320051)),
                    (F::Name("alpha"), I::F32(1065353216)),
                ]),
            ),
            (F::Slot(5), I::F32(1148846080)),
            (F::Slot(29), I::I32(2)),
            (
                F::Slot(26),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(6), I::F32(1092119167)),
            (F::Slot(7), I::F32(1065353216)),
            (F::Slot(4), I::Bool(1)),
            (F::Slot(9), I::F64(138538465167616)),
            (
                F::Slot(11),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(4639481672377565184), I::F64(0)]),
                )]),
            ),
            (F::Slot(12), I::F32(1036831949)),
        ],
    },
];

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
        id: "021828C6-83DD-43E8-AEE8-36F122DA3C6E",
        fields: &[(F::Slot(0), I::Bool(1))],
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
        id: "046C5B1E-B869-4A94-945A-55BCCE5554FC",
        fields: &[(
            F::Slot(1),
            I::Object(&[
                (F::Slot(12), I::Wide("")),
                (F::Slot(13), I::Wide("")),
                (F::Slot(2), I::Wide("")),
                (F::Slot(10), I::Wide("")),
            ]),
        )],
    },
    TypeDefaults {
        id: "046D6232-EDAB-414D-9CB0-A2E3F115AE1C",
        fields: &[(F::Slot(6), I::Bool(1))],
    },
    TypeDefaults {
        id: "04A353F2-AA37-4163-9D4D-A07A7AA9AFA5",
        fields: &[
            (F::Slot(0), I::U32(6)),
            (F::Slot(5), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "04CA8901-C8D5-48C4-BA69-2379ED42810F",
        fields: &[(F::Slot(1), I::U32(2))],
    },
    TypeDefaults {
        id: "04DBD77C-C53C-4040-BAE9-A5B5D4957306",
        fields: &[(
            F::Slot(0),
            I::Object(&[(
                F::Name("point"),
                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
            )]),
        )],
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
        id: "06251EFA-909F-4ED5-9C64-A70433810941",
        fields: &[(
            F::Slot(0),
            I::Object(&[(F::Base, I::Object(&[(F::Slot(0), I::Bool(0))]))]),
        )],
    },
    TypeDefaults {
        id: "070BA35C-A022-4B2C-B44E-DC5CCA3D26AA",
        fields: &[(F::Slot(2), I::U32(8))],
    },
    TypeDefaults {
        id: "072BE777-CFC4-4C48-8D91-74196C5C7001",
        fields: &[(F::Slot(10), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "074F9459-89C2-4B7D-8AB4-DCE67AE944FE",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "0981D5D4-9A38-494B-A1FC-AA1638690AC1",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::Bool(1)),
                (F::Slot(1), I::Bool(0)),
                (F::Slot(2), I::I32(0)),
                (F::Slot(3), I::I32(0)),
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
                (F::Slot(6), I::U32(0)),
                (
                    F::Slot(7),
                    I::Object(&[
                        (F::Name("x"), I::F64(0)),
                        (F::Name("y"), I::F64(0)),
                        (F::Name("z"), I::F64(0)),
                    ]),
                ),
                (F::Slot(8), I::I32(0)),
                (F::Slot(9), I::U32(0)),
                (
                    F::Slot(10),
                    I::Object(&[
                        (F::Name("x"), I::F64(0)),
                        (F::Name("y"), I::F64(0)),
                        (F::Name("z"), I::F64(0)),
                    ]),
                ),
            ]),
        )],
    },
    TypeDefaults {
        id: "0A6C6A4F-997A-49C3-A327-229FD4318E74",
        fields: &[(F::Slot(2), I::U32(1))],
    },
    TypeDefaults {
        id: "0A74598A-650C-4C66-8AF5-7383F8EB9DB1",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "0AFB7195-0FE8-413E-AE62-41DF233A1FB6",
        fields: &[
            (
                F::Slot(1),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(3),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(5),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "0C14F44F-C8F8-4DBB-A1B7-1E69E3E8A669",
        fields: &[
            (F::Slot(4), I::Bool(1)),
            (F::Slot(8), I::I32(64)),
            (F::Slot(9), I::I32(64)),
        ],
    },
    TypeDefaults {
        id: "0CD6B019-DC78-483E-A71C-7710939E51CC",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "0D0621DB-C4FD-4080-9166-F9BDDBF4F6CD",
        fields: &[(
            F::Slot(1),
            I::Object(&[
                (F::Slot(0), I::F64(13830554455654793216)),
                (F::Slot(1), I::F64(13830554455654793216)),
                (F::Slot(2), I::F64(13830554455654793216)),
            ]),
        )],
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
        id: "0DF2B100-B980-4367-8209-9F4A4CC69555",
        fields: &[
            (F::Slot(0), I::U32(1)),
            (F::Slot(3), I::F32(1148846080)),
            (F::Slot(4), I::F32(1092616192)),
            (F::Slot(5), I::F32(1120403456)),
        ],
    },
    TypeDefaults {
        id: "0E18EEF2-0D6F-480C-997E-5EBC7369AE5F",
        fields: &[(
            F::Slot(0),
            I::Object(&[(
                F::Name("point"),
                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
            )]),
        )],
    },
    TypeDefaults {
        id: "0F38E3C4-2E39-470B-A4FD-D3187224FB9F",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "0F46DA9D-49E4-4527-8F6D-AC39152946D1",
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
        id: "0FAF9824-8ECA-45ED-B199-589022ED5F6D",
        fields: &[
            (F::Slot(8), I::U32(1)),
            (F::Slot(6), I::U32(1)),
            (F::Slot(1), I::U32(1)),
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
        id: "10466D69-4C3A-4B12-ADE7-AE5B58772F42",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "10506394-5BEB-4090-9B33-CF4AC5EBF26D",
        fields: &[(
            F::Slot(0),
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
        id: "111a78c2-801b-4d1d-b92d-05e2b34d991f",
        fields: &[(F::Slot(0), I::F64(4602678819172646912))],
    },
    TypeDefaults {
        id: "112BFF0D-C817-4802-B534-9674B42695F2",
        fields: &[
            (F::Slot(2), I::U32(1)),
            (F::Slot(3), I::I32(5)),
            (F::Slot(4), I::F64(4607182418800017408)),
            (F::Slot(5), I::I32(1)),
        ],
    },
    TypeDefaults {
        id: "11B79F4A-4481-424B-B92F-04FF89CC7DBB",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "12FE0F97-67B9-4081-9397-1AC06CA463AB",
        fields: &[(
            F::Slot(0),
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
        id: "13397077-B4AF-4A45-ACDB-F1EB5EFC4111",
        fields: &[
            (F::Slot(0), I::F64(13830554455654793216)),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "13BE0EF0-467B-4F5A-BFFB-E0976171B678",
        fields: &[
            (F::Slot(0), I::U32(6)),
            (F::Slot(6), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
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
        id: "155685E8-D562-4A1A-9302-A80F34CEC3C3",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "15F1CA13-4A07-4CB0-B9D3-D869F49B7B13",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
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
        id: "1787C882-91E2-4363-9C18-80C98EBE4C77",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "186BF8F2-5FE5-45A4-A7DB-B4B85F3C5F2B",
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
            (F::Slot(3), I::Bool(1)),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Name("red"), I::F32(0)),
                    (F::Name("green"), I::F32(0)),
                    (F::Name("blue"), I::F32(0)),
                    (F::Name("alpha"), I::F32(1065353216)),
                ]),
            ),
            (F::Slot(2), I::F32(1065353216)),
            (F::Slot(4), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "19031004-3AB6-4D13-ABBF-C51EE214688D",
        fields: &[
            (F::Slot(1), I::F64(13845191154443747328)),
            (F::Slot(2), I::F64(4621819117588971520)),
        ],
    },
    TypeDefaults {
        id: "19145037-321E-4726-9066-A3AC06900DD0",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "195bd3c1-a681-4039-a758-8d7b53b727c3",
        fields: &[(F::Slot(0), I::U32(1)), (F::Slot(4), I::F32(1075838976))],
    },
    TypeDefaults {
        id: "199B8352-4C51-4cb3-9756-26722AE44E76",
        fields: &[(
            F::Slot(0),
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
        id: "19EC1235-3078-422F-ACE4-2123C5EEA6F6",
        fields: &[
            (F::Slot(0), I::F64(13830554455654793216)),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(2),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(3), I::F64(13830554455654793216)),
        ],
    },
    TypeDefaults {
        id: "1B5E90F7-9A8F-426E-ABB1-56242B1B4E02",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "1C037A07-4A15-43F6-ABFC-BBF61B9038D4",
        fields: &[(F::Slot(16), I::Bool(1)), (F::Slot(17), I::Bool(1))],
    },
    TypeDefaults {
        id: "1C216640-303D-11E9-B56E-0800200C9A66",
        fields: &[(F::Slot(0), I::U32(1))],
    },
    TypeDefaults {
        id: "1CF7B9E3-5DB6-4F9D-A131-6DE7535BFF52",
        fields: &[(F::Slot(9), I::Bool(1))],
    },
    TypeDefaults {
        id: "1D7C5EEF-3212-495C-B1B3-B7C9D20BB502",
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
                F::Slot(2),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "1D914FE5-F642-4DFB-9AB7-737D2B2A65F8",
        fields: &[(F::Slot(8), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "1E5F6CE7-7544-4DE1-8C7B-6BACF6DC8E40",
        fields: &[(F::Slot(0), I::I32(-1)), (F::Slot(7), I::Bool(1))],
    },
    TypeDefaults {
        id: "1E650EA7-07C5-4111-B639-7DEE3A659799",
        fields: &[(F::Slot(0), I::Bool(1)), (F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "1eb4dc19-42bc-477b-960e-427089308f47",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "21086CE0-C398-4b1b-9CD6-86F092429833",
        fields: &[(
            F::Slot(1),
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
        id: "21B67709-045F-4903-B3FA-FD82E3DC3ADA",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "21DA6EEB-1E42-4B58-81E2-D3FEBABA11B2",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "22EA973E-6A33-41E8-82E3-E4DEFCEDFB5C",
        fields: &[
            (F::Slot(0), I::F64(4562240673859314058)),
            (F::Slot(1), I::Wide("Water")),
            (F::Slot(2), I::F64(4532038292485246298)),
        ],
    },
    TypeDefaults {
        id: "2329EEA0-6C6D-45A0-87CE-D04685E7249D",
        fields: &[(F::Slot(0), I::Bool(1)), (F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "23322BFF-0EC8-42F7-B97B-3900071AA3D4",
        fields: &[(F::Slot(2), I::F32(1065353216))],
    },
    TypeDefaults {
        id: "2343b7ab-a2e0-4c66-8b74-99a05e4c670b",
        fields: &[
            (
                F::Slot(2),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(0),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "23A7839E-65CC-4A9A-BBF0-152DB5F18474",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "23FD63FB-4EBE-4c85-A42B-5D9809AA3499",
        fields: &[
            (F::Slot(1), I::F64(13830554455654793216)),
            (F::Slot(2), I::F64(13830554455654793216)),
            (
                F::Slot(3),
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
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (F::Slot(27), I::U32(1)),
            (F::Slot(7), I::F64(13830554455654793216)),
            (F::Slot(8), I::F64(13830554455654793216)),
            (
                F::Slot(9),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(11),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(12),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(13),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(14),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (F::Slot(16), I::F64(13830554455654793216)),
            (
                F::Slot(31),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(19),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(20),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (F::Slot(21), I::F64(13830554455654793216)),
            (
                F::Slot(22),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(23),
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
        id: "25C0150F-1326-46F3-8F4F-BAA52D09251E",
        fields: &[(F::Slot(3), I::Bool(1))],
    },
    TypeDefaults {
        id: "262a47e4-6544-4ec3-873a-41b02097822e",
        fields: &[(F::Slot(3), I::F32(1157234688))],
    },
    TypeDefaults {
        id: "26CCD8D7-44DF-49EC-8C4C-767FC28EA343",
        fields: &[
            (
                F::Slot(3),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(138538465171456), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(4), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "2740F019-450E-4D0E-95B0-C54F8F9EB4EF",
        fields: &[(F::Slot(0), I::Bool(1))],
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
            (F::Slot(4), I::U32(4)),
            (F::Slot(6), I::Bool(1)),
            (F::Slot(13), I::U32(2)),
            (F::Slot(7), I::Bool(1)),
            (F::Slot(14), I::U32(2)),
            (F::Slot(15), I::U32(2)),
        ],
    },
    TypeDefaults {
        id: "29f107c1-ada2-4819-94c9-6ae1bb015249",
        fields: &[(F::Slot(0), I::Bool(1)), (F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "2A94257F-2020-4B19-9A68-103A2672F1B7",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "2B8ADE87-F749-46FD-B0A7-9D97384236BB",
        fields: &[(F::Slot(0), I::F32(1065353216))],
    },
    TypeDefaults {
        id: "2BFDF62B-EE3F-4779-A4BB-DF11F935691D",
        fields: &[(F::Slot(5), I::Bool(1))],
    },
    TypeDefaults {
        id: "2C2C3F09-7F6E-4BB5-9A25-B69E08DDAB89",
        fields: &[(F::Slot(1), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "2C94168E-CCB3-4ADA-960F-2AC08B08EB6D",
        fields: &[(F::Slot(4), I::U32(1)), (F::Slot(5), I::U32(1))],
    },
    TypeDefaults {
        id: "2C96069D-832B-4CB5-9361-D668FF9299BC",
        fields: &[
            (F::Slot(5), I::Bool(1)),
            (F::Slot(4), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "2D2DB1B2-0E86-4308-AAC9-C0C4F92BB5DC",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "2D767F78-22BF-4DE4-95B5-665CDCEC02C0",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "2D78195B-55B9-4317-A8C4-A62A79F1F25A",
        fields: &[(F::Slot(1), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "2DF7DA30-A4E4-4260-AFD1-D9C7154CB44B",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "2E3AC990-483D-4A55-8662-C064B976A957",
        fields: &[
            (
                F::Slot(7),
                I::Object(&[
                    (F::Slot(0), I::Object(&[(F::Slot(2), I::Bool(0))])),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Object(&[(F::Slot(5), I::U8(3))])),
                    (F::Slot(3), I::Object(&[(F::Slot(2), I::Bool(0))])),
                ]),
            ),
            (F::Slot(2), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "2F3200BA-FDFB-48C6-97D4-71A4A0D86190",
        fields: &[(F::Slot(3), I::U32(1))],
    },
    TypeDefaults {
        id: "30CFC86A-0E7D-4A66-A6DF-EADABB096D3A",
        fields: &[
            (
                F::Slot(1),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(8), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(7), I::Bool(0)),
                    (F::Slot(2), I::Bool(0)),
                    (F::Slot(3), I::F64(0)),
                    (
                        F::Slot(9),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (
                        F::Slot(4),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (F::Slot(6), I::U32(0)),
                    (F::Slot(5), I::F64(0)),
                ]),
            ),
            (
                F::Slot(3),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(8), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(7), I::Bool(0)),
                    (F::Slot(2), I::Bool(0)),
                    (F::Slot(3), I::F64(0)),
                    (
                        F::Slot(9),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (
                        F::Slot(4),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (F::Slot(6), I::U32(0)),
                    (F::Slot(5), I::F64(0)),
                ]),
            ),
            (
                F::Slot(5),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(8), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(7), I::Bool(0)),
                    (F::Slot(2), I::Bool(0)),
                    (F::Slot(3), I::F64(0)),
                    (
                        F::Slot(9),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (
                        F::Slot(4),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (F::Slot(6), I::U32(0)),
                    (F::Slot(5), I::F64(0)),
                ]),
            ),
            (
                F::Slot(7),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(8), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(7), I::Bool(0)),
                    (F::Slot(2), I::Bool(0)),
                    (F::Slot(3), I::F64(0)),
                    (
                        F::Slot(9),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (
                        F::Slot(4),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (F::Slot(6), I::U32(0)),
                    (F::Slot(5), I::F64(0)),
                ]),
            ),
            (
                F::Slot(13),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(8), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(7), I::Bool(0)),
                    (F::Slot(2), I::Bool(0)),
                    (F::Slot(3), I::F64(0)),
                    (
                        F::Slot(9),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (
                        F::Slot(4),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (F::Slot(6), I::U32(0)),
                    (F::Slot(5), I::F64(0)),
                ]),
            ),
            (
                F::Slot(16),
                I::Object(&[
                    (F::Slot(0), I::Bool(0)),
                    (F::Slot(8), I::Bool(0)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(7), I::Bool(0)),
                    (F::Slot(2), I::Bool(0)),
                    (F::Slot(3), I::F64(0)),
                    (
                        F::Slot(9),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (
                        F::Slot(4),
                        I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                    ),
                    (F::Slot(6), I::U32(0)),
                    (F::Slot(5), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "30F1F5BB-B667-41DD-8732-239C09B671D2",
        fields: &[(F::Slot(0), I::U32(3))],
    },
    TypeDefaults {
        id: "312A88A1-FAFE-40E8-9778-962FC7DC0ACC",
        fields: &[(F::Slot(2), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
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
        id: "31EFC165-2BA0-4C3B-8A32-7E3A9AD27B5A",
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
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (F::Slot(2), I::U32(1)),
        ],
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
        id: "35B45379-3752-4E2F-A135-3231FA3D05BF",
        fields: &[
            (F::Slot(0), I::Bool(1)),
            (F::Slot(1), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "3673D64D-BBC8-4D1E-9C9F-C9B0BC0F55BF",
        fields: &[(
            F::Slot(1),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "369DDC0A-731F-4096-83AA-F8E9E2E129EC",
        fields: &[
            (F::Slot(1), I::F64(4609749470587618591)),
            (F::Slot(28), I::I32(3000)),
            (F::Slot(24), I::Bool(1)),
            (F::Slot(25), I::Bool(1)),
            (F::Slot(26), I::Bool(1)),
            (F::Slot(27), I::Bool(1)),
            (F::Slot(5), I::U32(1)),
            (F::Slot(19), I::U32(2)),
        ],
    },
    TypeDefaults {
        id: "37AD519C-AFB3-4CE2-9E6D-E3269FC6CDB9",
        fields: &[(F::Slot(3), I::U32(4294967295)), (F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "38D74556-DA7E-42AE-A470-499E8CAFA764",
        fields: &[(
            F::Slot(2),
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
        id: "3978701C-58EC-401A-8D24-A6FF4103DC24",
        fields: &[(F::Slot(1), I::Bool(1)), (F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "3A218162-55F3-492E-93A4-390F8A56FBEA",
        fields: &[
            (F::Slot(0), I::U32(4294967295)),
            (F::Slot(3), I::U32(2)),
            (F::Slot(4), I::U32(2)),
        ],
    },
    TypeDefaults {
        id: "3A8E00DC-E342-4C03-8521-846BD9F7513E",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "3ADC8F37-EE17-4A94-AFC6-36188081F201",
        fields: &[(F::Slot(3), I::Bool(1))],
    },
    TypeDefaults {
        id: "3B6814F4-D87B-46BD-AD9D-0BE07880F7BB",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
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
        id: "3BB90B6F-1D5F-4A54-A6CA-796159DE883B",
        fields: &[(F::Slot(1), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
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
        id: "3CE194E6-A591-44AB-9AF1-C695B3DCF486",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "3DD1E075-79DE-4C3B-AA1B-5258F47EDC59",
        fields: &[
            (F::Slot(0), I::Bool(1)),
            (F::Slot(1), I::Bool(1)),
            (F::Slot(2), I::Bool(1)),
            (
                F::Slot(3),
                I::Object(&[
                    (F::Name("x"), I::F64(4591870180066957722)),
                    (F::Name("y"), I::F64(4591870180066957722)),
                    (F::Name("z"), I::F64(4591870180066957722)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "3E233F81-456C-48DA-8B4C-380E999551B9",
        fields: &[(F::Slot(1), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "3E6B4053-651B-487C-8F56-885FAE5B75A6",
        fields: &[(F::Slot(0), I::U32(1))],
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
        id: "3FC8D001-4D0F-4A50-BB17-2CF3772B1DDA",
        fields: &[(F::Slot(0), I::Bool(1))],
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
        fields: &[
            (F::Slot(7), I::Bool(1)),
            (
                F::Slot(2),
                I::Object(&[
                    (F::Name("x"), I::F64(138538465167872)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(5),
                I::Object(&[
                    (F::Name("x"), I::F64(138538465167360)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "4132DC8E-6056-4FE7-AE03-D980638531FF",
        fields: &[(F::Slot(3), I::Narrow(b"SimBonded"))],
    },
    TypeDefaults {
        id: "413B01D5-8425-47E7-AB4E-947799E9AD17",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "419CFBCC-96E0-4283-A538-0439A4D76C8F",
        fields: &[(F::Slot(0), I::F64(13830554455654793216))],
    },
    TypeDefaults {
        id: "41A21DA1-0F3A-40D6-94E0-7790DD6354FE",
        fields: &[(F::Slot(0), I::Narrow(b"SimBonded"))],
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
        id: "428956BD-1956-4BAF-A4F8-D01D0C465FF1",
        fields: &[
            (F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (F::Slot(3), I::Uuid("00000000-0000-0000-0000-000000000000")),
        ],
    },
    TypeDefaults {
        id: "44A64366-4BD3-4B24-881A-F94C206E8F2D",
        fields: &[
            (F::Slot(6), I::U64(18446744073709551615)),
            (F::Slot(19), I::Bool(1)),
            (F::Slot(20), I::Bool(1)),
            (F::Slot(2), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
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
        id: "451E8658-9C8E-442D-BE92-A019B0F7AAF7",
        fields: &[(
            F::Slot(0),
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
        id: "455A5D29-4748-424C-896E-65F49BEE1F85",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "45B3FDEA-5EBA-4B33-ADF8-47041CAC3602",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "45F35437-9F70-49FD-86CF-0C73187EC9DA",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "4A557CE2-375C-4F69-AA76-2403109F1493",
        fields: &[(F::Slot(0), I::Bool(1)), (F::Slot(8), I::I32(-1))],
    },
    TypeDefaults {
        id: "4ABFFBB1-67E8-4356-9BA1-3BF4C4AFD497",
        fields: &[(F::Slot(0), I::U8(1)), (F::Slot(1), I::U64(32))],
    },
    TypeDefaults {
        id: "4AEDEE5D-22AA-41CA-8FA0-7180A761E31B",
        fields: &[(
            F::Slot(5),
            I::Object(&[
                (F::Slot(0), I::Bool(0)),
                (F::Slot(8), I::Bool(0)),
                (F::Slot(1), I::Bool(0)),
                (F::Slot(7), I::Bool(0)),
                (F::Slot(2), I::Bool(0)),
                (F::Slot(3), I::F64(0)),
                (
                    F::Slot(9),
                    I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                ),
                (
                    F::Slot(4),
                    I::Object(&[(F::Slot(0), I::Narrow(b"")), (F::Slot(1), I::Narrow(b""))]),
                ),
                (F::Slot(6), I::U32(0)),
                (F::Slot(5), I::F64(0)),
            ]),
        )],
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
        id: "4B9FCE03-F222-4702-98BA-567A3D74FD8C",
        fields: &[(F::Slot(3), I::Bool(1))],
    },
    TypeDefaults {
        id: "4C4DFDE7-39B0-4A3A-BFBA-6CF7D1555AC4",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "4C687846-AC85-4C6F-BA18-0CF629FEA74C",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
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
        id: "4C6C7AA7-1FFC-424A-A2E1-E8AE69AF7BE4",
        fields: &[(F::Slot(2), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "4C835764-5BAB-4421-B5D2-06015BEF6EB2",
        fields: &[(F::Slot(5), I::U8(3))],
    },
    TypeDefaults {
        id: "4E2EA301-63BF-4E83-AE7B-A097F147FFA6",
        fields: &[
            (F::Slot(4), I::Bool(1)),
            (F::Slot(3), I::Bool(1)),
            (F::Slot(0), I::I32(64)),
        ],
    },
    TypeDefaults {
        id: "4EDD0C5F-0879-48FA-9022-45880A02FCC5",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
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
        id: "5045D5B7-C296-46B3-AE71-3F4FCF673505",
        fields: &[
            (
                F::Slot(2),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(3),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "506564CA-C02F-4874-919A-9C5F8DC493D0",
        fields: &[(F::Slot(1), I::U32(1))],
    },
    TypeDefaults {
        id: "508CD3DA-48EF-47B5-93FC-3958BD60F195",
        fields: &[(F::Slot(5), I::U32(4294967295))],
    },
    TypeDefaults {
        id: "51AB43C6-836A-4F08-AD74-5F6418EEF21B",
        fields: &[
            (
                F::Slot(2),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(6),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "51c71553-f439-43ab-aef9-e9cadf7e295f",
        fields: &[(F::Slot(0), I::I32(100))],
    },
    TypeDefaults {
        id: "52745411-EEDB-4046-B984-EF34B8A9D4DF",
        fields: &[
            (F::Slot(1), I::Bool(1)),
            (F::Slot(8), I::U32(2)),
            (F::Slot(15), I::Bool(1)),
        ],
    },
    TypeDefaults {
        id: "5275CBA4-3D7D-40DC-A651-1DFF3FC8AFBF",
        fields: &[(F::Slot(1), I::Bool(1)), (F::Slot(3), I::Bool(1))],
    },
    TypeDefaults {
        id: "5326F5F0-9C10-4DEC-A017-52D0D8D04D63",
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
        id: "54F9ACE8-B5B8-4A6E-B582-64F629511DE4",
        fields: &[
            (F::Slot(3), I::Bool(1)),
            (F::Slot(4), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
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
        id: "574F04BD-CA44-441A-BF99-054C6D199CE2",
        fields: &[(F::Slot(0), I::I32(-1))],
    },
    TypeDefaults {
        id: "57C878F6-991F-46F2-9710-0ADCEEF2F467",
        fields: &[(
            F::Slot(5),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "5823ABE0-009D-45B5-8BB8-76A80C8F1F69",
        fields: &[(F::Slot(8), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "58636A13-3624-472F-96D7-5373C1473F6F",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "58C6C42F-57EB-4886-9D56-560FB22778C5",
        fields: &[(
            F::Slot(0),
            I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
        )],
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
        fields: &[
            (F::Slot(2), I::Bool(1)),
            (F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "5A2051D1-8B9A-466E-9E0E-56B38BCB566D",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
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
        id: "5B9F9417-CD9B-4A1B-B1E0-5412969A3A64",
        fields: &[(
            F::Slot(1),
            I::Object(&[
                (F::Slot(0), I::F64(13830554455654793216)),
                (F::Slot(1), I::F64(13830554455654793216)),
                (F::Slot(2), I::F64(13830554455654793216)),
            ]),
        )],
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
        id: "5D6DF26D-6FD1-409A-A6EF-2A27D7570489",
        fields: &[(F::Slot(1), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "5E0EFC66-813E-43D8-9897-BEF3045EC933",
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
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(11), I::Bool(1)),
            (F::Slot(9), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
            (F::Slot(7), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "5E8AB85B-79EB-4060-AA81-4C9B3F9A59DF",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[
                    (F::Slot(0), I::Narrow(b"")),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Narrow(b"")),
                    (F::Slot(6), I::Narrow(b"")),
                    (F::Slot(5), I::Wide("")),
                ]),
            ),
            (
                F::Slot(2),
                I::Object(&[
                    (F::Slot(0), I::Narrow(b"")),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::Narrow(b"")),
                    (F::Slot(6), I::Narrow(b"")),
                    (F::Slot(5), I::Wide("")),
                ]),
            ),
            (F::Slot(6), I::F32(8388608)),
            (F::Slot(7), I::F32(2139095039)),
            (F::Slot(8), I::F32(925353388)),
        ],
    },
    TypeDefaults {
        id: "5F21AFFB-7FC1-4592-9E7D-34C5A98AC586",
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
        id: "5F40832C-61AA-4A05-95B1-EFA0BA483138",
        fields: &[(F::Slot(3), I::Bool(1)), (F::Slot(0), I::U32(5))],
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
        id: "60F93DE2-6329-4598-A6AF-096AC63E627C",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "6280B821-3977-489B-9E4C-A759753C77B2",
        fields: &[(F::Slot(0), I::U32(1))],
    },
    TypeDefaults {
        id: "62B85DC3-27B5-47BA-9F13-B2527B72EE49",
        fields: &[(F::Slot(3), I::I32(-1))],
    },
    TypeDefaults {
        id: "63C24CD5-4EEE-43AD-B9F0-842A567B8C84",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
            (
                F::Slot(1),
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
                I::Object(&[
                    (
                        F::Slot(0),
                        I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
                    ),
                    (
                        F::Slot(1),
                        I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
                    ),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "65EDA218-240C-4071-8222-82A9BD6DC9CC",
        fields: &[(F::Slot(1), I::U32(2)), (F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "66883495-68F8-4807-90E3-A5584496B57E",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "67F4EECB-EB2C-48E6-8A25-1751E9924EAE",
        fields: &[(F::Slot(0), I::U32(4294967295)), (F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "683E4EA9-795F-4CAE-88B2-96319A4E78D2",
        fields: &[
            (F::Slot(0), I::U32(1)),
            (F::Slot(3), I::Bool(1)),
            (F::Slot(4), I::I32(50)),
        ],
    },
    TypeDefaults {
        id: "68A8DFDF-D683-4D84-9320-E4E5D0ADB11E",
        fields: &[(F::Slot(7), I::Bool(1)), (F::Slot(10), I::U32(1))],
    },
    TypeDefaults {
        id: "68B830F2-3215-4464-BBA2-82E5A02BE0FC",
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
        ],
    },
    TypeDefaults {
        id: "69EE2FA7-BCC7-449E-9CA9-976CEFDFED44",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
            (
                F::Slot(1),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(5),
                I::Object(&[
                    (F::Slot(0), I::F64(13830554455654793216)),
                    (F::Slot(1), I::F64(13830554455654793216)),
                    (F::Slot(2), I::F64(13830554455654793216)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "6AA4C36C-52A2-48D2-A062-69FE123B84D1",
        fields: &[
            (F::Slot(0), I::Bool(1)),
            (F::Slot(1), I::U32(6)),
            (F::Slot(7), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "6AE9DE8C-A6F6-40CB-B13D-4091AEA4968D",
        fields: &[(F::Slot(0), I::Bool(1))],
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
        id: "6D029C3E-BAD8-4DAF-A7A3-7CEC6D1F9A52",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::F64(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(10), I::Bool(0)),
                (F::Slot(2), I::Bool(0)),
                (F::Slot(9), I::U32(0)),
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
                (F::Slot(8), I::F64(0)),
                (
                    F::Base,
                    I::Object(&[
                        (F::Slot(5), I::Bool(0)),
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
                        (F::Slot(4), I::Wide("")),
                        (F::Slot(2), I::Wide("")),
                        (
                            F::Slot(3),
                            I::Object(&[(
                                F::Name("point"),
                                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                            )]),
                        ),
                    ]),
                ),
            ]),
        )],
    },
    TypeDefaults {
        id: "6DE3A58E-ABAB-470A-AA2B-4220672352CD",
        fields: &[(
            F::Slot(3),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "6DF166E7-443B-4C9F-A71C-D651DA452C7C",
        fields: &[(F::Slot(10), I::Bool(1)), (F::Slot(2), I::U8(1))],
    },
    TypeDefaults {
        id: "6EEAFDE5-59C4-424D-8EBE-77CDBC562017",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::F64(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(10), I::Bool(0)),
                (F::Slot(2), I::Bool(0)),
                (F::Slot(9), I::U32(0)),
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
                (F::Slot(8), I::F64(0)),
                (
                    F::Base,
                    I::Object(&[
                        (F::Slot(5), I::Bool(0)),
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
                        (F::Slot(4), I::Wide("")),
                        (F::Slot(2), I::Wide("")),
                        (
                            F::Slot(3),
                            I::Object(&[(
                                F::Name("point"),
                                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                            )]),
                        ),
                    ]),
                ),
            ]),
        )],
    },
    TypeDefaults {
        id: "6EECAFC2-8DE7-4DCD-88FB-BEBED6D4C9A7",
        fields: &[
            (
                F::Slot(0),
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
                F::Slot(1),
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
        id: "6FA5E7BB-CB51-45B3-BB26-A604E5BF7851",
        fields: &[(F::Slot(3), I::U32(1))],
    },
    TypeDefaults {
        id: "70DE7AE2-52B3-4531-85C7-970D9ED094DF",
        fields: &[(F::Slot(1), I::U32(2))],
    },
    TypeDefaults {
        id: "70ED35CF-A0AE-4CB1-827D-16C7C6612CC5",
        fields: &[(F::Slot(0), I::Bool(1))],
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
        id: "736DEAAF-2425-405E-B871-003AAB726295",
        fields: &[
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
        id: "73C51502-8B2B-434F-9A3E-22868D3F6AB8",
        fields: &[(F::Slot(0), I::F32(1065353216))],
    },
    TypeDefaults {
        id: "753A7679-B560-4540-8D49-0FAD9FD3C56C",
        fields: &[(F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "7581DB7E-903E-4E6F-80B5-77E76F2F7147",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "75A978CA-446B-4E5E-93B5-168851677535",
        fields: &[(F::Slot(1), I::Uuid("00000000-0000-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "763804AF-F157-401D-AC11-0D8E61D77BA1",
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
        ],
    },
    TypeDefaults {
        id: "76BE44F9-5982-4643-8EF3-5D2D13C880A5",
        fields: &[(F::Slot(0), I::Bool(1))],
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
        id: "772DE81C-5009-4BB7-9D8C-54DBAF536216",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "78210959-6738-41D5-AB68-E1A957F5A65F",
        fields: &[(F::Slot(3), I::U32(2))],
    },
    TypeDefaults {
        id: "78250E4E-678F-493F-B65A-762DD4E659C3",
        fields: &[(F::Slot(1), I::I32(-1))],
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
        id: "78DAD1D9-9FFF-483A-8397-74EDA6FB75A8",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "7A424A2A-352D-4091-B1F7-247794F5F001",
        fields: &[(F::Slot(1), I::Uuid("00000000-0000-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "7A6A3D31-BE74-4E19-9115-20642944C2E4",
        fields: &[(F::Slot(0), I::U32(4294967295))],
    },
    TypeDefaults {
        id: "7A739D5C-84A2-4423-ADC4-B899D2BD8301",
        fields: &[(F::Slot(0), I::Bool(1))],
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
            (F::Slot(0), I::U32(4)),
            (F::Slot(30), I::U32(1)),
            (
                F::Slot(6),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (F::Slot(9), I::U32(1)),
            (F::Slot(12), I::U32(1)),
            (F::Slot(33), I::U32(2)),
        ],
    },
    TypeDefaults {
        id: "7B1FF776-428B-4AA4-8075-A68E2DBB07AC",
        fields: &[(F::Slot(0), I::Bool(1))],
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
            (F::Slot(3), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
            (
                F::Slot(10),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
            (F::Slot(8), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "7BB0372A-E0C8-47A1-AC0D-46FB3FD8E5DB",
        fields: &[(F::Slot(0), I::Bool(1))],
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
        id: "7C7952FE-25E2-40FE-A1CD-F191F08BD5B6",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "7CAA6A9D-984D-487B-8C3D-D45A2448431F",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000")),
                (F::Slot(3), I::Wide("")),
                (F::Slot(4), I::U32(1)),
                (F::Slot(2), I::U32(0)),
            ]),
        )],
    },
    TypeDefaults {
        id: "7CDD6F7A-13AB-4C28-826A-7CB18D24B4E5",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "7E84430B-74C7-4B67-92D0-4131A0B79109",
        fields: &[(F::Slot(0), I::Bool(1))],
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
            (
                F::Slot(19),
                I::Narrow(b"00000000-0000-0000-0000-000000000000"),
            ),
            (
                F::Slot(20),
                I::Narrow(b"00000000-0000-0000-0000-000000000000"),
            ),
            (
                F::Slot(21),
                I::Narrow(b"00000000-0000-0000-0000-000000000000"),
            ),
            (
                F::Slot(23),
                I::Narrow(b"00000000-0000-0000-0000-000000000000"),
            ),
            (
                F::Slot(24),
                I::Narrow(b"00000000-0000-0000-0000-000000000000"),
            ),
        ],
    },
    TypeDefaults {
        id: "7FF54887-77A2-4698-8C2A-95CB4EDEFC2D",
        fields: &[
            (F::Slot(14), I::F64(4607182418800017408)),
            (F::Slot(1), I::F64(4626322717216342016)),
            (F::Slot(2), I::Bool(1)),
            (F::Slot(3), I::Bool(1)),
            (F::Slot(4), I::Bool(1)),
            (F::Slot(5), I::Bool(1)),
            (
                F::Slot(8),
                I::Object(&[
                    (F::Name("x"), I::F64(4591870180066957722)),
                    (F::Name("y"), I::F64(4591870180066957722)),
                    (F::Name("z"), I::F64(4591870180066957722)),
                ]),
            ),
            (F::Slot(10), I::Bool(1)),
            (F::Slot(12), I::F64(4611686018427387904)),
            (F::Slot(17), I::F64(4627730092099895296)),
        ],
    },
    TypeDefaults {
        id: "803DEC43-AEA6-42CC-B8D0-F593B5124BDD",
        fields: &[(F::Slot(0), I::U32(5))],
    },
    TypeDefaults {
        id: "8136E679-95E1-43D6-9D37-78D0008A11AF",
        fields: &[
            (F::Slot(0), I::F64(13830554455654793216)),
            (F::Slot(3), I::F64(13830554455654793216)),
        ],
    },
    TypeDefaults {
        id: "817554D7-7308-4C48-A93C-CD86F8D38958",
        fields: &[(F::Slot(8), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "8175838C-645F-48DD-8F5E-4B59FC139279",
        fields: &[(F::Slot(1), I::F32(3212836864))],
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
        id: "82641E09-3D3E-4ED2-BF48-F96B3D4F223D",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "828DDA62-2750-447D-8728-06C9B7C2B117",
        fields: &[(F::Slot(1), I::Bool(1)), (F::Slot(4), I::Bool(1))],
    },
    TypeDefaults {
        id: "83F914B4-9E2C-4922-811F-764BDE1F67F9",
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
        id: "8424FCE8-7404-4D5B-A4A1-2CEF5C28CBE0",
        fields: &[(F::Slot(0), I::U32(16))],
    },
    TypeDefaults {
        id: "84773C90-72D3-4C7E-AC6A-F8A38F1D50C5",
        fields: &[(
            F::Slot(0),
            I::Object(&[(
                F::Name("point"),
                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
            )]),
        )],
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
        id: "865BA2D5-955A-41DC-9A50-B81951897C0C",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "86773490-37A9-48F9-BCF1-70D521A03F1D",
        fields: &[(
            F::Slot(0),
            I::Object(&[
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
                (F::Slot(7), I::Bool(0)),
                (F::Slot(5), I::F64(0)),
                (
                    F::Slot(2),
                    I::Object(&[(
                        F::Name("point"),
                        I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                    )]),
                ),
                (
                    F::Base,
                    I::Object(&[
                        (F::Slot(5), I::Bool(0)),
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
                        (F::Slot(4), I::Wide("")),
                        (F::Slot(2), I::Wide("")),
                        (
                            F::Slot(3),
                            I::Object(&[(
                                F::Name("point"),
                                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                            )]),
                        ),
                    ]),
                ),
            ]),
        )],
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
        id: "88126937-5E99-4515-AD41-F6BED2FCE809",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "88277bc9-c80c-4758-9ad4-de6ccbea220a",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "89BF85E4-8555-4C13-80CB-AD5909FC8C49",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "89FB64C8-E332-4EC4-8994-F4494B486865",
        fields: &[
            (F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (F::Slot(2), I::Uuid("00000000-0000-0000-0000-000000000000")),
        ],
    },
    TypeDefaults {
        id: "8A1E49EA-827D-4B69-A5A2-FED5F6DF8375",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "8A983D5E-AF2A-4146-B253-030E5B61735A",
        fields: &[(F::Slot(2), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "8ACBA2E5-5A4C-4438-8351-276DE96E6982",
        fields: &[(F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "8B37DD00-125C-483B-81B3-C6684E29F637",
        fields: &[
            (F::Slot(0), I::U32(4294967295)),
            (F::Slot(1), I::Uuid("00000000-0000-0000-0000-000000000000")),
        ],
    },
    TypeDefaults {
        id: "8B7BB987-E1A9-42D7-B48C-64E3F2D55A85",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "8BBF444F-83E5-4CF1-9BAF-84ED3D79D8A0",
        fields: &[
            (F::Slot(0), I::F64(4607182418800017408)),
            (F::Slot(1), I::F64(4607182418800017408)),
            (F::Slot(2), I::U32(1)),
            (F::Slot(3), I::F64(4607182418800017408)),
        ],
    },
    TypeDefaults {
        id: "8C188F11-5D1B-4E1C-8E87-AF7214CA3C83",
        fields: &[(
            F::Slot(1),
            I::Object(&[(F::Base, I::Object(&[(F::Slot(0), I::Bool(0))]))]),
        )],
    },
    TypeDefaults {
        id: "8C780195-72C0-4a56-A911-E43AB14357F2",
        fields: &[(
            F::Slot(0),
            I::Object(&[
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
                (F::Slot(7), I::Bool(0)),
                (F::Slot(5), I::F64(0)),
                (
                    F::Slot(2),
                    I::Object(&[(
                        F::Name("point"),
                        I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                    )]),
                ),
                (
                    F::Base,
                    I::Object(&[
                        (F::Slot(5), I::Bool(0)),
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
                        (F::Slot(4), I::Wide("")),
                        (F::Slot(2), I::Wide("")),
                        (
                            F::Slot(3),
                            I::Object(&[(
                                F::Name("point"),
                                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                            )]),
                        ),
                    ]),
                ),
            ]),
        )],
    },
    TypeDefaults {
        id: "8D398934-5EB0-461B-A8F1-BEC91F2BD020",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "8D424E29-DE23-4B1F-A3AD-84C52A497D1A",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
            (
                F::Slot(2),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
        ],
    },
    TypeDefaults {
        id: "8DA771B7-52ED-42FC-94E2-2353FE141373",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "8DBAF917-44EA-4D28-8410-201D9454C98B",
        fields: &[(F::Slot(2), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "8DCB2226-E686-4A88-96AA-FB80918D363B",
        fields: &[(F::Slot(0), I::I32(-1))],
    },
    TypeDefaults {
        id: "8E8AEA84-5B7F-4C41-A38C-4C28EC814291",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "8E9871E2-E8EE-48CF-B4EC-01D93F97A9FA",
        fields: &[(F::Slot(8), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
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
        id: "8EF12734-4D22-4F6A-8A80-1462E6B40A13",
        fields: &[
            (F::Slot(1), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (F::Slot(2), I::Uuid("00000000-0000-0000-0000-000000000000")),
        ],
    },
    TypeDefaults {
        id: "8F05428E-590E-4DE6-9CEF-B34EDA0D27B9",
        fields: &[(F::Slot(5), I::Bool(1))],
    },
    TypeDefaults {
        id: "8FF232B1-6D87-44AE-A9F6-3136E7C9AEE5",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "90BCFB77-565B-419B-9CB0-9EDB83F1A131",
        fields: &[
            (F::Slot(0), I::Bool(1)),
            (
                F::Slot(1),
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
            (F::Slot(3), I::F32(1065353216)),
            (F::Slot(6), I::Bool(1)),
            (
                F::Slot(7),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (F::Slot(8), I::F32(1065353216)),
        ],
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
        id: "9354D50B-5ADE-4C51-9827-B5DCFB1294D5",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::F64(4611686018427387904)),
                (F::Slot(1), I::F64(0)),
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
            ]),
        )],
    },
    TypeDefaults {
        id: "954DDE34-BA45-48FF-A812-31940F3D11E6",
        fields: &[
            (F::Slot(3), I::Bool(1)),
            (
                F::Slot(9),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
            (F::Slot(12), I::Bool(1)),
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
        id: "96E1B59A-1989-4493-AA92-67E6072135F6",
        fields: &[
            (F::Slot(0), I::Object(&[(F::Slot(2), I::Bool(0))])),
            (F::Slot(4), I::U32(4294967295)),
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
        id: "98AEDD39-A8A1-425A-96FF-EA7C5A026260",
        fields: &[(
            F::Slot(1),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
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
        id: "994C518A-A831-400A-B7C7-16DAC55F4F1C",
        fields: &[(
            F::Slot(0),
            I::Object(&[(
                F::Name("point"),
                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
            )]),
        )],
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
                F::Slot(2),
                I::Object(&[
                    (F::Slot(0), I::F32(0)),
                    (F::Slot(1), I::F32(0)),
                    (F::Slot(2), I::F32(0)),
                ]),
            ),
            (
                F::Slot(12),
                I::Object(&[
                    (F::Slot(0), I::F32(0)),
                    (F::Slot(1), I::F32(0)),
                    (F::Slot(2), I::F32(0)),
                ]),
            ),
            (F::Slot(3), I::Bool(1)),
            (F::Slot(11), I::F32(1065353216)),
            (
                F::Slot(6),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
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
        id: "9B3B97D8-0E0A-43E8-BAFA-34F3326F0B53",
        fields: &[(
            F::Slot(1),
            I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
        )],
    },
    TypeDefaults {
        id: "9EE3EF85-29A4-492C-AC86-1F10E75472E2",
        fields: &[
            (F::Slot(0), I::U32(1)),
            (F::Slot(1), I::F32(3221225472)),
            (F::Slot(2), I::F32(1073741824)),
            (F::Slot(6), I::F32(3204448256)),
            (F::Slot(7), I::F32(1056964608)),
            (F::Slot(10), I::Bool(1)),
        ],
    },
    TypeDefaults {
        id: "9F29B5E8-1621-4685-994A-A525C67C4A55",
        fields: &[
            (
                F::Slot(2),
                I::Object(&[
                    (F::Slot(1), I::F64(4602678819172646912)),
                    (
                        F::Slot(0),
                        I::Object(&[
                            (F::Slot(0), I::Bool(0)),
                            (F::Slot(1), I::Bool(0)),
                            (F::Slot(2), I::Bool(1)),
                        ]),
                    ),
                ]),
            ),
            (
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
            ),
            (
                F::Slot(4),
                I::Object(&[
                    (F::Slot(0), I::F64(4587706674637958101)),
                    (F::Slot(1), I::F64(4608533498688228557)),
                    (F::Slot(2), I::F64(4594572339843380019)),
                    (F::Slot(3), I::U32(1)),
                    (
                        F::Slot(5),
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
                            (
                                F::Slot(2),
                                I::Object(&[
                                    (F::Slot(0), I::Bool(0)),
                                    (F::Slot(1), I::Bool(0)),
                                    (F::Slot(2), I::Bool(0)),
                                ]),
                            ),
                        ]),
                    ),
                    (F::Slot(4), I::U32(1)),
                ]),
            ),
            (F::Slot(9), I::F64(4599075939470750515)),
            (F::Slot(10), I::F64(4605249457297304856)),
            (F::Slot(12), I::Bool(1)),
        ],
    },
    TypeDefaults {
        id: "9F460778-1329-4085-8861-585EF03C94C2",
        fields: &[(F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "9FF71F46-205F-484B-A2B5-A245D0D8FE33",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "A0310DF6-2F56-45D2-BE18-4D77BA817039",
        fields: &[
            (F::Slot(2), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
            (F::Slot(4), I::Bool(1)),
        ],
    },
    TypeDefaults {
        id: "A0A15D26-1F3B-4120-A3F1-9CDDA189AB74",
        fields: &[(F::Slot(6), I::Bool(1))],
    },
    TypeDefaults {
        id: "A0F322A0-3894-4D74-A656-333734AF0BDA",
        fields: &[(F::Slot(3), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "A1F7759C-4C5A-410B-ADC7-305AB1E0AF2E",
        fields: &[
            (F::Slot(1), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (F::Slot(2), I::Uuid("00000000-0000-0000-0000-000000000000")),
        ],
    },
    TypeDefaults {
        id: "A2052F46-21B4-4AAA-9AF1-C371F0AB6CAB",
        fields: &[
            (F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (F::Slot(2), I::I32(-1)),
            (F::Slot(11), I::I32(-1)),
        ],
    },
    TypeDefaults {
        id: "A2A12FA8-43BD-4034-8B24-25EB123E0E19",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "A39ADF27-F2E4-40C5-8417-F95C72E772FA",
        fields: &[(F::Slot(3), I::Narrow(b"SimBonded"))],
    },
    TypeDefaults {
        id: "A65601C9-F324-4275-AD1D-39FF5D4548D3",
        fields: &[(
            F::Slot(0),
            I::Object(&[(
                F::Slot(0),
                I::Object(&[
                    (F::Slot(12), I::Wide("")),
                    (F::Slot(13), I::Wide("")),
                    (F::Slot(2), I::Wide("")),
                    (F::Slot(10), I::Wide("")),
                ]),
            )]),
        )],
    },
    TypeDefaults {
        id: "A7B2C8D1-4E5F-4A9B-8C3D-2E1F0A9B7C6D",
        fields: &[
            (F::Slot(0), I::Bool(1)),
            (F::Slot(1), I::Bool(1)),
            (
                F::Slot(5),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "A8338A26-5436-433C-8BAC-C3CF024AD595",
        fields: &[(F::Slot(5), I::Bool(1))],
    },
    TypeDefaults {
        id: "A8635B5F-1E2C-45FD-8BA9-0173B0FEB75E",
        fields: &[(F::Slot(3), I::Bool(1)), (F::Slot(5), I::Bool(1))],
    },
    TypeDefaults {
        id: "A8D2B292-A0DA-40AB-97EF-A7C125B03D56",
        fields: &[(
            F::Slot(0),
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
        id: "A8D4060F-FDFA-4149-B877-5D651339221E",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[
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
                ]),
            ),
            (F::Slot(4), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
            (F::Slot(18), I::F32(1065353216)),
            (
                F::Slot(5),
                I::Object(&[
                    (F::Slot(0), I::U32(0)),
                    (F::Slot(1), I::U32(0)),
                    (F::Slot(5), I::U32(0)),
                ]),
            ),
            (
                F::Slot(6),
                I::Object(&[
                    (F::Slot(7), I::U32(0)),
                    (F::Slot(0), I::U32(0)),
                    (F::Slot(1), I::U32(0)),
                    (F::Slot(2), I::U32(0)),
                ]),
            ),
            (F::Slot(7), I::Object(&[(F::Slot(1), I::U32(0))])),
            (
                F::Slot(8),
                I::Object(&[
                    (F::Slot(12), I::Wide("")),
                    (F::Slot(13), I::Wide("")),
                    (F::Slot(2), I::Wide("")),
                    (F::Slot(10), I::Wide("")),
                ]),
            ),
            (
                F::Slot(11),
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
        id: "A917FE80-93D6-45AD-B741-93BB1ACA5E61",
        fields: &[(F::Slot(0), I::U32(4294967295))],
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
        id: "A9DB7E42-E095-4A66-BE81-7F36DA04028E",
        fields: &[(F::Slot(0), I::U32(1))],
    },
    TypeDefaults {
        id: "A9E23439-6F4F-4ED3-A610-319F0AFABEED",
        fields: &[(
            F::Slot(1),
            I::Object(&[
                (F::Slot(2), I::Bool(0)),
                (F::Slot(1), I::Bool(0)),
                (
                    F::Base,
                    I::Object(&[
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
                        (F::Slot(7), I::Bool(0)),
                        (F::Slot(5), I::F64(0)),
                        (
                            F::Slot(2),
                            I::Object(&[(
                                F::Name("point"),
                                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                            )]),
                        ),
                        (
                            F::Base,
                            I::Object(&[
                                (F::Slot(5), I::Bool(0)),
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
                                (F::Slot(4), I::Wide("")),
                                (F::Slot(2), I::Wide("")),
                                (
                                    F::Slot(3),
                                    I::Object(&[(
                                        F::Name("point"),
                                        I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                                    )]),
                                ),
                            ]),
                        ),
                    ]),
                ),
            ]),
        )],
    },
    TypeDefaults {
        id: "A9F5263F-28FF-4E11-B0EC-240975BD5B1A",
        fields: &[
            (F::Slot(0), I::Bool(1)),
            (
                F::Slot(6),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(138538465166336), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(9),
                I::Object(&[
                    (F::Name("x"), I::F64(138538465166592)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(10),
                I::Object(&[
                    (F::Name("x"), I::F64(9223510575319942656)),
                    (F::Name("y"), I::F64(9223372036854775808)),
                    (F::Name("z"), I::F64(9223372036854775808)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "AA5AED9B-6345-4533-9650-D680CECA3653",
        fields: &[(
            F::Slot(1),
            I::Object(&[
                (F::Slot(0), I::F64(4611686018427387904)),
                (F::Slot(1), I::F64(0)),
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
            ]),
        )],
    },
    TypeDefaults {
        id: "AC2E902B-865C-47FE-A0A1-09DD2F69CAD2",
        fields: &[
            (F::Slot(4), I::F64(4607182418800017408)),
            (F::Slot(6), I::F64(4607182418800017408)),
        ],
    },
    TypeDefaults {
        id: "AD3F9695-7FDF-4708-AE05-B21309CDE969",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "AD483176-5C45-4B88-813C-00F5A0E53EC2",
        fields: &[
            (F::Slot(0), I::F64(13830554455654793216)),
            (
                F::Slot(1),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(2), I::F64(13830554455654793216)),
        ],
    },
    TypeDefaults {
        id: "AE11DEF5-3D80-4A4B-AE82-311B780CC2D1",
        fields: &[(F::Slot(1), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "AF463386-BF0F-4C7B-B543-A64719CED97E",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "AF87F427-3560-4C97-8519-F8433B74E4FE",
        fields: &[(
            F::Slot(4),
            I::Object(&[
                (F::Name("x"), I::F64(0)),
                (F::Name("y"), I::F64(0)),
                (F::Name("z"), I::F64(0)),
            ]),
        )],
    },
    TypeDefaults {
        id: "B0104A3B-5BCA-46D3-BE57-731033E61342",
        fields: &[
            (
                F::Slot(11),
                I::Object(&[(F::Slot(0), I::U32(0)), (F::Slot(1), I::U32(0))]),
            ),
            (F::Slot(8), I::Uuid("00000000-0000-0000-0000-000000000000")),
        ],
    },
    TypeDefaults {
        id: "B0EEF272-DF39-419E-905C-38FDB5032817",
        fields: &[
            (F::Slot(9), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (F::Slot(10), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
            (F::Slot(23), I::Bool(1)),
            (F::Slot(14), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (F::Slot(15), I::Uuid("00000000-0000-0000-0000-000000000000")),
        ],
    },
    TypeDefaults {
        id: "B16A4550-22AF-466B-90B9-5C4A96BF362A",
        fields: &[
            (F::Slot(1), I::U32(1)),
            (F::Slot(2), I::U32(3)),
            (F::Slot(3), I::Bool(1)),
            (F::Slot(4), I::Bool(1)),
            (F::Slot(5), I::F64(4591870180066957722)),
        ],
    },
    TypeDefaults {
        id: "B19390A5-1452-4AA4-8CBB-EDDAFA0116C8",
        fields: &[
            (
                F::Slot(1),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(2), I::I32(-1)),
        ],
    },
    TypeDefaults {
        id: "B1E5B971-C007-48C9-8FF5-F4CCD91F87A4",
        fields: &[(F::Slot(6), I::Bool(1))],
    },
    TypeDefaults {
        id: "B2BEE56B-6815-497F-B154-5FD9183808A2",
        fields: &[
            (F::Slot(15), I::Bool(1)),
            (F::Slot(12), I::Bool(1)),
            (F::Slot(0), I::Bool(1)),
            (
                F::Slot(1),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
            (
                F::Slot(2),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
            (F::Slot(3), I::F32(1065353216)),
            (
                F::Slot(6),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
            (
                F::Slot(7),
                I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
            ),
        ],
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
        id: "B42ED662-8999-4C1B-A744-759D1D446D55",
        fields: &[(
            F::Slot(1),
            I::Object(&[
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
                (F::Slot(6), I::U32(0)),
                (
                    F::Slot(7),
                    I::Object(&[
                        (F::Slot(0), I::Wide("")),
                        (F::Slot(1), I::F64(4591870180066957722)),
                    ]),
                ),
                (F::Slot(19), I::Narrow(b"")),
                (F::Slot(23), I::Narrow(b"")),
                (F::Slot(20), I::Narrow(b"")),
                (F::Slot(24), I::Narrow(b"")),
                (F::Slot(21), I::Narrow(b"")),
                (F::Slot(22), I::U32(0)),
                (F::Slot(9), I::U32(3)),
                (
                    F::Slot(10),
                    I::Object(&[
                        (F::Slot(0), I::Wide("")),
                        (F::Slot(1), I::F64(4591870180066957722)),
                    ]),
                ),
                (F::Slot(25), I::Wide("")),
                (F::Slot(13), I::Wide("")),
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
                (
                    F::Base,
                    I::Object(&[
                        (F::Slot(0), I::Bool(0)),
                        (F::Slot(1), I::Uuid("00000000-0000-0000-0000-000000000000")),
                        (F::Slot(2), I::Wide("")),
                    ]),
                ),
            ]),
        )],
    },
    TypeDefaults {
        id: "B4439D38-AFFE-464E-A4CB-CD6620BEBB78",
        fields: &[(F::Slot(0), I::F64(4601597955262077993))],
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
        id: "B6D90F2E-7C82-4F18-93C5-5A1AEB0CC4A1",
        fields: &[(F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "B722B5E6-C119-4518-94DB-4BEEFCBAA7CA",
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
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "B7E2F8A1-4C3D-4F8C-9A2B-1D5E7C3B2A9F",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[
                    (F::Slot(0), I::F64(13830554455654793216)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::U32(0)),
                    (F::Slot(3), I::F64(13830554455654793216)),
                ]),
            ),
            (
                F::Slot(18),
                I::Object(&[
                    (F::Slot(0), I::F64(13830554455654793216)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::U32(0)),
                    (F::Slot(3), I::F64(13830554455654793216)),
                ]),
            ),
            (
                F::Slot(21),
                I::Object(&[
                    (F::Slot(0), I::F64(13830554455654793216)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::U32(0)),
                    (F::Slot(3), I::F64(13830554455654793216)),
                ]),
            ),
            (
                F::Slot(22),
                I::Object(&[
                    (F::Slot(0), I::F64(13830554455654793216)),
                    (F::Slot(1), I::Bool(0)),
                    (F::Slot(2), I::U32(0)),
                    (F::Slot(3), I::F64(13830554455654793216)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "B893116E-5092-4D8A-96FD-361CC0068765",
        fields: &[(F::Slot(0), I::Bool(1))],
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
        id: "B8FAF483-794C-4220-9F2F-7474BDDD3828",
        fields: &[(F::Slot(0), I::U32(1))],
    },
    TypeDefaults {
        id: "B9A7DB0D-FD15-4315-AAFF-F39D2CCD1655",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::F64(13830554455654793216)),
                (F::Slot(1), I::F64(13830554455654793216)),
                (F::Slot(2), I::F64(13830554455654793216)),
            ]),
        )],
    },
    TypeDefaults {
        id: "BB702732-96A7-4EA6-AAF8-568B02CAD544",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "BC84911E-A581-4E51-ABE4-B0F681CFED06",
        fields: &[(F::Slot(0), I::U32(4294967295))],
    },
    TypeDefaults {
        id: "BCE0AD0E-377B-4A37-9F4F-112D0DAFEAA1",
        fields: &[(F::Slot(0), I::U32(4294967295))],
    },
    TypeDefaults {
        id: "BDB35CF6-5F13-4E7B-8EDC-FF565ABC44F2",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "BDE9CD95-14CD-485F-8A1C-4921EDB09E09",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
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
                F::Slot(4),
                I::Object(&[
                    (F::Name("red"), I::F32(0)),
                    (F::Name("green"), I::F32(0)),
                    (F::Name("blue"), I::F32(0)),
                    (F::Name("alpha"), I::F32(1065353216)),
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
            (
                F::Slot(6),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (
                F::Slot(8),
                I::Object(&[
                    (F::Name("red"), I::F32(0)),
                    (F::Name("green"), I::F32(0)),
                    (F::Name("blue"), I::F32(0)),
                    (F::Name("alpha"), I::F32(1065353216)),
                ]),
            ),
            (
                F::Slot(17),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "BE693D4C-741E-4794-A93E-5BFED71E9E13",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "BFB592FE-03DD-4DAA-A4AC-14D02ABB672A",
        fields: &[(
            F::Slot(1),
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
        id: "C0995C48-AC41-4A17-B51F-61E61C278699",
        fields: &[(F::Slot(1), I::U32(1))],
    },
    TypeDefaults {
        id: "C0AC484A-4173-47F8-A99D-A8226B0A8629",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "C111D08F-3FBD-437A-955F-D0DD2322A488",
        fields: &[
            (F::Slot(0), I::F64(4607182418800017408)),
            (F::Slot(1), I::Bool(1)),
            (F::Slot(12), I::F64(4562254508917369340)),
            (F::Slot(19), I::F64(4607182418800017408)),
            (F::Slot(20), I::F64(4607182418800017408)),
        ],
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
        id: "C2CEDAE7-1716-47C1-B7B1-07B70081D0FB",
        fields: &[(
            F::Slot(2),
            I::Object(&[(
                F::Name("point"),
                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
            )]),
        )],
    },
    TypeDefaults {
        id: "C3435357-4D56-4D94-8763-588F265C091F",
        fields: &[(F::Slot(11), I::I32(-1)), (F::Slot(43), I::Bool(1))],
    },
    TypeDefaults {
        id: "C3A9ECCE-7D25-4432-A645-3A0D9687F22A",
        fields: &[(F::Slot(1), I::Bool(1))],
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
        id: "C48F2071-4488-4FF6-8E0F-38BBC07AC630",
        fields: &[
            (F::Slot(0), I::Bool(1)),
            (
                F::Slot(1),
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
        id: "C49C30DD-8133-4946-8193-471F27415A6A",
        fields: &[(
            F::Slot(0),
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
        id: "C771939A-0470-4CC5-A192-09F6A8C409EB",
        fields: &[
            (
                F::Slot(0),
                I::Object(&[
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
                ]),
            ),
            (
                F::Slot(1),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(2), I::Object(&[(F::Slot(5), I::U8(3))])),
        ],
    },
    TypeDefaults {
        id: "CA12EC7A-FB0A-4045-A429-072D0874B557",
        fields: &[(F::Slot(0), I::Object(&[(F::Slot(5), I::U8(3))]))],
    },
    TypeDefaults {
        id: "CA4DBA8C-39D1-47F2-9369-1FAAF789F77A",
        fields: &[(F::Slot(1), I::U32(1))],
    },
    TypeDefaults {
        id: "CA63DF09-724B-4EB5-AA7D-C07F269F7866",
        fields: &[(F::Slot(5), I::Uuid("00000000-0000-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "CBB71039-2BCB-4831-B645-738F8CF48E03",
        fields: &[(F::Slot(2), I::Uuid("00000000-0000-0000-0000-000000000000"))],
    },
    TypeDefaults {
        id: "CC039B2C-C546-4F97-B1EA-2EFF4470D3E6",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "CCC6262E-AF34-483C-AD69-7653733FAF11",
        fields: &[
            (F::Slot(0), I::F32(1065353216)),
            (F::Slot(1), I::F32(1045220557)),
            (F::Slot(2), I::F32(1045220557)),
            (F::Slot(3), I::F32(1045220557)),
            (F::Slot(4), I::F32(1061997773)),
            (F::Slot(5), I::F32(1061997773)),
            (F::Slot(6), I::F32(1061997773)),
            (F::Slot(10), I::F32(1101004800)),
            (F::Slot(11), I::F32(1065353216)),
            (F::Slot(12), I::F32(1065353216)),
            (F::Slot(13), I::F32(1065353216)),
        ],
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
        id: "CEFBE745-7A24-4595-B8B0-01ACA41435CF",
        fields: &[(F::Slot(8), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "CF3D3BCE-00B1-4D90-B940-EA1A88A755CF",
        fields: &[(F::Slot(2), I::Object(&[(F::Slot(1), I::U64(0))]))],
    },
    TypeDefaults {
        id: "D1B70467-D463-4B9B-BC82-5D2D62553669",
        fields: &[(
            F::Slot(6),
            I::Object(&[(F::Name("point"), I::Record(&[I::F64(0), I::F64(0)]))]),
        )],
    },
    TypeDefaults {
        id: "D1C361B7-FA73-4D59-9406-066780667135",
        fields: &[(F::Slot(2), I::U32(1))],
    },
    TypeDefaults {
        id: "D2A5108E-55AD-4D49-8CE2-BCE0CCF4272A",
        fields: &[(F::Slot(2), I::Bool(1))],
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
            (
                F::Slot(8),
                I::Object(&[
                    (F::Slot(12), I::Wide("")),
                    (F::Slot(13), I::Wide("")),
                    (F::Slot(2), I::Wide("")),
                    (F::Slot(10), I::Wide("")),
                ]),
            ),
            (
                F::Slot(12),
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
            (F::Slot(23), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "D45FD6C4-161B-4240-BFAC-83A7C2C97A0C",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "D4CBC599-0FFB-4d32-BF14-A7F0AFA25013",
        fields: &[
            (F::Slot(14), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
            (F::Slot(1), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (F::Slot(3), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "D572415C-6C2C-460B-8C84-265C52D89EDF",
        fields: &[
            (F::Slot(0), I::F64(4613937818241073152)),
            (F::Slot(6), I::Bool(1)),
            (F::Slot(7), I::I32(3)),
            (F::Slot(5), I::F64(4576918229304087675)),
            (F::Slot(9), I::F64(4632233691727265792)),
            (F::Slot(10), I::U32(1)),
            (F::Slot(2), I::Bool(1)),
            (F::Slot(4), I::Bool(1)),
        ],
    },
    TypeDefaults {
        id: "D57B1A22-9D5A-4D7D-A909-E08C579612CA",
        fields: &[(F::Slot(3), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "D5F4B1F7-42CC-42CE-8F8D-FFD8B8086708",
        fields: &[(F::Slot(0), I::U32(11))],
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
        id: "D6C08065-52E6-401E-AB77-AD060C2585C6",
        fields: &[(
            F::Slot(0),
            I::Object(&[
                (F::Slot(0), I::U32(0)),
                (F::Slot(1), I::U32(0)),
                (F::Slot(3), I::F64(0)),
                (F::Slot(4), I::F64(4607182418800017408)),
                (F::Slot(5), I::F64(0)),
                (F::Slot(6), I::F64(4607182418800017408)),
            ]),
        )],
    },
    TypeDefaults {
        id: "D6EC8BC8-0B28-442F-9C00-1CAD8A7B251B",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "D76733BD-D9A0-4B3F-9707-B9711A6CC40E",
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
                F::Slot(4),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
        ],
    },
    TypeDefaults {
        id: "D77FB9D2-4981-418D-B38D-42D1EB0A804A",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "D7BC02D0-BCF2-4721-9729-0D93C46F3238",
        fields: &[
            (F::Slot(8), I::U32(1)),
            (F::Slot(2), I::Bool(1)),
            (F::Slot(3), I::Bool(1)),
            (
                F::Slot(4),
                I::Object(&[
                    (F::Slot(0), I::F64(4611686018427387904)),
                    (F::Slot(1), I::F64(0)),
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
                ]),
            ),
            (F::Slot(9), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "D82E012F-6DDD-4AED-BDE1-C0F7F9100B9B",
        fields: &[(F::Slot(0), I::U64(18446744073709551615))],
    },
    TypeDefaults {
        id: "D869265F-F339-4751-A066-91D30F81FF08",
        fields: &[
            (F::Slot(3), I::Bool(1)),
            (F::Slot(0), I::U32(8)),
            (F::Slot(4), I::Bool(1)),
        ],
    },
    TypeDefaults {
        id: "D95DBAC0-238B-4429-A0AD-4AE5BEE79ADF",
        fields: &[
            (F::Slot(0), I::U64(138538465556992)),
            (F::Slot(1), I::U64(6443857360)),
        ],
    },
    TypeDefaults {
        id: "DB2E4EDC-ADC2-4220-8A0C-011B6FE41C4F",
        fields: &[
            (F::Slot(1), I::U32(1)),
            (F::Slot(2), I::U32(1)),
            (F::Slot(5), I::Bool(1)),
            (F::Slot(9), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
            (F::Slot(11), I::U32(1)),
            (F::Slot(13), I::U32(1)),
        ],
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
            (F::Slot(2), I::Bool(1)),
            (
                F::Slot(5),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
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
            (F::Slot(1), I::F64(4607182418800017408)),
            (F::Slot(2), I::F64(4581421828931458171)),
            (F::Slot(3), I::Bool(1)),
            (F::Slot(4), I::F64(8030569296573975881)),
            (F::Slot(5), I::F64(8030569296573975881)),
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
        id: "DF53910F-02E4-457D-BA39-A4ED8CF19CB0",
        fields: &[
            (F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (F::Slot(2), I::Uuid("00000000-0000-0000-0000-000000000000")),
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
        id: "E0618268-3A06-450E-9E94-7CF4C2E66802",
        fields: &[(
            F::Slot(0),
            I::Object(&[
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
                (F::Slot(4), I::Bool(0)),
                (F::Slot(5), I::F64(4607182418800017408)),
                (F::Slot(6), I::U32(0)),
                (F::Slot(7), I::Bool(0)),
                (F::Slot(8), I::Bool(0)),
                (F::Slot(9), I::Bool(0)),
                (F::Slot(10), I::Wide("")),
                (F::Slot(11), I::U32(0)),
                (F::Slot(12), I::Bool(0)),
                (F::Slot(13), I::I32(1)),
            ]),
        )],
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
        id: "E1B1313D-EBCC-45D5-AB85-79AEA63FB6F5",
        fields: &[
            (F::Slot(3), I::F64(13830554455654793216)),
            (F::Slot(4), I::F64(13830554455654793216)),
            (F::Slot(5), I::F64(13830554455654793216)),
            (F::Slot(13), I::F64(13830554455654793216)),
            (F::Slot(14), I::F64(13830554455654793216)),
            (F::Slot(15), I::F64(13830554455654793216)),
            (F::Slot(16), I::F64(13830554455654793216)),
            (F::Slot(17), I::F64(13830554455654793216)),
            (F::Slot(18), I::F64(13830554455654793216)),
        ],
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
        fields: &[
            (F::Slot(1), I::I32(20)),
            (F::Slot(3), I::U32(5)),
            (F::Slot(7), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "E64744B0-35D6-4ED7-A383-EA3444CE9882",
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
        id: "E6E32358-57DC-4622-806E-C0C8F59348C5",
        fields: &[
            (
                F::Slot(0),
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
                F::Slot(1),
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
        id: "E75C74EA-DD4C-47E1-8EFB-4AA4F8A7D51A",
        fields: &[
            (F::Slot(0), I::Uuid("00000000-0000-0000-0000-000000000000")),
            (F::Slot(4), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "E7B29626-3D02-4F1E-B5D5-AEC9FA9B41D4",
        fields: &[(
            F::Slot(1),
            I::Object(&[
                (F::Slot(0), I::F64(13830554455654793216)),
                (F::Slot(1), I::F64(13830554455654793216)),
                (F::Slot(2), I::F64(13830554455654793216)),
            ]),
        )],
    },
    TypeDefaults {
        id: "E7C2308F-D9EA-4C91-B6DD-5B65A7A932E0",
        fields: &[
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
                F::Slot(11),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "E8BDB9D4-2E39-405C-B05E-E2206AD3F125",
        fields: &[(F::Slot(0), I::U32(264))],
    },
    TypeDefaults {
        id: "E9290048-7AF7-4290-9831-2EE1F0B2C236",
        fields: &[(F::Slot(1), I::U32(1)), (F::Slot(42), I::Bool(1))],
    },
    TypeDefaults {
        id: "E9F2168E-EB4D-4547-9B47-449B294FA81C",
        fields: &[(F::Name("alpha"), I::F32(1065353216))],
    },
    TypeDefaults {
        id: "EA0E146E-3126-42F0-9280-0DE74AB17D78",
        fields: &[
            (F::Slot(11), I::I32(-1)),
            (
                F::Slot(0),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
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
        fields: &[
            (F::Slot(1), I::Bool(1)),
            (F::Slot(2), I::Bool(1)),
            (F::Slot(3), I::Bool(1)),
            (F::Slot(13), I::F32(1065353216)),
            (
                F::Slot(6),
                I::Object(&[
                    (F::Slot(12), I::Wide("")),
                    (F::Slot(13), I::Wide("")),
                    (F::Slot(2), I::Wide("")),
                    (F::Slot(10), I::Wide("")),
                ]),
            ),
            (
                F::Slot(11),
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
        id: "EAF14CD0-75FD-4770-9C01-ABF1A66C2BCA",
        fields: &[
            (
                F::Slot(9),
                I::Object(&[
                    (F::Name("red"), I::F32(3212836864)),
                    (F::Name("green"), I::F32(3212836864)),
                    (F::Name("blue"), I::F32(3212836864)),
                    (F::Name("alpha"), I::F32(3212836864)),
                ]),
            ),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Slot(12), I::Wide("")),
                    (F::Slot(13), I::Wide("")),
                    (F::Slot(2), I::Wide("")),
                    (F::Slot(10), I::Wide("")),
                ]),
            ),
            (F::Slot(5), I::Uuid("00000000-0000-0000-0000-000000000000")),
        ],
    },
    TypeDefaults {
        id: "EBE2F056-3CB7-4CA6-9BA9-3F3A8701EE36",
        fields: &[
            (
                F::Slot(17),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(138538465165824), I::F64(0)]),
                )]),
            ),
            (F::Slot(1), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "EC032332-C99E-40EB-B46B-2E9316DC5AC9",
        fields: &[(F::Slot(2), I::U32(1))],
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
        id: "EF2380ED-F759-4FC7-9FE1-C1315CF9286F",
        fields: &[(
            F::Slot(2),
            I::Object(&[
                (F::Slot(0), I::F32(0)),
                (F::Slot(1), I::F32(0)),
                (F::Slot(2), I::F32(0)),
            ]),
        )],
    },
    TypeDefaults {
        id: "F0D56C84-FBC6-4D94-83D3-314B4B0959FE",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "F1451EC8-11A4-4952-84ED-5AB7C13E2E83",
        fields: &[
            (F::Slot(9), I::Bool(1)),
            (F::Slot(4), I::Bool(1)),
            (F::Slot(6), I::Bool(1)),
            (F::Slot(7), I::F64(4562254508917369340)),
            (F::Slot(1), I::U32(1)),
        ],
    },
    TypeDefaults {
        id: "F193B033-8CB7-4CC9-B18E-D1E06A07D72E",
        fields: &[
            (F::Slot(0), I::Bool(1)),
            (F::Slot(1), I::U32(6)),
            (F::Slot(10), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "F1C8A4E6-9D2B-4A73-8E51-7B0C3D6F2A9E",
        fields: &[(F::Slot(0), I::U32(1))],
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
        id: "F2BB02FC-681F-48F3-88F5-8AEDC6E9807B",
        fields: &[
            (
                F::Slot(0),
                I::Narrow(b"00000000-0000-0000-0000-000000000000"),
            ),
            (
                F::Slot(1),
                I::Narrow(b"00000000-0000-0000-0000-000000000000"),
            ),
            (
                F::Slot(2),
                I::Narrow(b"00000000-0000-0000-0000-000000000000"),
            ),
            (
                F::Slot(3),
                I::Narrow(b"00000000-0000-0000-0000-000000000000"),
            ),
            (
                F::Slot(4),
                I::Narrow(b"00000000-0000-0000-0000-000000000000"),
            ),
            (F::Slot(7), I::F64(4602678819172646912)),
        ],
    },
    TypeDefaults {
        id: "F3A8B7C2-D1E4-4F56-9A0B-1C2D3E4F5A6B",
        fields: &[
            (
                F::Slot(2),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
            (
                F::Slot(3),
                I::Object(&[
                    (F::Name("x"), I::F64(4607182418800017408)),
                    (F::Name("y"), I::F64(4607182418800017408)),
                    (F::Name("z"), I::F64(4607182418800017408)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "F405DA34-6952-47F3-9C43-ABE392459FFF",
        fields: &[
            (F::Slot(3), I::Bool(1)),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Name("red"), I::F32(0)),
                    (F::Name("green"), I::F32(0)),
                    (F::Name("blue"), I::F32(0)),
                    (F::Name("alpha"), I::F32(1065353216)),
                ]),
            ),
            (F::Slot(2), I::F32(1065353216)),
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
        id: "F47A46FB-DA27-4AFA-8A72-1B38FA596E23",
        fields: &[(F::Slot(0), I::Object(&[(F::Name("matrix"), I::Flag(1))]))],
    },
    TypeDefaults {
        id: "F57B2F19-9495-48E6-B52E-6CEFB1205A67",
        fields: &[(F::Slot(1), I::U32(1))],
    },
    TypeDefaults {
        id: "F670456D-872C-4818-95E9-DE115B264ACA",
        fields: &[(F::Slot(0), I::U32(1))],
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
        id: "F7FD1BED-7186-43FC-ACEE-0A801DB61C55",
        fields: &[
            (F::Slot(2), I::U32(1)),
            (F::Slot(4), I::U32(1)),
            (F::Slot(8), I::Object(&[(F::Name("matrix"), I::Flag(1))])),
        ],
    },
    TypeDefaults {
        id: "F812D0D9-4DF7-481E-B26E-B8C052399820",
        fields: &[
            (F::Slot(7), I::F32(1077936128)),
            (F::Slot(8), I::F32(1086324736)),
        ],
    },
    TypeDefaults {
        id: "F818966A-0AD2-4DB5-AF9A-7272F3064C86",
        fields: &[(F::Slot(0), I::Bool(1))],
    },
    TypeDefaults {
        id: "F83D3A6A-569E-4EF4-94B8-334034940D04",
        fields: &[(F::Slot(2), I::Bool(1))],
    },
    TypeDefaults {
        id: "F8CD0BB3-2CE6-4236-8C1B-6D0638BF215F",
        fields: &[(F::Slot(2), I::U32(4))],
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
            (F::Slot(0), I::Bool(1)),
            (F::Slot(13), I::F32(1065353216)),
            (
                F::Slot(1),
                I::Object(&[
                    (F::Slot(12), I::Wide("")),
                    (F::Slot(13), I::Wide("")),
                    (F::Slot(2), I::Wide("")),
                    (F::Slot(10), I::Wide("")),
                ]),
            ),
            (
                F::Slot(4),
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
        id: "FB4BD8F6-6C64-4DAC-A048-57D8E78BB02F",
        fields: &[(
            F::Slot(0),
            I::Object(&[(
                F::Name("point"),
                I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
            )]),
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
            (F::Slot(1), I::Bool(1)),
            (
                F::Slot(3),
                I::Object(&[
                    (F::Name("x"), I::F64(0)),
                    (F::Name("y"), I::F64(0)),
                    (F::Name("z"), I::F64(0)),
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "FCFA11CB-9D87-41D6-9FD8-92E23427386D",
        fields: &[(F::Name("matrix"), I::Flag(1))],
    },
    TypeDefaults {
        id: "FD3F32BD-6562-4E08-BFB7-7839CEC6F64F",
        fields: &[
            (F::Slot(4), I::F32(1065353216)),
            (F::Slot(5), I::F32(1065353216)),
        ],
    },
    TypeDefaults {
        id: "FF05708B-D11F-4134-AAAB-83CF2B24C31C",
        fields: &[(
            F::Slot(0),
            I::Object(&[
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
                (F::Slot(3), I::Wide("")),
                (F::Slot(4), I::Wide("")),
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
                (
                    F::Base,
                    I::Object(&[
                        (F::Slot(0), I::Bool(0)),
                        (F::Slot(1), I::Uuid("00000000-0000-0000-0000-000000000000")),
                        (F::Slot(2), I::Wide("")),
                    ]),
                ),
            ]),
        )],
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
    TypeDefaults {
        id: "e7a40f47-69e6-4b3c-8a72-ed2f15ca4969A",
        fields: &[(F::Slot(1), I::Bool(1))],
    },
    TypeDefaults {
        id: "eb7847af-e60d-4ab0-a736-4ac00c1f1d21",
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
                F::Slot(2),
                I::Object(&[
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
                ]),
            ),
        ],
    },
    TypeDefaults {
        id: "f0b1afa3-3baf-42d0-b2f3-94b95662f2a9",
        fields: &[
            (
                F::Slot(3),
                I::Object(&[
                    (F::Name("red"), I::F32(0)),
                    (F::Name("green"), I::F32(0)),
                    (F::Name("blue"), I::F32(0)),
                    (F::Name("alpha"), I::F32(1065353216)),
                ]),
            ),
            (F::Slot(5), I::F64(4621819117588971520)),
            (
                F::Slot(7),
                I::Object(&[(
                    F::Name("point"),
                    I::Record(&[I::F64(0), I::F64(0), I::F64(0)]),
                )]),
            ),
            (F::Slot(15), I::Bool(1)),
        ],
    },
    TypeDefaults {
        id: "f4baf092-3bf3-4447-8dd5-238104c6fd32",
        fields: &[
            (F::Slot(0), I::Wide("#SOLID")),
            (F::Slot(1), I::F32(1065353216)),
            (F::Slot(2), I::Bool(1)),
            (F::Slot(3), I::F32(1065353216)),
        ],
    },
];

//! The objects 2707 makes during a segment's set-up for the document settings' named views and
//! render setting and for the visual analyses root, when the segment has none: their members as
//! 2707's constructors and default makers set them, which do not depend on the design (the
//! default named views' cameras are fixed, for example). Each list is the member values in
//! stored order, at the current version of the type.

use crate::members::{Object, Value};
use crate::prefix::{Place, Reference};

/// The named views collection, a named view and its camera.
pub(crate) const NAMED_VIEWS: &str = "88A5C187-5E68-4318-8A33-3AAA72F9DDB1";
pub(crate) const NAMED_VIEW: &str = "1787C882-91E2-4363-9C18-80C98EBE4C77";
pub(crate) const CAMERA: &str = "736DEAAF-2425-405E-B871-003AAB726295";
/// The render setting and the type of each of its four owned objects.
pub(crate) const RENDER_SETTING: &str = "d9554b4f-2333-42c2-9495-2148d96f7437";
pub(crate) const RENDER_SETTING_PART: &str = "830A2A2B-0AA9-4D6A-ACA1-F7A2B2A06573";
/// The visual analyses root's type.
pub(crate) const VISUAL_ANALYSES_ROOT: &str = "0FAF9824-8ECA-45ED-B199-589022ED5F6D";

/// `44.36`, the distance of a default view's eye from the origin along its axis, and `25.61`
/// (`44.36 / √3` to two decimals), each coordinate of the home view's eye.
const AXIS: u64 = 0x4046_2E14_7AE1_47AE;
const DIAGONAL: u64 = 0x4039_9C28_F5C2_8F5C;
const ONE: u64 = 0x3FF0_0000_0000_0000;
const MINUS_ONE: u64 = 0xBFF0_0000_0000_0000;

/// The default named views in the order they are made: name, camera eye and camera up vector,
/// as `f64` bits. Every camera looks at the origin.
pub(crate) const DEFAULT_VIEWS: [(&str, [u64; 3], [u64; 3]); 4] = [
    ("TOP", [0, AXIS, 0], [0, 0, MINUS_ONE]),
    ("FRONT", [0, 0, AXIS], [0, ONE, 0]),
    ("RIGHT", [AXIS, 0, 0], [0, ONE, 0]),
    ("HOME", [DIAGONAL, DIAGONAL, DIAGONAL], [0, ONE, 0]),
];

fn point(xyz: [u64; 3]) -> Value {
    Value::Object(Object {
        type_id: "8EB02C29-F2C0-477A-8FAF-1B764DCFA9E8",
        version: 0,
        members: vec![("point", Value::Record(xyz.map(Value::F64).to_vec()))],
        base: None,
    })
}

fn vector(xyz: [u64; 3]) -> Value {
    Value::Object(Object {
        type_id: "B728301A-AB43-43A5-A612-8A1F6D5014E4",
        version: 0,
        members: vec![
            ("x", Value::F64(xyz[0])),
            ("y", Value::F64(xyz[1])),
            ("z", Value::F64(xyz[2])),
        ],
        base: None,
    })
}

fn strong_to(id: u64) -> Value {
    Value::Strong(Reference::Object {
        id,
        type_id: None,
        place: Place::SameSegment,
    })
}

/// The members of a default view's camera with eye `eye` and up vector `up`: a perspective
/// camera with extents 0.4 by 0.4, looking at the origin.
pub(crate) fn camera(eye: [u64; 3], up: [u64; 3]) -> Vec<Value> {
    vec![
        Value::Bool(1),
        Value::F64(0x4000_0000_0000_0000),
        Value::F64(0),
        Value::Bool(0),
        Value::F32(0x4140_0000),
        Value::F64(0x3FD9_9999_9999_999A),
        Value::F64(0x3FD9_9999_9999_999A),
        Value::F32(0x3F80_0000),
        Value::F32(0),
        Value::Bool(0),
        Value::Bool(0),
        Value::F64(0x3FD9_4441_F8F7_260C),
        point(eye),
        Value::U32(1),
        point([0, 0, 0]),
        vector(up),
    ]
}

/// The members of a default named view called `name` showing camera `camera`.
pub(crate) fn named_view(name: &str, camera: u64) -> Vec<Value> {
    vec![Value::Bool(0), Value::Wide(name.into()), strong_to(camera)]
}

/// The members of the default render setting, which owns `children` (in the order they are
/// made; it stores them third, fourth, first, second).
pub(crate) fn render_setting(children: [u64; 4]) -> Vec<Value> {
    vec![
        Value::Wide("Sharp Highlights".into()),
        Value::Wide("".into()),
        Value::I32(0),
        Value::I32(0),
        Value::Object(Object {
            type_id: "E9F2168E-EB4D-4547-9B47-449B294FA81C",
            version: 0,
            members: vec![
                ("red", Value::F32(1060320051)),
                ("green", Value::F32(1060320051)),
                ("blue", Value::F32(1060320051)),
                ("alpha", Value::F32(1065353216)),
            ],
            base: None,
        }),
        Value::I32(0),
        Value::F32(1148846080),
        Value::I32(2),
        Value::Object(Object {
            type_id: "8EB02C29-F2C0-477A-8FAF-1B764DCFA9E8",
            version: 0,
            members: vec![(
                "point",
                Value::Record(vec![Value::F64(0), Value::F64(0), Value::F64(0)]),
            )],
            base: None,
        }),
        Value::Bool(0),
        Value::F32(0),
        Value::F32(1092119167),
        Value::F32(1065353216),
        Value::Bool(0),
        Value::Bool(1),
        Value::Wide("".into()),
        Value::Wide("".into()),
        Value::F32(0),
        Value::Wide("Studio1".into()),
        Value::Bool(0),
        Value::F64(4600783544476182028),
        strong_to(children[2]),
        strong_to(children[3]),
        strong_to(children[0]),
        strong_to(children[1]),
        Value::Bool(0),
        Value::F32(0),
        Value::Object(Object {
            type_id: "8EB02C29-F2C0-477A-8FAF-1B764DCFA9E8",
            version: 0,
            members: vec![(
                "point",
                Value::Record(vec![
                    Value::F64(0),
                    Value::F64(4639481672377565184),
                    Value::F64(0),
                ]),
            )],
            base: None,
        }),
        Value::F32(1036831949),
        Value::F32(0),
    ]
}

/// The members of a new visual analyses root.
pub(crate) fn visual_analyses() -> Vec<Value> {
    let mut v = vec![Value::Bool(1)];
    v.extend((0..11).map(|i| Value::U32(u32::from(i == 6))));
    v
}

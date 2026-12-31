use std::f64::consts::FRAC_PI_4;

use cw_expr::NoVariables;
use cw_features::ValueInput;
use cw_math::{Matrix4, Point3, Vector3};
use cw_units::{UnitContext, UnitSystem};

use super::*;
use crate::enums::{ArrangePriority, ArrangeRotationType, ArrangeSolverType, FeatureHealthState};
use crate::host::{
    AssemblyView, BoundingBlock, EntityRef, OccurrencePath, StaticAssembly, StaticOccurrence,
};

const XY: EntityRef = EntityRef::ConstructionPlane(1);
const RAISED: EntityRef = EntityRef::ConstructionPlane(2);
const RECT_PROFILE: EntityRef = EntityRef::Profile(1);
const TRIANGLE_PROFILE: EntityRef = EntityRef::Profile(2);
/// A profile whose sketch holds a second profile.
const SHARED_PROFILE: EntityRef = EntityRef::Profile(3);
/// An L: 10 by 10 with legs 4 wide along its left and bottom sides.
const L_PROFILE: EntityRef = EntityRef::Profile(4);
const FLAT_FACE: EntityRef = EntityRef::Face(50);
const ROUND_FACE: EntityRef = EntityRef::Face(60);
const EDGE: EntityRef = EntityRef::Edge(70);
const TILTED_EDGE: EntityRef = EntityRef::Edge(71);

/// A design with boxes for parts, two construction planes, two profiles, two faces and two
/// edges (faces and edges belong to the first part). Copies are added below the root.
struct TestHost {
    assembly: StaticAssembly,
    volumes: Vec<(OccurrencePath, f64)>,
    outlines: Vec<(OccurrencePath, Vec<Vec<ShapeSegment>>)>,
    next_id: u64,
    created: Vec<OccurrencePath>,
    removed: Vec<OccurrencePath>,
    moved: Vec<(OccurrencePath, Matrix4)>,
}

impl TestHost {
    fn new() -> Self {
        Self {
            assembly: StaticAssembly::new("Root"),
            volumes: Vec::new(),
            outlines: Vec::new(),
            next_id: 1000,
            created: Vec::new(),
            removed: Vec::new(),
            moved: Vec::new(),
        }
    }

    /// A part: a box of the given size with its minimum corner at `at`; `None` size for a
    /// part without bodies.
    fn part(&mut self, id: u64, name: &str, at: Point3, size: Option<[f64; 3]>) -> OccurrencePath {
        let block = size.map(|s| {
            BoundingBlock::axis_aligned(at, Point3::new(at.x + s[0], at.y + s[1], at.z + s[2]))
        });
        let path = self
            .assembly
            .add(
                &OccurrencePath::root(),
                id,
                StaticOccurrence {
                    name: name.to_owned(),
                    transform: Matrix4::IDENTITY,
                    visible: true,
                    block,
                },
            )
            .expect("new id");
        if let Some(s) = size {
            self.volumes.push((path.clone(), s[0] * s[1] * s[2]));
        }
        path
    }

    fn first_part(&self) -> OccurrencePath {
        OccurrencePath::root().child(1)
    }
}

impl AssemblyView for TestHost {
    fn active_camera(&self) -> Option<crate::animation::CameraPose> {
        self.assembly.active_camera()
    }
    fn original_annotation_visibility(&self, annotation: u64) -> bool {
        self.assembly.original_annotation_visibility(annotation)
    }
    fn resolves(&self, path: &OccurrencePath) -> bool {
        self.assembly.resolves(path)
    }
    fn children(&self, path: &OccurrencePath) -> Vec<OccurrencePath> {
        self.assembly.children(path)
    }
    fn display_name(&self, path: &OccurrencePath) -> String {
        self.assembly.display_name(path)
    }
    fn original_transform(&self, path: &OccurrencePath) -> Matrix4 {
        self.assembly.original_transform(path)
    }
    fn original_visibility(&self, path: &OccurrencePath) -> bool {
        self.assembly.original_visibility(path)
    }
    fn bounding_block(&self, path: &OccurrencePath) -> Option<BoundingBlock> {
        self.assembly.bounding_block(path)
    }
}

/// The straight sides of a polygon.
fn closed(p: &[(f64, f64)]) -> Vec<ShapeSegment> {
    (0..p.len())
        .map(|k| ShapeSegment::Line {
            from: p[k],
            to: p[(k + 1) % p.len()],
        })
        .collect()
}

/// The sides of a square with its lower left corner at (`at`, `at`).
fn square(at: f64, size: f64) -> Vec<ShapeSegment> {
    let to = at + size;
    closed(&[(at, at), (to, at), (to, to), (at, to)])
}

fn rect_loop(l: f64, w: f64) -> Vec<Vec<(Vector3, bool)>> {
    let x = Vector3::new(l, 0.0, 0.0);
    let y = Vector3::new(0.0, w, 0.0);
    vec![vec![(x, true), (y, true), (-x, true), (-y, true)]]
}

impl ArrangeHost for TestHost {
    fn is_construction_plane(&self, entity: &EntityRef) -> bool {
        *entity == XY || *entity == RAISED
    }
    fn plane_frame(&self, entity: &EntityRef) -> Option<Matrix4> {
        match entity {
            e if *e == XY => Some(Matrix4::IDENTITY),
            e if *e == RAISED => Some(Matrix4::from_translation(Vector3::new(0.0, 0.0, 10.0))),
            _ => None,
        }
    }
    fn is_profile(&self, entity: &EntityRef) -> bool {
        *entity == RECT_PROFILE
            || *entity == TRIANGLE_PROFILE
            || *entity == SHARED_PROFILE
            || *entity == L_PROFILE
    }
    fn sketch_profile_count(&self, profile: &EntityRef) -> usize {
        match profile {
            p if *p == SHARED_PROFILE => 2,
            p if self.is_profile(p) => 1,
            _ => 0,
        }
    }
    fn is_planar_face(&self, entity: &EntityRef) -> bool {
        *entity == FLAT_FACE
    }
    fn is_face(&self, entity: &EntityRef) -> bool {
        *entity == FLAT_FACE || *entity == ROUND_FACE
    }
    fn is_edge(&self, entity: &EntityRef) -> bool {
        *entity == EDGE || *entity == TILTED_EDGE
    }
    fn owning_occurrence(&self, entity: &EntityRef) -> Option<OccurrencePath> {
        match entity {
            EntityRef::Occurrence(p) => Some(p.clone()),
            EntityRef::Face(_) | EntityRef::Edge(_) => Some(self.first_part()),
            _ => None,
        }
    }
    fn edge_direction(&self, edge: &EntityRef) -> Option<Vector3> {
        match *edge {
            EDGE => Some(Vector3::new(1.0, 1.0, 0.0)),
            TILTED_EDGE => Some(Vector3::new(1.0, -1.0, 1.0)),
            _ => None,
        }
    }
    fn part_orientation(&self, part: &EntityRef, face_up: bool) -> Option<(Vector3, Vector3)> {
        let path = self.owning_occurrence(part)?;
        self.assembly.bounding_block(&path)?;
        let up = if face_up { 1.0 } else { -1.0 };
        Some((Vector3::new(0.0, 0.0, up), Vector3::new(1.0, 0.0, 0.0)))
    }
    fn part_extreme_points(&self, path: &OccurrencePath) -> Option<Vec<Point3>> {
        let b = self.assembly.bounding_block(path)?;
        let (lo, hi) = (b.corners()[0], b.corners()[7]);
        Some(vec![lo, hi])
    }
    fn part_volume(&self, path: &OccurrencePath) -> f64 {
        self.volumes
            .iter()
            .find(|(p, _)| p == path)
            .map_or(0.0, |(_, v)| *v)
    }
    fn part_layout(&self, part: &EntityRef, _face_up: bool) -> Option<(f64, f64, Matrix4)> {
        let path = self.owning_occurrence(part)?;
        let b = self.assembly.bounding_block(&path)?;
        Some((
            b.edges[0].x,
            b.edges[1].y,
            Matrix4::from_translation(Vector3::new(-b.base.x, -b.base.y, -b.base.z)),
        ))
    }
    fn part_outline(&self, part: &EntityRef, _face_up: bool) -> Vec<Vec<ShapeSegment>> {
        let path = self.owning_occurrence(part);
        self.outlines
            .iter()
            .find(|(p, _)| Some(p) == path.as_ref())
            .map_or_else(Vec::new, |(_, o)| o.clone())
    }
    fn envelope_outline(&self, entity: &EntityRef) -> Vec<Vec<ShapeSegment>> {
        if *entity != L_PROFILE {
            return Vec::new();
        }
        vec![closed(&[
            (0.0, 0.0),
            (10.0, 0.0),
            (10.0, 4.0),
            (4.0, 4.0),
            (4.0, 10.0),
            (0.0, 10.0),
        ])]
    }
    fn envelope_region(&self, entity: &EntityRef) -> Option<(f64, f64, Matrix4)> {
        match entity {
            e if *e == RECT_PROFILE => Some((20.0, 10.0, Matrix4::IDENTITY)),
            e if *e == TRIANGLE_PROFILE || *e == L_PROFILE => Some((10.0, 10.0, Matrix4::IDENTITY)),
            e if *e == FLAT_FACE => Some((5.0, 5.0, Matrix4::IDENTITY)),
            _ => None,
        }
    }
    fn envelope_loops(&self, entity: &EntityRef) -> Option<Vec<Vec<(Vector3, bool)>>> {
        match entity {
            e if *e == RECT_PROFILE => Some(rect_loop(20.0, 10.0)),
            e if *e == FLAT_FACE => Some(rect_loop(5.0, 5.0)),
            e if *e == TRIANGLE_PROFILE => {
                let a = Vector3::new(10.0, 0.0, 0.0);
                let b = Vector3::new(-10.0, 10.0, 0.0);
                let c = Vector3::new(0.0, -10.0, 0.0);
                Some(vec![vec![(a, true), (b, true), (c, true)]])
            }
            _ => None,
        }
    }
    fn create_copy(&mut self, source: &OccurrencePath, transform: &Matrix4) -> OccurrencePath {
        self.next_id += 1;
        let name = format!("{} copy", self.assembly.display_name(source));
        let path = self
            .assembly
            .add(
                &OccurrencePath::root(),
                self.next_id,
                StaticOccurrence {
                    name,
                    transform: *transform,
                    visible: true,
                    block: None,
                },
            )
            .expect("fresh id");
        self.created.push(path.clone());
        path
    }
    fn remove_copy(&mut self, path: &OccurrencePath) {
        self.removed.push(path.clone());
    }
    fn set_transform(&mut self, path: &OccurrencePath, transform: &Matrix4) {
        self.moved.push((path.clone(), *transform));
        if let Some(o) = self.assembly.get_mut(path) {
            o.transform = *transform;
        }
    }
}

fn ctx() -> UnitContext {
    UnitContext::for_system(UnitSystem::CentimeterGram)
}

fn code<T: std::fmt::Debug>(r: ApiResult<T>) -> i32 {
    r.expect_err("expected a failure").code_value()
}

fn occ(p: &OccurrencePath) -> EntityRef {
    EntityRef::Occurrence(p.clone())
}

fn real(v: f64) -> ValueInput {
    ValueInput::Real(v)
}

/// The value text of the top-level statistic named `key` in a statistics document.
fn stat(doc: &str, key: &str) -> Option<String> {
    let top = doc.find("\n    \"statistics\": {")?;
    let rest = &doc[top..];
    let at = rest.find(&format!("\n        \"{key}\": {{"))?;
    let rest = &rest[at..];
    let start = rest.find("\"value\": ")? + "\"value\": ".len();
    let end = rest[start..].find('\n')?;
    Some(rest[start..start + end].to_owned())
}

/// Adds a feature with the local engines.
fn add(
    features: &mut ArrangeFeatures,
    input: &ArrangeFeatureInput,
    host: &mut TestHost,
    names: &mut CountingNames,
) -> ApiResult<usize> {
    features.add(
        input,
        host,
        names,
        &ctx(),
        &NoVariables,
        &mut VoxelBoxPacker,
        &mut NestingSheetPacker,
    )
}

fn three_d_input(host: &mut TestHost, parts: &[OccurrencePath]) -> ArrangeFeatureInput {
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::Box3D);
    for p in parts {
        input.add_component(host, &occ(p)).expect("component");
    }
    input
        .set_3d_envelope(host, &XY, real(10.0), real(5.0), real(10.0))
        .expect("envelope");
    input
}

#[test]
fn definition_defaults_and_2d_member_rules() {
    let input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    let d = input.definition();
    assert!(d.is_create_copies());
    assert_eq!(
        d.global_rotation().unwrap(),
        ArrangeRotationType::AllRotations
    );
    assert_eq!(d.global_quantity().unwrap(), &real(1.0));
    assert!(d.is_global_direction_face_up().unwrap());
    assert!(d.is_part_in_part_allowed().unwrap());
    assert_eq!(d.grain_direction().unwrap(), &real(0.0));

    // Every member is available: none is withheld behind an entitlement.
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    let d = input.definition_mut();
    d.set_global_quantity(Some(real(3.0))).unwrap();
    assert_eq!(d.global_quantity().unwrap(), &real(3.0));
    d.set_grain_direction(Some(real(1.0))).unwrap();
    assert_eq!(d.grain_direction().unwrap(), &real(1.0));
    d.set_global_rotation(ArrangeRotationType::NoRotation)
        .unwrap();
    assert_eq!(code(d.set_global_quantity(None)), 3);
    assert_eq!(code(d.set_grain_direction(None)), 3);
    d.set_global_quantity(Some(ValueInput::Expression("4".to_owned())))
        .unwrap();

    let mut three = ArrangeFeatureInput::new(ArrangeSolverType::Box3D);
    assert_eq!(code(three.definition().global_rotation()), 3);
    assert_eq!(
        code(three.definition_mut().set_is_part_in_part_allowed(false)),
        3
    );
}

#[test]
fn envelope_setters_fill_their_own_slot_and_every_input_stays_valid() {
    let host = TestHost::new();
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::Rectangular2D);
    // The solver type is not checked: a 2D input accepts a 3D envelope and ignores it.
    let ignored = input
        .set_3d_envelope(&host, &XY, real(1.0), real(1.0), real(1.0))
        .unwrap();
    assert!(input.current_envelope().is_none());
    assert!(input.is_envelope_valid(ignored));
    assert_eq!(
        code(input.set_plane_envelope(
            &host,
            &EntityRef::ConstructionPlane(9),
            real(1.0),
            real(1.0)
        )),
        3
    );
    let first = input
        .set_plane_envelope(&host, &XY, real(30.0), real(20.0))
        .unwrap();
    {
        let e = input.envelope(first).unwrap();
        assert!(!e.is_partial_arrange_allowed());
        // Unset values read back as null.
        assert_eq!(e.frame_width(), None);
        assert_eq!(e.object_spacing(), None);
        assert_eq!(e.placement_clearance(), None);
        assert!(!e.is_flipped().unwrap());
        assert_eq!(e.quantity().unwrap(), None);
        assert_eq!(e.envelope_spacing().unwrap(), None);
        assert_eq!(e.origin_x_offset().unwrap(), None);
        assert_eq!(e.length().unwrap(), Some(&real(30.0)));
        assert_eq!(code(e.height()), 3);
        assert_eq!(code(e.profiles_or_faces()), 3);
    }
    assert_eq!(code(input.set_profile_or_face_envelope(&[])), 3);
    // Several entries are accepted; the entries themselves are checked by compute, so a
    // curved face or an edge is accepted here.
    input
        .set_profile_or_face_envelope(&[RECT_PROFILE, FLAT_FACE])
        .unwrap();
    input.set_profile_or_face_envelope(&[ROUND_FACE]).unwrap();
    input.set_profile_or_face_envelope(&[EDGE]).unwrap();
    let second = input.set_profile_or_face_envelope(&[RECT_PROFILE]).unwrap();
    // Every envelope input stays valid, and a plane envelope wins over a profile envelope.
    assert!(input.is_envelope_valid(first));
    assert!(input.is_envelope_valid(second));
    assert_eq!(input.current_envelope().unwrap().handle(), first);
    input.envelope(first).unwrap();
    // A handle this input never returned (another input has issued more of them).
    let mut other = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    let unknown = (0..10)
        .map(|_| other.set_profile_or_face_envelope(&[RECT_PROFILE]).unwrap())
        .last()
        .unwrap();
    assert!(!input.is_envelope_valid(unknown));
    assert_eq!(code(input.envelope(unknown)), 3);
    let mut profile_only = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    let p = profile_only
        .set_profile_or_face_envelope(&[RECT_PROFILE, FLAT_FACE])
        .unwrap();
    assert_eq!(profile_only.current_envelope().unwrap().handle(), p);

    let mut three = ArrangeFeatureInput::new(ArrangeSolverType::Box3D);
    three
        .set_plane_envelope(&host, &XY, real(1.0), real(1.0))
        .unwrap();
    three.set_profile_or_face_envelope(&[RECT_PROFILE]).unwrap();
    assert!(three.current_envelope().is_none());
    let h = three
        .set_3d_envelope(&host, &XY, real(1.0), real(2.0), real(3.0))
        .unwrap();
    assert_eq!(three.current_envelope().unwrap().handle(), h);
    let e = three.envelope_mut(h).unwrap();
    assert_eq!(code(e.is_flipped()), 3);
    assert_eq!(code(e.set_is_flipped(true)), 3);
    assert_eq!(e.ceiling_clearance().unwrap(), None);
    assert_eq!(code(e.set_length(None)), 3);
    // Any value is stored; ranges are checked by compute.
    e.set_length(Some(real(-7.0))).unwrap();
    assert_eq!(e.length().unwrap(), Some(&real(-7.0)));
    assert_eq!(code(e.quantity()), 3);
    assert_eq!(code(e.set_plane(&host, Some(EntityRef::Profile(1)))), 3);
    e.set_plane(&host, Some(RAISED)).unwrap();
    assert_eq!(e.plane().unwrap(), &RAISED);
}

#[test]
fn sheet_quantity_and_spacing_are_always_available() {
    let host = TestHost::new();
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    let h = input
        .set_plane_envelope(&host, &XY, real(30.0), real(20.0))
        .unwrap();
    let e = input.envelope_mut(h).unwrap();
    // Any value is stored; the count is checked by compute.
    e.set_quantity(Some(real(5.0))).unwrap();
    assert_eq!(e.quantity().unwrap(), Some(&real(5.0)));
    e.set_quantity(Some(real(0.0))).unwrap();
    e.set_quantity(Some(ValueInput::Expression("3".to_owned())))
        .unwrap();
    assert_eq!(code(e.set_quantity(None)), 3);
    e.set_envelope_spacing(Some(real(2.0))).unwrap();
    assert_eq!(e.envelope_spacing().unwrap(), Some(&real(2.0)));
    assert_eq!(code(e.set_envelope_spacing(None)), 3);
}

#[test]
fn components_add_and_setter_rules() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([4.0, 4.0, 2.0]));
    let bare = host.part(2, "Bare", Point3::new(0.0, 0.0, 0.0), None);
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    assert_eq!(code(input.add_component(&host, &EDGE)), 3);
    // The input has no feature definition to orient a face with.
    assert_eq!(code(input.add_component(&host, &ROUND_FACE)), 2);
    assert_eq!(code(input.add_component(&host, &FLAT_FACE)), 2);
    assert_eq!(code(input.add_component(&host, &occ(&bare))), 3);
    assert_eq!(
        code(input.add_component(&host, &EntityRef::Occurrence(OccurrencePath::root()))),
        3
    );
    let i = input.add_component(&host, &occ(&a)).unwrap().unwrap();
    // The same occurrence again is not added and is not an error.
    assert_eq!(input.add_component(&host, &occ(&a)).unwrap(), None);
    assert_eq!(input.arrange_components().count(), 1);
    let c = input.arrange_components().item(i).unwrap();
    assert_eq!(c.occurrence(), &a);
    assert_eq!(c.quantity(), -1);
    assert_eq!(c.rotation_type(), ArrangeRotationType::Global);
    assert_eq!(c.priority(), ArrangePriority::Medium);
    assert!(!c.is_filler());
    assert_eq!(c.rotation(), 0.0);
    assert_eq!(c.up_direction(), Vector3::new(0.0, 0.0, 1.0));
    assert_eq!(code(input.arrange_components().item(5)), 3);

    let mut c = input.component_mut(i).unwrap();
    c.set_quantity(3).unwrap();
    assert_eq!(c.get().quantity(), 3);
    c.set_quantity(-1).unwrap();
    c.set_is_filler(true).unwrap();
    c.set_priority(ArrangePriority::VeryHigh).unwrap();
    c.set_rotation(1.0).unwrap();
    assert_eq!(code(c.set_rotation_using_edge(&host, None)), 3);
    assert_eq!(code(c.set_rotation_using_edge(&host, Some(&FLAT_FACE))), 3);
    // The chord (1, 1, 0) in the laid-flat frame.
    c.set_rotation_using_edge(&host, Some(&EDGE)).unwrap();
    assert!((c.get().rotation() - FRAC_PI_4).abs() < 1e-15);
    // The chord (1, −1, 1) is not projected: the 3D angle from X, negative because the Z
    // of X × chord is negative.
    c.set_rotation_using_edge(&host, Some(&TILTED_EDGE))
        .unwrap();
    let tilted = 2f64.sqrt().atan2(1.0);
    assert!((c.get().rotation() + tilted).abs() < 1e-15);
    // Flipped, the frame's Y and Z reverse, so the first chord turns the other way.
    c.set_is_direction_flipped(true);
    assert_eq!(c.get().up_direction(), Vector3::new(0.0, 0.0, -1.0));
    c.set_rotation_using_edge(&host, Some(&EDGE)).unwrap();
    assert!((c.get().rotation() + FRAC_PI_4).abs() < 1e-15);
    c.set_is_direction_flipped(false);
    // An edge of another occurrence is refused.
    let b = host.part(3, "B", Point3::new(0.0, 0.0, 0.0), Some([1.0, 1.0, 1.0]));
    let j = input.add_component(&host, &occ(&b)).unwrap().unwrap();
    let mut c = input.component_mut(j).unwrap();
    assert_eq!(code(c.set_rotation_using_edge(&host, Some(&EDGE))), 3);

    // Move mode refuses a quantity and fillers.
    let mut moving = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    let i = moving.add_component(&host, &occ(&a)).unwrap().unwrap();
    let mut c = moving.component_mut(i).unwrap();
    assert_eq!(code(c.set_quantity(-2)), 3);
    c.set_quantity(-1).unwrap();
    c.set_quantity(0).unwrap();
    c.set_quantity(4).unwrap();
    assert!(!moving.set_is_create_copies(false));
    let mut c = moving.component_mut(i).unwrap();
    assert_eq!(code(c.set_quantity(2)), 3);
    assert_eq!(code(c.set_is_filler(true)), 3);

    let mut rect = ArrangeFeatureInput::new(ArrangeSolverType::Rectangular2D);
    let i = rect.add_component(&host, &occ(&a)).unwrap().unwrap();
    let mut c = rect.component_mut(i).unwrap();
    assert_eq!(code(c.set_rotation(1.0)), 3);
    assert_eq!(code(c.set_is_filler(true)), 3);
    assert_eq!(code(c.set_rotation_using_edge(&host, Some(&EDGE))), 3);
    c.set_priority(ArrangePriority::Low).unwrap();

    let mut three = ArrangeFeatureInput::new(ArrangeSolverType::Box3D);
    let i = three.add_component(&host, &occ(&a)).unwrap().unwrap();
    {
        let c = three.arrange_components().item(i).unwrap();
        // 3D components read: quantity 0 until set, no rotation type, never flipped or filler.
        assert_eq!(c.quantity(), 0);
        assert_eq!(c.rotation_type(), ArrangeRotationType::NoRotation);
        assert!(!c.is_direction_flipped());
        assert!(!c.is_filler());
    }
    let mut c = three.component_mut(i).unwrap();
    assert_eq!(code(c.set_priority(ArrangePriority::High)), 3);
    assert_eq!(code(c.set_rotation(1.0)), 3);
    // Silently ignored for 3D.
    c.set_is_direction_flipped(true);
    c.set_rotation_type(ArrangeRotationType::AllRotations);
    assert!(!c.get().is_direction_flipped());
    assert_eq!(c.get().rotation_type(), ArrangeRotationType::NoRotation);
    three.delete_component(i).unwrap();
    assert_eq!(three.arrange_components().count(), 0);
    assert_eq!(code(three.delete_component(0)), 3);

    // On a 2D arrangement a face orients its part: a curved face is accepted (compute
    // reports it), and a face added while the global direction is face down starts flipped.
    let mut faces = ArrangeComponents::default();
    let f = faces
        .add(&host, ArrangeSolverType::TrueShape2D, false, &FLAT_FACE)
        .unwrap()
        .unwrap();
    assert!(faces.item(f).unwrap().is_direction_flipped());
    faces
        .add(&host, ArrangeSolverType::TrueShape2D, true, &ROUND_FACE)
        .unwrap()
        .unwrap();
    // A face and the occurrence it belongs to are different entries.
    faces
        .add(&host, ArrangeSolverType::TrueShape2D, true, &occ(&a))
        .unwrap()
        .unwrap();
    assert_eq!(
        faces
            .add(&host, ArrangeSolverType::TrueShape2D, true, &FLAT_FACE)
            .unwrap(),
        None
    );
    assert_eq!(faces.count(), 3);
}

#[test]
fn add_creates_parameters_in_order_and_refuses_bad_inputs() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([4.0, 4.0, 2.0]));
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();

    let empty = ArrangeFeatureInput::new(ArrangeSolverType::Box3D);
    assert_eq!(code(add(&mut features, &empty, &mut host, &mut names)), 3);
    let mut no_parts = ArrangeFeatureInput::new(ArrangeSolverType::Box3D);
    no_parts
        .set_3d_envelope(&host, &XY, real(1.0), real(1.0), real(1.0))
        .unwrap();
    assert_eq!(
        code(add(&mut features, &no_parts, &mut host, &mut names)),
        3
    );
    // A 3D input whose only envelope is a plane envelope has no envelope it uses.
    let mut plane_only = ArrangeFeatureInput::new(ArrangeSolverType::Box3D);
    plane_only.add_component(&host, &occ(&a)).unwrap();
    plane_only
        .set_plane_envelope(&host, &XY, real(1.0), real(1.0))
        .unwrap();
    assert_eq!(
        code(add(&mut features, &plane_only, &mut host, &mut names)),
        3
    );

    let mut bad = three_d_input(&mut host, std::slice::from_ref(&a));
    let h = bad.current_envelope().unwrap().handle();
    bad.envelope_mut(h)
        .unwrap()
        .set_height(Some(ValueInput::Expression("2 kg".to_owned())))
        .unwrap();
    assert_eq!(code(add(&mut features, &bad, &mut host, &mut names)), 3);
    // Nothing was allocated by the refused adds.
    assert_eq!(names.next_name(), "d1");

    let input = three_d_input(&mut host, std::slice::from_ref(&a));
    let index = add(&mut features, &input, &mut host, &mut names).unwrap();
    let f = features.item(index).unwrap();
    assert_eq!(f.name(), "Arrange1");
    let roles: Vec<_> = f
        .parameters()
        .iter()
        .map(|p| (p.name.as_str(), p.role, p.expression.as_str()))
        .collect();
    use ArrangeParamRole as R;
    assert_eq!(
        roles,
        vec![
            ("d2", R::OriginXOffset, "0"),
            ("d3", R::OriginYOffset, "0"),
            ("d4", R::Length, "10"),
            ("d5", R::Width, "5"),
            ("d6", R::Height, "10"),
            ("d7", R::ObjectSpacing, "0"),
            ("d8", R::FrameWidth, "0"),
            ("d9", R::CeilingClearance, "0"),
            ("d10", R::PlacementClearance, "0"),
        ]
    );
    assert!(f.parameter(R::GlobalQuantity).is_none());
    assert_eq!(features.count(), 1);
    assert_eq!(code(features.item(1)), 3);
    assert_eq!(code(features.item_by_name("")), 3);
    assert!(features.item_by_name("Arrange9").unwrap().is_none());
    assert!(features.item_by_name("Arrange1").unwrap().is_some());
    // The name counter is shared by every solver type.
    let mut two = ArrangeFeatureInput::new(ArrangeSolverType::Rectangular2D);
    two.add_component(&host, &occ(&a)).unwrap();
    two.set_plane_envelope(&host, &XY, real(30.0), real(20.0))
        .unwrap();
    let j = add(&mut features, &two, &mut host, &mut names).unwrap();
    assert_eq!(features.item(j).unwrap().name(), "Arrange2");
}

#[test]
fn two_d_parameters_and_value_domains() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([4.0, 4.0, 2.0]));
    let b = host.part(2, "B", Point3::new(0.0, 0.0, 0.0), Some([2.0, 2.0, 2.0]));
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();

    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    input.add_component(&host, &occ(&a)).unwrap();
    let j = input.add_component(&host, &occ(&b)).unwrap().unwrap();
    {
        let mut c = input.component_mut(j).unwrap();
        c.set_quantity(3).unwrap();
        c.set_priority(ArrangePriority::High).unwrap();
        c.set_is_filler(true).unwrap();
        c.set_rotation(0.25).unwrap();
    }
    input
        .set_plane_envelope(&host, &XY, real(30.0), real(20.0))
        .unwrap();
    input
        .definition_mut()
        .set_grain_direction(Some(real(0.5)))
        .unwrap();
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    let f = features.item(i).unwrap();
    use ArrangeParamRole as R;
    let roles: Vec<_> = f
        .parameters()
        .iter()
        .map(|p| (p.name.as_str(), p.role, p.index, p.expression.as_str()))
        .collect();
    assert_eq!(
        roles,
        vec![
            ("d1", R::GlobalQuantity, 0, "1"),
            // A component with quantity −1 has no quantity parameter.
            ("d2", R::ComponentAngle, 0, "0 rad"),
            ("d3", R::ComponentPriority, 0, "500"),
            ("d4", R::ComponentQuantity, 1, "3"),
            ("d5", R::ComponentAngle, 1, "0.25 rad"),
            // A filler's weight is negated.
            ("d6", R::ComponentPriority, 1, "-300"),
            ("d7", R::OriginXOffset, 0, "0"),
            ("d8", R::OriginYOffset, 0, "0"),
            ("d9", R::Length, 0, "30"),
            ("d10", R::Width, 0, "20"),
            ("d11", R::EnvelopeSpacing, 0, "0"),
            ("d12", R::Quantity, 0, "1"),
            ("d13", R::GrainDirection, 0, "0.5 rad"),
            ("d14", R::ObjectSpacing, 0, "0"),
            ("d15", R::FrameWidth, 0, "0"),
            ("d16", R::PlacementClearance, 0, "0"),
        ]
    );
    let grain = f.parameter(R::GrainDirection).unwrap();
    assert!(
        (evaluate_role(R::GrainDirection, &grain.expression, &ctx(), &NoVariables).unwrap() - 0.5)
            .abs()
            < 1e-15
    );
    // A string grain direction is read in degrees.
    assert!(
        (evaluate_role(R::GrainDirection, "90", &ctx(), &NoVariables).unwrap()
            - std::f64::consts::FRAC_PI_2)
            .abs()
            < 1e-12
    );

    // Value domains are compute errors: the feature is added in error and nothing is solved.
    let mut rect = ArrangeFeatureInput::new(ArrangeSolverType::Rectangular2D);
    rect.add_component(&host, &occ(&a)).unwrap();
    rect.set_plane_envelope(&host, &XY, real(30.0), real(20.0))
        .unwrap();
    let check = |features: &mut ArrangeFeatures,
                 host: &mut TestHost,
                 names: &mut CountingNames,
                 rect: &ArrangeFeatureInput,
                 expected: Option<&str>,
                 what: &str| {
        let i = add(features, rect, host, names).unwrap();
        let f = features.item(i).unwrap();
        let errors: Vec<_> = f
            .messages()
            .iter()
            .filter(|m| m.severity == Severity::Error)
            .map(|m| m.key)
            .collect();
        match expected {
            Some(key) => {
                assert_eq!(errors, vec![key], "{what}");
                assert_eq!(
                    f.health_state(),
                    FeatureHealthState::ErrorFeatureHealthState
                );
                assert_eq!(f.arrange_statistics(), "", "{what}");
            }
            None => assert!(errors.is_empty(), "{what}: {errors:?}"),
        }
    };
    for bad in [0.0, 1.5, -2.0] {
        rect.definition_mut()
            .set_global_quantity(Some(real(bad)))
            .unwrap();
        check(
            &mut features,
            &mut host,
            &mut names,
            &rect,
            Some(keys::INVALID_PARAMETER_COUNT),
            &format!("global {bad}"),
        );
    }
    // −1 is a valid count.
    rect.definition_mut()
        .set_global_quantity(Some(real(-1.0)))
        .unwrap();
    check(
        &mut features,
        &mut host,
        &mut names,
        &rect,
        None,
        "global -1",
    );
    rect.definition_mut()
        .set_global_quantity(Some(real(2.0)))
        .unwrap();
    let h = rect.current_envelope().unwrap().handle();
    for bad in [0.0, -2.0, 2.5] {
        rect.envelope_mut(h)
            .unwrap()
            .set_quantity(Some(real(bad)))
            .unwrap();
        check(
            &mut features,
            &mut host,
            &mut names,
            &rect,
            Some(keys::INVALID_PARAMETER_COUNT),
            &format!("sheets {bad}"),
        );
    }
    rect.envelope_mut(h)
        .unwrap()
        .set_quantity(Some(real(2.0)))
        .unwrap();
    check(
        &mut features,
        &mut host,
        &mut names,
        &rect,
        None,
        "sheets 2",
    );
    let e = rect.envelope_mut(h).unwrap();
    e.set_length(Some(real(0.0))).unwrap();
    check(
        &mut features,
        &mut host,
        &mut names,
        &rect,
        Some(keys::INVALID_PARAMETER_NOT_POSITIVE),
        "length 0",
    );
    let e = rect.envelope_mut(h).unwrap();
    e.set_length(Some(real(30.0))).unwrap();
    e.set_frame_width(Some(real(-0.5))).unwrap();
    check(
        &mut features,
        &mut host,
        &mut names,
        &rect,
        Some(keys::INVALID_PARAMETER_NEGATIVE),
        "frame width",
    );
    let e = rect.envelope_mut(h).unwrap();
    e.set_frame_width(Some(real(0.0))).unwrap();
    // The placement clearance is never checked.
    e.set_placement_clearance(Some(real(-0.5))).unwrap();
    check(
        &mut features,
        &mut host,
        &mut names,
        &rect,
        None,
        "placement clearance",
    );
}

#[test]
fn three_d_solve_places_copies_and_reports() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(1.0, 1.0, 1.0), Some([4.0, 4.0, 2.0]));
    let b = host.part(2, "B", Point3::new(0.0, 0.0, 0.0), Some([4.0, 4.0, 2.0]));
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    let mut input = three_d_input(&mut host, &[a.clone(), b.clone()]);
    let h = input.current_envelope().unwrap().handle();
    input
        .envelope_mut(h)
        .unwrap()
        .set_object_spacing(Some(real(1.0)))
        .unwrap();
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    let f = features.item(i).unwrap();
    assert_eq!(
        f.health_state(),
        FeatureHealthState::HealthyFeatureHealthState
    );
    let results = f.result_envelopes();
    assert_eq!(results.len(), 1);
    assert_eq!(results[0].name, "Envelope1(Qty: 1)");
    let ArrangeResultKind::Box3D { bounding_box } = &results[0].kind else {
        panic!("3D")
    };
    assert_eq!(bounding_box.base, Point3::new(0.0, 0.0, 0.0));
    assert_eq!(bounding_box.edges[2], Vector3::new(0.0, 0.0, 10.0));
    let occ_results = &results[0].occurrences;
    assert_eq!(occ_results.len(), 2);
    // A moves from (1,1,1) to the region origin; B sits 5 cm along X (4 cm + 1 cm spacing).
    assert_eq!(occ_results[0].component, 0);
    assert_eq!(
        occ_results[0].transform.translation(),
        Vector3::new(-1.0, -1.0, -1.0)
    );
    assert_eq!(
        occ_results[1].transform.translation(),
        Vector3::new(5.0, 0.0, 0.0)
    );
    assert_eq!(host.created.len(), 2);
    assert_eq!(occ_results[0].occurrence, host.created[0]);
    let stats = f.arrange_statistics();
    assert!(stats.contains("\"type\": \"3D\""));
    assert!(stats.contains("\"name\": \"Arrange1\""));
    assert_eq!(stat(stats, "Components Arranged").as_deref(), Some("2"));
    assert_eq!(stat(stats, "Arrangement Height").as_deref(), Some("2"));
    assert_eq!(stat(stats, "Components Volume").as_deref(), Some("64"));
    assert_eq!(stat(stats, "Components Unarranged").as_deref(), Some("0"));
}

#[test]
fn three_d_overfill_and_partial_rules() {
    let mut host = TestHost::new();
    let big = host.part(1, "Big", Point3::new(0.0, 0.0, 0.0), Some([9.0, 4.0, 9.0]));
    let other = host.part(
        2,
        "Other",
        Point3::new(0.0, 0.0, 0.0),
        Some([9.0, 4.0, 9.0]),
    );
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();

    let input = three_d_input(&mut host, &[big.clone(), other.clone()]);
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    let f = features.item_mut(i).unwrap();
    let keys_seen: Vec<_> = f.messages().iter().map(|m| (m.key, m.severity)).collect();
    assert!(keys_seen.contains(&(keys::NOT_ENOUGH_ROOM_3D, Severity::Error)));
    assert_eq!(
        f.health_state(),
        FeatureHealthState::ErrorFeatureHealthState
    );
    // The partial placement is kept.
    assert_eq!(f.result_envelopes()[0].occurrences.len(), 1);
    assert_eq!(code(f.unused_components()), 3);
    f.set_rolled_back(true);
    let unused: Vec<_> = f
        .unused_components()
        .unwrap()
        .iter()
        .map(|c| c.occurrence().clone())
        .collect();
    assert_eq!(unused, vec![other.clone()]);

    // Nothing fits and partial is allowed: one message per item, naming it.
    let mut tiny = three_d_input(&mut host, &[big.clone(), other.clone()]);
    let h = tiny.current_envelope().unwrap().handle();
    let e = tiny.envelope_mut(h).unwrap();
    e.set_is_partial_arrange_allowed(true);
    e.set_length(Some(real(1.0))).unwrap();
    let i = add(&mut features, &tiny, &mut host, &mut names).unwrap();
    let f = features.item(i).unwrap();
    let named: Vec<_> = f
        .messages()
        .iter()
        .filter(|m| m.key == keys::ITEM_DOES_NOT_FIT_3D)
        .map(|m| m.detail.clone().unwrap())
        .collect();
    assert_eq!(named, vec!["Big".to_owned(), "Other".to_owned()]);
    assert_eq!(
        stat(f.arrange_statistics(), "Components Arranged").as_deref(),
        Some("0")
    );
}

#[test]
fn three_d_move_mode_and_envelope_placement() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([2.0, 2.0, 2.0]));
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::Box3D);
    input.add_component(&host, &occ(&a)).unwrap();
    let h = input
        .set_3d_envelope(&host, &RAISED, real(10.0), real(10.0), real(10.0))
        .unwrap();
    let e = input.envelope_mut(h).unwrap();
    e.set_origin_x_offset(Some(real(3.0))).unwrap();
    e.set_frame_width(Some(real(1.0))).unwrap();
    e.set_placement_clearance(Some(real(0.5))).unwrap();
    input.set_is_create_copies(false);
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    let f = features.item(i).unwrap();
    assert!(host.created.is_empty());
    assert_eq!(host.moved.len(), 1);
    let r = &f.result_envelopes()[0].occurrences[0];
    assert_eq!(r.occurrence, a);
    // Region starts at (1, 1, 0.5) in the envelope; the envelope sits at x + 3, z + 10.
    assert_eq!(r.transform.translation(), Vector3::new(4.0, 1.0, 10.5));
}

/// Fails unless two points are the same but for rounding.
fn assert_near(a: Point3, b: Point3) {
    assert!(
        (a.x - b.x).abs() < 1e-5 && (a.y - b.y).abs() < 1e-5 && (a.z - b.z).abs() < 1e-5,
        "{a:?} is not {b:?}"
    );
}

fn rect_input(
    host: &mut TestHost,
    part: &OccurrencePath,
    copies: f64,
    sheets: f64,
) -> ArrangeFeatureInput {
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::Rectangular2D);
    input.add_component(host, &occ(part)).unwrap();
    input
        .definition_mut()
        .set_global_quantity(Some(real(copies)))
        .unwrap();
    let h = input
        .set_plane_envelope(host, &XY, real(10.0), real(5.0))
        .unwrap();
    let e = input.envelope_mut(h).unwrap();
    e.set_quantity(Some(real(sheets))).unwrap();
    e.set_envelope_spacing(Some(real(2.0))).unwrap();
    input
}

#[test]
fn two_d_plane_sheets_results_and_statistics() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([4.0, 4.0, 1.0]));
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    let input = rect_input(&mut host, &a, 3.0, -1.0);
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    let f = features.item(i).unwrap();
    assert_eq!(
        f.health_state(),
        FeatureHealthState::HealthyFeatureHealthState
    );
    let results = f.result_envelopes();
    // Two 4×4 squares fit a 10×5 sheet; the third opens a second sheet 12 cm further on.
    assert_eq!(results.len(), 2);
    assert_eq!(results[0].occurrences.len(), 2);
    assert_eq!(results[1].occurrences.len(), 1);
    let ArrangeResultKind::Plane { bounding_box } = results[1].kind else {
        panic!("plane")
    };
    assert_eq!(
        bounding_box,
        Rect2 {
            x: 12.0,
            y: 0.0,
            length: 10.0,
            width: 5.0
        }
    );
    // Squares may be turned, so their centres tell where they are.
    let centre = |sheet: usize, n: usize| {
        results[sheet].occurrences[n]
            .transform
            .transform_point(Point3::new(2.0, 2.0, 0.0))
    };
    assert_near(centre(0, 0), Point3::new(2.0, 2.0, 0.0));
    assert_near(centre(0, 1), Point3::new(6.0, 2.0, 0.0));
    assert_near(centre(1, 0), Point3::new(14.0, 2.0, 0.0));
    let stats = f.arrange_statistics();
    assert!(stats.contains("\"type\": \"2D Rectangular\""));
    assert!(stats.contains("\"name\": \"Arrange1\""));
    assert_eq!(stat(stats, "Components Arranged").as_deref(), Some("3"));
    assert_eq!(stat(stats, "Envelopes Used").as_deref(), Some("2"));

    // One sheet only: the third copy is left over; without partial arrange that is an error.
    let input = rect_input(&mut host, &a, 3.0, 1.0);
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    let f = features.item_mut(i).unwrap();
    assert_eq!(f.result_envelopes().len(), 1);
    assert!(f.messages().iter().any(|m| m.key == keys::NO_ROOM));
    f.set_rolled_back(true);
    // The component received placements for two of its copies, so it is not unused.
    assert!(f.unused_components().unwrap().is_empty());

    let mut partial = rect_input(&mut host, &a, 3.0, 1.0);
    let h = partial.current_envelope().unwrap().handle();
    partial
        .envelope_mut(h)
        .unwrap()
        .set_is_partial_arrange_allowed(true);
    let i = add(&mut features, &partial, &mut host, &mut names).unwrap();
    assert_eq!(
        features.item(i).unwrap().health_state(),
        FeatureHealthState::HealthyFeatureHealthState
    );
}

#[test]
fn two_d_flip_and_profile_envelopes() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([4.0, 4.0, 1.0]));
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    let mut input = rect_input(&mut host, &a, 1.0, -1.0);
    let h = input.current_envelope().unwrap().handle();
    let e = input.envelope_mut(h).unwrap();
    e.set_is_flipped(true).unwrap();
    e.set_placement_clearance(Some(real(1.0))).unwrap();
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    let t = features.item(i).unwrap().result_envelopes()[0].occurrences[0].transform;
    // Flipped about the sheet's X midline: the part lies against the far edge (y = 5), lifted
    // 1 cm on the other side of the plane.
    assert_near(
        t.transform_point(Point3::new(2.0, 2.0, 0.0)),
        Point3::new(2.0, 3.0, -1.0),
    );

    let mut profile = ArrangeFeatureInput::new(ArrangeSolverType::Rectangular2D);
    profile.add_component(&host, &occ(&a)).unwrap();
    profile
        .set_profile_or_face_envelope(&[TRIANGLE_PROFILE, RECT_PROFILE])
        .unwrap();
    let i = add(&mut features, &profile, &mut host, &mut names).unwrap();
    let f = features.item(i).unwrap();
    assert!(
        f.messages()
            .iter()
            .any(|m| m.key == keys::ENVELOPE_INVALID_RECTANGULAR)
    );
    assert!(f.result_envelopes().is_empty());
    assert_eq!(f.arrange_statistics(), "");

    // The true-shape solver does not require rectangles.
    let mut shape = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    shape.add_component(&host, &occ(&a)).unwrap();
    shape.set_profile_or_face_envelope(&[RECT_PROFILE]).unwrap();
    let i = add(&mut features, &shape, &mut host, &mut names).unwrap();
    let f = features.item(i).unwrap();
    assert_eq!(f.result_envelopes().len(), 1);
    assert_eq!(
        f.result_envelopes()[0].kind,
        ArrangeResultKind::ProfileOrFace {
            profile_or_face: RECT_PROFILE
        }
    );
}

#[test]
fn true_shape_rotation_turns_the_part() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([4.0, 2.0, 1.0]));
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    let c = input.add_component(&host, &occ(&a)).unwrap().unwrap();
    input
        .component_mut(c)
        .unwrap()
        .set_rotation(std::f64::consts::FRAC_PI_2)
        .unwrap();
    input
        .definition_mut()
        .set_global_rotation(ArrangeRotationType::NoRotation)
        .unwrap();
    input
        .set_plane_envelope(&host, &XY, real(10.0), real(10.0))
        .unwrap();
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    let t = features.item(i).unwrap().result_envelopes()[0].occurrences[0].transform;
    // Turned back a quarter turn: the 4×2 footprint now spans 2 along X and 4 along Y, its
    // origin at the top left.
    let corner = t.transform_point(Point3::new(4.0, 2.0, 0.0));
    assert!(
        (corner.x - 2.0).abs() < 1e-6 && corner.y.abs() < 1e-6,
        "{corner:?}"
    );
    let origin = t.transform_point(Point3::new(0.0, 0.0, 0.0));
    assert!(
        origin.x.abs() < 1e-6 && (origin.y - 4.0).abs() < 1e-6,
        "{origin:?}"
    );
}

#[test]
fn parts_go_inside_others_only_when_allowed() {
    for allowed in [true, false] {
        let mut host = TestHost::new();
        let ring = host.part(1, "Ring", Point3::new(0.0, 0.0, 0.0), Some([8.0, 8.0, 1.0]));
        let small = host.part(
            2,
            "Small",
            Point3::new(0.0, 0.0, 0.0),
            Some([3.0, 3.0, 1.0]),
        );
        host.outlines = vec![(ring.clone(), vec![square(0.0, 8.0), square(1.0, 6.0)])];
        let mut input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
        input.add_component(&host, &occ(&ring)).unwrap();
        input.add_component(&host, &occ(&small)).unwrap();
        input
            .definition_mut()
            .set_is_part_in_part_allowed(allowed)
            .unwrap();
        input
            .set_plane_envelope(&host, &XY, real(9.0), real(9.0))
            .unwrap();
        let h = input.current_envelope().unwrap().handle();
        input
            .envelope_mut(h)
            .unwrap()
            .set_quantity(Some(real(-1.0)))
            .unwrap();
        let mut features = ArrangeFeatures::default();
        let mut names = CountingNames::default();
        let i = add(&mut features, &input, &mut host, &mut names).unwrap();
        let sheets = features.item(i).unwrap().result_envelopes().len();
        assert_eq!(sheets, if allowed { 1 } else { 2 }, "allowed: {allowed}");
    }
}

#[test]
fn a_changed_hole_is_arranged_again() {
    let mut host = TestHost::new();
    let ring = host.part(1, "Ring", Point3::new(0.0, 0.0, 0.0), Some([8.0, 8.0, 1.0]));
    let small = host.part(
        2,
        "Small",
        Point3::new(0.0, 0.0, 0.0),
        Some([3.0, 3.0, 1.0]),
    );
    host.outlines = vec![(ring.clone(), vec![square(0.0, 8.0), square(1.0, 6.0)])];
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    input.add_component(&host, &occ(&ring)).unwrap();
    input.add_component(&host, &occ(&small)).unwrap();
    let h = input
        .set_plane_envelope(&host, &XY, real(9.0), real(9.0))
        .unwrap();
    let e = input.envelope_mut(h).unwrap();
    e.set_quantity(Some(real(-1.0))).unwrap();
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    assert_eq!(features.item(i).unwrap().result_envelopes().len(), 1);
    // The small part no longer fits the hole.
    host.outlines[0].1[1] = square(3.0, 2.0);
    let f = features.item_mut(i).unwrap();
    f.compute(
        &mut host,
        &ctx(),
        &NoVariables,
        &mut VoxelBoxPacker,
        &mut NestingSheetPacker,
    );
    assert_eq!(f.result_envelopes().len(), 2);
}

#[test]
fn parts_stay_inside_an_envelope_seen_from_behind() {
    for flipped in [false, true] {
        let mut host = TestHost::new();
        let bar = host.part(1, "Bar", Point3::new(0.0, 0.0, 0.0), Some([8.0, 2.0, 1.0]));
        let mut input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
        input.add_component(&host, &occ(&bar)).unwrap();
        input
            .definition_mut()
            .set_global_rotation(ArrangeRotationType::NoRotation)
            .unwrap();
        let h = input.set_profile_or_face_envelope(&[L_PROFILE]).unwrap();
        let e = input.envelope_mut(h).unwrap();
        e.set_is_flipped(flipped).unwrap();
        let mut features = ArrangeFeatures::default();
        let mut names = CountingNames::default();
        let i = add(&mut features, &input, &mut host, &mut names).unwrap();
        let t = features.item(i).unwrap().result_envelopes()[0].occurrences[0].transform;
        for (x, y) in [(0.0, 0.0), (8.0, 0.0), (8.0, 2.0), (0.0, 2.0)] {
            // Only the bottom leg is long enough.
            let p = t.transform_point(Point3::new(x, y, 0.0));
            assert!(
                p.x > -1e-5 && p.x < 10.0 + 1e-5 && p.y > -1e-5 && p.y < 4.0 + 1e-5,
                "flipped {flipped}: {p:?}"
            );
        }
    }
}

#[test]
fn rollback_gating_editing_and_recompute() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([4.0, 4.0, 1.0]));
    let b = host.part(2, "B", Point3::new(0.0, 0.0, 0.0), Some([4.0, 4.0, 1.0]));
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    let input = rect_input(&mut host, &a, 1.0, -1.0);
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    let f = features.item_mut(i).unwrap();
    assert_eq!(code(f.definition_2d()), 3);
    assert_eq!(code(f.arrange_components()), 3);
    assert_eq!(code(f.envelope_definition()), 3);
    assert_eq!(code(f.is_partial_arrange_allowed()), 3);
    assert_eq!(code(f.add_component(&host, &occ(&b))), 3);
    assert_eq!(f.result_envelopes().len(), 1);
    f.set_rolled_back(true);
    assert_eq!(
        f.envelope_definition().unwrap(),
        &EnvelopeSpec::Plane { plane: XY }
    );
    assert!(!f.is_recompute_pending());
    f.add_component(&host, &occ(&b)).unwrap();
    assert!(f.is_recompute_pending());
    f.set_global_rotation(ArrangeRotationType::Global).unwrap();
    f.set_global_rotation(ArrangeRotationType::NoRotation)
        .unwrap();
    assert_eq!(code(f.set_plane(&host, &RECT_PROFILE)), 3);
    assert_eq!(code(f.set_profiles_and_faces(&[RECT_PROFILE])), 3);

    // Parameter edits need no rollback and are checked.
    f.set_rolled_back(false);
    use ArrangeParamRole as R;
    assert_eq!(
        code(f.set_parameter_expression(R::Height, "1", &ctx(), &NoVariables)),
        3
    );
    assert_eq!(
        code(f.set_parameter_expression(R::Length, "3 kg", &ctx(), &NoVariables)),
        3
    );
    // Value domains are checked by the recompute, not by the edit.
    f.set_parameter_expression(R::Quantity, "0", &ctx(), &NoVariables)
        .unwrap();
    f.set_parameter_expression(R::Quantity, "-1", &ctx(), &NoVariables)
        .unwrap();
    f.set_parameter_expression(R::Length, "200 mm", &ctx(), &NoVariables)
        .unwrap();
    assert_eq!(f.parameter(R::Length).unwrap().expression, "200 mm");

    let first_copy = host.created[0].clone();
    f.compute(
        &mut host,
        &ctx(),
        &NoVariables,
        &mut VoxelBoxPacker,
        &mut NestingSheetPacker,
    );
    assert!(!f.is_recompute_pending());
    assert_eq!(host.removed, vec![first_copy]);
    // Both parts now sit on one 20 cm sheet.
    assert_eq!(f.result_envelopes().len(), 1);
    assert_eq!(f.result_envelopes()[0].occurrences.len(), 2);
    f.set_result_envelope_name(0, "Sheet A").unwrap();
    assert_eq!(f.result_envelopes()[0].name, "Sheet A");
    assert_eq!(code(f.set_result_envelope_name(4, "x")), 3);
}

#[test]
fn arrange_input_defaults() {
    let host = TestHost::new();
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    let h = input
        .set_plane_envelope(&host, &XY, real(1.0), real(1.0))
        .unwrap();
    let e = input.envelope(h).unwrap();
    assert!(!e.is_partial_arrange_allowed());
    assert!(!e.is_flipped().unwrap());
    // Unset values read back as null and are created at 0 (one sheet for the quantity).
    assert_eq!(e.frame_width(), None);
    assert_eq!(e.object_spacing(), None);
    assert_eq!(e.placement_clearance(), None);
    assert_eq!(e.envelope_spacing().unwrap(), None);
    assert_eq!(e.quantity().unwrap(), None);
    assert_eq!(input::DEFAULT_CLEARANCE, 0.0);
    assert_eq!(input::DEFAULT_SHEET_QUANTITY, 1.0);
    assert_eq!(input::DEFAULT_PRIORITY, ArrangePriority::Medium);
    assert_eq!(feature::priority_weight(ArrangePriority::VeryHigh), 100);
    assert_eq!(feature::priority_weight(ArrangePriority::VeryLow), 900);
}

#[test]
fn arrange_setters_accept_what_compute_checks() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([1.0, 1.0, 1.0]));
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    input
        .set_3d_envelope(&host, &XY, real(1.0), real(1.0), real(1.0))
        .unwrap();
    input
        .definition_mut()
        .set_global_rotation(ArrangeRotationType::Global)
        .unwrap();
    assert_eq!(
        input.definition().global_rotation().unwrap(),
        ArrangeRotationType::Global
    );
    input.add_component(&host, &occ(&a)).unwrap().unwrap();
    assert_eq!(input.add_component(&host, &occ(&a)).unwrap(), None);
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    // The only envelope is a 3D one, which a 2D arrangement does not use.
    assert_eq!(code(add(&mut features, &input, &mut host, &mut names)), 3);
    // With every component excluded there is nothing to arrange.
    let mut none = ArrangeFeatureInput::new(ArrangeSolverType::Rectangular2D);
    let i = none.add_component(&host, &occ(&a)).unwrap().unwrap();
    none.set_plane_envelope(&host, &XY, real(10.0), real(10.0))
        .unwrap();
    let f = add(&mut features, &none, &mut host, &mut names).unwrap();
    let f = features.item_mut(f).unwrap();
    f.set_rolled_back(true);
    f.delete_component(i).unwrap();
    f.compute(
        &mut host,
        &ctx(),
        &NoVariables,
        &mut VoxelBoxPacker,
        &mut NestingSheetPacker,
    );
    let errors: Vec<_> = f.messages().iter().map(|m| (m.key, m.severity)).collect();
    assert_eq!(errors, vec![(keys::NO_SHAPES, Severity::Error)]);
}

#[test]
fn arrange_parameter_names_continue_across_features() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([1.0, 1.0, 1.0]));
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    let input = three_d_input(&mut host, &[a]);
    add(&mut features, &input, &mut host, &mut names).unwrap();
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    let f = features.item(i).unwrap();
    assert_eq!(f.name(), "Arrange2");
    assert_eq!(f.parameters()[0].name, "d10");
    assert_eq!(f.parameters()[0].role, ArrangeParamRole::OriginXOffset);
    assert_eq!(f.result_envelopes()[0].name, "Envelope1(Qty: 1)");
    assert_eq!(envelope_name(3, 2), "Envelope3(Qty: 2)");
}

#[test]
fn arrange_statistics_number_writer() {
    let doc = statistics_3d(
        "Arrange1",
        &report::Stats3D {
            part_number: 1,
            build_height: 1.0,
            volume: 1.0,
            envelope_mm: [10.0, 10.0, 10.0],
            total_items: 1,
        },
    );
    assert!(doc.starts_with("{\n    \"name\": \"Arrange1\",\n    \"statistics\": {\n"));
    assert_eq!(stat(&doc, "Density by Volume").as_deref(), Some("100"));
    assert_eq!(format_number(1e17), "1e+17");
    assert_eq!(format_number(1e16), "10000000000000000");
    assert_eq!(format_number(0.0001), "0.0001");
    assert_eq!(format_number(0.00001), "1e-05");
}

#[test]
fn profile_envelope_entries_are_checked_by_compute() {
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([1.0, 1.0, 1.0]));
    let mut input = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    // A profile whose sketch holds other profiles is accepted by the setter.
    input
        .set_profile_or_face_envelope(&[SHARED_PROFILE])
        .unwrap();
    input
        .set_profile_or_face_envelope(&[RECT_PROFILE, FLAT_FACE])
        .unwrap();
    // An edge is accepted by the setter and refused by compute.
    let mut edge = ArrangeFeatureInput::new(ArrangeSolverType::TrueShape2D);
    edge.add_component(&host, &occ(&a)).unwrap();
    edge.set_profile_or_face_envelope(&[EDGE]).unwrap();
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    let i = add(&mut features, &edge, &mut host, &mut names).unwrap();
    let f = features.item(i).unwrap();
    assert!(
        f.messages()
            .iter()
            .any(|m| m.key == keys::ENVELOPE_TYPE_INVALID && m.severity == Severity::Error)
    );
    assert!(f.result_envelopes().is_empty());
}

#[test]
fn three_d_region_and_missing_bodies() {
    // Frame width insets X and Y on both sides, the placement clearance lifts the floor and
    // the ceiling clearance lowers the top (cm in, mm out).
    assert_eq!(
        usable_region(10.0, 5.0, 10.0, 1.0, 2.0, 6.0),
        ([10.0, 10.0, 20.0], [90.0, 40.0, 40.0])
    );
    assert!(region_is_usable([10.0, 10.0, 20.0], [90.0, 40.0, 40.0]));
    assert!(!region_is_usable([10.0, 10.0, 20.0], [90.0, 40.0, 20.0]));

    // A part without bodies is an error that stops the whole solve: nothing is placed and
    // every component is unused.
    let mut host = TestHost::new();
    let a = host.part(1, "A", Point3::new(0.0, 0.0, 0.0), Some([2.0, 2.0, 2.0]));
    let empty = host.part(2, "E", Point3::new(0.0, 0.0, 0.0), None);
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    let mut input = three_d_input(&mut host, &[a.clone(), empty.clone()]);
    let h = input.current_envelope().unwrap().handle();
    input
        .envelope_mut(h)
        .unwrap()
        .set_is_partial_arrange_allowed(true);
    let idx = add(&mut features, &input, &mut host, &mut names).unwrap();
    let f = features.item_mut(idx).unwrap();
    let messages: Vec<_> = f
        .messages()
        .iter()
        .map(|m| (m.key, m.severity, m.occurrence.clone()))
        .collect();
    assert_eq!(
        messages,
        vec![(keys::BODY_MISSING_3D, Severity::Error, Some(empty.clone()))]
    );
    assert_eq!(
        f.health_state(),
        FeatureHealthState::ErrorFeatureHealthState
    );
    assert!(f.result_envelopes().is_empty());
    assert!(host.created.is_empty());
    f.set_rolled_back(true);
    let unused: Vec<_> = f
        .unused_components()
        .unwrap()
        .iter()
        .map(|c| c.occurrence().clone())
        .collect();
    assert_eq!(unused, vec![a, empty]);
}

#[test]
fn three_d_placements_follow_the_voxel_scan_in_component_order() {
    // No spacing: 1 mm cells and no growth, so each part starts at the next free cell
    // along X; results are listed in component order.
    let mut host = TestHost::new();
    let parts: Vec<_> = (1..=3)
        .map(|i| host.part(i, "P", Point3::new(0.0, 0.0, 0.0), Some([3.0, 3.0, 3.0])))
        .collect();
    let mut features = ArrangeFeatures::default();
    let mut names = CountingNames::default();
    let input = three_d_input(&mut host, &parts);
    let i = add(&mut features, &input, &mut host, &mut names).unwrap();
    let got: Vec<_> = features.item(i).unwrap().result_envelopes()[0]
        .occurrences
        .iter()
        .map(|r| (r.component, r.transform.translation()))
        .collect();
    assert_eq!(
        got,
        vec![
            (0, Vector3::new(0.0, 0.0, 0.0)),
            (1, Vector3::new(3.0, 0.0, 0.0)),
            (2, Vector3::new(6.0, 0.0, 0.0)),
        ]
    );
}

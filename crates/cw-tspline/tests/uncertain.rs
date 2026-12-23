//! Behaviour of the public API on the default primitives: error codes,
//! naming, cage numbering and the TSM text, relationships and the editing
//! operations, with their expected values.
//!
//! The default box is 2 × 3 × 4 cm with face counts 2, 2, 2 at the identity
//! frame, so its lattice points are (i, 1.5j, 2k) for i, j, k in 0..2. The
//! default plane is 1 × 1 cm with one face.
use cw_math::{Matrix4, Point3, Vector3};
use cw_tspline::error::GenericErrorCode;
use cw_tspline::tsm::{TsmErrorKind, decode_cage, read_tsm, write_tsm};
use cw_tspline::{
    BodiesOwner, BoxInput, Cage, CageVertexId, Design, EditFormInput, Entity, EntityTarget,
    FaceCorner, FormAddFaceInput, FormEdgeInsertionSide, FormFeatureHandle, FormInsertEdgeInput,
    FormInsertionMode, FormSubdivideInput, KERNEL_REFUSAL_TEXT, PlaneInput, RelationshipType,
    ShapeInput, SphereInput, TorusInput, TsplineBodies,
};

fn frame() -> (Option<Point3>, Option<Vector3>, Option<Vector3>) {
    (Some(Point3::ORIGIN), Some(Vector3::X), Some(Vector3::Y))
}

/// The default box of the pins: sizes 2 × 3 × 4 cm, face counts 2, 2, 2, at
/// the identity frame.
fn box_input() -> BoxInput {
    let (origin, x, y) = frame();
    BoxInput::new(origin, x, y, 2.0, 3.0, 4.0).expect("valid")
}

/// The default plane of the pins: 1 × 1 cm with one face, at the identity
/// frame.
fn plane_input() -> PlaneInput {
    let (origin, x, y) = frame();
    let mut input = PlaneInput::new(origin, x, y, 1.0, 1.0).expect("valid");
    input.x_face_count = 1;
    input.y_face_count = 1;
    input
}

fn collection() -> TsplineBodies {
    TsplineBodies::new(
        Design::new(true),
        BodiesOwner::FormFeature(FormFeatureHandle::new(1)),
    )
}

fn create(collection: &mut TsplineBodies, input: ShapeInput) {
    collection
        .add_by_shape_input(Some(&input))
        .expect("created");
}

fn create_box(collection: &mut TsplineBodies) {
    create(collection, ShapeInput::Box(box_input()));
}

fn code<T: std::fmt::Debug>(result: Result<T, cw_tspline::TsplineError>) -> GenericErrorCode {
    result.expect_err("an error").code()
}

/// The vertex of the cage at a position.
fn vertex_at(cage: &Cage, p: Point3) -> CageVertexId {
    cage.vertices()
        .find(|v| v.position().distance_to(p) < 1e-9)
        .expect("a vertex at the position")
        .id()
}

// ---------------------------------------------------------------------------
// Active regressions
// ---------------------------------------------------------------------------

/// Caller mistakes are code 3, internal failures code 2; the message
/// text is this crate's own.
#[test]
fn error_codes_are_settled() {
    let (origin, x, y) = frame();
    let error = BoxInput::new(None, x, y, 1.0, 1.0, 1.0).unwrap_err();
    assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
    let mut input = BoxInput::new(origin, x, y, 1.0, 1.0, 1.0).expect("valid");
    assert!(!input.set_x_size(0.0));
    let mut collection = collection();
    assert_eq!(
        code(collection.add_by_shape_input(None)),
        GenericErrorCode::BadApiCallError
    );
    let error = collection.item(99).unwrap_err();
    assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
    assert!(!error.message().is_empty());
    // A missing kernel surface is internal: code 2.
    create_box(&mut collection);
    let body = &mut collection.bodies_mut()[0];
    body.clear_kernel_surface();
    assert_eq!(
        code(body.get_tsm_description()),
        GenericErrorCode::InternalValidationError
    );
}

/// Rename rules: null and empty names are code 3 and a failed rename request
/// is code 2. A whitespace-only name is kept exactly; a name another body
/// carries is stored with the smallest free " (k)" suffix; the derived body
/// takes a user-set name at the feature's next compute; undo restores the
/// earlier name.
#[test]
fn rename_rules() {
    let mut collection = collection();
    create_box(&mut collection);
    create_box(&mut collection);
    {
        let body = &mut collection.bodies_mut()[0];
        let (ok, error) = body.set_name(None);
        assert!(!ok);
        assert_eq!(error.unwrap().code(), GenericErrorCode::BadApiCallError);
        let (ok, error) = body.set_name(Some(""));
        assert!(!ok);
        assert_eq!(error.unwrap().code(), GenericErrorCode::BadApiCallError);
        assert!(body.set_name(Some("  ")).0);
        assert_eq!(body.name(), "  ");
        body.set_rename_request(Err("the request failed".to_string()));
        let (ok, error) = body.set_name(Some("X"));
        assert!(!ok);
        assert_eq!(
            error.unwrap().code(),
            GenericErrorCode::InternalValidationError
        );
        body.set_rename_request(Ok(()));
        body.set_b_rep_body(Some(cw_brep::BRepBody::new_empty()));
        assert_eq!(body.b_rep_body().unwrap().name(), "  ");
    }
    assert!(collection.bodies_mut()[1].set_name(Some("Dup")).0);
    assert!(collection.bodies_mut()[0].set_name(Some("Dup")).0);
    assert_eq!(collection.item(0).unwrap().name(), "Dup (1)");
    assert_eq!(collection.item(1).unwrap().name(), "Dup");
    // The derived body follows only when the feature computes.
    assert_eq!(collection.bodies()[0].b_rep_body().unwrap().name(), "  ");
    collection.bodies_mut()[0].set_b_rep_body(Some(cw_brep::BRepBody::new_empty()));
    assert_eq!(
        collection.bodies()[0].b_rep_body().unwrap().name(),
        "Dup (1)"
    );
    assert!(collection.undo());
    assert_eq!(collection.item(0).unwrap().name(), "  ");
}
/// Face lists hold ids of their own cage, the box faces are
/// wound outward, and ids are cage-scoped: one body's ids never resolve on
/// another body.
#[test]
fn face_lists_resolve_on_their_own_cage() {
    let mut collection = collection();
    create_box(&mut collection);
    create_box(&mut collection);
    let (a, b) = (collection.item(0).unwrap(), collection.item(1).unwrap());
    for face in a.cage().faces() {
        assert_eq!(face.vertices().len(), 4);
        assert!(face.edges().iter().all(|&e| a.edge(e).is_some()));
        assert!(face.vertices().iter().all(|&v| a.vertex(v).is_some()));
        assert!(face.edges().iter().all(|&e| b.edge(e).is_none()));
        // Outward winding: the loop normal points away from the centre.
        let p: Vec<Point3> = face
            .vertices()
            .iter()
            .map(|&v| a.vertex(v).unwrap().position())
            .collect();
        let normal = (p[1] - p[0]).cross(p[2] - p[0]);
        let centre = Point3::new(1.0, 1.5, 2.0);
        assert!(normal.dot(p[0] - centre) > 0.0);
    }
}

/// `sideCount` counts the corners of the face, not
/// the T-junction vertices on its sides.
#[test]
fn side_count_excludes_t_junctions() {
    let mut collection = collection();
    let (origin, x, y) = frame();
    let mut plane = PlaneInput::new(origin, x, y, 2.0, 1.0).expect("valid");
    plane.x_face_count = 2;
    plane.y_face_count = 1;
    create(&mut collection, ShapeInput::Plane(plane));
    let left = {
        let cage = collection.item(0).unwrap().cage();
        let left = vertex_at(cage, Point3::new(0.0, 0.0, 0.0));
        cage.vertex_faces(left)[0]
    };
    let mut manager = collection.manager();
    let input = FormSubdivideInput::new(vec![Entity::face(left)], 2, 2).unwrap();
    let (ok, error) = manager.subdivide(&input);
    assert!(ok, "{error:?}");
    drop(manager);
    let cage = collection.item(0).unwrap().cage();
    let right = cage
        .faces()
        .find(|f| f.t_junctions().len() == 1)
        .expect("the neighbour carries the new side vertex as a T-junction");
    assert_eq!(right.vertices().len(), 5);
    assert_eq!(right.side_count(), 4);
}

/// Bodies are in creation order; out-of-range indices are code 3;
/// every body's cage numbers its own entities from 0.
#[test]
fn collection_and_cage_index_order() {
    let mut collection = collection();
    for _ in 0..3 {
        create_box(&mut collection);
    }
    assert_eq!(collection.count(), 3);
    for (i, name) in ["Body1", "Body2", "Body3"].iter().enumerate() {
        assert_eq!(collection.item(i).unwrap().name(), *name);
    }
    assert_eq!(code(collection.item(3)), GenericErrorCode::BadApiCallError);
    for body in collection.bodies() {
        let cage = body.cage();
        let face = cage.face_id(0).expect("face 0");
        assert!(body.face(face).is_some());
        assert_eq!(cage.faces().next().unwrap().id().index(), 0);
    }
}

/// The owner gate is the only refusal channel ahead of the input
/// checks; there is no edit-state check, and the derived body stays null
/// until it is associated.
#[test]
fn owner_gates_without_edit_state_checks() {
    let mut parametric = TsplineBodies::new(Design::new(false), BodiesOwner::Component);
    assert_eq!(
        code(parametric.add_by_shape_input(Some(&ShapeInput::Box(box_input())))),
        GenericErrorCode::BadApiCallError
    );
    let mut direct = TsplineBodies::new(Design::new(true), BodiesOwner::Component);
    create_box(&mut direct);
    let face = Entity::face(direct.item(0).unwrap().cage().face_id(0).unwrap());
    let input = EditFormInput::new(vec![face], Matrix4::IDENTITY).unwrap();
    assert!(direct.manager().edit_form(&input).0);
    assert!(direct.item(0).unwrap().b_rep_body().is_none());
    // A parametric design's FormFeature collection creates and edits.
    let mut feature = TsplineBodies::new(
        Design::new(false),
        BodiesOwner::FormFeature(FormFeatureHandle::new(2)),
    );
    create_box(&mut feature);
    let face = Entity::face(feature.item(0).unwrap().cage().face_id(0).unwrap());
    let input = EditFormInput::new(vec![face], Matrix4::IDENTITY).unwrap();
    assert!(feature.manager().edit_form(&input).0);
}

/// The TSM basics — the tag, forced G1 caps, byte-exact round
/// trips, a bad-tag refusal for a wrong tag — and an import that rebuilds the cage.
#[test]
fn tsm_settled_items_and_nonempty_import() {
    let mut collection = collection();
    create_box(&mut collection);
    let body = collection.item(0).unwrap();
    let description = body.get_tsm_description().expect("description");
    assert!(description.starts_with("#TS0200"));
    assert!(description.contains("G1CAPS"));
    let surface = read_tsm(&description).expect("read");
    assert_eq!(write_tsm(&surface), description);
    assert_eq!(
        read_tsm("not a tsm file at all").unwrap_err().kind(),
        TsmErrorKind::BadTag
    );
    let source = decode_cage(&surface).expect("decode");
    assert_eq!(source, *body.cage());
    let imported = collection
        .add_by_tsm_description(Some(&description))
        .expect("import");
    assert_eq!(*imported.cage(), source);
    assert!(imported.cage().vertex_count() > 0);
}

/// The kernel bounds refuse with code 3 and create nothing; a
/// torus with `minorRadius ≥ majorRadius` builds, and so do an infinite box
/// size and an infinite plane size (sizes are only checked for > 0; the cage
/// they build is not finite).
#[test]
fn kernel_limits_and_unusual_inputs() {
    let (origin, x, y) = frame();
    let mut collection = collection();
    let torus = TorusInput::new(origin, x, y, 1.0, 5.0).expect("valid");
    create(&mut collection, ShapeInput::Torus(torus));
    assert!(collection.item(0).unwrap().cage().vertex_count() > 0);
    let built = [
        ShapeInput::Box(BoxInput::new(origin, x, y, f64::INFINITY, 1.0, 1.0).unwrap()),
        ShapeInput::Plane(PlaneInput::new(origin, x, y, f64::INFINITY, 2.0).unwrap()),
    ];
    for input in built {
        let body = collection
            .add_by_shape_input(Some(&input))
            .expect("created");
        assert!(!body.cage().is_finite());
    }
    assert_eq!(collection.count(), 3);
    let refused = [
        ShapeInput::Sphere(SphereInput::new(origin, x, y, 0.0005).unwrap()),
        ShapeInput::Sphere(SphereInput::new(origin, x, y, 1.0e8 + 1.0).unwrap()),
    ];
    for input in refused {
        let error = collection.add_by_shape_input(Some(&input)).unwrap_err();
        assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
        assert_eq!(error.message(), KERNEL_REFUSAL_TEXT);
        assert_eq!(collection.count(), 3);
    }
}

/// The relationship types walk the cage. Grow adds every face
/// sharing a vertex with the input (and keeps the input), Invert is the
/// complement, a Ring is closed under Ring, and a directional step that
/// cannot be made returns the inputs.
#[test]
fn relationships_walk_the_cage() {
    let mut collection = collection();
    create_box(&mut collection);
    let (face, edge, corner) = {
        let cage = collection.item(0).unwrap().cage();
        (
            Entity::face(cage.face_id(0).unwrap()),
            Entity::edge(cage.edge_id(0).unwrap()),
            Entity::vertex(vertex_at(cage, Point3::new(2.0, 3.0, 4.0))),
        )
    };
    let manager = collection.manager();
    let grown = manager
        .get_related_entities(&[face], RelationshipType::Grow, None)
        .unwrap();
    assert_eq!(grown.len(), 8);
    assert_eq!(grown[0], face);
    let inverted = manager
        .get_related_entities(&[face], RelationshipType::Invert, None)
        .unwrap();
    assert_eq!(inverted.len(), 23);
    assert!(!inverted.contains(&face));
    let ring = manager
        .get_related_entities(&[edge], RelationshipType::Ring, None)
        .unwrap();
    assert!(ring.len() >= 4 && ring.contains(&edge));
    for member in &ring {
        let again = manager
            .get_related_entities(&[*member], RelationshipType::Ring, None)
            .unwrap();
        let mut a: Vec<_> = again.iter().map(|e| format!("{e:?}")).collect();
        let mut b: Vec<_> = ring.iter().map(|e| format!("{e:?}")).collect();
        a.sort();
        b.sort();
        assert_eq!(a, b);
    }
    let stuck = manager
        .get_related_entities(&[corner], RelationshipType::NextX, None)
        .unwrap();
    assert_eq!(stuck, vec![corner]);
    // Input checks (§6.2): empty, mixed and body inputs are code 3.
    let serial = manager.bodies().next().unwrap().serial();
    for entities in [vec![], vec![face, edge], vec![Entity::body(serial)]] {
        assert_eq!(
            code(manager.get_related_entities(&entities, RelationshipType::Grow, None)),
            GenericErrorCode::BadApiCallError
        );
    }
}

/// `insertEdge` takes the input object, refuses an exact distance
/// outside (−1, 1) before anything changes and returns the new edges; the
/// whole insertion is one undo step.
#[test]
fn insert_edge_returns_the_new_edges() {
    let mut collection = collection();
    create_box(&mut collection);
    let (edge, faces) = {
        let cage = collection.item(0).unwrap().cage();
        (Entity::edge(cage.edge_id(0).unwrap()), cage.face_count())
    };
    let before = collection.item(0).unwrap().cage().clone();
    let mut manager = collection.manager();
    let mut exact = FormInsertEdgeInput::new(vec![edge], 1.0).unwrap();
    exact.insertion_mode = FormInsertionMode::Exact;
    let (edges, error) = manager.insert_edge(&exact);
    assert!(edges.is_empty());
    assert_eq!(error.unwrap().code(), GenericErrorCode::BadApiCallError);
    let mut input = FormInsertEdgeInput::new(vec![edge], 0.5).unwrap();
    input.insertion_side = FormEdgeInsertionSide::Single;
    let (edges, error) = manager.insert_edge(&input);
    assert!(error.is_none(), "{error:?}");
    assert!(!edges.is_empty());
    assert!(!edges.contains(&edge));
    drop(manager);
    assert!(collection.item(0).unwrap().cage().face_count() > faces);
    assert!(collection.undo());
    assert_eq!(collection.item(0).unwrap().cage().clone(), before);
}

/// Every body gets a token from its design that
/// resolves back to it; a proxy has its own token.
#[test]
fn entity_tokens_resolve() {
    let mut collection = collection();
    create_box(&mut collection);
    create_box(&mut collection);
    let design = collection.design().clone();
    let (a, b) = (collection.item(0).unwrap(), collection.item(1).unwrap());
    assert_ne!(a.entity_token(), b.entity_token());
    assert_eq!(
        design.find_entity_by_token(a.entity_token()),
        Some(Entity::body(a.serial()))
    );
    let occurrence = design.add_occurrence(Matrix4::IDENTITY).unwrap();
    let proxy = a.proxy_entity_token(occurrence);
    assert_ne!(proxy, a.entity_token());
    assert_eq!(
        design.find_entity_by_token(&proxy),
        Some(Entity::body(a.serial()).in_occurrence(occurrence))
    );
}

/// Handles of entities an edit keeps stay valid;
/// handles of entities an undo removes report a deleted object (code 4).
#[test]
fn handles_after_edit_and_undo() {
    let mut collection = collection();
    create_box(&mut collection);
    let (serial, edge) = {
        let body = collection.item(0).unwrap();
        (body.serial(), Entity::edge(body.cage().edge_id(0).unwrap()))
    };
    assert!(
        collection.bodies_mut()[0]
            .move_by(Vector3::new(1.0, 2.0, 3.0))
            .0
    );
    let input = FormInsertEdgeInput::new(vec![edge], 0.5).unwrap();
    let (new_edges, _) = collection.manager().insert_edge(&input);
    assert!(!new_edges.is_empty());
    let body = collection.item(0).unwrap();
    assert_eq!(body.serial(), serial);
    let EntityTarget::Edge(id) = edge.target else {
        unreachable!()
    };
    assert!(body.edge(id).is_some());
    assert!(collection.undo());
    let manager = collection.manager();
    assert_eq!(
        code(manager.get_related_entities(&new_edges[..1], RelationshipType::Grow, None)),
        GenericErrorCode::UnderlyingObjectDeletedError
    );
    assert!(
        manager
            .get_related_entities(&[edge], RelationshipType::Grow, None)
            .is_ok()
    );
}

/// The edge's smooth geometry runs from its start vertex to its
/// end vertex on the limit surface.
#[test]
fn smooth_geometry_runs_start_to_end() {
    let mut collection = collection();
    create_box(&mut collection);
    let body = collection.item(0).unwrap();
    for edge in body.cage().edges() {
        let curve = body.edge_smooth_geometry(edge.id()).unwrap();
        let points = curve.control_points();
        assert_eq!(
            points[0],
            body.vertex_smooth_geometry(edge.start()).unwrap()
        );
        assert_eq!(
            *points.last().unwrap(),
            body.vertex_smooth_geometry(edge.end()).unwrap()
        );
    }
}

/// `parentFormFeature` follows the collection's owner; a
/// Component-owned body has no feature reference (code 2).
#[test]
fn parent_form_feature_follows_the_owner() {
    let mut collection = collection();
    create_box(&mut collection);
    let (feature, error) = collection.item(0).unwrap().parent_form_feature();
    assert_eq!(feature, Some(FormFeatureHandle::new(1)));
    assert!(error.is_none());
    let mut direct = TsplineBodies::new(Design::new(true), BodiesOwner::Component);
    create_box(&mut direct);
    let (feature, error) = direct.item(0).unwrap().parent_form_feature();
    assert!(feature.is_none());
    assert_eq!(
        error.unwrap().code(),
        GenericErrorCode::InternalValidationError
    );
}

/// A non-null `snapDirection` must be a transform without scaling,
/// even when object snap is off.
#[test]
fn snap_direction_validation() {
    let mut collection = collection();
    create_box(&mut collection);
    let face = Entity::face(collection.item(0).unwrap().cage().face_id(0).unwrap());
    let mut manager = collection.manager();
    let mut input = EditFormInput::new(vec![face], Matrix4::IDENTITY).unwrap();
    input.snap_direction = Some(Matrix4::from_coordinate_system(
        Point3::ORIGIN,
        Vector3::X,
        Vector3::Y,
        Vector3::Z,
    ));
    assert!(manager.edit_form(&input).0);
    for (x, y) in [
        (Vector3::ZERO, Vector3::Y),
        (Vector3::X, Vector3::new(1.0, 1.0, 0.0)),
        (Vector3::X * 2.0, Vector3::Y * 2.0),
    ] {
        input.snap_direction = Some(Matrix4::from_coordinate_system(
            Point3::ORIGIN,
            x,
            y,
            x.cross(y),
        ));
        let (ok, error) = manager.edit_form(&input);
        assert!(!ok);
        assert_eq!(error.unwrap().code(), GenericErrorCode::BadApiCallError);
    }
}

// ---------------------------------------------------------------------------
// Behaviour on the default primitives
// ---------------------------------------------------------------------------

/// A box lattice point: x in cm, y in steps of 1.5 cm, z in steps of 2 cm.
fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

/// The face whose corner centroid is at a point.
fn face_at(cage: &Cage, centre: Point3) -> Entity {
    let face = cage
        .faces()
        .find(|f| {
            let corners = f.vertices();
            let n = corners.len() as f64;
            let sum = corners.iter().fold(Vector3::ZERO, |acc, &v| {
                acc + (cage.vertex(v).unwrap().position() - Point3::ORIGIN)
            });
            (Point3::ORIGIN + sum * (1.0 / n)).distance_to(centre) < 1e-9
        })
        .unwrap_or_else(|| panic!("a face centred at {centre:?}"));
    Entity::face(face.id())
}

/// The edge joining two positions, in either direction.
fn edge_at(cage: &Cage, a: Point3, b: Point3) -> Entity {
    let (va, vb) = (vertex_at(cage, a), vertex_at(cage, b));
    let edge = cage
        .edges()
        .find(|e| (e.start() == va && e.end() == vb) || (e.start() == vb && e.end() == va))
        .unwrap_or_else(|| panic!("an edge {a:?}–{b:?}"));
    Entity::edge(edge.id())
}

fn v_at(cage: &Cage, at: Point3) -> Entity {
    Entity::vertex(vertex_at(cage, at))
}

/// A geometric key for an entity: its corner positions, sorted, so that a
/// set of entities compares independently of ids and order.
fn key(cage: &Cage, entity: &Entity) -> String {
    let mut points: Vec<Point3> = match entity.target {
        EntityTarget::Face(id) => cage
            .face(id)
            .unwrap()
            .vertices()
            .iter()
            .map(|&v| cage.vertex(v).unwrap().position())
            .collect(),
        EntityTarget::Edge(id) => {
            let e = cage.edge(id).unwrap();
            vec![
                cage.vertex(e.start()).unwrap().position(),
                cage.vertex(e.end()).unwrap().position(),
            ]
        }
        EntityTarget::Vertex(id) => vec![cage.vertex(id).unwrap().position()],
        other => panic!("not a cage entity: {other:?}"),
    };
    points.sort_by(|a, b| {
        (a.x, a.y, a.z)
            .partial_cmp(&(b.x, b.y, b.z))
            .expect("finite")
    });
    format!("{points:?}")
}

fn keys(cage: &Cage, entities: &[Entity]) -> Vec<String> {
    let mut keys: Vec<String> = entities.iter().map(|e| key(cage, e)).collect();
    keys.sort();
    keys
}

/// The kernel index of a cage entity.
fn index(entity: &Entity) -> u32 {
    match entity.target {
        EntityTarget::Face(id) => id.index(),
        EntityTarget::Edge(id) => id.index(),
        EntityTarget::Vertex(id) => id.index(),
        other => panic!("not a cage entity: {other:?}"),
    }
}

/// The description of the default box is byte-identical to
/// the kernel's: 26 vertices, 48 edges, 24 faces and 96 links in the
/// builder's numbering, every face wound outward from its listed start.
#[test]
fn box_description_is_the_kernel_text() {
    let expected = include_str!("data/box-default.tsm");
    let mut collection = collection();
    create_box(&mut collection);
    let body = collection.item(0).unwrap();
    assert_eq!(body.get_tsm_description().unwrap(), expected);
    let cage = body.cage();
    assert_eq!(
        (cage.vertex_count(), cage.edge_count(), cage.face_count()),
        (26, 48, 24)
    );
    assert_eq!(expected.lines().filter(|l| l.starts_with("l ")).count(), 96);
    let loop_of = |index: u32| -> Vec<Point3> {
        let face = cage.face(cage.face_id(index).unwrap()).unwrap();
        face.vertices()
            .iter()
            .map(|&v| cage.vertex(v).unwrap().position())
            .collect()
    };
    assert_eq!(
        loop_of(0),
        [
            p(1.0, 0.0, 0.0),
            p(0.0, 0.0, 0.0),
            p(0.0, 1.5, 0.0),
            p(1.0, 1.5, 0.0)
        ]
    );
    assert_eq!(
        loop_of(23),
        [
            p(2.0, 1.5, 4.0),
            p(2.0, 1.5, 2.0),
            p(2.0, 3.0, 2.0),
            p(2.0, 3.0, 4.0)
        ]
    );
    // Box edge 1 runs (0,0,0)→(0,1.5,0); its first face is the bottom face
    // beside it, its second the x = 0 face.
    let edge = cage.edge(cage.edge_id(1).unwrap()).unwrap();
    assert_eq!(
        cage.vertex(edge.start()).unwrap().position(),
        p(0.0, 0.0, 0.0)
    );
    assert_eq!(
        cage.vertex(edge.end()).unwrap().position(),
        p(0.0, 1.5, 0.0)
    );
    let faces: Vec<String> = edge
        .faces()
        .iter()
        .map(|&f| key(cage, &Entity::face(f)))
        .collect();
    assert_eq!(
        faces,
        [
            key(cage, &face_at(cage, p(0.5, 0.75, 0.0))),
            key(cage, &face_at(cage, p(0.0, 0.75, 1.0))),
        ]
    );
    // The import of the kernel text rebuilds the same cage.
    let decoded = decode_cage(&read_tsm(expected).unwrap()).unwrap();
    assert_eq!(decoded, *cage);
}

/// Each caller mistake reports code 3.
#[test]
fn caller_mistakes_report_code_3() {
    let (_, x, y) = frame();
    let mut collection = collection();
    create_box(&mut collection);
    let three = GenericErrorCode::BadApiCallError;
    assert_eq!(code(BoxInput::new(None, x, y, 1.0, 1.0, 1.0)), three);
    assert_eq!(code(collection.add_by_shape_input(None)), three);
    assert_eq!(code(collection.item(99)), three);
    assert_eq!(
        code(
            collection
                .manager()
                .get_related_entities(&[], RelationshipType::Grow, None)
        ),
        three
    );
    let (ok, error) = collection.bodies_mut()[0].set_name(Some(""));
    assert!(!ok);
    assert_eq!(error.unwrap().code(), three);
    let (ok, error) = collection.bodies_mut()[0].set_name(None);
    assert!(!ok);
    assert_eq!(error.unwrap().code(), three);
}

/// A whitespace-only name and another body's name are both
/// accepted; the duplicate is stored with the smallest free " (k)" suffix.
#[test]
fn whitespace_and_duplicate_names_are_accepted() {
    let mut collection = collection();
    create_box(&mut collection);
    create_box(&mut collection);
    assert_eq!(collection.item(0).unwrap().name(), "Body1");
    assert_eq!(collection.item(1).unwrap().name(), "Body2");
    let (ok, error) = collection.bodies_mut()[0].set_name(Some("Body2"));
    assert!(ok && error.is_none());
    assert_eq!(collection.item(0).unwrap().name(), "Body2 (1)");
    let (ok, error) = collection.bodies_mut()[0].set_name(Some("  "));
    assert!(ok && error.is_none());
    assert_eq!(collection.item(0).unwrap().name(), "  ");
}

/// A face with a T-junction on one side lists the T-vertex among
/// its vertices and edges but does not count it as a side; the two faces
/// above it, which have a corner there, have four sides each.
#[test]
fn side_count_skips_the_t_vertex() {
    let mut cage = Cage::new();
    let at = |cage: &mut Cage, x: f64, y: f64| cage.add_vertex(p(x, y, 0.0)).unwrap();
    let (a0, a1, a2) = (
        at(&mut cage, 0.0, 0.0),
        at(&mut cage, 2.0, 0.0),
        at(&mut cage, 2.0, 1.0),
    );
    let (t, a4) = (at(&mut cage, 1.0, 1.0), at(&mut cage, 0.0, 1.0));
    let (b2, b3, c2) = (
        at(&mut cage, 1.0, 2.0),
        at(&mut cage, 0.0, 2.0),
        at(&mut cage, 2.0, 2.0),
    );
    let face_a = cage.add_face(&[a0, a1, a2, t, a4]).unwrap();
    cage.add_face(&[a4, t, b2, b3]).unwrap();
    cage.add_face(&[t, a2, c2, b2]).unwrap();
    // Mark A's link leaving the T-vertex as a T-junction (flags 1).
    let text = write_tsm(&cw_tspline::encode_cage(
        &cage,
        &cw_tspline::TsmSurface::new(),
    ));
    let (t, face_a) = (t.index().to_string(), face_a.index().to_string());
    let text: String = text
        .lines()
        .map(|line| {
            let fields: Vec<&str> = line.split(' ').collect();
            if fields[0] == "l" && fields[4] == t && fields[5] == face_a {
                format!(
                    "l {} {} {} {} {} {} 1\n",
                    fields[1], fields[2], fields[3], t, face_a, fields[6]
                )
            } else {
                format!("{line}\n")
            }
        })
        .collect();
    let mut collection = collection();
    let body = collection
        .add_by_tsm_description(Some(&text))
        .expect("the cage imports");
    let faces: Vec<(usize, usize, usize)> = body
        .cage()
        .faces()
        .map(|f| (f.vertices().len(), f.edges().len(), f.side_count()))
        .collect();
    assert_eq!(faces, [(5, 5, 4), (4, 4, 4), (4, 4, 4)]);
}

/// An infinite box size, an infinite plane size and a crossed
/// torus (major 1 cm, minor 5 cm) are all created.
#[test]
fn unusual_inputs_are_created() {
    let (origin, x, y) = frame();
    let inputs = [
        ShapeInput::Box(BoxInput::new(origin, x, y, f64::INFINITY, 1.0, 1.0).unwrap()),
        ShapeInput::Plane(PlaneInput::new(origin, x, y, f64::INFINITY, 1.0).unwrap()),
        ShapeInput::Torus(TorusInput::new(origin, x, y, 1.0, 5.0).unwrap()),
    ];
    for input in inputs {
        let mut collection = collection();
        let created = collection.add_by_shape_input(Some(&input));
        assert!(created.is_ok(), "{input:?}: {created:?}");
    }
}

/// Every relationship type on the default box, compared as sets
/// of positions; the output is in ascending kernel id.
#[test]
fn relationships_on_the_default_box() {
    use RelationshipType::*;
    let mut collection = collection();
    create_box(&mut collection);
    let manager = collection.manager();
    let c = manager.bodies().next().unwrap().cage();
    let run = |inputs: &[Entity], kind: RelationshipType| -> Vec<Entity> {
        let out = manager
            .get_related_entities(inputs, kind, None)
            .unwrap_or_else(|e| panic!("{kind:?}: {e:?}"));
        let ids: Vec<u32> = out.iter().map(index).collect();
        let mut sorted = ids.clone();
        sorted.sort_unstable();
        assert_eq!(ids, sorted, "{kind:?}: ascending kernel id");
        out
    };
    let check = |inputs: &[Entity], kind: RelationshipType, expected: &[Entity]| {
        assert_eq!(
            keys(c, &run(inputs, kind)),
            keys(c, expected),
            "{kind:?} of {:?}",
            keys(c, inputs)
        );
    };
    let f = |x: f64, y: f64, z: f64| face_at(c, p(x, y, z));
    let e = |a: Point3, b: Point3| edge_at(c, a, b);
    let v = |x: f64, y: f64, z: f64| v_at(c, p(x, y, z));

    // Grow.
    let face0 = f(0.5, 0.75, 0.0);
    let grown_face = [
        face0,
        f(1.5, 0.75, 0.0),
        f(0.5, 2.25, 0.0),
        f(1.5, 2.25, 0.0),
        f(0.5, 0.0, 1.0),
        f(1.5, 0.0, 1.0),
        f(0.0, 0.75, 1.0),
        f(0.0, 2.25, 1.0),
    ];
    check(&[face0], Grow, &grown_face);
    let origin = p(0.0, 0.0, 0.0);
    let x1 = p(1.0, 0.0, 0.0);
    let edge_x = e(origin, x1);
    let grown_edge = [
        edge_x,
        e(origin, p(0.0, 1.5, 0.0)),
        e(origin, p(0.0, 0.0, 2.0)),
        e(x1, p(2.0, 0.0, 0.0)),
        e(x1, p(1.0, 1.5, 0.0)),
        e(x1, p(1.0, 0.0, 2.0)),
    ];
    check(&[edge_x], Grow, &grown_edge);
    let corner = v(0.0, 0.0, 0.0);
    let grown_vertex = [
        corner,
        v(1.0, 0.0, 0.0),
        v(0.0, 1.5, 0.0),
        v(0.0, 0.0, 2.0),
        v(1.0, 1.5, 0.0),
        v(1.0, 0.0, 2.0),
        v(0.0, 1.5, 2.0),
    ];
    check(&[corner], Grow, &grown_vertex);

    // Shrink.
    check(&grown_face, Shrink, &[face0]);
    check(&grown_edge, Shrink, &[edge_x]);
    check(&grown_vertex, Shrink, &[corner]);
    check(&[face0], Shrink, &[]);
    check(&grown_face[..4], Shrink, &[]);

    // Loop.
    check(&[edge_x], Loop, &[edge_x, e(x1, p(2.0, 0.0, 0.0))]);
    let rung = e(x1, p(1.0, 1.5, 0.0));
    let x_plane: Vec<Point3> = [
        (0.0, 0.0),
        (1.5, 0.0),
        (3.0, 0.0),
        (3.0, 2.0),
        (3.0, 4.0),
        (1.5, 4.0),
        (0.0, 4.0),
        (0.0, 2.0),
    ]
    .iter()
    .map(|&(y, z)| p(1.0, y, z))
    .collect();
    let x_loop: Vec<Entity> = (0..8)
        .map(|i| e(x_plane[i], x_plane[(i + 1) % 8]))
        .collect();
    check(&[rung], Loop, &x_loop);
    let pair = [face0, f(1.5, 0.75, 0.0)];
    check(
        &pair,
        Loop,
        &[
            face0,
            f(1.5, 0.75, 0.0),
            f(2.0, 0.75, 1.0),
            f(2.0, 0.75, 3.0),
            f(1.5, 0.75, 4.0),
            f(0.5, 0.75, 4.0),
            f(0.0, 0.75, 3.0),
            f(0.0, 0.75, 1.0),
        ],
    );
    let x_vertices: Vec<Entity> = x_plane.iter().map(|&q| v_at(c, q)).collect();
    check(&x_vertices[..2], Loop, &x_vertices);
    check(&[face0], Loop, &[face0]);
    check(&[corner], Loop, &[corner]);
    check(
        &[face0, f(1.5, 2.25, 4.0)],
        Loop,
        &[face0, f(1.5, 2.25, 4.0)],
    );

    // LoopGrow and LoopShrink.
    let rung_grown = [
        rung,
        e(p(1.0, 1.5, 0.0), p(1.0, 3.0, 0.0)),
        e(x1, p(1.0, 0.0, 2.0)),
    ];
    check(&[rung], LoopGrow, &rung_grown);
    check(
        &pair,
        LoopGrow,
        &[
            face0,
            f(1.5, 0.75, 0.0),
            f(0.0, 0.75, 1.0),
            f(2.0, 0.75, 1.0),
        ],
    );
    check(
        &x_vertices[..2],
        LoopGrow,
        &[
            x_vertices[0],
            x_vertices[1],
            v(1.0, 3.0, 0.0),
            v(1.0, 0.0, 2.0),
        ],
    );
    check(&rung_grown, LoopShrink, &[rung]);
    check(
        &[corner, v(1.0, 0.0, 0.0), v(2.0, 0.0, 0.0)],
        LoopShrink,
        &[v(1.0, 0.0, 0.0)],
    );
    check(
        &[face0, f(1.5, 0.75, 0.0), f(2.0, 0.75, 1.0)],
        LoopShrink,
        &[f(1.5, 0.75, 0.0)],
    );

    // Ring, RingGrow and RingShrink.
    let ring: Vec<Entity> = [
        (0.0, 0.0),
        (1.0, 0.0),
        (2.0, 0.0),
        (2.0, 2.0),
        (2.0, 4.0),
        (1.0, 4.0),
        (0.0, 4.0),
        (0.0, 2.0),
    ]
    .iter()
    .map(|&(x, z)| e(p(x, 0.0, z), p(x, 1.5, z)))
    .collect();
    check(&[rung], Ring, &ring);
    let ring_grown = [
        e(origin, p(0.0, 1.5, 0.0)),
        rung,
        e(p(2.0, 0.0, 0.0), p(2.0, 1.5, 0.0)),
    ];
    check(&[rung], RingGrow, &ring_grown);
    check(&ring_grown, RingShrink, &[rung]);
    check(&[face0], Ring, &[face0]);
    check(&[corner], Ring, &[corner]);

    // Invert.
    assert_eq!(run(&[corner], Invert).len(), 25);
    assert_eq!(run(&[edge_x], Invert).len(), 47);
    let inverted = run(&[face0], Invert);
    assert_eq!(inverted.len(), 23);
    assert!(!inverted.contains(&face0));

    // Range.
    check(
        &[corner, v(2.0, 0.0, 0.0)],
        Range,
        &[corner, v(1.0, 0.0, 0.0), v(2.0, 0.0, 0.0)],
    );
    check(
        &[v(1.0, 0.0, 0.0), v(1.0, 3.0, 0.0)],
        Range,
        &[v(1.0, 0.0, 0.0), v(1.0, 1.5, 0.0), v(1.0, 3.0, 0.0)],
    );
    check(
        &[face0, f(2.0, 0.75, 1.0)],
        Range,
        &[face0, f(1.5, 0.75, 0.0), f(2.0, 0.75, 1.0)],
    );
    check(
        &[rung, e(p(1.0, 3.0, 0.0), p(1.0, 3.0, 2.0))],
        Range,
        &[
            rung,
            e(p(1.0, 1.5, 0.0), p(1.0, 3.0, 0.0)),
            e(p(1.0, 3.0, 0.0), p(1.0, 3.0, 2.0)),
        ],
    );

    // Feature: the 16 faces of the sides z = 0, z = 4, x = 0 and x = 2.
    let feature: Vec<Entity> = c
        .faces()
        .filter(|face| {
            face.vertices().iter().all(|&id| {
                let q = c.vertex(id).unwrap().position();
                q.z == 0.0
            }) || face
                .vertices()
                .iter()
                .all(|&id| c.vertex(id).unwrap().position().z == 4.0)
                || face
                    .vertices()
                    .iter()
                    .all(|&id| c.vertex(id).unwrap().position().x == 0.0)
                || face
                    .vertices()
                    .iter()
                    .all(|&id| c.vertex(id).unwrap().position().x == 2.0)
        })
        .map(|face| Entity::face(face.id()))
        .collect();
    assert_eq!(feature.len(), 16);
    check(&[face0], Feature, &feature);
    check(&[edge_x], Feature, &[edge_x]);
    check(&[corner], Feature, &[corner]);

    // Next and Previous.
    check(&[corner], NextX, &[v(1.0, 0.0, 0.0)]);
    check(&[corner], NextY, &[v(0.0, 1.5, 0.0)]);
    check(&[corner], PreviousX, &[corner]);
    check(&[e(origin, p(0.0, 1.5, 0.0))], NextX, &[rung]);
    check(&[face0], NextX, &[f(1.5, 0.75, 0.0)]);
    check(&[face0], NextY, &[f(0.5, 2.25, 0.0)]);
    check(&[face0], PreviousX, &[face0]);
    check(&[face0], PreviousY, &[face0]);
    check(
        &[corner, v(0.0, 0.0, 4.0)],
        NextX,
        &[v(1.0, 0.0, 0.0), v(1.0, 0.0, 4.0)],
    );
    check(
        &[corner, v(2.0, 0.0, 0.0)],
        NextX,
        &[corner, v(2.0, 0.0, 0.0)],
    );
}

/// `insertEdge` on box edge 1 ((0,0,0)→(0,1.5,0)). The positive
/// side is the face holding the edge's first link (the bottom face); the new
/// edges come back as a set; the cage text after the edit carries the
/// kernel's records.
#[test]
fn insert_edge_on_the_default_box() {
    let run = |distance: f64, mode: i32, side: i32| {
        let mut collection = collection();
        create_box(&mut collection);
        let edge = Entity::edge(collection.item(0).unwrap().cage().edge_id(1).unwrap());
        let mut input = FormInsertEdgeInput::new(vec![edge], distance).unwrap();
        assert!(input.set_insertion_mode_value(mode));
        assert!(input.set_insertion_side_value(side));
        let (edges, error) = collection.manager().insert_edge(&input);
        (collection, edges, error)
    };
    let a = p(0.5, 0.0, 0.0);
    let b = p(0.5, 1.5, 0.0);

    // d = +0.5, simple, single side.
    let (collection, edges, error) = run(0.5, 0, 0);
    assert!(error.is_none(), "{error:?}");
    let body = collection.item(0).unwrap();
    let cage = body.cage();
    assert_eq!(
        (cage.vertex_count(), cage.edge_count(), cage.face_count()),
        (28, 51, 25)
    );
    assert_eq!(
        keys(cage, &edges),
        keys(
            cage,
            &[
                edge_at(cage, a, p(1.0, 0.0, 0.0)),
                edge_at(cage, b, p(1.0, 1.5, 0.0)),
                edge_at(cage, a, b),
            ]
        )
    );
    let text = body.get_tsm_description().unwrap();
    let lines: Vec<&str> = text.lines().collect();
    let table = |prefix: &str| -> Vec<&str> {
        lines
            .iter()
            .copied()
            .filter(|l| l.starts_with(prefix))
            .collect()
    };
    let links = table("l ");
    // Two links per edge: links 96 to 101 are new.
    assert_eq!(links.len(), 102);
    for (i, line) in [
        (0, "l 33 12 11 0 24 1 0"),
        (1, "l 5 96 33 0 1 0 0"),
        (12, "l 0 101 46 18 24 8 0"),
        (33, "l 101 0 1 26 24 0 0"),
        (35, "l 96 36 38 2 1 22 0"),
        (45, "l 98 97 32 24 0 21 0"),
        (46, "l 99 10 12 27 6 8 1"),
        (52, "l 23 99 44 3 6 28 0"),
        (96, "l 1 35 97 26 1 48 1"),
        (97, "l 45 100 96 2 0 48 0"),
        (98, "l 100 45 99 27 0 49 0"),
        (99, "l 52 46 98 24 6 49 0"),
        (100, "l 97 98 101 26 0 50 0"),
        (101, "l 12 33 100 27 24 50 0"),
    ] {
        assert_eq!(links[i], line, "link {i}");
    }
    let faces = table("f ");
    assert_eq!(
        (faces[0], faces[6], faces[24]),
        ("f 97 0", "f 99 0", "f 101 0")
    );
    let edges_t = table("e ");
    assert_eq!(
        (
            edges_t[0],
            edges_t[8],
            edges_t[48],
            edges_t[49],
            edges_t[50]
        ),
        ("e 1 0.5", "e 12 0.5", "e 96 0.5", "e 98 0.5", "e 101 1")
    );
    let vertices = table("v ");
    assert_eq!((vertices[26], vertices[27]), ("v 96 NORTH", "v 98 NORTH"));
    let grips = table("0g");
    assert_eq!((grips[26], grips[27]), ("0g 0.5 0 0 1", "0g 0.5 1.5 0 1"));

    // d = −0.5 picks the x = 0 face.
    let (collection, edges, error) = run(-0.5, 0, 0);
    assert!(error.is_none(), "{error:?}");
    let cage = collection.item(0).unwrap().cage();
    assert_eq!(edges.len(), 3);
    vertex_at(cage, p(0.0, 0.0, 1.0));
    vertex_at(cage, p(0.0, 1.5, 1.0));

    // d = 0 on a single side inserts nothing, in either mode.
    for mode in [0, 1] {
        let (collection, edges, error) = run(0.0, mode, 0);
        assert!(error.is_none() && edges.is_empty(), "{error:?}");
        assert_eq!(collection.item(0).unwrap().cage().edge_count(), 48);
    }

    // d = 0 on both sides in simple mode inserts on the positive side only.
    let (collection, edges, error) = run(0.0, 0, 1);
    assert!(error.is_none(), "{error:?}");
    let cage = collection.item(0).unwrap().cage();
    assert_eq!(keys(cage, &edges).len(), 3);
    assert_eq!(cage.edge_count(), 51);
    vertex_at(cage, a);
    vertex_at(cage, b);

    // Exact mode at ±1 and any distance outside [−1, 1] are code 3.
    for (distance, mode) in [(1.0, 1), (-1.0, 1), (1.5, 0), (-1.5, 1), (f64::NAN, 0)] {
        let (collection, edges, error) = run(distance, mode, 0);
        assert!(edges.is_empty());
        assert_eq!(
            error.map(|e| e.code()),
            Some(GenericErrorCode::BadApiCallError),
            "{distance} {mode}"
        );
        assert_eq!(collection.item(0).unwrap().cage().edge_count(), 48);
    }
}

/// `addFace` builds the face from the corners in the given order,
/// never reversed, and welds it to the body. Corners walking an existing
/// border edge the same way leave two coincident border edges; corners
/// walking it the opposite way share it.
#[test]
fn add_face_keeps_the_corner_order() {
    let corners_of = |order: [Point3; 4], existing: [bool; 4]| {
        let mut collection = collection();
        create(&mut collection, ShapeInput::Plane(plane_input()));
        let cage = collection.item(0).unwrap().cage();
        assert_eq!(
            (cage.vertex_count(), cage.edge_count(), cage.face_count()),
            (4, 4, 1)
        );
        let corners: Vec<FaceCorner> = order
            .iter()
            .zip(existing)
            .map(|(&q, old)| {
                if old {
                    FaceCorner::Vertex(vertex_at(cage, q))
                } else {
                    FaceCorner::Point(q)
                }
            })
            .collect();
        let input = FormAddFaceInput::new(corners).unwrap();
        let (face, error) = collection.manager().add_face(&input);
        assert!(error.is_none(), "{error:?}");
        let EntityTarget::Face(face) = face.unwrap().target else {
            panic!("a face");
        };
        (collection, face)
    };
    let (o, x) = (p(0.0, 0.0, 0.0), p(1.0, 0.0, 0.0));
    let (xm, om) = (p(1.0, -1.0, 0.0), p(0.0, -1.0, 0.0));

    let (collection, face) = corners_of([o, x, xm, om], [true, true, false, false]);
    let cage = collection.item(0).unwrap().cage();
    assert_eq!(
        (cage.vertex_count(), cage.edge_count(), cage.face_count()),
        (6, 8, 2)
    );
    let loop_: Vec<Point3> = cage
        .face(face)
        .unwrap()
        .vertices()
        .iter()
        .map(|&v| cage.vertex(v).unwrap().position())
        .collect();
    assert_eq!(loop_, [o, x, xm, om]);
    let (vo, vx) = (vertex_at(cage, o), vertex_at(cage, x));
    let joining = cage
        .edges()
        .filter(|e| (e.start() == vo && e.end() == vx) || (e.start() == vx && e.end() == vo))
        .count();
    assert_eq!(joining, 2);
    // The face's vertices were appended as 4 to 7; the two welded onto the
    // plane's corners leave free slots 4 and 5, written as bare lines.
    let text = collection.item(0).unwrap().get_tsm_description().unwrap();
    let vertex_lines: Vec<&str> = text
        .lines()
        .filter(|l| *l == "v" || l.starts_with("v "))
        .collect();
    assert_eq!(vertex_lines.len(), 8);
    assert_eq!((vertex_lines[4], vertex_lines[5]), ("v", "v"));
    assert!(vertex_lines[6].starts_with("v ") && vertex_lines[7].starts_with("v "));
    assert_eq!(text.lines().filter(|l| l.starts_with("e ")).count(), 8);
    assert!(cage.edges().all(|e| e.faces().len() == 1));

    let (collection, face) = corners_of([x, o, om, xm], [true, true, false, false]);
    let cage = collection.item(0).unwrap().cage();
    assert_eq!(
        (cage.vertex_count(), cage.edge_count(), cage.face_count()),
        (6, 7, 2)
    );
    let loop_: Vec<Point3> = cage
        .face(face)
        .unwrap()
        .vertices()
        .iter()
        .map(|&v| cage.vertex(v).unwrap().position())
        .collect();
    assert_eq!(loop_, [x, o, om, xm]);
    assert_eq!(cage.edges().filter(|e| e.faces().len() == 2).count(), 1);
}

/// `addFace` across two bodies merges them into the first corner's body,
/// but the newest body keeps its numbering: its vertices stay first and the
/// older body's follow, whichever body the first corner is on.
#[test]
fn add_face_across_bodies_keeps_the_newest_numbering() {
    let mut collection = collection();
    create(&mut collection, ShapeInput::Plane(plane_input()));
    let (_, x, y) = frame();
    let mut far = PlaneInput::new(Some(p(3.0, 0.0, 0.0)), x, y, 1.0, 1.0).expect("valid");
    far.x_face_count = 1;
    far.y_face_count = 1;
    create(&mut collection, ShapeInput::Plane(far));
    let older: Vec<Point3> = {
        let cage = collection.item(0).unwrap().cage();
        cage.vertices().map(|v| v.position()).collect()
    };
    let newer: Vec<Point3> = {
        let cage = collection.item(1).unwrap().cage();
        cage.vertices().map(|v| v.position()).collect()
    };
    let older_serial = collection.item(0).unwrap().serial();
    let newer_serial = collection.item(1).unwrap().serial();

    // The first corner is on the newer body, the last two on the older one.
    let (a, b) = (p(3.0, 0.0, 0.0), p(3.0, 1.0, 0.0));
    let (c, d) = (p(1.0, 1.0, 0.0), p(1.0, 0.0, 0.0));
    let corners = {
        let newer_cage = collection.item(1).unwrap().cage();
        let older_cage = collection.item(0).unwrap().cage();
        vec![
            FaceCorner::Vertex(vertex_at(newer_cage, a)),
            FaceCorner::Vertex(vertex_at(newer_cage, b)),
            FaceCorner::Vertex(vertex_at(older_cage, c)),
            FaceCorner::Vertex(vertex_at(older_cage, d)),
        ]
    };
    let input = FormAddFaceInput::new(corners).unwrap();
    let (face, error) = collection.manager().add_face(&input);
    assert!(error.is_none(), "{error:?}");
    assert!(matches!(face.unwrap().target, EntityTarget::Face(_)));

    assert_eq!(collection.count(), 1);
    let body = collection.item(0).unwrap();
    assert_eq!(body.serial(), newer_serial);
    assert_ne!(body.serial(), older_serial);
    let merged: Vec<Point3> = body.cage().vertices().map(|v| v.position()).collect();
    assert_eq!(merged.len(), 8);
    assert_eq!(merged[..4], newer[..]);
    assert_eq!(merged[4..], older[..]);
    assert_eq!(body.cage().face_count(), 3);
}

/// `addFace` from points alone creates a new body with one vertex per
/// corner: coincident points are not merged and the face is still built.
#[test]
fn add_face_from_points_keeps_every_corner() {
    let mut collection = collection();
    let (a, b, c) = (p(0.0, 0.0, 0.0), p(1.0, 0.0, 0.0), p(1.0, 1.0, 0.0));
    let corners = vec![
        FaceCorner::Point(a),
        FaceCorner::Point(b),
        FaceCorner::Point(b),
        FaceCorner::Point(c),
    ];
    let input = FormAddFaceInput::new(corners).unwrap();
    let (face, error) = collection.manager().add_face(&input);
    assert!(error.is_none(), "{error:?}");
    let EntityTarget::Face(face) = face.unwrap().target else {
        panic!("a face");
    };
    assert_eq!(collection.count(), 1);
    let cage = collection.item(0).unwrap().cage();
    assert_eq!(
        (cage.vertex_count(), cage.edge_count(), cage.face_count()),
        (4, 4, 1)
    );
    let loop_: Vec<Point3> = cage
        .face(face)
        .unwrap()
        .vertices()
        .iter()
        .map(|&v| cage.vertex(v).unwrap().position())
        .collect();
    assert_eq!(loop_, [a, b, b, c]);
}

/// The surface of a face built from points, its mutation counter left out.
fn points_face_text(corners: &[Point3]) -> String {
    let mut collection = collection();
    let input =
        FormAddFaceInput::new(corners.iter().map(|&c| FaceCorner::Point(c)).collect()).unwrap();
    let (_, error) = collection.manager().add_face(&input);
    assert!(error.is_none(), "{error:?}");
    let text = collection.item(0).unwrap().get_tsm_description().unwrap();
    text.lines()
        .filter(|l| !l.starts_with("ver "))
        .map(|l| format!("{l}\n"))
        .collect()
}

#[test]
fn add_face_from_points_clamps_a_quad() {
    let text = points_face_text(&[
        p(0.0, 0.0, 0.0),
        p(1.0, 0.0, 0.0),
        p(1.0, 1.0, 0.0),
        p(0.0, 1.0, 0.0),
    ]);
    assert_eq!(text, QUAD_POINTS);
}

#[test]
fn add_face_from_points_clamps_a_triangle() {
    let text = points_face_text(&[p(0.0, 0.0, 0.0), p(1.0, 0.0, 0.0), p(0.0, 1.0, 0.0)]);
    assert_eq!(text, TRIANGLE_POINTS);
}

const QUAD_POINTS: &str = "\
#TS0200

degree 3
cap-type G1CAPS
star-smoothness 0
units 1 meters
end-conditions SUBD_CREASES
star-knot-rule NURCCS
f 0 0
e 0 1
e 2 1
e 4 1
e 6 1
v 0 EAST
v 2 NORTH
v 4 WEST
v 6 SOUTH
l 6 2 1 0 0 0 0
l 3 7 0 1 -1 0 2
l 0 4 3 1 0 1 0
l 5 1 2 2 -1 1 2
l 2 6 5 2 0 2 0
l 7 3 4 3 -1 2 2
l 4 0 7 3 0 3 0
l 1 5 6 0 -1 3 2
ec 0 0
ec 1 0
ec 2 0
ec 3 0
0m odd-grip-map
0m gvp 0
0m gvp 1
0m gvp 2
0m gvp 3
0m gv 0
0m gv 1
0m gv 1
0m gv 1
0m gv 2
0m gv 2
0m gv 2
0m gv 3
0m gv 3
0m gv 3
0m gv 0
0m gv 0
0m cg 0 4 1 0 0 1 4 14 15
0m cg 1 4 1 1 0 0 5 6 7
0m cg 2 4 0 1 1 0 8 9 10
0m cg 3 4 0 0 1 1 11 12 13
0g 0 0 0 1
0g 1 0 0 1
0g 1 1 0 1
0g 0 1 0 1
0g 0 0.333333333333333315 0 1
0g 1 0.333333333333333315 0 1
0g 0.666666666666666741 0.33333333333333337 0 1
0g 0.66666666666666663 0 0 1
0g 0.66666666666666663 1 0 1
0g 0.666666666666666741 0.666666666666666741 0 1.00000000000000022
0g 1 0.66666666666666663 0 1
0g 0 0.66666666666666663 0 1
0g 0.33333333333333337 0.666666666666666741 0 1
0g 0.333333333333333315 1 0 1
0g 0.333333333333333315 0 0 1
0g 0.33333333333333337 0.33333333333333337 0 1.00000000000000022
100edges 0 1 2 3
100verts 0 1 2 3
50000grip 4
50000grip 5
50000grip 6
50000grip 7
50000grip 8
50000grip 9
50000grip 10
50000grip 11
50000grip 12
50000grip 13
50000grip 14
50000grip 15

tol 1.00000000000000008e-05
geom-tol 1.00000000000000008e-05
behavior-version 14.2.0
compat-version 13.3.0
";

const TRIANGLE_POINTS: &str = "\
#TS0200

degree 3
cap-type G1CAPS
star-smoothness 0
units 1 meters
end-conditions SUBD_CREASES
star-knot-rule NURCCS
f 0 0
e 0 1
e 2 1
e 4 1
v 0 EAST
v 2 NORTH
v 4 WEST
l 4 2 1 0 0 0 0
l 3 5 0 1 -1 0 2
l 0 4 3 1 0 1 0
l 5 1 2 2 -1 1 2
l 2 0 5 2 0 2 0
l 1 3 4 0 -1 2 2
ec 0 0
ec 1 0
ec 2 0
0m odd-grip-map
0m gvp 0
0m gvp 1
0m gvp 2
0m gv 0
0m gv 0
0m gv 0
0m gv 1
0m gv 1
0m gv 1
0m gv 2
0m gv 2
0m gv 2
0m cg 0 4 1 0 0 1 3 4 5
0m cg 1 4 1 1 0 0 7 8 6
0m cg 2 4 0 1 1 0 10 11 9
0g 0 0 0 1
0g 1 0 0 1
0g 0 1 0 1
0g 0 0.333333333333333315 0 1
0g 0.333333333333333315 0 0 1
0g 0.333333333333333315 0.333333333333333315 0 0.999999999999999778
0g 0.66666666666666663 0 0 1
0g 0.66666666666666663 0.333333333333333315 0 1
0g 0.333333333333333259 0.333333333333333315 0 0.999999999999999778
0g 0.333333333333333315 0.66666666666666663 0 1
0g 0 0.66666666666666663 0 1
0g 0.333333333333333315 0.333333333333333259 0 0.999999999999999889
100edges 0 1 2
100verts 0 1 2
50000grip 3
50000grip 4
50000grip 5
50000grip 6
50000grip 7
50000grip 8
50000grip 9
50000grip 10
50000grip 11

tol 1.00000000000000008e-05
geom-tol 1.00000000000000008e-05
behavior-version 14.2.0
compat-version 13.3.0
";

//! Differential-confirmation pins for the open choices of `UNCERTAIN.md`.
//!
//! Unconfirmed tests here are `#[ignore = "needs differential confirmation"]`:
//! they pin the behaviour the crate implements today, and their doc comments
//! state what to compare against Fusion (the register row of the area feature
//! map). Confirmed tests stand as active regressions. Run the open ones with
//! `cargo test -p cw-tspline -- --ignored`.

use cw_math::{Matrix4, Point3, Vector3};
use cw_tspline::cage::{CageEdgeId, CageFaceId, CageGripId, CageVertexId};
use cw_tspline::error::GenericErrorCode;
use cw_tspline::tsm::{OUTCOME_REFUSED, read_tsm, write_tsm};
use cw_tspline::{
    BodiesOwner, BoxInput, Entity, FaceCorner, FormEdgeInsertionSide, FormFeatureHandle,
    FormInsertionMode, Manager, ManagerOwner, RelationshipType, ShapeInput, TsplineBodies,
};

fn frame() -> (Option<Point3>, Option<Vector3>, Option<Vector3>) {
    (Some(Point3::ORIGIN), Some(Vector3::X), Some(Vector3::Y))
}

fn box_input() -> BoxInput {
    let (origin, x, y) = frame();
    BoxInput::new(origin, x, y, 2.0, 3.0, 4.0).expect("valid")
}

fn collection() -> TsplineBodies {
    TsplineBodies::new(BodiesOwner::FormFeature, true)
}

fn create_box(collection: &mut TsplineBodies) {
    collection
        .add_by_shape_input(Some(&ShapeInput::Box(box_input())))
        .expect("box created");
}

/// Register 01 (open): the error codes are settled (3 caller mistakes, 2
/// internal), the binding message strings are not. Compare `getLastError`
/// under Wine for each failing case; if a code differs, fix the factory.
#[test]
#[ignore = "needs differential confirmation"]
fn error_strings_are_model_choices() {
    let (origin, x, y) = frame();
    // A null frame argument at input construction is code 3.
    let error = BoxInput::new(None, x, y, 1.0, 1.0, 1.0).unwrap_err();
    assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
    // A size ≤ 0 at set time is refused (false).
    let mut input = BoxInput::new(origin, x, y, 1.0, 1.0, 1.0).expect("valid");
    assert!(!input.set_x_size(0.0));
    // A null shape input to addByShapeInput is code 3.
    let mut collection = collection();
    let error = collection.add_by_shape_input(None).unwrap_err();
    assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
    // An out-of-range collection index is code 3.
    let error = collection.item(99).unwrap_err();
    assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
    // The crate's message text is descriptive; the binding's text is open.
    assert!(!error.message().is_empty());
}

/// Register 04 (open): null and empty names are code 3; what the body's
/// `IRenameTarget` accepts (duplicates, whitespace-only) and when the derived
/// B-Rep body shows the name are open. Compare the rename outcomes under
/// Wine; if duplicates are refused, add the check to `set_name`.
#[test]
#[ignore = "needs differential confirmation"]
fn rename_target_rules() {
    let mut collection = collection();
    create_box(&mut collection);
    {
        let body = &mut collection.bodies_mut()[0];
        // Null and empty names are code 3.
        let (ok, error) = body.set_name(None);
        assert!(!ok);
        assert_eq!(
            error.expect("error").code(),
            GenericErrorCode::BadApiCallError
        );
        let (ok, error) = body.set_name(Some(""));
        assert!(!ok);
        assert_eq!(
            error.expect("error").code(),
            GenericErrorCode::BadApiCallError
        );
        // Whitespace-only names are accepted (the crate does not check the
        // target's rules).
        assert!(body.set_name(Some("  ")).0);
        // A failed rename request is code 2 carrying its text.
        body.set_rename_request(Err("the request failed".to_string()));
        let (ok, error) = body.set_name(Some("X"));
        assert!(!ok);
        assert_eq!(
            error.expect("error").code(),
            GenericErrorCode::InternalValidationError
        );
        body.set_rename_request(Ok(()));
    }
    // Duplicate names across bodies: both keep the name, lookup finds the
    // first. Compare with Fusion's browser behaviour under Wine.
    create_box(&mut collection);
    assert!(collection.bodies_mut()[1].set_name(Some("Dup")).0);
    assert!(collection.bodies_mut()[0].set_name(Some("Dup")).0);
    assert!(collection.item_by_name("Dup").is_some());
}

/// Register 06 (open): the ordering of `TSplineFace.edges` and `vertices`
/// (winding, start) is not recorded. The crate stores builder insertion
/// order. Dump a known primitive against Fusion and compare the lists; if
/// the order differs, reorder the builders.
#[test]
#[ignore = "needs differential confirmation"]
fn face_edge_vertex_ordering() {
    let mut collection = collection();
    create_box(&mut collection);
    let body = collection.item(0).expect("body");
    let cage = body.cage();
    // Every cage face is a quad in the boundary-grid box; its edge list has
    // one edge per side and its vertex list matches the sides.
    for face in cage.faces() {
        assert_eq!(face.side_count(), face.edges().len());
        assert_eq!(face.vertices().len(), 4);
        // Ids are 0-based collection indices (register 09): every id in a
        // face's lists is in range of its own cage.
        assert!(
            face.edges()
                .iter()
                .all(|id| id.index() < (cage.edges().len() as u32))
        );
        assert!(
            face.vertices()
                .iter()
                .all(|id| id.index() < (cage.vertices().len() as u32))
        );
    }
}

/// Register 07 (open): whether `sideCount` includes T-junction vertices is
/// open. The crate has no limit-surface layer: `sideCount` is the cage
/// face's edge count and the cage carries no T-junctions. Test a face with a
/// T-point under Wine; if the limit surface counts them, the model needs a
/// side-count offset.
#[test]
#[ignore = "needs differential confirmation"]
fn side_count_without_t_junctions() {
    let mut collection = collection();
    create_box(&mut collection);
    let body = collection.item(0).expect("body");
    // The cage model has no T-junctions: every side count equals the cage
    // face's edge count, and every cage edge joins two vertices.
    for face in body.cage().faces() {
        assert_eq!(face.side_count(), face.edges().len());
        assert_eq!(face.side_count(), 4);
    }
    for edge in body.cage().edges() {
        assert_ne!(edge.start(), edge.end());
    }
}

/// Register 09 (open): the collection index order is not compared with the
/// TSM order. The crate's ids are 0-based insertion indices and the body
/// collection is in creation order. Compare a TSM dump's record order with
/// the collection order under Wine.
#[test]
#[ignore = "needs differential confirmation"]
fn collection_index_order() {
    let mut collection = collection();
    create_box(&mut collection);
    create_box(&mut collection);
    create_box(&mut collection);
    assert_eq!(collection.count(), 3);
    // Bodies are in creation order; out-of-range indices are code 3.
    assert_eq!(collection.item(0).expect("0").name(), "T-Spline1");
    assert_eq!(collection.item(1).expect("1").name(), "T-Spline2");
    assert_eq!(collection.item(2).expect("2").name(), "T-Spline3");
    assert_eq!(
        collection.item(3).unwrap_err().code(),
        GenericErrorCode::BadApiCallError
    );
    // Cage ids are per-cage 0-based collection indices: every body owns its
    // face 0, edge 0 and vertex 0.
    for index in 0..3 {
        let body = collection.item(index).expect("body");
        assert!(body.face(CageFaceId::new(0)).is_some());
        assert!(body.edge(CageEdgeId::new(0)).is_some());
        assert!(body.vertex(CageVertexId::new(0)).is_some());
    }
}

/// Register 10 (partly resolved): the API layer makes no edit-state check;
/// which states make the `NaFusion10` requests fail and whether
/// `bRepBody` is stale until `updateBRep` are open. The crate mirrors the API
/// layer (owner/direct-modeling gates only) and keeps `bRepBody` null until
/// set. Compare the request failures under Wine per edit state.
#[test]
#[ignore = "needs differential confirmation"]
fn edit_state_gating() {
    // A non-direct-modeling Component collection refuses every creating
    // method with code 3 (§5.1); direct modeling allows them.
    let mut parametric = TsplineBodies::new(BodiesOwner::Component, false);
    let error = parametric
        .add_by_shape_input(Some(&ShapeInput::Box(box_input())))
        .unwrap_err();
    assert_eq!(error.code(), GenericErrorCode::BadApiCallError);
    let mut direct = TsplineBodies::new(BodiesOwner::Component, true);
    create_box(&mut direct);
    assert_eq!(direct.count(), 1);
    // The manager's mutators: the Component owner in a non-direct-modeling
    // design is refused (§6); the FormFeature owner always passes the gate.
    let mut collection = collection();
    create_box(&mut collection);
    let body = &mut collection.bodies_mut()[0];
    let input = cw_tspline::EditFormInput {
        entities: vec![Entity::Face(CageFaceId::new(0))],
        transform: Matrix4::IDENTITY,
        ..cw_tspline::EditFormInput::default()
    };
    {
        let mut manager = Manager::new(ManagerOwner::Component, false, vec![&mut *body]);
        let (ok, error) = manager.edit_form(&input);
        assert!(!ok);
        assert_eq!(
            error.expect("error").code(),
            GenericErrorCode::BadApiCallError
        );
    }
    {
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut *body]);
        assert!(manager.edit_form(&input).0);
    }
    // `bRepBody` is null until explicitly set (the staleness question is
    // open; the crate models no implicit derivation).
    assert!(body.b_rep_body().is_none());
}

/// Register 13 (narrowed): settled and covered by active tests — the tag,
/// record order, `%.18g` reals, `0g` lines, the trailing version lines, the
/// forced G1 caps in the description and byte-exact round trips. Open: the
/// body-record field meanings, the per-entry and optional blocks, the `ver`
/// value, `units` values, reader tolerance, the final LF of the description
/// and partial files on a failed save. Compare `getTSMDescription` and the
/// reader's edge cases under Wine.
#[test]
#[ignore = "needs differential confirmation"]
fn tsm_open_items() {
    let mut with_box = collection();
    create_box(&mut with_box);
    let body = with_box.item(0).expect("body");
    // The description forces G1 caps unconditionally (§4.1).
    let description = body.get_tsm_description().expect("description");
    assert!(description.contains("G1CAPS"));
    // Round trip: write → read → write is byte-identical.
    let surface = read_tsm(&description).expect("read");
    assert_eq!(write_tsm(&surface), description);
    // The reader reads exactly the seven-byte tag and refuses anything else
    // with kernel outcome 6.
    let error = read_tsm("not a tsm file at all").unwrap_err();
    assert_eq!(error.outcome(), OUTCOME_REFUSED);
    // TSM body records carry no positional data: an imported body's cage is
    // empty (the field-meaning question is open).
    let surface = cw_tspline::tsm::TsmSurface::new();
    let mut imported = collection();
    imported
        .add_by_tsm_description(Some(&write_tsm(&surface)))
        .expect("import");
    assert!(imported.item(0).expect("body").cage().vertices().is_empty());
}

/// Register 16 (partly resolved): the API rules and kernel limits are
/// settled; the geometry the kernel builds for infinite box/plane sizes and
/// `minorRadius ≥ majorRadius` is open. The crate accepts both without a
/// check. Sweep the inputs under Wine and compare cages.
#[test]
#[ignore = "needs differential confirmation"]
fn unusual_inputs_accepted() {
    let (origin, x, y) = frame();
    let mut collection = collection();
    // minorRadius ≥ majorRadius is accepted: no such check exists anywhere
    // in the API layer (§5.1), and the kernel limit only bounds each radius.
    let torus = cw_tspline::TorusInput::new(origin, x, y, 1.0, 5.0).expect("valid");
    let body = collection
        .add_by_shape_input(Some(&ShapeInput::Torus(torus)))
        .expect("torus with minor > major");
    assert!(!body.cage().vertices().is_empty());
    // Infinite box and plane sizes pass the API layer (only `> 0` is
    // checked); the kernel does not range-check size either.
    let input = BoxInput::new(origin, x, y, f64::INFINITY, 1.0, 1.0).expect("valid");
    assert!(
        collection
            .add_by_shape_input(Some(&ShapeInput::Box(input)))
            .is_ok()
    );
    let plane = cw_tspline::PlaneInput::new(origin, x, y, f64::INFINITY, 2.0).expect("valid");
    assert!(
        collection
            .add_by_shape_input(Some(&ShapeInput::Plane(plane)))
            .is_ok()
    );
    // The kernel radius bounds: radii below 0.001 cm or above 1e8 cm are
    // refused (outcomes 22/21 → code 3).
    let sphere = cw_tspline::SphereInput::new(origin, x, y, 0.0005).expect("valid");
    assert_eq!(
        collection
            .add_by_shape_input(Some(&ShapeInput::Sphere(sphere)))
            .unwrap_err()
            .code(),
        GenericErrorCode::BadApiCallError
    );
    let sphere = cw_tspline::SphereInput::new(origin, x, y, 1.0e8 + 1.0).expect("valid");
    assert!(
        collection
            .add_by_shape_input(Some(&ShapeInput::Sphere(sphere)))
            .is_err()
    );
}

/// Register 17 (open): the exact include/exclude rules of each
/// `TSplineRelationshipTypes` value are not recorded. The crate models the
/// structural part and returns the inputs unchanged for directional types.
/// Run on a reference cage and dump the results; if the rules differ, extend
/// `get_related_entities`.
#[test]
#[ignore = "needs differential confirmation"]
fn relationship_rules() {
    let mut collection = collection();
    create_box(&mut collection);
    let body = &mut collection.bodies_mut()[0];
    let manager = Manager::new(ManagerOwner::FormFeature, true, vec![body]);
    // A single face resolves; directional types return the inputs unchanged
    // (the step cannot be validated without the kernel topology).
    let face = Entity::Face(CageFaceId::new(0));
    let result = manager
        .get_related_entities(&[face], RelationshipType::Grow, 1)
        .expect("resolved");
    assert_eq!(result, vec![face]);
    // Empty input and mixed entity kinds are code 3 (§6.2).
    assert_eq!(
        manager
            .get_related_entities(&[], RelationshipType::Grow, 1)
            .unwrap_err()
            .code(),
        GenericErrorCode::BadApiCallError
    );
    let mixed = [
        Entity::Face(CageFaceId::new(0)),
        Entity::Edge(CageEdgeId::new(0)),
    ];
    assert_eq!(
        manager
            .get_related_entities(&mixed, RelationshipType::Grow, 1)
            .unwrap_err()
            .code(),
        GenericErrorCode::BadApiCallError
    );
}

/// Registers 17b and 31b: the real API is
/// `insertEdge(FormInsertEdgeInput)` with `edges`, `distance`,
/// `insertionMode`, `insertionSide`, `isObjectSnap` and `offset`, and it
/// returns the newly created edges (their order is 17b); with the exact flag
/// the host refuses distance ≤ −1 or ≥ 1 before the kernel runs (31b; the API
/// code and text are open). The crate's `insert_edge(locations, mode)` is a
/// structural stand-in without distance or created-edge list. Compare the
/// refusal text and the edge order under Wine.
#[test]
#[ignore = "needs differential confirmation"]
fn insert_edge_structural_rules() {
    let mut collection = collection();
    create_box(&mut collection);
    let body = &mut collection.bodies_mut()[0];
    let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![body]);
    // An empty location array is code 3.
    let (ok, error) = manager.insert_edge(&[], FormInsertionMode::Simple);
    assert!(!ok);
    assert_eq!(
        error.expect("error").code(),
        GenericErrorCode::BadApiCallError
    );
    // A location that is neither an edge nor a vertex is code 3.
    let (ok, error) = manager.insert_edge(
        &[Entity::Face(CageFaceId::new(0))],
        FormInsertionMode::Simple,
    );
    assert!(!ok);
    assert_eq!(
        error.expect("error").code(),
        GenericErrorCode::BadApiCallError
    );
    // Exact mode accepts a single edge location: a second one is code 3.
    let (ok, error) = manager.insert_edge(
        &[
            Entity::Edge(CageEdgeId::new(0)),
            Entity::Edge(CageEdgeId::new(1)),
        ],
        FormInsertionMode::Exact,
    );
    assert!(!ok);
    assert_eq!(
        error.expect("error").code(),
        GenericErrorCode::BadApiCallError
    );
    // A single edge location succeeds — and returns no edge list: the
    // `TSplineEdge[]` result (order UNCERTAIN-17b) is not modelled.
    let (ok, error) = manager.insert_edge(
        &[Entity::Edge(CageEdgeId::new(0))],
        FormInsertionMode::Exact,
    );
    assert!(ok);
    assert!(error.is_none());
}

/// Register 21 (open): the kernel's face-normal convention after `addFace`
/// is not recorded. The crate builds the new cage face from the corners in
/// the given order. Check the normals after adding under Wine; if the
/// winding convention differs, reverse the corner order.
#[test]
#[ignore = "needs differential confirmation"]
fn add_face_orientation() {
    let mut collection = collection();
    create_box(&mut collection);
    let body = &mut collection.bodies_mut()[0];
    // Fewer than three corners is code 3.
    let corners = [
        FaceCorner::Vertex(CageVertexId::new(0)),
        FaceCorner::Vertex(CageVertexId::new(1)),
    ];
    let face_id = {
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut *body]);
        let (face, error) = manager.add_face(&corners, FormEdgeInsertionSide::Single);
        assert!(face.is_none());
        assert_eq!(
            error.expect("error").code(),
            GenericErrorCode::BadApiCallError
        );
        // Three vertex corners build the face; the winding follows the input
        // order (the normal convention is open).
        let corners = [
            FaceCorner::Vertex(CageVertexId::new(0)),
            FaceCorner::Vertex(CageVertexId::new(1)),
            FaceCorner::Vertex(CageVertexId::new(2)),
        ];
        let (face, error) = manager.add_face(&corners, FormEdgeInsertionSide::Single);
        let face = face.expect("face created");
        assert!(error.is_none());
        face
    };
    let face = body.face(face_id).expect("face registered");
    assert_eq!(
        face.vertices(),
        &[
            CageVertexId::new(0),
            CageVertexId::new(1),
            CageVertexId::new(2)
        ]
    );
    // A grip corner returns null without an error: the kernel's topology
    // (T-junctions, edge-insertion sides) is not modelled.
    let corners = [
        FaceCorner::Vertex(CageVertexId::new(0)),
        FaceCorner::Vertex(CageVertexId::new(1)),
        FaceCorner::Grip(CageGripId::new(0)),
    ];
    let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut *body]);
    let (face, error) = manager.add_face(&corners, FormEdgeInsertionSide::Both);
    assert!(face.is_none());
    assert!(error.is_none());
}

/// Registers 71 and 72 (open): whether entity tokens are written into .f3d
/// and how they stay valid across delete, rollback, save/reopen and
/// proxy/native lookup are open. The crate stores the token as the empty
/// string and models no token generation or persistence;
/// `FormFeatureHandle` carries a raw index only. Inspect an .f3d archive and
/// run the token-validity differential test.
#[test]
#[ignore = "needs differential confirmation"]
fn entity_token_empty() {
    let mut collection = collection();
    create_box(&mut collection);
    let body = &mut collection.bodies_mut()[0];
    // No token generation is modelled: the browser token is empty.
    assert_eq!(body.entity_token(), "");
    // The form-feature handle carries identity only.
    let handle = FormFeatureHandle::new(7);
    assert_eq!(handle.index(), 7);
    body.set_parent_form_feature(Some(handle));
    assert_eq!(body.parent_form_feature().0, Some(handle));
    // The serial is a process-wide index, stable for the body's lifetime.
    let serial = body.serial();
    assert!(serial < usize::MAX);
}

/// Register 74 (open): whether existing `TSpline*` handles stay valid after
/// an edit is open. The crate's handles are identity values (serials, raw
/// feature indices) that edits never invalidate. Hold handles across
/// `move`/`insertEdge` under Wine.
#[test]
#[ignore = "needs differential confirmation"]
fn handles_stay_valid_after_edit() {
    let mut collection = collection();
    create_box(&mut collection);
    let body = &mut collection.bodies_mut()[0];
    let serial = body.serial();
    let handle = FormFeatureHandle::new(3);
    body.set_parent_form_feature(Some(handle));
    // Edit the body: a translation and a grip move leave every identity
    // value untouched.
    assert!(body.move_by(Vector3::new(1.0, 2.0, 3.0)).0);
    let grip = body.cage().grips().first().expect("a grip").id();
    assert!(body.move_grip(grip, Point3::new(9.0, 9.0, 9.0)));
    assert_eq!(body.serial(), serial);
    assert_eq!(body.parent_form_feature().0, Some(handle));
    // The entity ids survive too: face 0 still resolves after the edits.
    assert!(body.face(CageFaceId::new(0)).is_some());
}

/// Register 87 (open): whether every direct-modeling T-Spline body lacks a
/// feature reference — so that `parentFormFeature` always fails with code 2
/// for them — is open. The crate raises code 2 when the stored reference has
/// no target. Query it in a direct design under Wine.
#[test]
fn parent_form_feature_code_2() {
    let mut collection = collection();
    create_box(&mut collection);
    let body = &mut collection.bodies_mut()[0];
    // No stored reference: null with a code-2 error, not a quiet null.
    let (handle, error) = body.parent_form_feature();
    assert!(handle.is_none());
    assert_eq!(
        error.expect("error").code(),
        GenericErrorCode::InternalValidationError
    );
    // A stored reference resolves.
    let handle = FormFeatureHandle::new(1);
    body.set_parent_form_feature(Some(handle));
    let (resolved, error) = body.parent_form_feature();
    assert_eq!(resolved, Some(handle));
    assert!(error.is_none());
    // Clearing the reference restores the code-2 failure.
    body.set_parent_form_feature(None);
    assert!(body.parent_form_feature().1.is_some());
}

/// Register 88 (narrowed): the search order, tie handling and `offset`
/// displacement are settled; the remaining open items (self-exclusion,
/// occurrence and face/curve order, the sketch vector, the displacement
/// formula, the insert-edge/insert-point snap path, the off-edge projection
/// and the returned entity identity) are listed in `UNCERTAIN.md`. The crate
/// validates a non-null `snapDirection` as a valid unscaled transform even
/// when object snap is off, and models no snap search. Read
/// `TSplineUtil::getBodiesinRootComponent` and run the Wine fixtures.
#[test]
#[ignore = "needs differential confirmation"]
fn snap_direction_validation() {
    let mut collection = collection();
    create_box(&mut collection);
    let body = &mut collection.bodies_mut()[0];
    let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![body]);
    let (origin, x, y) = frame();
    let z = x.expect("x").cross(y.expect("y"));
    // A non-null snap direction is validated even when object snap is off:
    // a valid coordinate system passes.
    let mut input = cw_tspline::EditFormInput {
        entities: vec![Entity::Face(CageFaceId::new(0))],
        transform: Matrix4::IDENTITY,
        snap_direction: Some(Matrix4::from_coordinate_system(
            origin.expect("origin"),
            x.expect("x"),
            y.expect("y"),
            z,
        )),
        ..cw_tspline::EditFormInput::default()
    };
    assert!(manager.edit_form(&input).0);
    // A singular direction (a zero axis) is code 3.
    input.snap_direction = Some(Matrix4::from_coordinate_system(
        Point3::ORIGIN,
        Vector3::ZERO,
        Vector3::Y,
        Vector3::Z,
    ));
    let (ok, error) = manager.edit_form(&input);
    assert!(!ok);
    assert_eq!(
        error.expect("error").code(),
        GenericErrorCode::BadApiCallError
    );
    // A non-perpendicular direction is code 3.
    input.snap_direction = Some(Matrix4::from_coordinate_system(
        Point3::ORIGIN,
        Vector3::X,
        Vector3::new(1.0, 1.0, 0.0),
        Vector3::Z,
    ));
    let (ok, error) = manager.edit_form(&input);
    assert!(!ok);
    assert_eq!(
        error.expect("error").code(),
        GenericErrorCode::BadApiCallError
    );
}

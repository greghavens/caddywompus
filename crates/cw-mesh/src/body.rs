//! The mesh body model (§3.1, §7.2, §7.3) and the `MeshBodies` collection
//! (§3.3) with the settled §7.1 `add` / `addByTriangleMeshData` behaviors.
//!
//! A [`MeshBody`] owns a browser name, its original imported [`PolygonMesh`]
//! (§7.3 `mesh`: triangles, quads and n-gons as imported), the display meshes it
//! owns (§9.4) and an optional converted B-Rep body (gained through the §8
//! convert feature; [`brep_body`](MeshBody::brep_body) is `None` before that).
//!
//! [`MeshBodies::add`] reproduces the settled §7.1 `add` steps 1-6 (extension-only
//! format detection, the unit factor table, one body for STL, several for a
//! multi-object OBJ, code 2 when the body count did not grow);
//! [`MeshBodies::add_by_triangle_mesh_data`] reproduces `addByTriangleMeshData`
//! (the settled details of §7.1: argument checks each code 3, normals
//! ignored after validation, unreferenced nodes dropped and renumbered,
//! coordinates narrowed to `f32` and interpreted as cm, index count not checked
//! for multiple-of-3, non-finite coordinates not checked).

use crate::enums::MeshUnits;
use crate::error::MeshError;
use crate::mesh_data::{PolygonFace, PolygonMesh, TriangleMesh, TriangleMeshList};
use crate::query;
use crate::readers::{ImportFormat, add_mesh_file};

/// The text of a refused mesh file name or extension (code 3).
pub const UNSUPPORTED_FORMAT: &str = "Unsupport file format";

/// The text of every failed mesh import (code 2).
pub const IMPORT_FAILED: &str =
    "InternalValidationError : insertProcessor.execute(pInsertRequest.get())";

/// A mesh body (§3.1, §7.3).
///
/// The settled members modelled here: `name` (get/set, the browser name),
/// `mesh` (get, the **original** imported `PolygonMesh`), `displayMesh`/
/// `meshes` (the display `TriangleMesh`es, §9.4) and the owning base or form
/// feature slot (`baseOrFormFeature` returns null when the design has no
/// history — the direct-modeling case is represented by [`None`]).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshBody {
    name: String,
    /// The body's placement (`None` is the identity): the queries see the
    /// mesh through it, and a mirroring placement turns the volume's sign.
    transform: Option<cw_math::Matrix4>,
    /// The body's own opacity override, stored in single precision.
    opacity: f32,
    /// The display overrides (§7.4): bit 1 suppresses the face-group colours,
    /// bit 2 the triangle edges.
    display_overrides: u32,
    /// Whether the body can be picked in the graphics window.
    is_selectable: bool,
    /// The body's visibility toggle.
    is_light_bulb_on: bool,
    /// The original imported data (§7.3 `mesh`), mixed tri/quad/ngon (§9.5).
    mesh: PolygonMesh,
    /// The display meshes (§7.3 `displayMesh`, §9.4).
    display_meshes: TriangleMeshList,
    /// The converted B-Rep body (settled §8 convert output: a B-Rep solid if the
    /// mesh is closed, otherwise a surface body).
    brep_body: Option<cw_brep::BRepBody>,
    /// The owning base or form feature (§7.3 `baseOrFormFeature`). Null when the
    /// design has no history (direct modeling).
    base_or_form_feature: Option<String>,
}

impl Default for MeshBody {
    fn default() -> Self {
        Self {
            name: String::new(),
            transform: None,
            opacity: 1.0,
            display_overrides: 0,
            is_selectable: true,
            is_light_bulb_on: true,
            mesh: PolygonMesh::default(),
            display_meshes: TriangleMeshList::default(),
            brep_body: None,
            base_or_form_feature: None,
        }
    }
}

/// The two display overrides of a mesh body (§7.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DisplayOverride {
    /// Face groups are drawn in the body's appearance.
    SuppressFaceGroupColors = 1,
    /// Only face-group boundary edges are drawn.
    SuppressTriangleEdges = 2,
}

impl MeshBody {
    /// A body with the given name.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Self::default()
        }
    }

    /// The body's placement; `None` is the identity.
    #[must_use]
    pub fn transform(&self) -> Option<&cw_math::Matrix4> {
        self.transform.as_ref()
    }

    /// Sets the body's placement.
    pub fn set_transform(&mut self, transform: Option<cw_math::Matrix4>) -> &Self {
        self.transform = transform;
        self
    }

    /// `area`: the sum of the triangle areas of the placed mesh, cm².
    #[must_use]
    pub fn area(&self) -> f64 {
        let nodes = query::placed_nodes(&self.mesh, self.transform.as_ref());
        query::area(&nodes, &query::triangles(&self.mesh))
    }

    /// `volume`, cm³: zero unless the mesh is closed and oriented; otherwise
    /// the determinant of the placement times the signed volume of the mesh
    /// as stored, so a mirroring placement turns the sign.
    #[must_use]
    pub fn volume(&self) -> f64 {
        if !self.is_closed() || !self.is_oriented() {
            return 0.0;
        }
        let tris = query::triangles(&self.mesh);
        let det = self
            .transform
            .as_ref()
            .map_or(1.0, cw_math::Matrix4::determinant);
        det * query::signed_volume(self.mesh.node_coordinates_as_float(), &tris)
    }

    /// `isClosed`: no edge has exactly one triangle on it.
    #[must_use]
    pub fn is_closed(&self) -> bool {
        query::is_closed(&query::triangles(&self.mesh))
    }

    /// `isOriented`: no edge carries three or more triangles, and the two
    /// triangles of an inner edge run along it in opposite directions.
    #[must_use]
    pub fn is_oriented(&self) -> bool {
        query::is_oriented(&query::triangles(&self.mesh))
    }

    /// `boundingBox`: the axis-aligned box of the placed mesh, cm, as
    /// (minimum, maximum); `None` for a mesh without triangles.
    #[must_use]
    pub fn bounding_box(&self) -> Option<([f64; 3], [f64; 3])> {
        let nodes = query::placed_nodes(&self.mesh, self.transform.as_ref());
        query::bounding_box(&nodes, &query::triangles(&self.mesh))
    }

    /// `silhouette(plane)` (§7.3): the outline of the mesh, placed by the body transform,
    /// projected onto `plane`, as closed polylines (first point repeated last), each running
    /// anticlockwise about the plane normal around the area it bounds, listed and started
    /// as [`crate::silhouette`] describes. The plane's origin and unit normal are narrowed
    /// to single precision, and the points come back at single precision, as the reference
    /// keeps the outline. A mesh seen edge-on has no outline (an empty list).
    ///
    /// # Errors
    /// An internal error (code 3) for a mesh without triangles or an outline whose edges do
    /// not close into loops; the reference fails both without a recorded code.
    pub fn silhouette(
        &self,
        plane: &cw_geom::Plane,
    ) -> Result<Vec<Vec<cw_math::Point3>>, MeshError> {
        let nodes = query::placed_nodes(&self.mesh, self.transform.as_ref());
        let tris = query::triangles(&self.mesh);
        let o = plane.origin();
        let n = plane.normal();
        #[allow(clippy::cast_possible_truncation)]
        let loops = crate::silhouette::outline(
            &nodes,
            &tris,
            [o.x as f32, o.y as f32, o.z as f32],
            [n.x as f32, n.y as f32, n.z as f32],
        )
        .ok_or_else(|| MeshError::internal("compute_outline"))?;
        Ok(loops
            .iter()
            .map(|pl| {
                pl.iter()
                    .map(|p| {
                        cw_math::Point3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))
                    })
                    .collect()
            })
            .collect())
    }

    /// `orientedMinimumBoundingBox` (§7.3): the approximate minimum-surface
    /// box of every mesh node placed by the body transform. The box block
    /// runs from minus to plus the half extents in the fitted frame; its edge
    /// vectors and centre are mapped into place, the sizes are the lengths of
    /// the mapped edges (in frame order, not sorted) and the directions are
    /// the mapped first and second edges.
    ///
    /// # Errors
    /// Code 2 for a mesh without nodes; code 3 when the length direction is
    /// of zero length or the width direction is of zero length or not
    /// perpendicular to it (a flat or degenerate fitted box).
    pub fn oriented_minimum_bounding_box(
        &self,
    ) -> Result<cw_math::OrientedBoundingBox3, MeshError> {
        let points: Vec<cw_math::Point3> = self
            .mesh
            .node_coordinates_as_float()
            .iter()
            .map(|n| {
                let p = cw_math::Point3::new(f64::from(n[0]), f64::from(n[1]), f64::from(n[2]));
                match &self.transform {
                    Some(m) => m.transform_point(p),
                    None => p,
                }
            })
            .collect();
        let frame = query::fit_box(&points).ok_or_else(|| {
            MeshError::internal("pMeshBody->getOrientedBoundingBox(block, trans)")
        })?;
        let [u, v, w] = frame.axes;
        let m = cw_math::Matrix4::from_coordinate_system(frame.center, u, v, w);
        let edge = |k: usize| {
            let h = frame.half[k];
            let mut e = [0.0; 3];
            e[k] = h - -h;
            m.transform_vector(cw_math::Vector3::new(e[0], e[1], e[2]))
        };
        let (e0, e1, e2) = (edge(0), edge(1), edge(2));
        let center = m.transform_point(cw_math::Point3::new(
            -frame.half[0] + (frame.half[0] - -frame.half[0]) * 0.5,
            -frame.half[1] + (frame.half[1] - -frame.half[1]) * 0.5,
            -frame.half[2] + (frame.half[2] - -frame.half[2]) * 0.5,
        ));
        cw_math::OrientedBoundingBox3::new(center, e0, e1, e0.length(), e1.length(), e2.length())
            .map_err(|e| MeshError::validation_message(e.to_string()))
    }

    /// `calculateCollisionsWithRay` (§7.3): every point where the ray from
    /// `origin` along `direction` (whose length plays no role) meets the
    /// mesh, ordered along the direction. Origin and direction are taken into
    /// the mesh's own space by the inverse body transform and narrowed to
    /// single precision; each hit is widened back and placed by the body
    /// transform. A hit at the origin counts, the ray runs forward only, and
    /// a ray through a shared edge or vertex reports it once per triangle. A
    /// zero direction meets nothing.
    #[must_use]
    pub fn calculate_collisions_with_ray(
        &self,
        origin: cw_math::Point3,
        direction: cw_math::Vector3,
    ) -> Vec<cw_math::Point3> {
        let (o, d) = match &self.transform {
            Some(m) => {
                let inv = m.inverse();
                (inv.transform_point(origin), inv.transform_vector(direction))
            }
            None => (origin, direction),
        };
        let hits = query::ray_hits(
            self.mesh.node_coordinates_as_float(),
            &query::triangles(&self.mesh),
            [o.x as f32, o.y as f32, o.z as f32],
            [d.x as f32, d.y as f32, d.z as f32],
        );
        hits.iter()
            .map(|h| {
                let p = cw_math::Point3::new(f64::from(h[0]), f64::from(h[1]), f64::from(h[2]));
                match &self.transform {
                    Some(m) => m.transform_point(p),
                    None => p,
                }
            })
            .collect()
    }

    /// `opacity`: the body's own override, read back at single precision.
    ///
    /// # Errors
    /// Code 2 when the stored value is exactly zero.
    pub fn opacity(&self) -> Result<f64, MeshError> {
        if self.opacity == 0.0 {
            return Err(MeshError::internal("the opacity is zero"));
        }
        Ok(f64::from(self.opacity))
    }

    /// Sets the opacity override: the value is narrowed to single precision
    /// and kept as it is, with no range check.
    pub fn set_opacity(&mut self, value: f64) -> &Self {
        self.opacity = value as f32;
        self
    }

    /// `visibleOpacity` of a body that no occurrence or component overrides:
    /// its own opacity.
    ///
    /// # Errors
    /// As [`Self::opacity`].
    pub fn visible_opacity(&self) -> Result<f64, MeshError> {
        self.opacity()
    }

    /// A display override (§7.4 getters).
    #[must_use]
    pub fn display_override(&self, kind: DisplayOverride) -> bool {
        self.display_overrides & kind as u32 != 0
    }

    /// Sets or clears a display override (§7.4 setters).
    pub fn set_display_override(&mut self, kind: DisplayOverride, value: bool) -> &Self {
        if value {
            self.display_overrides |= kind as u32;
        } else {
            self.display_overrides &= !(kind as u32);
        }
        self
    }

    /// The display overrides as their stored bit mask.
    #[must_use]
    pub fn display_override_mask(&self) -> u32 {
        self.display_overrides
    }

    /// Replaces the stored display-override bit mask.
    pub fn set_display_override_mask(&mut self, mask: u32) -> &Self {
        self.display_overrides = mask;
        self
    }

    /// `isSelectable`.
    #[must_use]
    pub fn is_selectable(&self) -> bool {
        self.is_selectable
    }

    /// Sets `isSelectable`.
    pub fn set_is_selectable(&mut self, value: bool) -> &Self {
        self.is_selectable = value;
        self
    }

    /// `isLightBulbOn`.
    #[must_use]
    pub fn is_light_bulb_on(&self) -> bool {
        self.is_light_bulb_on
    }

    /// Sets `isLightBulbOn`.
    pub fn set_is_light_bulb_on(&mut self, value: bool) -> &Self {
        self.is_light_bulb_on = value;
        self
    }

    /// The browser name (§7.3 `name`).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Sets the browser name.
    pub fn set_name(&mut self, value: impl Into<String>) -> &Self {
        self.name = value.into();
        self
    }

    /// The original imported mesh (§7.3 `mesh`): may mix triangles, quads and
    /// n-gons (§9.5).
    #[must_use]
    pub fn mesh(&self) -> &PolygonMesh {
        &self.mesh
    }

    /// Replaces the original mesh and rebuilds the display meshes from it: the
    /// list then holds exactly one mesh, the polygon mesh's display form
    /// ([`PolygonMesh::to_triangle_mesh`]).
    pub fn set_mesh(&mut self, mesh: PolygonMesh) -> &Self {
        self.mesh = mesh;
        self.refresh_display_meshes();
        self
    }

    /// Changes the original mesh in place through `edit`, then rebuilds the
    /// display meshes from it as [`set_mesh`](Self::set_mesh) does.
    pub fn edit_mesh<R>(&mut self, edit: impl FnOnce(&mut PolygonMesh) -> R) -> R {
        let result = edit(&mut self.mesh);
        self.refresh_display_meshes();
        result
    }

    fn refresh_display_meshes(&mut self) {
        let mut list = TriangleMeshList::new();
        list.add(self.mesh.to_triangle_mesh());
        self.display_meshes = list;
    }

    /// The display meshes (§7.3 `displayMesh`, §9.4).
    #[must_use]
    pub fn display_meshes(&self) -> &TriangleMeshList {
        &self.display_meshes
    }

    /// The display meshes (mutable).
    pub fn display_meshes_mut(&mut self) -> &mut TriangleMeshList {
        &mut self.display_meshes
    }

    /// The converted B-Rep body, if any.
    #[must_use]
    pub fn brep_body(&self) -> Option<&cw_brep::BRepBody> {
        self.brep_body.as_ref()
    }

    /// Replaces the converted B-Rep body.
    pub fn set_brep_body(&mut self, body: cw_brep::BRepBody) -> &Self {
        self.brep_body = Some(body);
        self
    }

    /// The owning base or form feature name (§7.3 `baseOrFormFeature`); `None`
    /// in a direct-modeling design (the settled null case).
    #[must_use]
    pub fn base_or_form_feature(&self) -> Option<&str> {
        self.base_or_form_feature.as_deref()
    }

    /// Records the owning base or form feature.
    pub fn set_base_or_form_feature(&mut self, feature: Option<impl Into<String>>) -> &Self {
        self.base_or_form_feature = feature.map(Into::into);
        self
    }
}

/// The list of mesh bodies in a component (§7.2 `MeshBodyList`): read-only
/// `item`/`count` over a returned list of bodies.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshBodyList {
    bodies: Vec<MeshBody>,
}

impl MeshBodyList {
    /// An empty list.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The body count (§7.2).
    #[must_use]
    pub fn count(&self) -> usize {
        self.bodies.len()
    }

    /// The body at `index`, or `None` (§7.2 `item`).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshBody> {
        self.bodies.get(index)
    }

    /// Appends a body.
    pub fn add(&mut self, body: MeshBody) -> &Self {
        self.bodies.push(body);
        self
    }

    /// Removes and returns the body at `index`, or `None`.
    pub fn remove(&mut self, index: usize) -> Option<MeshBody> {
        if index < self.bodies.len() {
            Some(self.bodies.remove(index))
        } else {
            None
        }
    }
}

/// The mesh body collection with the §7.1 import methods (§3.3, obtained from
/// `Component.meshBodies`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshBodies {
    list: MeshBodyList,
    /// The raw `units` ordinal of the last [`MeshBodies::add`] (§7.1 step 3):
    /// Fusion's derived factor treats any integer outside 0..=4 as
    /// millimetres.
    last_units: Option<i32>,
}

impl MeshBodies {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The body count (§3.3 `count`).
    #[must_use]
    pub fn count(&self) -> usize {
        self.list.count()
    }

    /// The body at `index`, or `None` (§3.3 `item`).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshBody> {
        self.list.item(index)
    }

    /// Appends a body.
    pub fn add_body(&mut self, body: MeshBody) -> &Self {
        self.list.add(body);
        self
    }

    /// Imports a mesh file (§7.1 `add(fullFilename, units, baseOrFormFeature)`).
    ///
    /// The settled behavior, in order:
    ///
    /// 1. a null filename is an error (code 3);
    /// 2. the format is chosen **by file extension only**: the extension is
    ///    lower-cased and must be one of the three four-character extensions
    ///    `.obj`, `.stl`, `.3mf` (dot included). Anything else — including a
    ///    missing extension or a longer one — is an error (code 3) **before the
    ///    file is opened** (no content sniffing);
    /// 3. `units` becomes a millimetres-per-file-unit factor: Centimeter 10,
    ///    Millimeter 1, Meter 1000, Inch 25.4, Foot 304.8. **Any other integer
    ///    is treated as millimetres (factor 1), not rejected**;
    /// 4. STL always produces exactly **one** body; a multi-object OBJ can
    ///    produce several; a 3MF that declares its own units ignores `units`
    ///    (step 8: the file's own unit table drives the scale);
    /// 5. the result list is the bodies appended to the component by this call;
    ///    **if the count did not grow, the call fails (code 2)**;
    /// 6. any import failure returns null (encoded here as code 2).
    ///
    /// The failure texts are fixed: `Unsupport file format` for a refused
    /// filename or extension, and [`IMPORT_FAILED`] for every import failure
    /// (a missing or unreadable file, content the reader refuses, no body).
    ///
    /// Parametric design: the call itself makes a fresh mesh-type base feature
    /// to hold the result (the caller does no startEdit/finishEdit bracketing);
    /// `base_or_form_feature` does not place the bodies in that feature — it is
    /// backwards compatibility only: passing it makes the call behave as if it
    /// were made inside `BaseFeature.startEdit`.
    ///
    /// # Errors
    /// Code 3 for a null filename or an unsupported extension; code 2 for any
    /// import failure (including a body count that did not grow).
    pub fn add(
        &mut self,
        filename: Option<&str>,
        units: i32,
        base_or_form_feature: Option<&str>,
    ) -> Result<Vec<MeshBody>, MeshError> {
        let filename = filename.ok_or_else(|| MeshError::validation_message(UNSUPPORTED_FORMAT))?;
        let format = format_from_extension(filename)
            .ok_or_else(|| MeshError::validation_message(UNSUPPORTED_FORMAT))?;
        self.last_units = Some(units);
        // Step 3: the mm-per-file-unit factor for this import.
        let mm_per_unit = MeshUnits::millimetres_per_unit_from_raw(units);
        let before = self.list.count();
        let bodies = add_mesh_file(filename, format, mm_per_unit)
            .map_err(|_| MeshError::internal(IMPORT_FAILED))?;
        // Step 5: the result list is the bodies appended by this call; if the
        // count did not grow, the call fails (code 2).
        if bodies.is_empty() {
            return Err(MeshError::internal(IMPORT_FAILED));
        }
        let mut produced = Vec::with_capacity(bodies.len());
        for mut body in bodies {
            // Step 4/6: this call re-parents any mesh base feature it created;
            // `baseOrFormFeature` is the as-if-inside-startEdit case.
            if base_or_form_feature.is_some() {
                body.set_base_or_form_feature(base_or_form_feature);
            }
            produced.push(body.clone());
            self.list.add(body);
        }
        let _ = before;
        Ok(produced)
    }

    /// The raw `units` ordinal of the last [`MeshBodies::add`] call.
    #[must_use]
    pub fn last_units(&self) -> Option<i32> {
        self.last_units
    }

    /// Builds a triangle mesh body from raw data (§7.1
    /// `addByTriangleMeshData(coordinates, coordinateIndexList, normalVectors,
    /// normalIndexList)`).
    ///
    /// `coordinates` is a flat xyz list (`double[3n]`); indices are 0-based and
    /// taken in threes. The settled behavior:
    ///
    /// 1. argument checks, each an error with **code 3** and no body created:
    ///    a null `coordinates` pointer (an empty list is passed as null, so an
    ///    **empty coordinate list is an error**); a non-empty-but-null
    ///    `coordinateIndexList`/`normalVectors`/`normalIndexList` (unrepresentable
    ///    in Rust — empty slices are the null case); a `normalIndexList` whose
    ///    length differs from `coordinateIndexList`; a `coordinates` length that
    ///    is not a multiple of 3; any `coordinateIndexList` index that is
    ///    negative or not smaller than the node count (only that list is
    ///    range-checked);
    /// 2. **normals are ignored**: once validated, `normalVectors` and
    ///    `normalIndexList` have no effect; the stored mesh gets the normals
    ///    the mesh layer computes;
    /// 3. **unreferenced nodes are dropped**: only nodes that appear in
    ///    `coordinateIndexList` are kept, in their original relative order, and
    ///    the indices are renumbered to the compacted list. With an **empty
    ///    `coordinateIndexList` no node is kept** (the sequential-triples
    ///    fallback the API documentation describes is not implemented), so the request
    ///    produces no body and the call fails with **code 2**;
    /// 4. coordinates are **narrowed to 32-bit floats** before they are stored;
    ///    coordinates are interpreted as **cm** (scale factor 10, i.e. mm per cm);
    /// 5. the index count is **not** checked for being a multiple of 3, and
    ///    non-finite coordinates are **not** checked (UNCERTAIN.md item 6 resolved
    ///    2026-12-22: the triangle count is floor(indexCount/3), so
    ///    a trailing partial triple is never read; coordinates pass through
    ///    verbatim, non-finite included).
    ///
    /// Context: works in both modes with no edit
    /// bracket; the returned body is the **first** body produced by the request.
    ///
    /// # Errors
    /// Code 3 for any argument-check failure; code 2 for an empty index list or
    /// any other import failure.
    pub fn add_by_triangle_mesh_data(
        &mut self,
        coordinates: &[f64],
        coordinate_index_list: &[i32],
        // §7.1 item 2: after validation the normal vectors are not passed on —
        // the normal index list is checked for null and length match only, its
        // indices are never range-checked (the product discards normals with
        // `verticesAndIndices` receiving vertices and indices alone).
        _normal_vectors: &[f64],
        normal_index_list: &[i32],
    ) -> Result<MeshBody, MeshError> {
        // Item 1, check 1: a null coordinates pointer — an empty list is the
        // null case in Rust.
        if coordinates.is_empty() {
            return Err(MeshError::validation("coordinates"));
        }
        // Item 1: normalIndexList non-empty and of a different length from
        // coordinateIndexList.
        if !normal_index_list.is_empty() && normal_index_list.len() != coordinate_index_list.len() {
            return Err(MeshError::validation("normalIndexList"));
        }
        // Item 1: coordinates length not a multiple of 3.
        if !coordinates.len().is_multiple_of(3) {
            return Err(MeshError::validation("coordinates"));
        }
        let node_count = coordinates.len() / 3;
        // Item 1: any coordinateIndexList index negative or not smaller than
        // the node count. The product range-checks only coordinateIndexList:
        // normalIndexList gets the null and length-match checks above and is
        // then discarded with the normal vectors, so its indices are never
        // range-checked.
        for &index in coordinate_index_list.iter() {
            if index < 0 || index as usize >= node_count {
                return Err(MeshError::validation("coordinateIndexList"));
            }
        }
        // Item 3: empty coordinateIndexList keeps no node → code 2.
        if coordinate_index_list.is_empty() {
            return Err(MeshError::internal(
                "addByTriangleMeshData: empty coordinateIndexList keeps no node",
            ));
        }
        // Item 4: coordinates narrowed to f32, interpreted as cm.
        let mut raw = TriangleMesh::new();
        for chunk in coordinates.as_chunks::<3>().0 {
            raw.add_node([chunk[0] as f32, chunk[1] as f32, chunk[2] as f32]);
        }
        raw.extend_node_indices(coordinate_index_list);
        // Item 3: unreferenced nodes dropped, the kept ones in their original
        // relative order, the connectivity remapped. Item 2: the given normals
        // are not passed on; the mesh derives its own from the geometry.
        let compact = raw.compacted();
        let mut mesh = PolygonMesh::new();
        for &node in compact.node_coordinates_as_float() {
            mesh.add_node(node);
        }
        // Item 5: floor(indexCount / 3) triangles; a trailing partial triple
        // is never read.
        for triple in compact.node_indices().as_chunks::<3>().0 {
            mesh.add_face(PolygonFace::Triangle(*triple));
        }
        // Item 6: the returned body is the first body produced by the request.
        // Its original mesh is the authoritative data; the display mesh is
        // derived from it.
        let mut body = MeshBody::new("MeshBody");
        body.set_mesh(mesh);
        self.list.add(body.clone());
        Ok(body)
    }
}

/// The import format from the filename extension (§7.1 step 2): lower-cased,
/// exactly four characters including the dot; `None` for anything else.
fn format_from_extension(filename: &str) -> Option<ImportFormat> {
    let dot = filename.rfind('.')?;
    match filename[dot..].to_ascii_lowercase().as_str() {
        ".obj" => Some(ImportFormat::Obj),
        ".stl" => Some(ImportFormat::Stl),
        ".3mf" => Some(ImportFormat::Tmf),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_geom::ErrorCode;

    /// §7.1 step 2: extension-only detection — lower-cased, exactly four
    /// characters including the dot; missing or longer extensions rejected.
    #[test]
    fn extension_detection() {
        assert_eq!(format_from_extension("part.STL"), Some(ImportFormat::Stl));
        assert_eq!(format_from_extension("a.b.stl"), Some(ImportFormat::Stl));
        assert_eq!(format_from_extension("x.3MF"), Some(ImportFormat::Tmf));
        assert_eq!(format_from_extension("x.stlx"), None);
        assert_eq!(format_from_extension("x.stl.bak"), None);
        assert_eq!(format_from_extension("noext"), None);
        assert_eq!(format_from_extension("x.ply"), None);
    }

    /// §7.1 step 1: a null filename is an error (code 3).
    #[test]
    fn null_filename_is_code_3() {
        let mut bodies = MeshBodies::new();
        let err = bodies.add(None, 0, None).expect_err("null filename");
        assert_eq!(err.code(), ErrorCode::BadApiCallError);
    }

    /// §7.1 step 2: an unsupported extension fails with code 3 BEFORE opening
    /// the file (the name does not exist; the error is the extension, not IO).
    #[test]
    fn unsupported_extension_is_code_3_before_opening() {
        let mut bodies = MeshBodies::new();
        let err = bodies
            .add(Some("does-not-exist.ply"), 0, None)
            .expect_err("bad extension");
        assert_eq!(err.code(), ErrorCode::BadApiCallError);
        assert_eq!(err.message(), UNSUPPORTED_FORMAT);
    }

    /// §7.1 step 3: the raw units ordinal is recorded; the factor table lives in
    /// `MeshUnits` (any other integer → millimetres).
    #[test]
    fn units_recorded() {
        let mut bodies = MeshBodies::new();
        let err = bodies.add(Some("missing.stl"), 7, None);
        // The extension check passed (step 2), so the failure is the import
        // (code 2), and the units ordinal was recorded before it.
        assert_eq!(
            err.expect_err("missing file").code(),
            ErrorCode::InternalValidationError
        );
        assert_eq!(bodies.last_units(), Some(7));
    }

    /// §7.1 addByTriangleMeshData item 1: empty coordinate list → code 3.
    #[test]
    fn empty_coordinates_is_code_3() {
        let mut bodies = MeshBodies::new();
        let err = bodies
            .add_by_triangle_mesh_data(&[], &[0, 1, 2], &[], &[])
            .expect_err("empty coords");
        assert_eq!(err.code(), ErrorCode::BadApiCallError);
        assert_eq!(bodies.count(), 0);
    }

    /// §7.1 item 1: coordinates length not a multiple of 3 → code 3.
    #[test]
    fn coordinates_not_multiple_of_3() {
        let mut bodies = MeshBodies::new();
        let err = bodies
            .add_by_triangle_mesh_data(&[0.0, 0.0, 0.0, 1.0], &[0, 1, 2], &[], &[])
            .expect_err("not multiple of 3");
        assert_eq!(err.code(), ErrorCode::BadApiCallError);
    }

    /// §7.1 item 1: normalIndexList length differing from coordinateIndexList
    /// → code 3.
    #[test]
    fn normal_index_length_mismatch() {
        let mut bodies = MeshBodies::new();
        let err = bodies
            .add_by_triangle_mesh_data(
                &[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                &[0, 1, 2],
                &[0.0, 0.0, 1.0],
                &[0, 1],
            )
            .expect_err("length mismatch");
        assert_eq!(err.code(), ErrorCode::BadApiCallError);
    }

    /// §7.1 item 1: an index negative or not smaller than the node count →
    /// code 3.
    #[test]
    fn out_of_range_index_is_code_3() {
        let mut bodies = MeshBodies::new();
        let coords = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0];
        let err = bodies
            .add_by_triangle_mesh_data(&coords, &[0, 1, 3], &[], &[])
            .expect_err("index 3 >= node count 3");
        assert_eq!(err.code(), ErrorCode::BadApiCallError);
        let err = bodies
            .add_by_triangle_mesh_data(&coords, &[-1, 1, 2], &[], &[])
            .expect_err("negative index");
        assert_eq!(err.code(), ErrorCode::BadApiCallError);
    }

    /// The product range-checks only coordinateIndexList: a normalIndexList
    /// index outside the node range is accepted (normals are discarded after
    /// the null and length-match checks).
    #[test]
    fn out_of_range_normal_index_is_accepted() {
        let mut bodies = MeshBodies::new();
        let coords = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0];
        let body = bodies
            .add_by_triangle_mesh_data(&coords, &[0, 1, 2], &[0.0; 9], &[99, 0, 1])
            .expect("normal index not range-checked");
        assert_eq!(
            body.display_meshes()
                .item(0)
                .expect("mesh")
                .triangle_count(),
            1
        );
    }

    /// §7.1 item 3: empty coordinateIndexList keeps no node → code 2 (the
    /// sequential-triples fallback is not implemented).
    #[test]
    fn empty_index_list_is_code_2() {
        let mut bodies = MeshBodies::new();
        let err = bodies
            .add_by_triangle_mesh_data(&[0.0, 0.0, 0.0], &[], &[], &[])
            .expect_err("empty indices");
        assert_eq!(err.code(), ErrorCode::InternalValidationError);
        assert_eq!(bodies.count(), 0);
    }

    /// §7.1 items 2-4: happy path — normals ignored, unreferenced nodes dropped
    /// and renumbered, coordinates narrowed to f32.
    #[test]
    fn triangle_mesh_data_happy_path() {
        let mut bodies = MeshBodies::new();
        let coords = [
            0.0_f64, 0.0, 0.0, // node 0
            1.0, 0.0, 0.0, // node 1
            0.0, 1.0, 0.0, // node 2
            5.0, 5.0, 5.0, // node 3 (unreferenced)
        ];
        let body = bodies
            .add_by_triangle_mesh_data(&coords, &[0, 1, 2], &[0.0, 0.0, 1.0], &[0, 1, 2])
            .expect("valid");
        let mesh = body.display_meshes().item(0).expect("one mesh");
        assert_eq!(mesh.node_count(), 3); // the unreferenced node dropped
        assert_eq!(mesh.node_indices(), &[0, 1, 2]); // renumbered
        assert_eq!(mesh.triangle_count(), 1);
        assert_eq!(bodies.count(), 1);
    }

    /// §7.1 items 3-4: the body's original mesh is populated, nodes keep their
    /// original relative order after compaction (not first-reference order),
    /// the connectivity is remapped, and the display mesh is derived from the
    /// same data.
    #[test]
    fn triangle_mesh_data_keeps_original_node_order() {
        let mut bodies = MeshBodies::new();
        let coords = [
            0.0_f64, 0.0, 0.0, // node 0
            1.0, 0.0, 0.0, // node 1
            7.0, 7.0, 7.0, // node 2 (unreferenced)
            0.0, 1.0, 0.0, // node 3
        ];
        let body = bodies
            .add_by_triangle_mesh_data(&coords, &[3, 0, 1], &[], &[])
            .expect("valid");
        let expected_nodes = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];
        let mesh = body.mesh();
        assert_eq!(mesh.node_count(), 3);
        assert_eq!(mesh.node_coordinates_as_double(), expected_nodes);
        assert_eq!(mesh.triangle_count(), 1);
        assert_eq!(mesh.triangle_node_indices(), vec![2, 0, 1]);
        let display = body.display_meshes().item(0).expect("display mesh");
        assert_eq!(display.node_coordinates_as_double(), expected_nodes);
        assert_eq!(display.node_indices(), &[2, 0, 1]);
    }

    /// §7.1 item 5: the index count is NOT checked for multiple-of-3 — a
    /// trailing partial triple is accepted here; Fusion reads
    /// floor(indexCount/3) triples, so the trailing partial triple is never
    /// read (UNCERTAIN.md item 6 resolved 2026-12-22).
    #[test]
    fn partial_triple_accepted() {
        let mut bodies = MeshBodies::new();
        let coords = [0.0_f64, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0];
        let body = bodies
            .add_by_triangle_mesh_data(&coords, &[0, 1, 2, 0], &[], &[])
            .expect("partial triple accepted");
        let mesh = body.display_meshes().item(0).expect("one mesh");
        assert_eq!(mesh.node_indices().len(), 3);
        assert_eq!(mesh.triangle_count(), 1); // truncated on read
        assert_eq!(body.mesh().triangle_count(), 1);
    }
}

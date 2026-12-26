//! Created PMI: hole/thread notes and leader line notes, their creation inputs, and what
//! they need from the design ([`PmiGeometryHost`]).

use cw_math::{Point3, Vector3};

use super::hole_text::{HoleNoteTextParameters, UserText, generate_hole_note};
use super::segments::PmiSegment;
use super::values::{
    DisplaySettings, GeometricValue, GeometricValueTolerance, PmiPreferences, PmiSettings,
    UnitDisplayPreferences,
};
use crate::enums::{
    HoleType, HorizontalAlignment, LeaderLineNotePlaneType, PmiStandardType, PmiSymbolType,
    VerticalAlignment,
};
use crate::error::{ApiError, ApiResult};
use crate::host::EntityRef;
use crate::image::PlaneFrame;

/// Thread description of a threaded hole or boss.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ThreadInfo {
    /// Thread type (table name).
    pub thread_type: String,
    /// Thread size.
    pub size: String,
    /// Designation; must be non-empty for downstream consumers to see the thread.
    pub designation: String,
    /// Class.
    pub class: String,
    /// Left-handed.
    pub is_left_handed: bool,
}

/// What the design measures on a set of hole or boss faces (cm, rad).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HoleFacts {
    /// Hole (else boss).
    pub is_hole: bool,
    /// Hole type.
    pub hole_type: Option<HoleType>,
    /// Conical segment of a complex hole.
    pub is_conical_part: bool,
    /// Number of holes or bosses referenced.
    pub quantity: i32,
    /// Diameter.
    pub diameter: Option<f64>,
    /// Depth (boss height); `None` for through holes.
    pub depth: Option<f64>,
    /// Through hole.
    pub is_through: bool,
    /// Bottom radius.
    pub radius: Option<f64>,
    /// Modeled thread.
    pub thread: Option<ThreadInfo>,
    /// Threaded through.
    pub is_threaded_through: bool,
    /// Thread depth.
    pub thread_depth: Option<f64>,
    /// Counterbore diameter.
    pub counterbore_diameter: Option<f64>,
    /// Counterbore depth.
    pub counterbore_depth: Option<f64>,
    /// Counterbore radius.
    pub counterbore_radius: Option<f64>,
    /// Countersink diameter.
    pub countersink_diameter: Option<f64>,
    /// Countersink angle.
    pub countersink_angle: Option<f64>,
    /// Default annotation plane.
    pub plane: Option<PlaneFrame>,
    /// Default text point.
    pub text_point: Option<Point3>,
}

/// Why a face set cannot carry a hole/thread note.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaceSetProblem {
    /// An entry is not a usable face.
    Invalid,
    /// A face is in a read-only component.
    ReadOnlyComponent,
    /// The faces come from different component instances.
    MixedInstances,
    /// The faces are not equivalent holes or bosses.
    NotHoleOrBoss,
}

/// The kind of geometry a leader line note points at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LeaderGeometryKind {
    /// A planar face.
    PlanarFace,
    /// A cylindrical or conical face.
    CylinderOrConeFace,
    /// Any other face.
    OtherFace,
    /// A straight edge running in this direction (start to end).
    LinearEdge(Vector3),
    /// A circular edge.
    CircularEdge,
    /// An elliptical edge.
    EllipticalEdge,
    /// A vertex at this point.
    Vertex(Point3),
}

/// What PMI needs from the design.
pub trait PmiGeometryHost {
    /// Whether the design's active unit system is imperial (it decides the inferred PMI
    /// standard).
    fn is_imperial_unit_system(&self) -> bool;
    /// The application's unit-value display preferences; the standard ones by default.
    fn unit_display_preferences(&self) -> UnitDisplayPreferences {
        UnitDisplayPreferences::default()
    }
    /// The application's PMI preferences; the standard ones by default.
    fn pmi_preferences(&self) -> PmiPreferences {
        PmiPreferences::default()
    }
    /// The diameter (cm) of the bounding box of the design's bodies; `None` without bodies.
    fn bodies_box_diameter(&self) -> Option<f64>;
    /// The length (cm) of one of the document's default length units.
    fn document_length_unit_cm(&self) -> f64;
    /// Analyses a face set for a hole/thread note.
    ///
    /// # Errors
    /// The problem that makes the set unusable.
    fn analyze_hole_faces(&self, faces: &[EntityRef]) -> Result<HoleFacts, FaceSetProblem>;
    /// The kind of a face, edge or vertex a leader line note may point at; `None` for other
    /// entities and other edge kinds.
    fn leader_geometry(&self, entity: &EntityRef) -> Option<LeaderGeometryKind>;
    /// The default target point on the geometry.
    fn default_target_point(&self, entity: &EntityRef) -> Point3;
    /// Whether a point lies on the geometry.
    fn is_point_on(&self, entity: &EntityRef, point: Point3) -> bool;
    /// Whether a face is planar.
    fn is_planar_face(&self, face: &EntityRef) -> bool;
    /// The planar faces adjacent to the geometry.
    fn adjacent_planar_faces(&self, entity: &EntityRef) -> Vec<EntityRef>;
    /// The normal of a candidate annotation plane of a plane type on the geometry (with its
    /// face for the face-based types); `None` when the plane has no fixed normal.
    fn candidate_plane_normal(
        &self,
        kind: LeaderLineNotePlaneType,
        geometry: &EntityRef,
        face: Option<&EntityRef>,
    ) -> Option<Vector3>;
    /// The annotation plane of a plane type through a target point.
    fn annotation_plane(
        &self,
        kind: LeaderLineNotePlaneType,
        geometry: &EntityRef,
        face: Option<&EntityRef>,
        target: Point3,
    ) -> Option<PlaneFrame>;
}

/// The point tolerance of the on-plane test (cm).
const POINT_TOLERANCE: f64 = 1e-10;

/// The coordinates of an on-plane point along the plane's axes; `None` off the plane.
fn plane_offset(pl: &PlaneFrame, p: Point3) -> Option<(f64, f64)> {
    let d = p - pl.origin;
    let n = pl.normal.length();
    let distance = if n > 0.0 {
        d.dot(pl.normal) / n
    } else {
        f64::NAN
    };
    if !(distance.abs() <= POINT_TOLERANCE) {
        return None;
    }
    let (u, v) = (pl.x_axis, pl.y_axis);
    let (uu, uv, vv) = (u.dot(u), u.dot(v), v.dot(v));
    let (du, dv) = (d.dot(u), d.dot(v));
    let det = uu * vv - uv * uv;
    Some(((du * vv - dv * uv) / det, (dv * uu - du * uv) / det))
}

fn finite(p: Point3) -> ApiResult<Point3> {
    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
        Ok(p)
    } else {
        Err(ApiError::bad_call("invalid point"))
    }
}

/// Members shared by `PMIInput` and `PMICreatedAnnotation`.
#[derive(Clone, Debug, PartialEq)]
pub struct AnnotationLayout {
    /// `isPerpendicularLine`.
    pub is_perpendicular_line: bool,
    /// `horizontalAlignment`.
    pub horizontal_alignment: HorizontalAlignment,
    /// `verticalAlignment`.
    pub vertical_alignment: VerticalAlignment,
    plane: Option<PlaneFrame>,
    /// The text point as coordinates along the plane's axes.
    text_offset: Option<(f64, f64)>,
    /// `leaderLineExtension` (cm).
    pub leader_line_extension: f64,
    segments: Vec<PmiSegment>,
    show_imported_geometry: bool,
    has_imported_geometry: bool,
}

impl Default for AnnotationLayout {
    fn default() -> Self {
        Self {
            is_perpendicular_line: false,
            horizontal_alignment: HorizontalAlignment::Left,
            vertical_alignment: VerticalAlignment::Middle,
            plane: None,
            text_offset: None,
            leader_line_extension: 0.0,
            segments: Vec::new(),
            show_imported_geometry: false,
            has_imported_geometry: false,
        }
    }
}

impl AnnotationLayout {
    /// `plane`.
    ///
    /// # Errors
    /// Code 3 when no plane is set.
    pub fn plane(&self) -> ApiResult<PlaneFrame> {
        self.plane
            .ok_or_else(|| ApiError::bad_call("the annotation plane is not set"))
    }

    /// `annotationTextPoint`: the stored offset along the current plane's axes, so the
    /// point follows the plane.
    ///
    /// # Errors
    /// Code 3 when the point has not been set; code 2 without a plane.
    pub fn annotation_text_point(&self) -> ApiResult<Point3> {
        let (a, b) = self
            .text_offset
            .ok_or_else(|| ApiError::bad_call("the text point has not been set"))?;
        let pl = self
            .plane
            .ok_or_else(|| ApiError::internal("the annotation plane is not set"))?;
        Ok(pl.origin + pl.x_axis * a + pl.y_axis * b)
    }

    /// `annotationTextPoint` (set): the point must lie on the annotation plane (within the
    /// point tolerance); it is kept as its offset along the plane's axes.
    ///
    /// # Errors
    /// Code 3 for a point off the plane; code 2 without a plane.
    pub fn set_annotation_text_point(&mut self, p: Point3) -> ApiResult<bool> {
        let pl = self
            .plane
            .ok_or_else(|| ApiError::internal("the annotation plane is not set"))?;
        let offset = plane_offset(&pl, p)
            .ok_or_else(|| ApiError::bad_call("the text point must be on the annotation plane"))?;
        self.text_offset = Some(offset);
        Ok(true)
    }

    /// `segments`.
    #[must_use]
    pub fn segments(&self) -> &[PmiSegment] {
        &self.segments
    }

    /// `segments` (set): replaces the text.
    pub fn set_segments(&mut self, s: Vec<PmiSegment>) -> bool {
        self.segments = s;
        true
    }

    /// `plainText`.
    #[must_use]
    pub fn plain_text(&self) -> String {
        super::segments::plain_text(&self.segments)
    }

    /// `hasImportedGeometry`.
    #[must_use]
    pub const fn has_imported_geometry(&self) -> bool {
        self.has_imported_geometry
    }

    /// Marks the annotation as made by conversion.
    pub fn mark_converted(&mut self) {
        self.has_imported_geometry = true;
    }

    /// `isShowImportedGeometry`.
    #[must_use]
    pub const fn is_show_imported_geometry(&self) -> bool {
        self.show_imported_geometry
    }

    /// `isShowImportedGeometry` (set): turning it on needs imported geometry.
    ///
    /// # Errors
    /// Code 3 when turning it on without imported geometry.
    pub fn set_show_imported_geometry(&mut self, v: bool) -> ApiResult<bool> {
        if v && !self.has_imported_geometry {
            return Err(ApiError::bad_call(
                "the annotation has no imported geometry",
            ));
        }
        self.show_imported_geometry = v;
        Ok(true)
    }
}

/// Splits a hole-note template into segments: `<br/>` becomes a line break, drafting
/// characters become symbol segments, escaped tokens are shown as `<NAME>`.
#[must_use]
pub fn template_segments(template: &str) -> Vec<PmiSegment> {
    let glyph = |c: char| match c {
        '\u{2300}' => Some(PmiSymbolType::Diameter),
        '\u{2334}' => Some(PmiSymbolType::Counterbore),
        '\u{2335}' => Some(PmiSymbolType::Countersink),
        '\u{21A7}' => Some(PmiSymbolType::Depth),
        _ => None,
    };
    let mut out = Vec::new();
    for (i, line) in template.split("<br/>").enumerate() {
        if i > 0 {
            out.push(PmiSegment::LineBreak);
        }
        let text = line.replace("&lt;", "<").replace("&gt;", ">");
        let mut buf = String::new();
        for c in text.chars() {
            if let Some(s) = glyph(c) {
                if !buf.is_empty() {
                    out.push(PmiSegment::Text(std::mem::take(&mut buf)));
                }
                out.push(PmiSegment::Symbol(s));
            } else {
                buf.push(c);
            }
        }
        if !buf.is_empty() {
            out.push(PmiSegment::Text(buf));
        }
    }
    out
}

/// The semantic data of a hole/thread note, shared by the input and the note.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleNoteData {
    existing: bool,
    standard: PmiStandardType,
    facts: HoleFacts,
    faces: Vec<EntityRef>,
    /// `isWantSelectAllMatchingHoles`.
    pub is_want_select_all_matching_holes: bool,
    /// `primaryDisplaySettings`.
    pub primary_display_settings: DisplaySettings,
    has_secondary: bool,
    secondary: DisplaySettings,
    want_quantity: bool,
    diameter: GeometricValue,
    shaft_tolerance: GeometricValueTolerance,
    is_through: bool,
    depth: GeometricValue,
    radius: GeometricValue,
    is_threaded: bool,
    thread_info: Option<ThreadInfo>,
    is_threaded_through: bool,
    thread_depth: GeometricValue,
    counterbore_diameter: GeometricValue,
    counterbore_depth: GeometricValue,
    counterbore_radius: GeometricValue,
    countersink_diameter: GeometricValue,
    countersink_angle: GeometricValue,
    /// `isFlipHoleNormal`.
    pub is_flip_hole_normal: bool,
    /// Layout members.
    pub layout: AnnotationLayout,
    user_text: UserText,
}

fn modeled(v: Option<f64>) -> GeometricValue {
    v.map_or_else(GeometricValue::create, GeometricValue::modeled)
}

fn problem_error(p: FaceSetProblem) -> ApiError {
    ApiError::bad_call(match p {
        FaceSetProblem::Invalid => "the faces are not valid",
        FaceSetProblem::ReadOnlyComponent => "a face is in a read-only component",
        FaceSetProblem::MixedInstances => "the faces come from different component instances",
        FaceSetProblem::NotHoleOrBoss => "the faces are not equivalent holes or bosses",
    })
}

impl HoleNoteData {
    fn from_facts(
        faces: Vec<EntityRef>,
        facts: HoleFacts,
        settings: &PmiSettings,
        preferences: UnitDisplayPreferences,
        imperial: bool,
    ) -> Self {
        let mut layout = AnnotationLayout {
            plane: facts.plane,
            ..AnnotationLayout::default()
        };
        if let Some(t) = facts.text_point {
            // The default text point lies on the default plane.
            let _ = layout.set_annotation_text_point(t);
        }
        layout.segments.clear();
        let mut d = Self {
            existing: false,
            standard: settings.pmi_standard_type(imperial),
            faces,
            is_want_select_all_matching_holes: false,
            primary_display_settings: DisplaySettings::create(preferences),
            has_secondary: false,
            secondary: DisplaySettings::create(preferences),
            want_quantity: true,
            diameter: modeled(facts.diameter),
            shaft_tolerance: GeometricValueTolerance::create(),
            is_through: facts.is_through,
            depth: modeled(facts.depth),
            radius: modeled(facts.radius),
            is_threaded: facts.thread.is_some(),
            thread_info: facts.thread.clone(),
            is_threaded_through: facts.is_threaded_through,
            thread_depth: modeled(facts.thread_depth),
            counterbore_diameter: modeled(facts.counterbore_diameter),
            counterbore_depth: modeled(facts.counterbore_depth),
            counterbore_radius: modeled(facts.counterbore_radius),
            countersink_diameter: modeled(facts.countersink_diameter),
            countersink_angle: modeled(facts.countersink_angle),
            is_flip_hole_normal: false,
            layout,
            user_text: UserText::new(),
            facts,
        };
        d.regenerate();
        d
    }

    /// The template parameters of the current data.
    #[must_use]
    pub fn text_parameters(&self) -> HoleNoteTextParameters {
        let model_type = self.facts.hole_type.map_or(1, |t| t.value() + 1);
        HoleNoteTextParameters {
            hole_type: model_type,
            want_quantity: self.want_quantity,
            has_nominal_diameter: self.diameter.has_value(),
            has_tolerances: self.diameter.tolerance.has_tolerances(),
            is_through: self.is_through,
            has_depth: self.depth.has_value() && !self.is_through,
            has_depth_tolerances: self.depth.tolerance.has_tolerances(),
            has_radius: self.radius.has_value(),
            has_radius_tolerances: self.radius.tolerance.has_tolerances(),
            has_counterbore_diameter: self.counterbore_diameter.has_value(),
            has_counterbore_depth: self.counterbore_depth.has_value(),
            has_counterbore_radius: self.counterbore_radius.has_value(),
            has_counterbore_radius_tolerances: self.counterbore_radius.tolerance.has_tolerances(),
            has_countersink_angle: self.countersink_angle.has_value(),
            has_countersink_diameter: self.countersink_diameter.has_value(),
            is_threaded: self.is_threaded && self.thread_info.is_some(),
            is_threaded_through: self.is_threaded_through,
            has_thread_depth: self.thread_depth.has_value() && !self.is_threaded_through,
            has_thread_depth_tolerances: self.thread_depth.tolerance.has_tolerances(),
            is_conical_part: self.facts.is_conical_part,
        }
    }

    /// Regenerates the segments from the semantic data, keeping user text.
    pub fn regenerate(&mut self) {
        let t = generate_hole_note(self.standard, &self.text_parameters(), &self.user_text);
        self.layout.segments = template_segments(&t);
    }

    /// The user-typed text kept around the tokens.
    pub fn user_text_mut(&mut self) -> &mut UserText {
        &mut self.user_text
    }

    /// `faces` (input).
    #[must_use]
    pub fn faces(&self) -> &[EntityRef] {
        &self.faces
    }

    /// `faces` (set, input): re-analyses the set.
    ///
    /// # Errors
    /// Code 3 for an empty or unusable set.
    pub fn set_faces(
        &mut self,
        host: &dyn PmiGeometryHost,
        faces: &[EntityRef],
    ) -> ApiResult<bool> {
        if faces.is_empty() {
            return Err(ApiError::bad_call("no faces were given"));
        }
        let facts = host.analyze_hole_faces(faces).map_err(problem_error)?;
        self.faces = faces.to_vec();
        self.facts = facts;
        Ok(true)
    }

    /// `isHoleAnnotation`.
    #[must_use]
    pub const fn is_hole_annotation(&self) -> bool {
        self.facts.is_hole
    }

    /// `holeType`.
    #[must_use]
    pub const fn hole_type(&self) -> Option<HoleType> {
        self.facts.hole_type
    }

    /// `quantity`.
    #[must_use]
    pub const fn quantity(&self) -> i32 {
        self.facts.quantity
    }

    /// `hasSecondaryDisplaySettings`.
    #[must_use]
    pub const fn has_secondary_display_settings(&self) -> bool {
        self.has_secondary
    }

    /// `hasSecondaryDisplaySettings` (set).
    pub fn set_has_secondary_display_settings(&mut self, v: bool) -> bool {
        self.has_secondary = v;
        true
    }

    /// `secondaryDisplaySettings`.
    #[must_use]
    pub const fn secondary_display_settings(&self) -> &DisplaySettings {
        &self.secondary
    }

    /// `secondaryDisplaySettings` (set): also turns dual dimensioning on.
    pub fn set_secondary_display_settings(&mut self, v: DisplaySettings) -> bool {
        self.secondary = v;
        self.has_secondary = true;
        true
    }

    /// `isWantQuantityNote`.
    #[must_use]
    pub const fn is_want_quantity_note(&self) -> bool {
        self.want_quantity
    }

    /// `isWantQuantityNote` (set): resets the segments.
    pub fn set_want_quantity_note(&mut self, v: bool) -> bool {
        self.want_quantity = v;
        self.regenerate();
        true
    }

    /// Stores a hole value the way every value setter does: a value with `hasValue` is
    /// refused unless `allowed`; an essentially zero value with `hasValue` takes the modeled
    /// one when `has_modeled`; a value not essentially the modeled one is flagged as
    /// overridden. Resets the segments.
    fn apply_value(
        &mut self,
        slot: fn(&mut Self) -> &mut GeometricValue,
        mut v: GeometricValue,
        allowed: bool,
        has_modeled: bool,
        modeled: Option<f64>,
        refusal: &'static str,
    ) -> ApiResult<bool> {
        if v.has_value() && !allowed {
            return Err(ApiError::bad_call(refusal));
        }
        v.resolve_against(modeled.unwrap_or(0.0), has_modeled);
        *slot(self) = v;
        self.regenerate();
        Ok(true)
    }

    /// `diameter`.
    #[must_use]
    pub const fn diameter(&self) -> &GeometricValue {
        &self.diameter
    }

    /// `diameter` (set): a value of 0 with `hasValue` takes the modeled diameter, and a
    /// value that is not the modeled one is flagged as overridden. Resets the segments. A
    /// limits-and-fits value with a shaft class then passes that class, with its limits at
    /// the value, on as `shaftTolerance`.
    ///
    /// # Errors
    /// Code 3 for a value on the conical part of a complex hole; code 2 when the shaft class
    /// has no limits at the value (the diameter stays set).
    pub fn set_diameter(&mut self, v: GeometricValue) -> ApiResult<bool> {
        let conical = self.facts.is_conical_part;
        if v.has_value() && conical {
            return Err(ApiError::bad_call("the hole has no diameter"));
        }
        let mut v = v;
        v.resolve_against(self.facts.diameter.unwrap_or(0.0), !conical);
        self.diameter = v;
        self.regenerate();
        let t = &self.diameter.tolerance;
        if self.diameter.has_value() && t.has_shaft_tolerance_class() && t.is_limits_fits() {
            self.shaft_tolerance = t
                .shaft_fit_at(self.diameter.value())
                .ok_or_else(|| ApiError::internal("the shaft fit has no limits at this size"))?;
        }
        Ok(true)
    }

    /// `shaftTolerance`.
    #[must_use]
    pub const fn shaft_tolerance(&self) -> &GeometricValueTolerance {
        &self.shaft_tolerance
    }

    /// `shaftTolerance` (set): does not reset the segments.
    pub fn set_shaft_tolerance(&mut self, v: GeometricValueTolerance) -> bool {
        self.shaft_tolerance = v;
        true
    }

    /// `isThrough`.
    #[must_use]
    pub const fn is_through(&self) -> bool {
        self.is_through
    }

    /// `isThrough` (set): `true` removes the depth; `false` on a note restores the measured
    /// depth without tolerance, on an input passes the depth on. Resets the segments.
    pub fn set_through(&mut self, v: bool) -> bool {
        self.is_through = v;
        if v {
            self.depth = GeometricValue::create();
        } else if self.existing {
            self.depth = modeled(self.facts.depth);
        }
        self.regenerate();
        true
    }

    /// `depth`.
    #[must_use]
    pub const fn depth(&self) -> &GeometricValue {
        &self.depth
    }

    /// `depth` (set).
    ///
    /// # Errors
    /// Code 3 for a value on the conical part of a complex hole.
    pub fn set_depth(&mut self, v: GeometricValue) -> ApiResult<bool> {
        let conical = self.facts.is_conical_part;
        let modeled = self.facts.depth;
        self.apply_value(
            |d| &mut d.depth,
            v,
            !conical,
            !conical,
            modeled,
            "the hole has no depth",
        )
    }

    /// `radius`.
    #[must_use]
    pub const fn radius(&self) -> &GeometricValue {
        &self.radius
    }

    /// `radius` (set).
    ///
    /// # Errors
    /// Code 3 for a value while the hole is through.
    pub fn set_radius(&mut self, v: GeometricValue) -> ApiResult<bool> {
        let through = self.is_through;
        let modeled = self.facts.radius;
        self.apply_value(
            |d| &mut d.radius,
            v,
            !through,
            modeled.is_some(),
            modeled,
            "a through hole has no bottom radius",
        )
    }

    fn no_conical(&self) -> ApiResult<()> {
        if self.facts.is_conical_part {
            Err(ApiError::bad_call("a conical segment has no thread"))
        } else {
            Ok(())
        }
    }

    /// `isThreaded`.
    #[must_use]
    pub const fn is_threaded(&self) -> bool {
        self.is_threaded
    }

    /// `isThreaded` (set): on a note `false` removes the thread; on an input it is ignored
    /// until `true`, which needs `threadInfo` at `add`. Resets the segments.
    ///
    /// # Errors
    /// Code 3 on a conical segment.
    pub fn set_threaded(&mut self, v: bool) -> ApiResult<bool> {
        self.no_conical()?;
        self.is_threaded = v;
        if !v && self.existing {
            self.thread_info = None;
        }
        self.regenerate();
        Ok(true)
    }

    /// `threadInfo`: `None` when not threaded.
    #[must_use]
    pub fn thread_info(&self) -> Option<&ThreadInfo> {
        if self.is_threaded {
            self.thread_info.as_ref()
        } else {
            None
        }
    }

    /// `threadInfo` (set): resets the segments.
    ///
    /// # Errors
    /// Code 3 on a conical segment.
    pub fn set_thread_info(&mut self, v: Option<ThreadInfo>) -> ApiResult<bool> {
        self.no_conical()?;
        self.thread_info = v;
        self.regenerate();
        Ok(true)
    }

    /// `isThreadedThrough`.
    #[must_use]
    pub const fn is_threaded_through(&self) -> bool {
        self.is_threaded_through
    }

    /// `isThreadedThrough` (set): `true` removes the thread depth. Resets the segments.
    ///
    /// # Errors
    /// Code 3 on a conical segment.
    pub fn set_threaded_through(&mut self, v: bool) -> ApiResult<bool> {
        self.no_conical()?;
        self.is_threaded_through = v;
        if v {
            self.thread_depth = GeometricValue::create();
        }
        self.regenerate();
        Ok(true)
    }

    /// `threadDepth`.
    #[must_use]
    pub const fn thread_depth(&self) -> &GeometricValue {
        &self.thread_depth
    }

    /// `threadDepth` (set): the modeled value is the thread's depth (the hole's depth for a
    /// full-length thread).
    ///
    /// # Errors
    /// Code 3 for a value on the conical part of a complex hole.
    pub fn set_thread_depth(&mut self, v: GeometricValue) -> ApiResult<bool> {
        let conical = self.facts.is_conical_part;
        let threaded = self.facts.thread.is_some();
        let modeled = self.facts.thread_depth;
        self.apply_value(
            |d| &mut d.thread_depth,
            v,
            !conical,
            threaded,
            modeled,
            "a conical segment has no thread",
        )
    }

    /// Whether the hole has countersink properties: a countersink hole or the conical part
    /// of a complex hole.
    fn has_countersink(&self) -> bool {
        self.facts.hole_type == Some(HoleType::Countersink) || self.facts.is_conical_part
    }

    /// Counterbore values: 0 diameter, 1 depth, 2 radius.
    #[must_use]
    pub const fn counterbore(&self, which: usize) -> &GeometricValue {
        match which {
            0 => &self.counterbore_diameter,
            1 => &self.counterbore_depth,
            _ => &self.counterbore_radius,
        }
    }

    /// Sets a counterbore value (0 diameter, 1 depth, 2 radius).
    ///
    /// # Errors
    /// Code 3 for a value when the hole is not a counterbore hole (for the radius: has no
    /// counterbore radius).
    pub fn set_counterbore(&mut self, which: usize, v: GeometricValue) -> ApiResult<bool> {
        let counterbore = self.facts.hole_type == Some(HoleType::Counterbore);
        let (slot, ok, modeled): (fn(&mut Self) -> &mut GeometricValue, bool, Option<f64>) =
            match which {
                0 => (
                    |d| &mut d.counterbore_diameter,
                    counterbore,
                    self.facts.counterbore_diameter,
                ),
                1 => (
                    |d| &mut d.counterbore_depth,
                    counterbore,
                    self.facts.counterbore_depth,
                ),
                _ => (
                    |d| &mut d.counterbore_radius,
                    self.facts.counterbore_radius.is_some(),
                    self.facts.counterbore_radius,
                ),
            };
        self.apply_value(
            slot,
            v,
            ok,
            ok,
            modeled,
            "the hole is not a counterbore hole",
        )
    }

    /// `countersinkDiameter`.
    #[must_use]
    pub const fn countersink_diameter(&self) -> &GeometricValue {
        &self.countersink_diameter
    }

    /// `countersinkDiameter` (set).
    ///
    /// # Errors
    /// Code 3 for a value when the hole has no countersink.
    pub fn set_countersink_diameter(&mut self, v: GeometricValue) -> ApiResult<bool> {
        let ok = self.has_countersink();
        let modeled = self.facts.countersink_diameter;
        self.apply_value(
            |d| &mut d.countersink_diameter,
            v,
            ok,
            ok,
            modeled,
            "the hole has no countersink",
        )
    }

    /// `countersinkAngle` (rad).
    #[must_use]
    pub const fn countersink_angle(&self) -> &GeometricValue {
        &self.countersink_angle
    }

    /// `countersinkAngle` (set).
    ///
    /// # Errors
    /// Code 3 for a value when the hole has no countersink.
    pub fn set_countersink_angle(&mut self, v: GeometricValue) -> ApiResult<bool> {
        let ok = self.has_countersink();
        let modeled = self.facts.countersink_angle;
        self.apply_value(
            |d| &mut d.countersink_angle,
            v,
            ok,
            ok,
            modeled,
            "the hole has no countersink",
        )
    }
}

/// `PMIHoleThreadNoteInput`.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleThreadNoteInput {
    /// The note data.
    pub data: HoleNoteData,
}

impl HoleThreadNoteInput {
    /// `PMIHoleThreadNotes.createInput(faces)`.
    ///
    /// # Errors
    /// Code 3 for an empty or unusable face set.
    pub fn new(
        host: &dyn PmiGeometryHost,
        settings: &PmiSettings,
        faces: &[EntityRef],
    ) -> ApiResult<Self> {
        if faces.is_empty() {
            return Err(ApiError::bad_call("no faces were given"));
        }
        let facts = host.analyze_hole_faces(faces).map_err(problem_error)?;
        Ok(Self {
            data: HoleNoteData::from_facts(
                faces.to_vec(),
                facts,
                settings,
                host.unit_display_preferences(),
                host.is_imperial_unit_system(),
            ),
        })
    }

    /// The note data `add` makes from this input.
    ///
    /// # Errors
    /// Code 3 when threading was asked for without thread information.
    pub fn into_note_data(&self) -> ApiResult<HoleNoteData> {
        if self.data.is_threaded && self.data.thread_info.is_none() {
            return Err(ApiError::bad_call(
                "a threaded note needs thread information",
            ));
        }
        let mut d = self.data.clone();
        d.existing = true;
        d.faces.clear();
        Ok(d)
    }
}

/// The leader-line part of a leader line note or its input.
#[derive(Clone, Debug, PartialEq)]
pub struct LeaderNoteData {
    geometries: Vec<EntityRef>,
    kind: LeaderGeometryKind,
    target: Option<Point3>,
    plane_type: LeaderLineNotePlaneType,
    plane_face: Option<EntityRef>,
    /// Layout members.
    pub layout: AnnotationLayout,
}

/// One candidate annotation plane: its type and, for a face-based type, its face.
pub type CandidatePlane = (LeaderLineNotePlaneType, Option<EntityRef>);

/// The equal-vector tolerance of the parallel tests.
const PARALLEL_TOLERANCE: f64 = 1e-12;

fn unit_or_self(v: Vector3) -> Vector3 {
    let l = v.length();
    if l > 1e-12 { v * (1.0 / l) } else { v }
}

/// Whether two vectors are parallel or anti-parallel within the vector tolerance.
fn is_parallel(a: Vector3, b: Vector3) -> bool {
    let a = unit_or_self(a);
    let mut b = unit_or_self(b);
    if a.dot(b) < 0.0 {
        b = -b;
    }
    (a - b).length() <= PARALLEL_TOLERANCE
}

/// The candidate annotation planes of a leader line note's geometry, in order, without a
/// plane parallel to an earlier one; `None` when the geometry has none.
///
/// A planar face offers its own plane, a cylinder or cone its axis plane, and every face the
/// three principal planes. A circular or elliptical edge offers only the plane normal to it.
/// A straight edge offers its adjacent planar faces, then each principal plane whose normal
/// is not along the edge. A vertex offers its adjacent planar faces, then the principal
/// planes. Other edges offer none.
#[must_use]
pub fn leader_candidate_planes(
    host: &dyn PmiGeometryHost,
    kind: LeaderGeometryKind,
    geometry: &EntityRef,
) -> Option<Vec<CandidatePlane>> {
    use LeaderLineNotePlaneType as T;
    const PRINCIPAL: [(LeaderLineNotePlaneType, Vector3); 3] = [
        (T::PrincipalXY, Vector3::Z),
        (T::PrincipalYZ, Vector3::X),
        (T::PrincipalZX, Vector3::Y),
    ];
    let adjacent = || {
        host.adjacent_planar_faces(geometry)
            .into_iter()
            .map(|f| (T::NormalToFace, Some(f)))
            .collect::<Vec<_>>()
    };
    let principal = || PRINCIPAL.iter().map(|(t, _)| (*t, None));
    let raw: Vec<CandidatePlane> = match kind {
        LeaderGeometryKind::PlanarFace => {
            std::iter::once((T::NormalToFace, Some(geometry.clone())))
                .chain(principal())
                .collect()
        }
        LeaderGeometryKind::CylinderOrConeFace => std::iter::once((T::AxisCylinderAndCone, None))
            .chain(principal())
            .collect(),
        LeaderGeometryKind::OtherFace => principal().collect(),
        LeaderGeometryKind::CircularEdge | LeaderGeometryKind::EllipticalEdge => {
            vec![(T::NormalToCircularEdge, None)]
        }
        LeaderGeometryKind::LinearEdge(dir) => {
            let mut v = adjacent();
            v.extend(
                PRINCIPAL
                    .iter()
                    .filter(|(_, n)| !is_parallel(dir, *n))
                    .map(|(t, _)| (*t, None)),
            );
            v
        }
        LeaderGeometryKind::Vertex(_) => {
            let mut v = adjacent();
            v.extend(principal());
            v
        }
    };
    let mut kept: Vec<(CandidatePlane, Option<Vector3>)> = Vec::with_capacity(raw.len());
    for c in raw {
        let n = host.candidate_plane_normal(c.0, geometry, c.1.as_ref());
        let duplicate = n.is_some_and(|n| {
            kept.iter()
                .any(|(_, k)| k.is_some_and(|k| is_parallel(k, n)))
        });
        if !duplicate {
            kept.push((c, n));
        }
    }
    if kept.is_empty() {
        None
    } else {
        Some(kept.into_iter().map(|(c, _)| c).collect())
    }
}

impl LeaderNoteData {
    /// `PMILeaderLineNotes.createInput(entity)`: sets the default plane and target point.
    ///
    /// # Errors
    /// Code 3 for an entity that is not an accepted face, edge or vertex.
    pub fn new(host: &dyn PmiGeometryHost, entity: &EntityRef) -> ApiResult<Self> {
        let mut d = Self {
            geometries: Vec::new(),
            kind: LeaderGeometryKind::OtherFace,
            target: None,
            plane_type: LeaderLineNotePlaneType::Unknown,
            plane_face: None,
            layout: AnnotationLayout::default(),
        };
        d.set_geometries(host, std::slice::from_ref(entity))?;
        Ok(d)
    }

    /// `geometries`.
    #[must_use]
    pub fn geometries(&self) -> &[EntityRef] {
        &self.geometries
    }

    /// `geometry` (the first element).
    #[must_use]
    pub fn geometry(&self) -> Option<&EntityRef> {
        self.geometries.first()
    }

    /// `geometries` (set) / `setGeometries`: the geometries are stored, then the first one
    /// sets the default target point and, unless the plane is normal to a custom face, the
    /// plane: the first candidate plane of the geometry.
    ///
    /// # Errors
    /// Code 3 for an empty array. Code 2 when the first geometry is not a face, edge or
    /// vertex, or has no candidate plane; the new geometries stay stored.
    pub fn set_geometries(
        &mut self,
        host: &dyn PmiGeometryHost,
        g: &[EntityRef],
    ) -> ApiResult<bool> {
        if g.is_empty() {
            return Err(ApiError::bad_call("no geometry was given"));
        }
        self.geometries = g.to_vec();
        let first = g[0].clone();
        if !matches!(
            first,
            EntityRef::Face(_) | EntityRef::Edge(_) | EntityRef::Vertex(_)
        ) {
            return Err(ApiError::internal(
                "the geometry is not a face, edge or vertex",
            ));
        }
        let target = host.default_target_point(&first);
        self.target = Some(target);
        let kind = host.leader_geometry(&first);
        if let Some(k) = kind {
            self.kind = k;
        }
        if self.plane_type != LeaderLineNotePlaneType::NormalToCustomFace {
            let (plane_type, face) = kind
                .and_then(|k| leader_candidate_planes(host, k, &first))
                .and_then(|c| c.into_iter().next())
                .ok_or_else(|| ApiError::internal("the geometry has no annotation plane"))?;
            self.plane_type = plane_type;
            self.plane_face = face;
        }
        self.layout.plane =
            host.annotation_plane(self.plane_type, &first, self.plane_face.as_ref(), target);
        Ok(true)
    }

    /// `annotationTargetPoint`.
    #[must_use]
    pub const fn annotation_target_point(&self) -> Option<Point3> {
        self.target
    }

    /// `annotationTargetPoint` (set) / `setAnnotationTargetPoint`: the point must lie on the
    /// geometry (on a vertex: coincide with it).
    ///
    /// # Errors
    /// Code 3 for an invalid point, no geometry, or a point off the geometry.
    pub fn set_annotation_target_point(
        &mut self,
        host: &dyn PmiGeometryHost,
        p: Point3,
    ) -> ApiResult<bool> {
        let p = finite(p)?;
        let g = self
            .geometries
            .first()
            .cloned()
            .ok_or_else(|| ApiError::bad_call("no geometry is set"))?;
        let on = match self.kind {
            LeaderGeometryKind::Vertex(v) => (v - p).length() <= 1e-10,
            _ => host.is_point_on(&g, p),
        };
        if !on {
            return Err(ApiError::bad_call("the point is not on the geometry"));
        }
        self.target = Some(p);
        self.layout.plane = host.annotation_plane(self.plane_type, &g, self.plane_face.as_ref(), p);
        Ok(true)
    }

    /// `supportedAnnotationPlaneTypes`: the types of the geometry's candidate planes and
    /// the custom-face type, in enumeration order.
    ///
    /// # Errors
    /// Code 3 when no geometry is set; code 2 when it has no candidate plane.
    pub fn supported_annotation_plane_types(
        &self,
        host: &dyn PmiGeometryHost,
    ) -> ApiResult<Vec<LeaderLineNotePlaneType>> {
        let g = self
            .geometries
            .first()
            .ok_or_else(|| ApiError::bad_call("no geometry is set"))?;
        let candidates = host
            .leader_geometry(g)
            .and_then(|k| leader_candidate_planes(host, k, g))
            .ok_or_else(|| ApiError::internal("the geometry has no annotation plane"))?;
        let mut v: Vec<LeaderLineNotePlaneType> = candidates
            .into_iter()
            .map(|(t, _)| t)
            .chain(std::iter::once(LeaderLineNotePlaneType::NormalToCustomFace))
            .collect();
        v.sort_by_key(|t| t.value());
        v.dedup();
        Ok(v)
    }

    /// `adjacentPlanarFaces`.
    ///
    /// # Errors
    /// Code 3 when no geometry is set.
    pub fn adjacent_planar_faces(&self, host: &dyn PmiGeometryHost) -> ApiResult<Vec<EntityRef>> {
        let g = self
            .geometries
            .first()
            .ok_or_else(|| ApiError::bad_call("no geometry is set"))?;
        Ok(host.adjacent_planar_faces(g))
    }

    /// `annotationPlaneType`.
    #[must_use]
    pub const fn annotation_plane_type(&self) -> LeaderLineNotePlaneType {
        self.plane_type
    }

    /// `annotationPlaneReferencedFace`: for the two face-based plane types.
    ///
    /// # Errors
    /// Code 3 for a plane type without a referenced face.
    pub fn annotation_plane_referenced_face(&self) -> ApiResult<&EntityRef> {
        self.plane_face
            .as_ref()
            .ok_or_else(|| ApiError::bad_call("the plane type has no referenced face"))
    }

    /// `setAnnotationPlane(planeType, face)` with a raw integer: a plane normal to a custom
    /// face needs a planar face; any other type must be one of the geometry's candidate
    /// planes, and for the normal-to-face type the face must be that candidate's face.
    ///
    /// # Errors
    /// Code 3 without geometry, for the unknown type or a value outside the enumeration, a
    /// missing or non-planar custom face, a missing face for the normal-to-face type, or a
    /// type (or face) that is not a candidate; code 2 when the geometry has no candidate
    /// plane.
    pub fn set_annotation_plane(
        &mut self,
        host: &dyn PmiGeometryHost,
        kind: i32,
        face: Option<&EntityRef>,
    ) -> ApiResult<bool> {
        let g = self
            .geometries
            .first()
            .cloned()
            .ok_or_else(|| ApiError::bad_call("no geometry is set"))?;
        let kind = LeaderLineNotePlaneType::from_value(kind)
            .ok_or_else(|| ApiError::bad_call("invalid plane type"))?;
        if kind == LeaderLineNotePlaneType::Unknown {
            return Err(ApiError::bad_call("the unknown plane type cannot be set"));
        }
        let candidates = host
            .leader_geometry(&g)
            .and_then(|k| leader_candidate_planes(host, k, &g))
            .ok_or_else(|| ApiError::internal("the geometry has no annotation plane"))?;
        let face = if kind == LeaderLineNotePlaneType::NormalToCustomFace {
            let f = face.ok_or_else(|| ApiError::bad_call("a face is required"))?;
            if !host.is_planar_face(f) {
                return Err(ApiError::bad_call("the face must be planar"));
            }
            Some(f.clone())
        } else {
            let mut found = None;
            for (t, cf) in &candidates {
                if *t != kind {
                    continue;
                }
                if kind != LeaderLineNotePlaneType::NormalToFace {
                    found = Some(cf.clone());
                    break;
                }
                let f = face.ok_or_else(|| ApiError::bad_call("a face is required"))?;
                if cf.as_ref() == Some(f) {
                    found = Some(cf.clone());
                    break;
                }
            }
            found.ok_or_else(|| {
                ApiError::bad_call("the plane type is not supported for this geometry")
            })?
        };
        let target = self
            .target
            .ok_or_else(|| ApiError::bad_call("the target point is not set"))?;
        self.layout.plane = host.annotation_plane(kind, &g, face.as_ref(), target);
        self.plane_type = kind;
        self.plane_face = face;
        Ok(true)
    }

    /// `plane`.
    ///
    /// # Errors
    /// Code 3 when the plane or the target point is not set.
    pub fn plane(&self) -> ApiResult<PlaneFrame> {
        if self.target.is_none() {
            return Err(ApiError::bad_call("the target point is not set"));
        }
        self.layout.plane()
    }
}

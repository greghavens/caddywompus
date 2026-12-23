//! §9 sketch text: the input object, the layout definition selected by `setAs*`, and the
//! `Sketch::add_text` creator.
//!
//! The two-phase flow follows the reference: `SketchTexts.createInput*` builds a
//! [`SketchTextInput`], one of `setAsFitOnPath` / `setAsAlongPath` / `setAsMultiLine` selects
//! a [`TextDefinition`] (required before `add` for the `createInput2`/`createInput3` forms),
//! then `SketchTexts.add` creates the [`SketchText`](crate::entity::SketchText) entity. The
//! retired `createInput` form needs no definition and yields legacy single-line text.
//!
//! The original's `add` also creates a text `ModelParameter` and a height `ModelParameter`
//! (except on the retired `createInput`); those live in the parameter table the crate does
//! not model (the §6.4 BRep / request-dispatch precedent). The entity keeps the input's
//! height, font, angle, flips and layout ([`TextFormat`]). Glyph layout, font resolution,
//! `explode`/`asCurves` and the height `ModelParameter` are §9.5 text-engine surface,
//! absent from this crate.

use crate::entity::{
    CurveGeometry, EntityId, SketchCurve, SketchEntity, SketchText, TextKind, TextPlane,
};
use crate::error::SketchError;
use crate::patterns::ValueInput;
use crate::sketch::Sketch;
use cw_math::{Matrix4, Point3, Vector3};

/// Horizontal text alignment (§4.2, the public `HorizontalAlignments` enum): Left = 0,
/// Center = 1, Right = 2. The typed enum makes the original's code-3 rejection of an alignment
/// outside the enum unrepresentable (the §12.1 null-vs-value precedent).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum HorizontalAlignments {
    Left,
    Center,
    Right,
}

/// Vertical text alignment (§4.2): Top = 0, Middle = 1, Bottom = 2. As above, the typed enum
/// makes the out-of-enum rejection unrepresentable.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum VerticalAlignments {
    Top,
    Middle,
    Bottom,
}

/// The layout definition a `setAs*` call selects (§9.2). `None` until one succeeds; reading
/// the unset definition raises code 2 in Python (§9.2), which the crate's `Option` models.
///
/// The path is a `SketchCurve` of the sketch the text is added to; the original also accepts a
/// `BRepEdge`, which the crate does not model (the §6.4 absence precedent). The created
/// entity keeps the definition as a [`TextLayout`], with the path as a live curve id.
#[derive(Clone, Debug)]
pub enum TextDefinition {
    /// `setAsFitOnPath(path, isAbovePath)`: character spacing stretched so the text spans the
    /// whole path.
    FitOnPath {
        path: SketchCurve,
        is_above_path: bool,
    },
    /// `setAsAlongPath(path, isAbovePath, horizontalAlignment, characterSpacing)`: the text
    /// follows the path. `character_spacing` is an extra percentage of the default spacing
    /// (0 = none; 50 = default + 50 %).
    AlongPath {
        path: SketchCurve,
        is_above_path: bool,
        horizontal: HorizontalAlignments,
        character_spacing: f64,
    },
    /// `setAsMultiLine(corner, diagonal, horizontalAlignment, verticalAlignment,
    /// characterSpacing)`: a rectangle box on the X-Y plane.
    MultiLine {
        corner: Point3,
        diagonal: Point3,
        horizontal: HorizontalAlignments,
        vertical: VerticalAlignments,
        character_spacing: f64,
    },
}

/// The layout a text entity keeps from its input's definition (§9.2–9.3). Path text holds
/// its path as the id of a curve of the same sketch: the text follows that live curve, and
/// deleting the curve deletes the text with it.
#[derive(Clone, Debug, PartialEq)]
pub enum TextLayout {
    /// Spread over the whole path.
    FitOnPath { path: EntityId, is_above_path: bool },
    /// Along the path, aligned and spaced as given.
    AlongPath {
        path: EntityId,
        is_above_path: bool,
        horizontal: HorizontalAlignments,
        character_spacing: f64,
    },
    /// In the box with these opposite corners (sketch space).
    MultiLine {
        corner: Point3,
        diagonal: Point3,
        horizontal: HorizontalAlignments,
        vertical: VerticalAlignments,
        character_spacing: f64,
    },
}

/// The definition and style a text entity keeps from its input: height, font, the retired
/// form's angle and flips, and the layout.
#[derive(Clone, Debug, PartialEq)]
pub struct TextFormat {
    pub(crate) height: ValueInput,
    pub(crate) font_name: String,
    pub(crate) angle: f64,
    pub(crate) is_horizontal_flip: bool,
    pub(crate) is_vertical_flip: bool,
    pub(crate) layout: Option<TextLayout>,
}

impl Default for TextFormat {
    fn default() -> Self {
        Self {
            height: ValueInput::Real(DEFAULT_INPUT_HEIGHT_CM),
            font_name: DEFAULT_FONT_NAME.to_string(),
            angle: 0.0,
            is_horizontal_flip: false,
            is_vertical_flip: false,
            layout: None,
        }
    }
}

impl TextFormat {
    /// The height in cm, or `None` when it is an unevaluable expression.
    #[must_use]
    pub fn height(&self) -> Option<f64> {
        self.height.as_real()
    }

    /// The height as given (a real in cm, or a length expression).
    #[must_use]
    pub fn height2(&self) -> &ValueInput {
        &self.height
    }

    /// The font family name.
    #[must_use]
    pub fn font_name(&self) -> &str {
        &self.font_name
    }

    /// The retired form's angle (rad from sketch X).
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.angle
    }

    #[must_use]
    pub fn is_horizontal_flip(&self) -> bool {
        self.is_horizontal_flip
    }

    #[must_use]
    pub fn is_vertical_flip(&self) -> bool {
        self.is_vertical_flip
    }

    /// The layout; `None` for the retired single-line form.
    #[must_use]
    pub fn layout(&self) -> Option<&TextLayout> {
        self.layout.as_ref()
    }

    /// The path curve of path text.
    #[must_use]
    pub fn path(&self) -> Option<EntityId> {
        match &self.layout {
            Some(TextLayout::FitOnPath { path, .. } | TextLayout::AlongPath { path, .. }) => {
                Some(*path)
            }
            _ => None,
        }
    }
}

/// The default font family (§9.2: a new input's `fontName` is `Arial`).
pub const DEFAULT_FONT_NAME: &str = "Arial";

/// The default stored height of a new input before the `createInput*` height argument
/// overwrites it (§9.2: 0.1 cm). The crate stores the height argument directly; this constant
/// documents the original's default.
pub const DEFAULT_INPUT_HEIGHT_CM: f64 = 0.1;

/// §9.2 `SketchTextInput`. The three constructors mirror `createInput` / `createInput2` /
/// `createInput3`; the original's null-argument rejections (null text, null position, null
/// expression, null height) are unrepresentable through the crate's owned-value inputs and
/// are listed in the constructor docs rather than modelled.
#[derive(Clone, Debug)]
pub struct SketchTextInput {
    content: String,
    height: ValueInput,
    /// The retired `createInput` position (X-Y only; z forced to 0).
    position: Option<Point3>,
    angle: f64,
    font_name: String,
    definition: Option<TextDefinition>,
    is_horizontal_flip: bool,
    is_vertical_flip: bool,
    /// `true` for the `createInput2`/`createInput3` forms, which require a `setAs*` call
    /// before `add` (§9.1); `false` for the retired `createInput` (legacy single-line text).
    definition_required: bool,
}

impl SketchTextInput {
    /// §9.1 (retired): `createInput(formattedText, height, position)` — plain single-line
    /// text; `height` in cm; `position` on X-Y (z ignored and forced to 0). The original fails
    /// code 3 for a null text, `height ≤ 0`, or a null position; the crate checks the height
    /// (the null arms are unrepresentable). Yields legacy single-line text — no `setAs*`
    /// definition required.
    ///
    /// # Errors
    /// Code 3 [`SketchError::InvalidInput`] `"height"` when the height is non-finite or
    /// `≤ 0`.
    pub fn create_input(text: &str, height: f64, position: Point3) -> Result<Self, SketchError> {
        if !height.is_finite() || height <= 0.0 {
            return Err(SketchError::InvalidInput("height"));
        }
        Ok(Self {
            content: text.to_string(),
            height: ValueInput::Real(height),
            // z forced to 0 (§9.1: the position is on X-Y).
            position: Some(Point3::new(position.x, position.y, 0.0)),
            angle: 0.0,
            font_name: DEFAULT_FONT_NAME.to_string(),
            definition: None,
            is_horizontal_flip: false,
            is_vertical_flip: false,
            definition_required: false,
        })
    }

    /// §9.1 (retired): `createInput2(formattedText, height)` — the text may be plain, or an
    /// expression whose literal parts are single-quoted; the kind must then be chosen with a
    /// `setAs*` method. The original fails code 3 for a null text or `height ≤ 0`; an empty text is
    /// accepted.
    ///
    /// # Errors
    /// Code 3 [`SketchError::InvalidInput`] `"height"` when the height is non-finite or
    /// `≤ 0`.
    pub fn create_input2(text: &str, height: f64) -> Result<Self, SketchError> {
        if !height.is_finite() || height <= 0.0 {
            return Err(SketchError::InvalidInput("height"));
        }
        Ok(Self {
            content: text.to_string(),
            height: ValueInput::Real(height),
            position: None,
            angle: 0.0,
            font_name: DEFAULT_FONT_NAME.to_string(),
            definition: None,
            is_horizontal_flip: false,
            is_vertical_flip: false,
            definition_required: true,
        })
    }

    /// §9.1: `createInput3(expression, height)` — `expression` becomes the text parameter's
    /// expression (literal text single-quoted and joined with `+`); `height` becomes the
    /// height parameter (a real in cm, or a length expression). One of `setAsFitOnPath`,
    /// `setAsAlongPath` or `setAsMultiLine` must be called before `add`. The original fails
    /// code 3 for a null expression or a null height; there is no `height ≤ 0` check here
    /// (§22.2: `h = -1` and `1e-6` both produce the box lines).
    ///
    /// # Errors
    /// Never at construction (the null arms are unrepresentable; an unevaluable height is
    /// rejected by [`Sketch::add_text`], not here).
    pub fn create_input3(expression: &str, height: ValueInput) -> Result<Self, SketchError> {
        Ok(Self {
            content: expression.to_string(),
            height,
            position: None,
            angle: 0.0,
            font_name: DEFAULT_FONT_NAME.to_string(),
            definition: None,
            is_horizontal_flip: false,
            is_vertical_flip: false,
            definition_required: true,
        })
    }

    /// §9.2 `setAsFitOnPath(path, isAbovePath)`. The original fails code 3 for a null or
    /// unusable path; the crate's `SketchCurve` input cannot carry null, and "unusable" is
    /// the original's layout check (absent — §9.5), so the definition is recorded directly.
    pub fn set_as_fit_on_path(&mut self, path: SketchCurve, is_above_path: bool) {
        self.definition = Some(TextDefinition::FitOnPath {
            path,
            is_above_path,
        });
    }

    /// §9.2 `setAsAlongPath(path, isAbovePath, horizontalAlignment, characterSpacing)`. The
    /// original fails code 3 for a null/unusable path or an alignment outside the enum; the
    /// crate's typed enum and value inputs make those unrepresentable.
    pub fn set_as_along_path(
        &mut self,
        path: SketchCurve,
        is_above_path: bool,
        horizontal: HorizontalAlignments,
        character_spacing: f64,
    ) {
        self.definition = Some(TextDefinition::AlongPath {
            path,
            is_above_path,
            horizontal,
            character_spacing,
        });
    }

    /// §9.2 `setAsMultiLine(corner, diagonal, horizontalAlignment, verticalAlignment,
    /// characterSpacing)`. A rectangle box on the sketch X-Y plane. The checks run in order:
    /// a usable corner, a usable diagonal, then both points on the sketch plane within
    /// [`TEXT_BOX_TOLERANCE`]. The box's shape is not checked here: an axis-aligned
    /// diagonal is accepted, and [`Sketch::add_text`] refuses a box of zero width or height.
    /// The typed alignment enums make the out-of-enum rejections unrepresentable.
    ///
    /// # Errors
    /// Code 3 [`SketchError::InvalidGeometry`]: `"text_corner_position"` or
    /// `"text_diagonal_position"` for a non-finite point, `"text_point_off_plane"` for a
    /// point whose |z| exceeds [`TEXT_BOX_TOLERANCE`]. A rejected call keeps the previous
    /// definition.
    pub fn set_as_multi_line(
        &mut self,
        corner: Point3,
        diagonal: Point3,
        horizontal: HorizontalAlignments,
        vertical: VerticalAlignments,
        character_spacing: f64,
    ) -> Result<(), SketchError> {
        for (p, key) in [
            (corner, "text_corner_position"),
            (diagonal, "text_diagonal_position"),
        ] {
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                return Err(SketchError::InvalidGeometry(key));
            }
        }
        if corner.z.abs() > TEXT_BOX_TOLERANCE || diagonal.z.abs() > TEXT_BOX_TOLERANCE {
            return Err(SketchError::InvalidGeometry("text_point_off_plane"));
        }
        self.definition = Some(TextDefinition::MultiLine {
            corner: Point3::new(corner.x, corner.y, 0.0),
            diagonal: Point3::new(diagonal.x, diagonal.y, 0.0),
            horizontal,
            vertical,
            character_spacing,
        });
        Ok(())
    }

    /// §9.2 `text`: the evaluated display string (the retired form's plain content). Setting
    /// it replaces any expression with plain text (§9.2).
    #[must_use]
    pub fn text(&self) -> &str {
        &self.content
    }

    /// §9.2 `expression`: the parameter expression (the `createInput3` form's source). For
    /// the plain forms this is the plain content.
    #[must_use]
    pub fn expression(&self) -> &str {
        &self.content
    }

    /// §9.2 `height` (retired): the height in cm, or `None` when the height is an unevaluable
    /// expression.
    #[must_use]
    pub fn height(&self) -> Option<f64> {
        self.height.as_real()
    }

    /// §9.2 `height2`: the height as a `ValueInput` (a real in cm, or a length expression).
    #[must_use]
    pub fn height2(&self) -> ValueInput {
        self.height.clone()
    }

    /// §9.2 `position` (retired): the X-Y position, or `None` for the forms without one.
    #[must_use]
    pub fn position(&self) -> Option<Point3> {
        self.position
    }

    /// §9.2 `fontName`: the font family name (default [`DEFAULT_FONT_NAME`]).
    #[must_use]
    pub fn font_name(&self) -> &str {
        &self.font_name
    }

    /// §9.2 `fontName` setter. An empty (or blank) name names no font and is rejected.
    ///
    /// # Errors
    /// Code 3 [`SketchError::InvalidInput`] `"fontName"`; the name is kept.
    pub fn set_font_name(&mut self, name: &str) -> Result<(), SketchError> {
        if name.trim().is_empty() {
            return Err(SketchError::InvalidInput("fontName"));
        }
        self.font_name = name.to_string();
        Ok(())
    }

    /// §9.2 `height` setter: a height in cm, accepted when positive and finite.
    ///
    /// # Errors
    /// Code 3 [`SketchError::InvalidInput`] `"height"`; the height is kept.
    pub fn set_height(&mut self, height: f64) -> Result<(), SketchError> {
        if !height.is_finite() || height <= 0.0 {
            return Err(SketchError::InvalidInput("height"));
        }
        self.height = ValueInput::Real(height);
        Ok(())
    }

    /// §9.2 `text` setter: replaces any expression with this plain text.
    pub fn set_text(&mut self, text: &str) {
        self.content = text.to_string();
    }

    /// §9.2 `angle` (retired): rad relative to sketch X. The setter accepts only
    /// `0 ≤ angle ≤ 2π` (inclusive); anything else is code 3 (§9.2, no normalisation).
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// §9.2 `angle` setter.
    ///
    /// # Errors
    /// Code 3 [`SketchError::InvalidInput`] `"angle"` when the angle is outside `[0, 2π]`.
    pub fn set_angle(&mut self, angle: f64) -> Result<(), SketchError> {
        let two_pi = std::f64::consts::PI * 2.0;
        if !angle.is_finite() || angle < 0.0 || angle > two_pi {
            return Err(SketchError::InvalidInput("angle"));
        }
        self.angle = angle;
        Ok(())
    }

    /// §9.2 `isHorizontalFlip`.
    #[must_use]
    pub fn is_horizontal_flip(&self) -> bool {
        self.is_horizontal_flip
    }

    pub fn set_is_horizontal_flip(&mut self, value: bool) {
        self.is_horizontal_flip = value;
    }

    /// §9.2 `isVerticalFlip`.
    #[must_use]
    pub fn is_vertical_flip(&self) -> bool {
        self.is_vertical_flip
    }

    pub fn set_is_vertical_flip(&mut self, value: bool) {
        self.is_vertical_flip = value;
    }

    /// §9.2 `definition`: the selected layout definition, or `None` until a `setAs*` call
    /// succeeds (reading the unset definition raises code 2 in Python).
    #[must_use]
    pub fn definition(&self) -> Option<&TextDefinition> {
        self.definition.as_ref()
    }

    /// Whether this input requires a `setAs*` definition before `add` (§9.1): `true` for the
    /// `createInput2`/`createInput3` forms, `false` for the retired `createInput`.
    #[must_use]
    pub fn requires_definition(&self) -> bool {
        self.definition_required
    }
}

/// The tolerance of the text box checks: a box point is on the sketch plane when its |z| is
/// at most this, and a box whose width or height is at most this is empty.
pub const TEXT_BOX_TOLERANCE: f64 = 1e-10;

/// The legacy text's placement matrix (§9.3), built in the text's own frame: the translation
/// to the position (z forced to 0), then the rotation by `angle` about the sketch Z axis
/// through that anchor, then the flips as mirrors of the local x (horizontal) and local y
/// (vertical) axes — `T(position) · Rz(angle) · Mx · My` acting on column vectors. The anchor
/// stays at the position for every angle. With the defaults at the origin this is the
/// identity, which the legacy `is2D` test reads as 2D.
fn legacy_matrix(input: &SketchTextInput) -> Matrix4 {
    let pos = input.position.unwrap_or(Point3::new(0.0, 0.0, 0.0));
    let mut m = Matrix4::from_translation(Vector3::new(pos.x, pos.y, 0.0));
    if input.angle != 0.0 {
        m *= Matrix4::rotation_about_unit_axis(input.angle, Vector3::Z);
    }
    if input.is_horizontal_flip || input.is_vertical_flip {
        let sx = if input.is_horizontal_flip { -1.0 } else { 1.0 };
        let sy = if input.is_vertical_flip { -1.0 } else { 1.0 };
        let mut flips = Matrix4::IDENTITY;
        // row 0, col 0 = x scale; row 1, col 1 = y scale.
        let _ = flips.set_cell(0, 0, sx);
        let _ = flips.set_cell(1, 1, sy);
        m *= flips;
    }
    m
}

/// The plane a path text lies in: the plane of its path curve. An arc, circle, ellipse or
/// elliptical arc gives its own plane. Any other curve gives the plane of its defining
/// points (a line's ends, a spline's or conic's control or fit points): for collinear points
/// that is the plane through the line that is closest to horizontal, so an in-plane line
/// gives the sketch plane; a line along the sketch normal gives a vertical plane.
pub(crate) fn path_plane(curve: &CurveGeometry) -> TextPlane {
    let points: Vec<Point3> = match curve {
        CurveGeometry::Arc(a) => return TextPlane::new(a.center(), a.normal()),
        CurveGeometry::Circle(c) => return TextPlane::new(c.center(), c.normal()),
        CurveGeometry::Ellipse(e) => return TextPlane::new(e.center(), e.normal()),
        CurveGeometry::EllipticalArc(e) => return TextPlane::new(e.center(), e.normal()),
        CurveGeometry::Line(l) => vec![l.start(), l.end()],
        CurveGeometry::Conic { control_points, .. }
        | CurveGeometry::ControlPointSpline { control_points, .. }
        | CurveGeometry::FixedSpline { control_points, .. } => control_points.clone(),
        CurveGeometry::FittedSpline { fit_points, .. } => fit_points.clone(),
    };
    let first = points.first().copied().unwrap_or(Point3::ORIGIN);
    let far = points
        .iter()
        .copied()
        .max_by(|a, b| first.distance_to(*a).total_cmp(&first.distance_to(*b)))
        .unwrap_or(first);
    let Some(axis) = (far - first).try_normalized() else {
        return TextPlane::new(first, Vector3::Z);
    };
    let off_axis = |p: Point3| {
        let d = p - first;
        d - axis * axis.dot(d)
    };
    let widest = points
        .iter()
        .copied()
        .max_by(|a, b| off_axis(*a).length().total_cmp(&off_axis(*b).length()))
        .unwrap_or(first);
    if off_axis(widest).length() > crate::entity::IS_2D_CURVE_TOLERANCE
        && let Some(n) = axis.cross(widest - first).try_normalized()
    {
        return TextPlane::new(first, n);
    }
    // Collinear: the plane through the line whose normal is nearest the sketch Z axis.
    let n = (Vector3::Z - axis * axis.z)
        .try_normalized()
        .unwrap_or(Vector3::X - axis * axis.x);
    TextPlane::new(first, n)
}

impl Sketch {
    /// Give every path text the current plane of its path curve; run after edits that move
    /// curves.
    pub(crate) fn refresh_path_text_planes(&mut self) {
        let planes: Vec<(EntityId, TextPlane)> = self
            .iter()
            .filter_map(|e| match e {
                SketchEntity::Text(t) => {
                    let path = t.format.path()?;
                    match self.entity_by_id(path)? {
                        SketchEntity::Curve(c) => Some((t.id, path_plane(c.geometry()))),
                        _ => None,
                    }
                }
                _ => None,
            })
            .collect();
        for (id, plane) in planes {
            if let Some(index) = self.entity_index(id)
                && let SketchEntity::Text(t) = &mut self.entities[index]
            {
                t.plane = Some(plane);
            }
        }
    }
}

impl Sketch {
    /// §9.1 `SketchTexts.add(input) → SketchText`. Creates the text entity. The original also
    /// creates a text `ModelParameter` and a height `ModelParameter` (except on the retired
    /// `createInput`); those live in the parameter table the crate does not model, so this
    /// records the entity only (the §6.4 / §9.5 absence precedent).
    ///
    /// The `createInput2`/`createInput3` forms leave the text type unset until a `setAs*`
    /// call; with no type, no text is created and the call fails with code 2. A multi-line box
    /// whose width or height (the diagonal projected on the sketch X and Y axes) is within
    /// [`TEXT_BOX_TOLERANCE`] creates no text either (code 2). The retired `createInput` form
    /// needs no definition and yields [`TextKind::LegacyText`].
    ///
    /// Placement: legacy text takes the placement matrix from the position/angle/flips;
    /// multi-line text takes the X-Y box plane; path text takes the plane of its path curve
    /// and follows it when the curve moves. The entity keeps the input's style and layout
    /// ([`SketchText::format`](crate::entity::SketchText::format)).
    ///
    /// # Errors
    /// Code 2 [`SketchError::InternalValidation`] `"text_not_created"` when no text is
    /// produced (no definition, or an empty box); code 3 [`SketchError::InvalidGeometry`]
    /// `"text_path_not_in_sketch"` when the path is not a curve of this sketch.
    pub fn add_text(&mut self, input: SketchTextInput) -> Result<EntityId, SketchError> {
        if input.definition_required && input.definition.is_none() {
            return Err(SketchError::InternalValidation("text_not_created"));
        }
        if let Some(TextDefinition::MultiLine {
            corner, diagonal, ..
        }) = &input.definition
            && ((diagonal.x - corner.x).abs() <= TEXT_BOX_TOLERANCE
                || (diagonal.y - corner.y).abs() <= TEXT_BOX_TOLERANCE)
        {
            return Err(SketchError::InternalValidation("text_not_created"));
        }
        let layout = match &input.definition {
            None => None,
            Some(TextDefinition::FitOnPath {
                path,
                is_above_path,
            }) => Some(TextLayout::FitOnPath {
                path: self.text_path(path)?,
                is_above_path: *is_above_path,
            }),
            Some(TextDefinition::AlongPath {
                path,
                is_above_path,
                horizontal,
                character_spacing,
            }) => Some(TextLayout::AlongPath {
                path: self.text_path(path)?,
                is_above_path: *is_above_path,
                horizontal: *horizontal,
                character_spacing: *character_spacing,
            }),
            Some(TextDefinition::MultiLine {
                corner,
                diagonal,
                horizontal,
                vertical,
                character_spacing,
            }) => Some(TextLayout::MultiLine {
                corner: *corner,
                diagonal: *diagonal,
                horizontal: *horizontal,
                vertical: *vertical,
                character_spacing: *character_spacing,
            }),
        };
        let format = TextFormat {
            height: input.height.clone(),
            font_name: input.font_name.clone(),
            angle: input.angle,
            is_horizontal_flip: input.is_horizontal_flip,
            is_vertical_flip: input.is_vertical_flip,
            layout,
        };
        let (kind, matrix, plane) = match &input.definition {
            Some(TextDefinition::MultiLine { corner, .. }) => (
                TextKind::MultiLineText,
                None,
                // The box lies on X-Y: a plane at the corner's (x, y) with a Z normal is
                // coplanar with the sketch plane (§9.2 setAsMultiLine).
                Some(TextPlane::new(
                    Point3::new(corner.x, corner.y, 0.0),
                    Vector3::Z,
                )),
            ),
            Some(
                TextDefinition::FitOnPath { path, .. } | TextDefinition::AlongPath { path, .. },
            ) => {
                // Path text lies in the plane of its (live) path curve.
                let plane = match self.entity_by_id(path.id()) {
                    Some(SketchEntity::Curve(c)) => path_plane(c.geometry()),
                    _ => path_plane(path.geometry()),
                };
                (TextKind::PathText, None, Some(plane))
            }
            None => (TextKind::LegacyText, Some(legacy_matrix(&input)), None),
        };
        let id = self.alloc();
        self.entities.push(SketchEntity::Text(SketchText {
            id,
            name: None,
            kind,
            content: input.content.clone(),
            matrix,
            plane,
            is_fixed: false,
            is_reference: false,
            is_visible: true,
            format,
        }));
        Ok(id)
    }

    /// The id of a text path: the curve must be one of this sketch's curves — same id,
    /// same kind and the same defining points.
    fn text_path(&self, path: &SketchCurve) -> Result<EntityId, SketchError> {
        match self.entity_by_id(path.id()) {
            Some(SketchEntity::Curve(c))
                if c.kind() == path.kind()
                    && crate::solve::features(c.geometry())
                        == crate::solve::features(path.geometry()) =>
            {
                Ok(c.id())
            }
            _ => Err(SketchError::InvalidGeometry("text_path_not_in_sketch")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::entity::SketchEntity as SE;
    use crate::error::SketchErrorCode;
    use cw_math::Matrix4 as M4;

    fn text_of(s: &Sketch, id: EntityId) -> SketchText {
        match s.entity_by_id(id).expect("entity") {
            SE::Text(t) => t.clone(),
            _ => panic!("not text"),
        }
    }

    #[test]
    fn create_input_defaults() {
        let input =
            SketchTextInput::create_input("Hello", 1.0, Point3::new(0.0, 0.0, 0.0)).expect("input");
        assert_eq!(input.text(), "Hello");
        assert_eq!(input.height(), Some(1.0));
        assert_eq!(input.font_name(), DEFAULT_FONT_NAME);
        assert_eq!(input.angle(), 0.0);
        assert!(!input.is_horizontal_flip());
        assert!(!input.is_vertical_flip());
        assert!(input.definition().is_none());
        assert!(!input.requires_definition());
    }

    #[test]
    fn create_input_height_le_zero_is_code_3() {
        // §9.2: createInput/createInput2 fail code 3 for height ≤ 0.
        let origin = Point3::new(0.0, 0.0, 0.0);
        let err = SketchTextInput::create_input("t", 0.0, origin).expect_err("h");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(err, SketchError::InvalidInput("height"));
        assert_eq!(err.message(), "the text input's height is not valid");
        assert!(SketchTextInput::create_input("t", -1.0, origin).is_err());
        assert!(SketchTextInput::create_input2("t", 0.0).is_err());
        // Non-finite height.
        assert!(SketchTextInput::create_input("t", f64::NAN, origin).is_err());
        // A positive height is fine.
        assert!(SketchTextInput::create_input("t", 0.1, origin).is_ok());
    }

    #[test]
    fn create_input2_requires_definition() {
        let input = SketchTextInput::create_input2("t", 1.0).expect("input");
        assert!(input.requires_definition());
        assert!(input.definition().is_none());
    }

    #[test]
    fn create_input3_height_is_value_input() {
        let input =
            SketchTextInput::create_input3("'Gap ' + g1", ValueInput::Real(1.0)).expect("in");
        assert_eq!(input.expression(), "'Gap ' + g1");
        assert_eq!(input.height(), Some(1.0));
        assert!(input.requires_definition());
        // An expression height is unevaluable at the input level.
        let input =
            SketchTextInput::create_input3("e", ValueInput::Expression("g1".into())).expect("in");
        assert_eq!(input.height(), None);
    }

    #[test]
    fn set_angle_accepts_zero_to_two_pi() {
        // §9.2: only 0 ≤ angle ≤ 2π (inclusive).
        let mut input =
            SketchTextInput::create_input("t", 1.0, Point3::new(0.0, 0.0, 0.0)).expect("input");
        assert!(input.set_angle(0.0).is_ok());
        assert!(input.set_angle(std::f64::consts::PI).is_ok());
        assert!(input.set_angle(std::f64::consts::PI * 2.0).is_ok());
        let err = input.set_angle(-0.1).expect_err("neg");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert!(input.set_angle(std::f64::consts::PI * 2.0 + 0.1).is_err());
        assert!(input.set_angle(f64::NAN).is_err());
    }

    #[test]
    fn set_as_multi_line_checks_points() {
        let mut input = SketchTextInput::create_input3("t", ValueInput::Real(1.0)).expect("in");
        let set = |input: &mut SketchTextInput, a: Point3, b: Point3| {
            input.set_as_multi_line(
                a,
                b,
                HorizontalAlignments::Left,
                VerticalAlignments::Top,
                0.0,
            )
        };
        // Non-finite corner, then non-finite diagonal.
        let err = set(
            &mut input,
            Point3::new(f64::NAN, 0.0, 0.0),
            Point3::new(f64::NAN, 0.0, 0.0),
        )
        .expect_err("corner");
        assert_eq!(err, SketchError::InvalidGeometry("text_corner_position"));
        let err = set(
            &mut input,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, f64::INFINITY, 0.0),
        )
        .expect_err("diagonal");
        assert_eq!(err, SketchError::InvalidGeometry("text_diagonal_position"));
        // Off the sketch plane beyond 1e-10.
        let err = set(
            &mut input,
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(4.0, 5.0, 0.001),
        )
        .expect_err("off plane");
        assert_eq!(err, SketchError::InvalidGeometry("text_point_off_plane"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert!(
            set(
                &mut input,
                Point3::new(0.0, 0.0, 2e-10),
                Point3::new(4.0, 5.0, 0.0)
            )
            .is_err()
        );
        assert!(input.definition().is_none());
        // Within 1e-10 of the plane is accepted.
        set(
            &mut input,
            Point3::new(0.0, 0.0, 1e-10),
            Point3::new(100.0, 5.0, 0.0),
        )
        .expect("valid");
        assert!(matches!(
            input.definition(),
            Some(TextDefinition::MultiLine { .. })
        ));
    }

    #[test]
    fn add_text_legacy_is_2d_at_origin() {
        // The is2D pin's constructible core: a legacy text at the origin has the identity
        // placement matrix and is 2D.
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let before = s.entity_count();
        let input =
            SketchTextInput::create_input("t", 1.0, Point3::new(0.0, 0.0, 0.0)).expect("input");
        let id = s.add_text(input).expect("add");
        let text = text_of(&s, id);
        assert_eq!(text.kind(), TextKind::LegacyText);
        assert!(text.is2d());
        assert_eq!(s.entity_count(), before + 1);
    }

    #[test]
    fn add_text_legacy_off_origin_is_not_2d() {
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let input =
            SketchTextInput::create_input("t", 1.0, Point3::new(5.0, 3.0, 0.0)).expect("input");
        let id = s.add_text(input).expect("add");
        let text = text_of(&s, id);
        assert_eq!(text.kind(), TextKind::LegacyText);
        // A translated placement matrix is not the identity.
        assert!(!text.is2d());
    }

    #[test]
    fn add_text_position_z_forced_to_zero() {
        // §9.1: the retired position's z is ignored and forced to 0; a position with z = 7
        // still yields the identity matrix at the origin's x/y = 0.
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let input =
            SketchTextInput::create_input("t", 1.0, Point3::new(0.0, 0.0, 7.0)).expect("input");
        assert_eq!(input.position(), Some(Point3::new(0.0, 0.0, 0.0)));
        let id = s.add_text(input).expect("add");
        assert!(text_of(&s, id).is2d());
    }

    #[test]
    fn add_text_create_input3_without_definition_is_code_2() {
        // §22.2: add fails code 2 for a createInput3 input without any definition.
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let input =
            SketchTextInput::create_input3("'Q' + g1", ValueInput::Real(1.0)).expect("input");
        let err = s.add_text(input).expect_err("no definition");
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
    }

    #[test]
    fn add_text_multi_line_is_coplanar() {
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let mut input = SketchTextInput::create_input3("t", ValueInput::Real(1.0)).expect("input");
        input
            .set_as_multi_line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(100.0, 5.0, 0.0),
                HorizontalAlignments::Left,
                VerticalAlignments::Top,
                0.0,
            )
            .expect("box");
        let id = s.add_text(input).expect("add");
        let text = text_of(&s, id);
        assert_eq!(text.kind(), TextKind::MultiLineText);
        assert!(text.is2d());
    }

    /// A line of `s` from (10, 0) to (0, 10) and its curve record (the text path input).
    fn path_line(s: &mut Sketch) -> (EntityId, SketchCurve) {
        let id = s
            .add_line_by_two_points(
                Some(crate::sketch::PointArg::Raw(Point3::new(10.0, 0.0, 0.0))),
                Some(crate::sketch::PointArg::Raw(Point3::new(0.0, 10.0, 0.0))),
            )
            .expect("line");
        match s.entity_by_id(id) {
            Some(SE::Curve(c)) => (id, c.clone()),
            other => panic!("expected a curve, got {other:?}"),
        }
    }

    #[test]
    fn add_text_path_text_kind() {
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let (line, curve) = path_line(&mut s);
        let mut input = SketchTextInput::create_input3("t", ValueInput::Real(1.0)).expect("input");
        input.set_as_fit_on_path(curve, true);
        let id = s.add_text(input).expect("add");
        let text = text_of(&s, id);
        assert_eq!(text.kind(), TextKind::PathText);
        assert_eq!(
            text.format().layout(),
            Some(&TextLayout::FitOnPath {
                path: line,
                is_above_path: true,
            })
        );
        // The path lies in the sketch plane, so the text does too.
        assert!(text.is2d());
    }

    #[test]
    fn path_text_keeps_its_definition_and_style() {
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let (line, curve) = path_line(&mut s);
        let mut input =
            SketchTextInput::create_input3("'Gap ' + g1", ValueInput::Expression("4 mm".into()))
                .expect("input");
        input.set_font_name("Courier").expect("font");
        input.set_as_along_path(curve, false, HorizontalAlignments::Right, 50.0);
        let id = s.add_text(input).expect("add");
        let check = |s: &Sketch| {
            let text = text_of(s, id);
            let format = text.format();
            assert_eq!(format.font_name(), "Courier");
            assert_eq!(format.height2(), &ValueInput::Expression("4 mm".into()));
            assert_eq!(format.height(), None);
            assert_eq!(format.path(), Some(line));
            assert_eq!(
                format.layout(),
                Some(&TextLayout::AlongPath {
                    path: line,
                    is_above_path: false,
                    horizontal: HorizontalAlignments::Right,
                    character_spacing: 50.0,
                })
            );
        };
        check(&s);
        // Moving the path keeps the text on the same live curve.
        let shift = M4::from_translation(Vector3::new(1.0, 2.0, 0.0));
        s.move_entities(&[crate::sketch::SketchEntityArg::Entity(line)], &shift)
            .expect("move path");
        check(&s);
        // Moving the text itself keeps the definition too.
        s.move_entities(&[crate::sketch::SketchEntityArg::Entity(id)], &shift)
            .expect("move text");
        check(&s);
        // Deleting the path deletes the text that follows it.
        assert!(s.delete_entity(line));
        assert!(s.entity_by_id(id).is_none());
    }

    #[test]
    fn multi_line_text_keeps_its_box_alignment_and_spacing() {
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let mut input = SketchTextInput::create_input3("t", ValueInput::Real(0.5)).expect("in");
        input
            .set_as_multi_line(
                Point3::new(1.0, 1.0, 0.0),
                Point3::new(5.0, 4.0, 0.0),
                HorizontalAlignments::Center,
                VerticalAlignments::Bottom,
                25.0,
            )
            .expect("box");
        let id = s.add_text(input).expect("add");
        let layout = |s: &Sketch| text_of(s, id).format().layout().cloned();
        assert_eq!(
            layout(&s),
            Some(TextLayout::MultiLine {
                corner: Point3::new(1.0, 1.0, 0.0),
                diagonal: Point3::new(5.0, 4.0, 0.0),
                horizontal: HorizontalAlignments::Center,
                vertical: VerticalAlignments::Bottom,
                character_spacing: 25.0,
            })
        );
        assert_eq!(text_of(&s, id).format().height(), Some(0.5));
        // A move carries the box corners with it.
        let shift = M4::from_translation(Vector3::new(2.0, -1.0, 0.0));
        s.move_entities(&[crate::sketch::SketchEntityArg::Entity(id)], &shift)
            .expect("move");
        assert_eq!(
            layout(&s),
            Some(TextLayout::MultiLine {
                corner: Point3::new(3.0, 0.0, 0.0),
                diagonal: Point3::new(7.0, 3.0, 0.0),
                horizontal: HorizontalAlignments::Center,
                vertical: VerticalAlignments::Bottom,
                character_spacing: 25.0,
            })
        );
    }

    #[test]
    fn a_path_from_another_sketch_is_rejected() {
        let mut other = Sketch::new("Other", M4::IDENTITY);
        let (_, foreign) = path_line(&mut other);
        let mut s = Sketch::new("Text", M4::IDENTITY);
        // Same id range, different geometry.
        s.add_line_by_two_points(
            Some(crate::sketch::PointArg::Raw(Point3::new(0.0, 0.0, 0.0))),
            Some(crate::sketch::PointArg::Raw(Point3::new(1.0, 0.0, 0.0))),
        )
        .expect("line");
        let before = s.entity_count();
        let mut input = SketchTextInput::create_input3("t", ValueInput::Real(1.0)).expect("in");
        input.set_as_fit_on_path(foreign, true);
        let err = s.add_text(input).expect_err("foreign path");
        assert_eq!(err, SketchError::InvalidGeometry("text_path_not_in_sketch"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(s.entity_count(), before);
    }

    fn placement_of(s: &Sketch, id: EntityId) -> M4 {
        text_of(s, id).matrix.expect("legacy placement")
    }

    #[test]
    fn legacy_matrix_rotates_and_flips_about_the_anchor() {
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let anchor = Point3::new(2.0, 0.0, 0.0);
        let mut input = SketchTextInput::create_input("t", 1.0, anchor).expect("input");
        input.set_angle(std::f64::consts::FRAC_PI_2).expect("angle");
        let rotated = s.add_text(input.clone()).expect("add");
        let m = placement_of(&s, rotated);
        assert!(m.transform_point(Point3::ORIGIN).distance_to(anchor) < 1e-12);
        assert!((m.transform_vector(Vector3::X) - Vector3::Y).length() < 1e-12);
        assert!(!text_of(&s, rotated).is2d());
        // A horizontal flip mirrors the local x axis after the rotation.
        input.set_is_horizontal_flip(true);
        let flipped = s.add_text(input.clone()).expect("add");
        let m = placement_of(&s, flipped);
        assert!(m.transform_point(Point3::ORIGIN).distance_to(anchor) < 1e-12);
        assert!((m.transform_vector(Vector3::X) - Vector3::new(0.0, -1.0, 0.0)).length() < 1e-12);
        assert!((m.transform_vector(Vector3::Y) - Vector3::new(-1.0, 0.0, 0.0)).length() < 1e-12);
        // A vertical flip mirrors the local y axis.
        input.set_is_horizontal_flip(false);
        input.set_is_vertical_flip(true);
        let id = s.add_text(input).expect("add");
        let m = placement_of(&s, id);
        assert!((m.transform_vector(Vector3::Y) - Vector3::X).length() < 1e-12);
        assert!((m.transform_vector(Vector3::X) - Vector3::Y).length() < 1e-12);
        assert!(m.transform_point(Point3::ORIGIN).distance_to(anchor) < 1e-12);
    }

    #[test]
    fn text_rejections_use_the_invalid_input_family() {
        let origin = Point3::new(0.0, 0.0, 0.0);
        let err = SketchTextInput::create_input("t", 0.0, origin).expect_err("h");
        assert_eq!(err, SketchError::InvalidInput("height"));
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(
            SketchTextInput::create_input2("t", -1.0).expect_err("h"),
            SketchError::InvalidInput("height")
        );
        // An empty text is accepted.
        assert!(SketchTextInput::create_input2("", 1.0).is_ok());
        let mut input = SketchTextInput::create_input("t", 1.0, origin).expect("input");
        input.set_angle(0.25).expect("angle");
        for bad in [-0.1, std::f64::consts::TAU + 1e-9] {
            let err = input.set_angle(bad).expect_err("angle");
            assert_eq!(err, SketchError::InvalidInput("angle"));
            assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        }
        assert_eq!(input.angle(), 0.25);
        input
            .set_angle(std::f64::consts::TAU)
            .expect("2π is accepted");
        assert_eq!(
            input.set_height(0.0).expect_err("height"),
            SketchError::InvalidInput("height")
        );
        assert_eq!(input.height(), Some(1.0));
        input.set_height(2.5).expect("height");
        assert_eq!(input.height(), Some(2.5));
        assert_eq!(
            input.set_font_name("").expect_err("font"),
            SketchError::InvalidInput("fontName")
        );
        assert_eq!(input.font_name(), DEFAULT_FONT_NAME);
        input.set_text("u");
        assert_eq!(input.text(), "u");
    }

    #[test]
    fn an_axis_aligned_box_is_accepted_but_creates_no_text() {
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let before = s.entity_count();
        let mut input = SketchTextInput::create_input3("t", ValueInput::Real(1.0)).expect("in");
        let boxed = |input: &mut SketchTextInput, d: Point3| {
            input
                .set_as_multi_line(
                    Point3::new(0.0, 0.0, 0.0),
                    d,
                    HorizontalAlignments::Left,
                    VerticalAlignments::Top,
                    0.0,
                )
                .expect("an aligned diagonal is accepted");
        };
        boxed(&mut input, Point3::new(0.0, 5.0, 0.0));
        let err = s.add_text(input.clone()).expect_err("zero width");
        assert_eq!(err, SketchError::InternalValidation("text_not_created"));
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        boxed(&mut input, Point3::new(4.0, 5e-11, 0.0));
        assert!(s.add_text(input.clone()).is_err());
        assert_eq!(s.entity_count(), before);
        boxed(&mut input, Point3::new(4.0, 5.0, 0.0));
        s.add_text(input).expect("a real box");
        assert_eq!(s.entity_count(), before + 1);
    }

    #[test]
    fn create_input2_without_definition_creates_nothing() {
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let before = s.entity_count();
        let input = SketchTextInput::create_input2("t", 1.0).expect("input");
        let err = s.add_text(input).expect_err("no definition");
        assert_eq!(err, SketchError::InternalValidation("text_not_created"));
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        assert_eq!(s.entity_count(), before);
    }

    #[test]
    fn path_text_takes_the_plane_of_its_path() {
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let (line, curve) = path_line(&mut s);
        let mut input = SketchTextInput::create_input3("t", ValueInput::Real(1.0)).expect("in");
        input.set_as_fit_on_path(curve, true);
        let id = s.add_text(input).expect("add");
        assert!(text_of(&s, id).is2d());
        // The text follows its path: lifting the path lifts the text's plane.
        let lift = |s: &mut Sketch, dz: f64| {
            s.move_entities(
                &[crate::sketch::SketchEntityArg::Entity(line)],
                &M4::from_translation(Vector3::new(0.0, 0.0, dz)),
            )
            .expect("move path");
        };
        lift(&mut s, 5e-7);
        assert!(text_of(&s, id).is2d());
        lift(&mut s, 1e-5 - 5e-7);
        assert!(!text_of(&s, id).is2d());
        // Paths drawn off the plane from the start.
        let mut s = Sketch::new("Text", M4::IDENTITY);
        for (z, flat) in [(1e-5, false), (5e-7, true)] {
            let path = s
                .add_line_by_two_points(
                    Some(crate::sketch::PointArg::Raw(Point3::new(10.0, 0.0, z))),
                    Some(crate::sketch::PointArg::Raw(Point3::new(0.0, 10.0, z))),
                )
                .expect("line");
            let Some(SE::Curve(c)) = s.entity_by_id(path).cloned() else {
                panic!("curve");
            };
            let mut input = SketchTextInput::create_input3("t", ValueInput::Real(1.0)).expect("in");
            input.set_as_along_path(c, true, HorizontalAlignments::Left, 0.0);
            let id = s.add_text(input).expect("add");
            assert_eq!(text_of(&s, id).is2d(), flat, "z = {z}");
        }
    }

    #[test]
    fn path_planes_follow_the_curve_kind() {
        use cw_geom::Circle3D;
        let tilted = Vector3::new(0.0, 1.0, 1.0);
        let circle = Circle3D::create_by_center(Point3::ORIGIN, tilted, 1.0).expect("circle");
        assert!(!path_plane(&CurveGeometry::Circle(circle)).is_coplanar_with_sketch_plane());
        let vertical = CurveGeometry::Line(crate::entity::SketchLine::new(
            Point3::ORIGIN,
            Point3::new(0.0, 0.0, 1.0),
        ));
        assert!(!path_plane(&vertical).is_coplanar_with_sketch_plane());
        let flat_spline = CurveGeometry::FittedSpline {
            degree: 5,
            fit_points: vec![
                Point3::ORIGIN,
                Point3::new(1.0, 1.0, 0.0),
                Point3::new(2.0, 0.0, 0.0),
            ],
            conditions: Vec::new(),
            curve: None,
        };
        assert!(path_plane(&flat_spline).is_coplanar_with_sketch_plane());
    }
}

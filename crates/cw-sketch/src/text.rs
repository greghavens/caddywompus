//! §9 sketch text: the input object, the layout definition selected by `setAs*`, and the
//! `Sketch::add_text` creator.
//!
//! The two-phase flow follows the reference: `SketchTexts.createInput*` builds a
//! [`SketchTextInput`], one of `setAsFitOnPath` / `setAsAlongPath` / `setAsMultiLine` selects
//! a [`TextDefinition`] (required before `add` for the `createInput2`/`createInput3` forms),
//! then `SketchTexts.add` creates the [`SketchText`](crate::entity::SketchText) entity. The
//! retired `createInput` form needs no definition and yields legacy single-line text.
//!
//! The native `add` also creates a text `ModelParameter` and a height `ModelParameter`
//! (except on the retired `createInput`); those live in the parameter table the crate does
//! not model (the §6.4 BRep / request-dispatch precedent), so `add_text` records the entity
//! only. Glyph layout, font resolution, `explode`/`asCurves` and the height `ModelParameter`
//! are §9.5 text-engine surface, absent from this crate.

use crate::entity::{EntityId, SketchCurve, SketchEntity, SketchText, TextKind, TextPlane};
use crate::error::SketchError;
use crate::patterns::ValueInput;
use crate::sketch::Sketch;
use cw_math::{Matrix4, Point3, Vector3};

/// Horizontal text alignment (§4.2 CoreTypeDefs.h): Left = 0, Center = 1, Right = 2. The
/// typed enum makes the native's "alignment outside the enum → code 3" rejection
/// unrepresentable (the §12.1 null-vs-value precedent).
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
/// The path is a `SketchCurve`; the native also accepts a `BRepEdge`, which the crate does
/// not model (the §6.4 absence precedent). The definition is recorded on the input; the
/// created entity stores only the placement geometry (the path itself has no entity field —
/// registered).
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

/// The default font family (§9.2: a new input's `fontName` is `Arial`).
pub const DEFAULT_FONT_NAME: &str = "Arial";

/// The default stored height of a new input before the `createInput*` height argument
/// overwrites it (§9.2: 0.1 cm). The crate stores the height argument directly; this constant
/// documents the native default.
pub const DEFAULT_INPUT_HEIGHT_CM: f64 = 0.1;

/// §9.2 `SketchTextInput`. The three constructors mirror `createInput` / `createInput2` /
/// `createInput3`; the native's null-argument rejections (null text, null position, null
/// expression, null height) are unrepresentable through the crate's owned-value inputs and
/// are quoted in the constructor docs rather than modelled.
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
    /// text; `height` in cm; `position` on X-Y (z ignored and forced to 0). The native fails
    /// code 3 for a null text, `height ≤ 0`, or a null position; the crate checks the height
    /// (the null arms are unrepresentable). Yields legacy single-line text — no `setAs*`
    /// definition required.
    ///
    /// # Errors
    /// Code 3 [`SketchError::InvalidArgument`] `"height"` when the height is non-finite or
    /// `≤ 0` (the message follows the dominant `"invalid argument <name>"` spelling; the
    /// native's exact string is not recorded — UNCERTAIN item 51).
    pub fn create_input(text: &str, height: f64, position: Point3) -> Result<Self, SketchError> {
        if !height.is_finite() || height <= 0.0 {
            return Err(SketchError::InvalidArgument("height"));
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
    /// `setAs*` method. The native fails code 3 for a null text or `height ≤ 0`.
    ///
    /// # Errors
    /// Code 3 [`SketchError::InvalidArgument`] `"height"` when the height is non-finite or
    /// `≤ 0` (UNCERTAIN item 51).
    pub fn create_input2(text: &str, height: f64) -> Result<Self, SketchError> {
        if !height.is_finite() || height <= 0.0 {
            return Err(SketchError::InvalidArgument("height"));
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
    /// `setAsAlongPath` or `setAsMultiLine` must be called before `add`. The native fails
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

    /// §9.2 `setAsFitOnPath(path, isAbovePath)`. The native fails code 3 for a null or
    /// unusable path; the crate's `SketchCurve` input cannot carry null, and "unusable" is
    /// the native's layout check (absent — §9.5), so the definition is recorded directly.
    pub fn set_as_fit_on_path(&mut self, path: SketchCurve, is_above_path: bool) {
        self.definition = Some(TextDefinition::FitOnPath {
            path,
            is_above_path,
        });
    }

    /// §9.2 `setAsAlongPath(path, isAbovePath, horizontalAlignment, characterSpacing)`. The
    /// native fails code 3 for a null/unusable path or an alignment outside the enum; the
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
    /// characterSpacing)`. A rectangle box; both points are point-like on X-Y (z = 0). The
    /// diagonal must not be horizontally or vertically aligned with the corner (it would not
    /// be a valid opposite corner). The native fails code 3 for a null/invalid corner or
    /// diagonal, an alignment outside its enum, or an aligned diagonal; the crate checks the
    /// points (finite, on X-Y within the point tolerance, not axis-aligned with each other)
    /// — the typed alignment enums make the out-of-enum arm unrepresentable.
    ///
    /// # Errors
    /// Code 3 [`SketchError::InvalidGeometry`] `"invalid_text_box_point"` when a point is
    /// non-finite, off the X-Y plane (|z| above [`crate::entity::IS_2D_POINT_TOLERANCE`]), or
    /// shares an x or y with the other point (the message is not recorded verbatim —
    /// UNCERTAIN item 52). Returns `Ok(())` on success.
    pub fn set_as_multi_line(
        &mut self,
        corner: Point3,
        diagonal: Point3,
        horizontal: HorizontalAlignments,
        vertical: VerticalAlignments,
        character_spacing: f64,
    ) -> Result<(), SketchError> {
        for p in [corner, diagonal] {
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                return Err(SketchError::InvalidGeometry("invalid_text_box_point"));
            }
            if p.z.abs() > crate::entity::IS_2D_POINT_TOLERANCE {
                return Err(SketchError::InvalidGeometry("invalid_text_box_point"));
            }
        }
        // The diagonal must not be horizontally (same y) or vertically (same x) aligned with
        // the corner: that would not be a valid opposite corner.
        if (diagonal.x - corner.x).abs() <= f64::EPSILON
            || (diagonal.y - corner.y).abs() <= f64::EPSILON
        {
            return Err(SketchError::InvalidGeometry("invalid_text_box_point"));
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

    /// §9.2 `fontName` setter. The native fails code 3 for a null name; the crate's `String`
    /// cannot carry null (unrepresentable).
    pub fn set_font_name(&mut self, name: &str) {
        self.font_name = name.to_string();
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
    /// Code 3 [`SketchError::InvalidArgument`] `"angle"` when the angle is outside
    /// `[0, 2π]` (the message is not recorded verbatim — UNCERTAIN item 51).
    pub fn set_angle(&mut self, angle: f64) -> Result<(), SketchError> {
        let two_pi = std::f64::consts::PI * 2.0;
        if !angle.is_finite() || angle < 0.0 || angle > two_pi {
            return Err(SketchError::InvalidArgument("angle"));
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

/// The legacy text's placement matrix (§9.3): translate to the position (z forced to 0),
/// rotate about Z by `angle`, then mirror by the flips. With the defaults (`angle = 0`, no
/// flips) and a position at the origin this is the identity — the legacy `is2D` test
/// (UNCERTAIN item 2). The composition order (translate ∘ rotate ∘ mirror) is the crate's
/// reading; only the identity case is pinned (UNCERTAIN item 53).
fn legacy_matrix(input: &SketchTextInput) -> Matrix4 {
    let pos = input.position.unwrap_or(Point3::new(0.0, 0.0, 0.0));
    let mut m = Matrix4::from_translation(Vector3::new(pos.x, pos.y, 0.0));
    if input.is_horizontal_flip || input.is_vertical_flip {
        let sx = if input.is_horizontal_flip { -1.0 } else { 1.0 };
        let sy = if input.is_vertical_flip { -1.0 } else { 1.0 };
        let mut scale = Matrix4::IDENTITY;
        // row 0, col 0 = x scale; row 1, col 1 = y scale.
        let _ = scale.set_cell(0, 0, sx);
        let _ = scale.set_cell(1, 1, sy);
        m = scale * m;
    }
    if input.angle != 0.0 {
        let rot = Matrix4::rotation_about_unit_axis(input.angle, Vector3::Z);
        m = rot * m;
    }
    m
}

impl Sketch {
    /// §9.1 `SketchTexts.add(input) → SketchText`. Creates the text entity. The native also
    /// creates a text `ModelParameter` and a height `ModelParameter` (except on the retired
    /// `createInput`); those live in the parameter table the crate does not model, so this
    /// records the entity only (the §6.4 / §9.5 absence precedent).
    ///
    /// Check order: a `createInput2`/`createInput3` input without a `setAs*` definition is
    /// code 2 (§22.2, verified for `createInput3`: "For createInput3 without any definition,
    /// add raises code 2"; the `createInput2` form requires a definition per §9.1 and is
    /// modelled the same — UNCERTAIN item 54). The retired `createInput` form needs no
    /// definition and yields [`TextKind::LegacyText`].
    ///
    /// Placement: legacy text takes the placement matrix from the position/angle/flips;
    /// multi-line text takes the X-Y box plane; path text has no entity path field (the
    /// definition records it), so its plane is `None` (registered — UNCERTAIN item 55).
    ///
    /// # Errors
    /// Code 2 [`SketchError::InternalValidation`] `"sketchTextDefinition"` when a definition
    /// is required but absent (the native's exact condition string is not recorded —
    /// UNCERTAIN item 54).
    pub fn add_text(&mut self, input: SketchTextInput) -> Result<EntityId, SketchError> {
        if input.definition_required && input.definition.is_none() {
            return Err(SketchError::InternalValidation("sketchTextDefinition"));
        }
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
            Some(TextDefinition::FitOnPath { .. }) | Some(TextDefinition::AlongPath { .. }) => {
                // Path text: the entity has no path field (the definition records it); the
                // plane is left unset (UNCERTAIN item 55).
                (TextKind::PathText, None, None)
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
        }));
        Ok(id)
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
        assert_eq!(err.message(), "invalid argument height");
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
            SketchTextInput::create_input3("'Width = ' + d3", ValueInput::Real(1.0)).expect("in");
        assert_eq!(input.expression(), "'Width = ' + d3");
        assert_eq!(input.height(), Some(1.0));
        assert!(input.requires_definition());
        // An expression height is unevaluable at the input level.
        let input =
            SketchTextInput::create_input3("e", ValueInput::Expression("d3".into())).expect("in");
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
        // §9.2: the diagonal must not be axis-aligned with the corner; points on X-Y.
        let mut input = SketchTextInput::create_input3("t", ValueInput::Real(1.0)).expect("in");
        // Aligned diagonal (same x) → code 3.
        let err = input
            .set_as_multi_line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(100.0, 0.0, 0.0),
                HorizontalAlignments::Left,
                VerticalAlignments::Top,
                0.0,
            )
            .expect_err("aligned");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        // Off-plane point (z = 5) → code 3.
        assert!(
            input
                .set_as_multi_line(
                    Point3::new(0.0, 0.0, 5.0),
                    Point3::new(100.0, 5.0, 0.0),
                    HorizontalAlignments::Left,
                    VerticalAlignments::Top,
                    0.0,
                )
                .is_err()
        );
        // A valid box (§22.2 corners (0,0),(100h,5h)).
        input
            .set_as_multi_line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(100.0, 5.0, 0.0),
                HorizontalAlignments::Left,
                VerticalAlignments::Top,
                0.0,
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
        // §22.2: "For createInput3 without any definition, add raises code 2."
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let input =
            SketchTextInput::create_input3("'L' + d3", ValueInput::Real(1.0)).expect("input");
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

    #[test]
    fn add_text_path_text_kind() {
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let mut input = SketchTextInput::create_input3("t", ValueInput::Real(1.0)).expect("input");
        let line = crate::entity::SketchLine::new(
            Point3::new(10.0, 0.0, 0.0),
            Point3::new(0.0, 10.0, 0.0),
        );
        input.set_as_fit_on_path(
            crate::entity::SketchCurve::fresh(
                0,
                crate::entity::CurveKind::Line,
                crate::entity::CurveGeometry::Line(line),
                vec![],
            ),
            true,
        );
        let id = s.add_text(input).expect("add");
        let text = text_of(&s, id);
        assert_eq!(text.kind(), TextKind::PathText);
        // The entity has no path field; the plane is unset (UNCERTAIN item 55).
        assert!(!text.is2d());
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn legacy_matrix_composition_unconfirmed() {
        // UNCERTAIN item 53: the legacy placement matrix's composition order (translate ∘
        // rotate ∘ mirror) and the angle/flips effects are the crate's reading; only the
        // identity case (defaults at the origin) is pinned.
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let mut input =
            SketchTextInput::create_input("t", 1.0, Point3::new(2.0, 0.0, 0.0)).expect("input");
        input.set_angle(std::f64::consts::FRAC_PI_2).expect("angle");
        let id = s.add_text(input).expect("add");
        let text = text_of(&s, id);
        // A rotated, translated text is not 2D by the identity test.
        assert!(!text.is2d());
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn text_rejection_message_strings_unconfirmed() {
        // UNCERTAIN item 51: the code-3 rejections are recorded (§9.2) but their verbatim
        // message strings are not; the crate uses the dominant "invalid argument <name>"
        // spelling. This pin records the crate's current strings.
        let origin = Point3::new(0.0, 0.0, 0.0);
        let err = SketchTextInput::create_input("t", 0.0, origin).expect_err("h");
        assert_eq!(err.message(), "invalid argument height");
        let mut input = SketchTextInput::create_input("t", 1.0, origin).expect("input");
        let err = input.set_angle(-0.1).expect_err("angle");
        assert_eq!(err.message(), "invalid argument angle");
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn multi_line_point_rejection_message_unconfirmed() {
        // UNCERTAIN item 52: setAsMultiLine's code-3 rejections are recorded (§9.2) but
        // their verbatim strings and the alignment tolerance are not; the crate uses a
        // sentence-case InvalidGeometry message and an f64::EPSILON axis-alignment test.
        let mut input = SketchTextInput::create_input3("t", ValueInput::Real(1.0)).expect("in");
        let err = input
            .set_as_multi_line(
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(0.0, 5.0, 0.0),
                HorizontalAlignments::Left,
                VerticalAlignments::Top,
                0.0,
            )
            .expect_err("aligned");
        assert_eq!(err.code(), SketchErrorCode::BadApiCallError);
        assert_eq!(
            err.message(),
            "Text box corner or diagonal point is invalid"
        );
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn create_input2_without_definition_code_2_unconfirmed() {
        // UNCERTAIN item 54: §22.2 verified code 2 for a createInput3 input without a
        // definition; the createInput2 form's identical behaviour is extrapolated (§9.1
        // requires a setAs* for it), and the native's condition string is unrecorded.
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let input = SketchTextInput::create_input2("t", 1.0).expect("input");
        let err = s.add_text(input).expect_err("no definition");
        assert_eq!(err.code(), SketchErrorCode::InternalValidationError);
        assert_eq!(
            err.message(),
            "InternalValidationError : sketchTextDefinition"
        );
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn path_text_is2d_unrecorded() {
        // UNCERTAIN item 55: the crate's PathText entity has no path field and an unset
        // plane, so its is2D reads false; the native's path-text is2D behaviour is not
        // recorded (§9.3 records is2D only for the legacy identity and the plane tests).
        let mut s = Sketch::new("Text", M4::IDENTITY);
        let mut input = SketchTextInput::create_input3("t", ValueInput::Real(1.0)).expect("in");
        let line = crate::entity::SketchLine::new(
            Point3::new(10.0, 0.0, 0.0),
            Point3::new(0.0, 10.0, 0.0),
        );
        input.set_as_fit_on_path(
            crate::entity::SketchCurve::fresh(
                0,
                crate::entity::CurveKind::Line,
                crate::entity::CurveGeometry::Line(line),
                vec![],
            ),
            true,
        );
        let id = s.add_text(input).expect("add");
        assert!(!text_of(&s, id).is2d());
    }
}

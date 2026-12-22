//! Colour effects and placement helpers of custom graphics.

use cw_math::{Point2, Point3, Vector3};

use crate::enums::{BillBoardStyle, ViewCorner};
use crate::error::{ApiError, ApiResult};
use crate::host::Color;

fn unit_range(v: f64, what: &'static str) -> ApiResult<f64> {
    if (0.0..=1.0).contains(&v) {
        Ok(v)
    } else {
        Err(ApiError::bad_call(format!(
            "{what} must be between 0 and 1"
        )))
    }
}

fn glossiness_range(v: f64) -> ApiResult<f64> {
    if (0.0..=128.0).contains(&v) {
        Ok(v)
    } else {
        Err(ApiError::bad_call(
            "the glossiness must be between 0 and 128",
        ))
    }
}

fn need_color(c: Option<Color>) -> ApiResult<Color> {
    c.ok_or_else(|| ApiError::bad_call("the colour is missing"))
}

fn finite_point(p: Point3) -> ApiResult<Point3> {
    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
        Ok(p)
    } else {
        Err(ApiError::bad_call("invalid point"))
    }
}

fn finite_point2(p: Point2) -> ApiResult<Point2> {
    if p.x.is_finite() && p.y.is_finite() {
        Ok(p)
    } else {
        Err(ApiError::bad_call("invalid point"))
    }
}

/// Phong material values of a basic material effect.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BasicMaterial {
    /// Diffuse colour.
    pub diffuse: Color,
    /// Ambient colour (defaults to the diffuse colour).
    pub ambient: Color,
    /// Specular colour (defaults to white).
    pub specular: Color,
    /// Emissive colour (defaults to black).
    pub emissive: Color,
    /// Glossiness 0..128.
    pub glossiness: f64,
    /// Opacity 0..1.
    pub opacity: f64,
}

/// `CustomGraphicsColorEffect` and its subclasses.
#[derive(Clone, Debug, PartialEq)]
pub enum ColorEffect {
    /// `CustomGraphicsSolidColorEffect`: flat, unlit; alpha ignored.
    Solid(Color),
    /// `CustomGraphicsBasicMaterialColorEffect`.
    BasicMaterial(BasicMaterial),
    /// `CustomGraphicsAppearanceColorEffect`: the id of an appearance of the design.
    Appearance(String),
    /// `CustomGraphicsVertexColorEffect`: per-vertex colours of the coordinates.
    VertexColor,
    /// `CustomGraphicsShowThroughColorEffect`.
    ShowThrough {
        /// Colour drawn through occluders.
        color: Color,
        /// 0 hidden by occluders .. 1 fully covers them.
        opacity: f64,
    },
}

impl ColorEffect {
    /// `CustomGraphicsSolidColorEffect.create(color)`.
    ///
    /// # Errors
    /// Code 3 for a missing colour.
    pub fn solid(color: Option<Color>) -> ApiResult<Self> {
        Ok(Self::Solid(need_color(color)?))
    }

    /// `CustomGraphicsBasicMaterialColorEffect.create(...)`: ambient defaults to diffuse,
    /// specular to white, emissive to black.
    ///
    /// # Errors
    /// Code 3 for a missing diffuse colour (`UNCERTAIN.md` U-CG-10), glossiness outside
    /// 0..128 or opacity outside 0..1.
    pub fn basic_material(
        diffuse: Option<Color>,
        ambient: Option<Color>,
        specular: Option<Color>,
        emissive: Option<Color>,
        glossiness: f64,
        opacity: f64,
    ) -> ApiResult<Self> {
        let diffuse = need_color(diffuse)?;
        Ok(Self::BasicMaterial(BasicMaterial {
            diffuse,
            ambient: ambient.unwrap_or(diffuse),
            specular: specular.unwrap_or(Color::WHITE),
            emissive: emissive.unwrap_or(Color::BLACK),
            glossiness: glossiness_range(glossiness)?,
            opacity: unit_range(opacity, "the opacity")?,
        }))
    }

    /// `CustomGraphicsAppearanceColorEffect.create(appearance)`: whether the appearance is
    /// in the target design is checked when the effect is assigned to an entity.
    ///
    /// # Errors
    /// Code 3 for a missing or empty appearance id.
    pub fn appearance(id: Option<&str>) -> ApiResult<Self> {
        let id = id
            .filter(|i| !i.is_empty())
            .ok_or_else(|| ApiError::bad_call("the appearance is missing"))?;
        Ok(Self::Appearance(id.to_owned()))
    }

    /// `CustomGraphicsShowThroughColorEffect.create(color, opacity)`.
    ///
    /// # Errors
    /// Code 3 for a missing colour or an opacity outside 0..1.
    pub fn show_through(color: Option<Color>, opacity: f64) -> ApiResult<Self> {
        Ok(Self::ShowThrough {
            color: need_color(color)?,
            opacity: unit_range(opacity, "the opacity")?,
        })
    }

    /// Sets the colour of a solid or show-through effect, or the diffuse colour of a basic
    /// material.
    ///
    /// # Errors
    /// Code 3 for a missing colour or an effect without that colour.
    pub fn set_color(&mut self, color: Option<Color>) -> ApiResult<bool> {
        let c = need_color(color)?;
        match self {
            Self::Solid(s) | Self::ShowThrough { color: s, .. } => *s = c,
            Self::BasicMaterial(m) => m.diffuse = c,
            _ => return Err(ApiError::bad_call("this effect has no colour")),
        }
        Ok(true)
    }

    /// Sets the glossiness of a basic material.
    ///
    /// # Errors
    /// Code 3 outside 0..128 or for another effect.
    pub fn set_glossiness(&mut self, v: f64) -> ApiResult<bool> {
        let Self::BasicMaterial(m) = self else {
            return Err(ApiError::bad_call("this effect has no glossiness"));
        };
        m.glossiness = glossiness_range(v)?;
        Ok(true)
    }

    /// Sets the opacity of a basic material or show-through effect.
    ///
    /// # Errors
    /// Code 3 outside 0..1 or for another effect.
    pub fn set_opacity(&mut self, v: f64) -> ApiResult<bool> {
        let v = unit_range(v, "the opacity")?;
        match self {
            Self::BasicMaterial(m) => m.opacity = v,
            Self::ShowThrough { opacity, .. } => *opacity = v,
            _ => return Err(ApiError::bad_call("this effect has no opacity")),
        }
        Ok(true)
    }

    /// Sets the ambient, specular or emissive colour of a basic material (`which` 0, 1, 2).
    ///
    /// # Errors
    /// Code 3 for a missing colour or another effect.
    pub fn set_material_color(&mut self, which: usize, color: Option<Color>) -> ApiResult<bool> {
        let c = need_color(color)?;
        let Self::BasicMaterial(m) = self else {
            return Err(ApiError::bad_call("this effect is not a basic material"));
        };
        match which {
            0 => m.ambient = c,
            1 => m.specular = c,
            _ => m.emissive = c,
        }
        Ok(true)
    }
}

/// `CustomGraphicsBillBoard`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BillBoard {
    /// `billBoardStyle`.
    pub style: BillBoardStyle,
    axis: Vector3,
}

impl BillBoard {
    /// `create(anchorPoint)`: the anchor is ignored. The axis starts as +Z
    /// (`UNCERTAIN.md` U-RND-CG-AXIS).
    #[must_use]
    pub const fn create(_anchor: Option<Point3>) -> Self {
        Self {
            style: BillBoardStyle::Screen,
            axis: Vector3::Z,
        }
    }

    /// `anchorPoint`: retired, always the origin.
    #[must_use]
    pub const fn anchor_point(&self) -> Point3 {
        Point3::ORIGIN
    }

    /// `anchorPoint` (set): ignored.
    pub fn set_anchor_point(&mut self, _p: Point3) -> bool {
        true
    }

    /// `axis`.
    #[must_use]
    pub const fn axis(&self) -> Vector3 {
        self.axis
    }

    /// `axis` (set).
    ///
    /// # Errors
    /// Code 3 for a non-finite or zero-length vector.
    pub fn set_axis(&mut self, v: Vector3) -> ApiResult<bool> {
        if !(v.x.is_finite() && v.y.is_finite() && v.z.is_finite()) || v.length_squared() == 0.0 {
            return Err(ApiError::bad_call("invalid axis"));
        }
        self.axis = v;
        Ok(true)
    }

    /// The axis the graphics turn about: `axis` for the axial style, otherwise the view's X
    /// axis.
    #[must_use]
    pub fn effective_axis(&self, view_x: Vector3) -> Vector3 {
        if self.style == BillBoardStyle::Axial {
            self.axis
        } else {
            view_x
        }
    }
}

/// `CustomGraphicsViewPlacement`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewPlacement {
    anchor: Point3,
    corner: ViewCorner,
    view_point: Point2,
}

impl ViewPlacement {
    /// `create(anchorPoint, viewCorner, viewPoint)`.
    ///
    /// # Errors
    /// Code 3 for a non-finite point.
    pub fn create(anchor: Point3, corner: ViewCorner, view_point: Point2) -> ApiResult<Self> {
        Ok(Self {
            anchor: finite_point(anchor)?,
            corner,
            view_point: finite_point2(view_point)?,
        })
    }

    /// `anchorPoint`.
    #[must_use]
    pub const fn anchor_point(&self) -> Point3 {
        self.anchor
    }

    /// `anchorPoint` (set).
    ///
    /// # Errors
    /// Code 3 for a non-finite point.
    pub fn set_anchor_point(&mut self, p: Point3) -> ApiResult<bool> {
        self.anchor = finite_point(p)?;
        Ok(true)
    }

    /// `viewCorner`.
    #[must_use]
    pub const fn view_corner(&self) -> ViewCorner {
        self.corner
    }

    /// `viewCorner` (set) with a raw integer.
    ///
    /// # Errors
    /// Code 3 for a value outside the enumeration.
    pub fn set_view_corner(&mut self, v: i32) -> ApiResult<bool> {
        self.corner =
            ViewCorner::from_value(v).ok_or_else(|| ApiError::bad_call("invalid view corner"))?;
        Ok(true)
    }

    /// `viewPoint` (px from the corner).
    #[must_use]
    pub const fn view_point(&self) -> Point2 {
        self.view_point
    }

    /// `viewPoint` (set).
    ///
    /// # Errors
    /// Code 3 for a non-finite point.
    pub fn set_view_point(&mut self, p: Point2) -> ApiResult<bool> {
        self.view_point = finite_point2(p)?;
        Ok(true)
    }

    /// The anchor's position in viewport pixels (origin upper left, +y down) for a viewport
    /// of `width` × `height`: the corner's axis directions point into the viewport.
    #[must_use]
    pub fn screen_position(&self, width: f64, height: f64) -> Point2 {
        let Point2 { x, y } = self.view_point;
        match self.corner {
            ViewCorner::UpperLeft => Point2::new(x, y),
            ViewCorner::UpperRight => Point2::new(width - x, y),
            ViewCorner::LowerLeft => Point2::new(x, height - y),
            ViewCorner::LowerRight => Point2::new(width - x, height - y),
        }
    }
}

/// `CustomGraphicsViewScale`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewScale {
    pixel_scale: f64,
    anchor: Point3,
}

fn valid_scale(v: f64) -> ApiResult<f64> {
    if v.is_finite() && v > 0.0 {
        Ok(v)
    } else {
        Err(ApiError::bad_call("the pixel scale must be positive"))
    }
}

impl ViewScale {
    /// `create(pixelScale, anchorPoint)`: a scale that is not positive and finite is
    /// refused (`UNCERTAIN.md` U-RND-CG-SCALE).
    ///
    /// # Errors
    /// Code 3 for an invalid scale or point.
    pub fn create(pixel_scale: f64, anchor: Point3) -> ApiResult<Self> {
        Ok(Self {
            pixel_scale: valid_scale(pixel_scale)?,
            anchor: finite_point(anchor)?,
        })
    }

    /// `pixelScale`: pixels per cm.
    #[must_use]
    pub const fn pixel_scale(&self) -> f64 {
        self.pixel_scale
    }

    /// `pixelScale` (set).
    ///
    /// # Errors
    /// Code 3 for an invalid scale.
    pub fn set_pixel_scale(&mut self, v: f64) -> ApiResult<bool> {
        self.pixel_scale = valid_scale(v)?;
        Ok(true)
    }

    /// `anchorPoint`: the scaling origin.
    #[must_use]
    pub const fn anchor_point(&self) -> Point3 {
        self.anchor
    }

    /// `anchorPoint` (set).
    ///
    /// # Errors
    /// Code 3 for a non-finite point.
    pub fn set_anchor_point(&mut self, p: Point3) -> ApiResult<bool> {
        self.anchor = finite_point(p)?;
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn effect_validation() {
        assert!(ColorEffect::solid(None).is_err());
        let mut m =
            ColorEffect::basic_material(Some(Color::new(1, 2, 3, 255)), None, None, None, 5.0, 1.0)
                .unwrap();
        let ColorEffect::BasicMaterial(b) = &m else {
            panic!()
        };
        assert_eq!(b.ambient, Color::new(1, 2, 3, 255));
        assert_eq!(b.specular, Color::WHITE);
        assert_eq!(b.emissive, Color::BLACK);
        assert!(m.set_glossiness(128.5).is_err());
        m.set_glossiness(0.0).unwrap();
        assert!(m.set_opacity(-0.1).is_err());
        assert!(m.set_opacity(f64::NAN).is_err());
        assert!(
            ColorEffect::basic_material(Some(Color::WHITE), None, None, None, 129.0, 1.0).is_err()
        );
        let mut s = ColorEffect::show_through(Some(Color::WHITE), 0.3).unwrap();
        assert!(s.set_opacity(1.5).is_err());
        assert!(s.set_color(None).is_err());
        assert!(ColorEffect::show_through(None, 0.3).is_err());
        assert!(ColorEffect::appearance(Some("")).is_err());
        assert!(ColorEffect::VertexColor.clone().set_opacity(0.5).is_err());
    }

    #[test]
    fn placements() {
        let mut b = BillBoard::create(None);
        assert_eq!(b.style, BillBoardStyle::Screen);
        b.set_anchor_point(Point3::new(5.0, 5.0, 5.0));
        assert_eq!(b.anchor_point(), Point3::ORIGIN);
        assert!(b.set_axis(Vector3::ZERO).is_err());
        b.set_axis(Vector3::Y).unwrap();
        assert_eq!(b.effective_axis(Vector3::X), Vector3::X);
        b.style = BillBoardStyle::Axial;
        assert_eq!(b.effective_axis(Vector3::X), Vector3::Y);
        let p = ViewPlacement::create(
            Point3::ORIGIN,
            ViewCorner::LowerRight,
            Point2::new(10.0, 20.0),
        )
        .unwrap();
        assert_eq!(p.screen_position(800.0, 600.0), Point2::new(790.0, 580.0));
        assert!(
            ViewPlacement::create(
                Point3::new(f64::NAN, 0.0, 0.0),
                ViewCorner::UpperLeft,
                Point2::new(0.0, 0.0)
            )
            .is_err()
        );
        let mut v = ViewScale::create(2.0, Point3::ORIGIN).unwrap();
        assert!(v.set_pixel_scale(f64::INFINITY).is_err());
        assert_eq!(v.pixel_scale(), 2.0);
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn basic_material_needs_a_diffuse_colour() {
        // U-CG-10: an emissive-only material is refused.
        assert_eq!(
            ColorEffect::basic_material(None, None, None, Some(Color::WHITE), 5.0, 1.0)
                .unwrap_err()
                .code_value(),
            3
        );
    }

    #[test]
    #[ignore = "needs differential confirmation"]
    fn placement_helper_defaults() {
        // U-RND-CG-AXIS and U-RND-CG-SCALE.
        assert_eq!(BillBoard::create(None).axis(), Vector3::Z);
        assert!(ViewScale::create(0.0, Point3::ORIGIN).is_err());
    }
}

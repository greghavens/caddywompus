//! Custom graphics: transient display-only meshes, lines, points, curves, text and body
//! copies that client programs draw in a component's space.
//!
//! Custom graphics are never part of the design: no timeline item, no undo record and no
//! saved data. A component owns one [`CustomGraphicsGroups`] tree; every entity of the tree
//! (groups included) carries the shared display attributes of [`EntityAttributes`]. The
//! display itself belongs to the application's graphics layer, which reads this tree; the
//! fonts, the design's appearances and the client program's resource folder are reached
//! through [`GraphicsHost`].

pub mod coordinates;
pub mod effects;

pub use coordinates::CustomGraphicsCoordinates;
pub use effects::{BasicMaterial, BillBoard, ColorEffect, ViewPlacement, ViewScale};

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use cw_brep::BRepBody;
use cw_geom::Curve3D;
use cw_math::eval::CurveEvaluator;
use cw_math::{BoundingBox3, Matrix4, Point3, Vector3};

use crate::enums::{CullMode, LineStylePattern, PointType};
use crate::error::{ApiError, ApiResult};

/// Samples per curve when bounding a curve entity.
pub const CURVE_BOX_SAMPLES: usize = 64;

/// What custom graphics need from the running application.
pub trait GraphicsHost {
    /// Whether a font of this name is installed.
    fn font_exists(&self, font: &str) -> bool;
    /// The extents (width, height, cm) of one line of text.
    fn measure_text(
        &self,
        text: &str,
        font: &str,
        size: f64,
        bold: bool,
        italic: bool,
    ) -> (f64, f64);
    /// Whether the appearance with this id is in the design.
    fn appearance_in_design(&self, id: &str) -> bool;
    /// The resource folder of the running script or add-in, if any.
    fn resources_folder(&self) -> Option<PathBuf>;
}

/// Id of a custom graphics entity.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct GraphicsId(pub u64);

/// The parent of an entity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GraphicsParent {
    /// The component (top-level groups).
    Component,
    /// A group.
    Group(GraphicsId),
}

/// Attributes every entity carries.
#[derive(Clone, Debug, PartialEq)]
pub struct EntityAttributes {
    /// `isVisible`.
    pub visible: bool,
    /// `isSelectable`.
    pub selectable: bool,
    opacity: f32,
    opacity_override: bool,
    /// `transform`.
    pub transform: Matrix4,
    /// `depthPriority`.
    pub depth_priority: i32,
    /// `cullMode`.
    pub cull_mode: CullMode,
    color: Option<ColorEffect>,
    /// `id`: the client's identifier.
    pub id: String,
    /// `name`.
    pub name: String,
    /// `billBoarding`.
    pub billboard: Option<BillBoard>,
    /// `viewPlacement`.
    pub view_placement: Option<ViewPlacement>,
    /// `viewScale`.
    pub view_scale: Option<ViewScale>,
}

impl Default for EntityAttributes {
    fn default() -> Self {
        Self {
            visible: true,
            selectable: true,
            opacity: 1.0,
            opacity_override: false,
            transform: Matrix4::IDENTITY,
            depth_priority: 0,
            cull_mode: CullMode::Back,
            color: None,
            id: String::new(),
            name: String::new(),
            billboard: None,
            view_placement: None,
            view_scale: None,
        }
    }
}

impl EntityAttributes {
    /// `getOpacity()`: the stored 32-bit opacity and the override flag.
    #[must_use]
    pub fn opacity(&self) -> (f64, bool) {
        (f64::from(self.opacity), self.opacity_override)
    }

    /// `setOpacity(opacity, isOverride)`: no range check; narrowed to a 32-bit float
    /// (`UNCERTAIN.md` U-CG-2).
    pub fn set_opacity(&mut self, opacity: f64, is_override: bool) -> bool {
        self.opacity = opacity as f32;
        self.opacity_override = is_override;
        true
    }

    /// `color`: `None` means the default display colour (`UNCERTAIN.md` U-CG-3).
    #[must_use]
    pub const fn color(&self) -> Option<&ColorEffect> {
        self.color.as_ref()
    }
}

/// `CustomGraphicsMesh`.
#[derive(Clone, Debug, PartialEq)]
pub struct Mesh {
    /// `coordinates`.
    pub coordinates: CustomGraphicsCoordinates,
    vertex_index_list: Vec<i32>,
    normal_vectors: Vec<f64>,
    normal_index_list: Vec<i32>,
    texture_coordinates: Vec<f64>,
}

fn non_empty<'a, T>(v: Option<&'a [T]>, what: &'static str) -> ApiResult<&'a [T]> {
    v.filter(|v| !v.is_empty())
        .ok_or_else(|| ApiError::bad_call(format!("{what} is empty")))
}

fn index_of(i: i32, count: usize) -> Option<usize> {
    usize::try_from(i).ok().filter(|&i| i < count)
}

impl Mesh {
    /// `vertexIndexList`.
    #[must_use]
    pub fn vertex_index_list(&self) -> &[i32] {
        &self.vertex_index_list
    }

    /// `vertexIndexList` (set): indices are not range-checked (`UNCERTAIN.md` U-CG-5).
    ///
    /// # Errors
    /// Code 3 for a missing or empty list.
    pub fn set_vertex_index_list(&mut self, v: Option<&[i32]>) -> ApiResult<bool> {
        self.vertex_index_list = non_empty(v, "the vertex index list")?.to_vec();
        Ok(true)
    }

    /// `normalVectors`.
    #[must_use]
    pub fn normal_vectors(&self) -> &[f64] {
        &self.normal_vectors
    }

    /// `normalVectors` (set).
    ///
    /// # Errors
    /// Code 3 for a missing or empty list.
    pub fn set_normal_vectors(&mut self, v: Option<&[f64]>) -> ApiResult<bool> {
        self.normal_vectors = non_empty(v, "the normal list")?.to_vec();
        Ok(true)
    }

    /// `normalIndexList`.
    #[must_use]
    pub fn normal_index_list(&self) -> &[i32] {
        &self.normal_index_list
    }

    /// `normalIndexList` (set).
    ///
    /// # Errors
    /// Code 3 for a missing or empty list.
    pub fn set_normal_index_list(&mut self, v: Option<&[i32]>) -> ApiResult<bool> {
        self.normal_index_list = non_empty(v, "the normal index list")?.to_vec();
        Ok(true)
    }

    /// `textureCoordinates`.
    #[must_use]
    pub fn texture_coordinates(&self) -> &[f64] {
        &self.texture_coordinates
    }

    /// `textureCoordinates` (set).
    ///
    /// # Errors
    /// Code 3 for a missing or empty list.
    pub fn set_texture_coordinates(&mut self, v: Option<&[f64]>) -> ApiResult<bool> {
        self.texture_coordinates = non_empty(v, "the texture coordinate list")?.to_vec();
        Ok(true)
    }

    /// The triangles as vertex indices: index triples, or consecutive coordinate triples
    /// when the index list is empty. Triangles with an index outside the coordinates and a
    /// trailing partial triple are dropped (`UNCERTAIN.md` U-CG-5).
    #[must_use]
    pub fn triangles(&self) -> Vec<[usize; 3]> {
        let n = self.coordinates.coordinate_count();
        if self.vertex_index_list.is_empty() {
            return (0..n / 3).map(|t| [3 * t, 3 * t + 1, 3 * t + 2]).collect();
        }
        self.vertex_index_list
            .as_chunks::<3>()
            .0
            .iter()
            .filter_map(|c| Some([index_of(c[0], n)?, index_of(c[1], n)?, index_of(c[2], n)?]))
            .collect()
    }

    /// The normal of each corner of each triangle: given normals through the normal index
    /// list (or 1:1 with the vertices when that list is empty), else the flat normal of the
    /// triangle by the right-hand rule.
    #[must_use]
    pub fn corner_normals(&self) -> Vec<[Vector3; 3]> {
        let pts = self.coordinates.points();
        let normals: Vec<Vector3> = self
            .normal_vectors
            .as_chunks::<3>()
            .0
            .iter()
            .map(|c| Vector3::new(c[0], c[1], c[2]))
            .collect();
        let tris = self.triangles();
        let flat = |t: &[usize; 3]| {
            let n = (pts[t[1]] - pts[t[0]]).cross(pts[t[2]] - pts[t[0]]);
            n.try_normalized().unwrap_or(Vector3::Z)
        };
        if normals.is_empty() {
            return tris.iter().map(|t| [flat(t); 3]).collect();
        }
        let by_index = !self.normal_index_list.is_empty();
        let corner_indices: Vec<usize> = if self.vertex_index_list.is_empty() {
            (0..tris.len() * 3).collect()
        } else {
            (0..self.vertex_index_list.len()).collect()
        };
        tris.iter()
            .enumerate()
            .map(|(k, t)| {
                let mut out = [Vector3::ZERO; 3];
                for (j, o) in out.iter_mut().enumerate() {
                    let nidx = if by_index {
                        corner_indices
                            .get(k * 3 + j)
                            .and_then(|&c| self.normal_index_list.get(c))
                            .and_then(|&i| usize::try_from(i).ok())
                    } else {
                        Some(t[j])
                    };
                    *o = nidx
                        .and_then(|i| normals.get(i).copied())
                        .unwrap_or_else(|| flat(t));
                }
                out
            })
            .collect()
    }
}

/// `CustomGraphicsLines`.
#[derive(Clone, Debug, PartialEq)]
pub struct Lines {
    /// `coordinates`.
    pub coordinates: CustomGraphicsCoordinates,
    index_list: Vec<i32>,
    /// `isLineStrip`.
    pub is_line_strip: bool,
    line_strip_lengths: Vec<i32>,
    /// `weight` (px), stored as a 32-bit float without a range check.
    pub weight: f32,
    /// `lineStyleScale`, stored as a 32-bit float without a range check.
    pub line_style_scale: f32,
    /// `isScreenSpaceLineStyle`.
    pub is_screen_space_line_style: bool,
    /// `lineStylePattern`.
    pub line_style_pattern: LineStylePattern,
}

/// Line weight (px) of an entity without a line style.
pub const DEFAULT_LINE_WEIGHT: f32 = 1.0;

impl Lines {
    /// `indexList`.
    #[must_use]
    pub fn index_list(&self) -> &[i32] {
        &self.index_list
    }

    /// `indexList` (set): empty means all coordinates in order.
    ///
    /// # Errors
    /// Code 3 for a missing list.
    pub fn set_index_list(&mut self, v: Option<&[i32]>) -> ApiResult<bool> {
        self.index_list = v
            .ok_or_else(|| ApiError::bad_call("the index list is missing"))?
            .to_vec();
        Ok(true)
    }

    /// `lineStripLengths`.
    #[must_use]
    pub fn line_strip_lengths(&self) -> &[i32] {
        &self.line_strip_lengths
    }

    /// `lineStripLengths` (set).
    ///
    /// # Errors
    /// Code 3 for a missing list.
    pub fn set_line_strip_lengths(&mut self, v: Option<&[i32]>) -> ApiResult<bool> {
        self.line_strip_lengths = v
            .ok_or_else(|| ApiError::bad_call("the strip length list is missing"))?
            .to_vec();
        Ok(true)
    }

    fn sequence(&self) -> Vec<usize> {
        let n = self.coordinates.coordinate_count();
        if self.index_list.is_empty() {
            (0..n).collect()
        } else {
            self.index_list
                .iter()
                .filter_map(|&i| index_of(i, n))
                .collect()
        }
    }

    /// The drawn polylines as vertex indices. Segment mode: consecutive pairs (a trailing
    /// single point is dropped). Strip mode: each strip length consumes that many points
    /// from the front of the sequence; no lengths means one polyline. A length beyond the
    /// remaining points takes what remains; points left after the last length are not drawn
    /// (`UNCERTAIN.md` U-CG-5).
    #[must_use]
    pub fn polylines(&self) -> Vec<Vec<usize>> {
        let seq = self.sequence();
        if !self.is_line_strip {
            return seq.as_chunks::<2>().0.iter().map(|c| c.to_vec()).collect();
        }
        if self.line_strip_lengths.is_empty() {
            return if seq.is_empty() {
                Vec::new()
            } else {
                vec![seq]
            };
        }
        let mut rest = seq.as_slice();
        let mut out = Vec::new();
        for &len in &self.line_strip_lengths {
            let take = usize::try_from(len).unwrap_or(0).min(rest.len());
            let (head, tail) = rest.split_at(take);
            if !head.is_empty() {
                out.push(head.to_vec());
            }
            rest = tail;
        }
        out
    }
}

/// `CustomGraphicsPointSet`.
#[derive(Clone, Debug, PartialEq)]
pub struct PointSet {
    /// `coordinates`.
    pub coordinates: CustomGraphicsCoordinates,
    index_list: Vec<i32>,
    point_type: PointType,
    point_image: String,
}

impl PointSet {
    /// `indexList`.
    #[must_use]
    pub fn index_list(&self) -> &[i32] {
        &self.index_list
    }

    /// `indexList` (set): empty means all coordinates.
    ///
    /// # Errors
    /// Code 3 for a missing list.
    pub fn set_index_list(&mut self, v: Option<&[i32]>) -> ApiResult<bool> {
        self.index_list = v
            .ok_or_else(|| ApiError::bad_call("the index list is missing"))?
            .to_vec();
        Ok(true)
    }

    /// The drawn points as vertex indices (out-of-range indices dropped).
    #[must_use]
    pub fn point_indices(&self) -> Vec<usize> {
        let n = self.coordinates.coordinate_count();
        if self.index_list.is_empty() {
            (0..n).collect()
        } else {
            self.index_list
                .iter()
                .filter_map(|&i| index_of(i, n))
                .collect()
        }
    }

    /// `pointType`.
    #[must_use]
    pub const fn point_type(&self) -> PointType {
        self.point_type
    }

    /// `pointType` (set): only the point-cloud type; the user-defined type comes from
    /// `pointImage`.
    ///
    /// # Errors
    /// Code 3 for the user-defined type.
    pub fn set_point_type(&mut self, t: PointType) -> ApiResult<bool> {
        if t == PointType::UserDefined {
            return Err(ApiError::bad_call(
                "set the point image to use a user-defined point",
            ));
        }
        self.point_type = t;
        Ok(true)
    }

    /// `pointImage`: empty unless the set is user-defined.
    #[must_use]
    pub fn point_image(&self) -> &str {
        if self.point_type == PointType::UserDefined {
            &self.point_image
        } else {
            ""
        }
    }
}

/// `CustomGraphicsCurve`.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveGraphics {
    curve: Curve3D,
    /// `weight` (px), stored as a 32-bit float without a range check.
    pub weight: f32,
    /// `lineStylePattern`.
    pub line_style_pattern: LineStylePattern,
    /// `lineStyleScale`, stored as a 32-bit float without a range check.
    pub line_style_scale: f32,
}

impl CurveGraphics {
    /// `curve`.
    #[must_use]
    pub const fn curve(&self) -> &Curve3D {
        &self.curve
    }
}

/// `CustomGraphicsText`.
#[derive(Clone, Debug, PartialEq)]
pub struct Text {
    formatted_text: String,
    font: String,
    /// `size` (cm).
    size: f64,
    /// Placement of the text's upper-left corner.
    pub text_transform: Matrix4,
    /// `isBold`.
    pub is_bold: bool,
    /// `isItalic`.
    pub is_italic: bool,
    /// `isUnderline`.
    pub is_underline: bool,
    /// `isStrikeThrough`.
    pub is_strike_through: bool,
}

impl Text {
    /// `formattedText`, with any inline formatting codes verbatim (`UNCERTAIN.md` U-CG-4).
    #[must_use]
    pub fn formatted_text(&self) -> &str {
        &self.formatted_text
    }

    /// `font`.
    #[must_use]
    pub fn font(&self) -> &str {
        &self.font
    }

    /// `size` (cm).
    #[must_use]
    pub const fn size(&self) -> f64 {
        self.size
    }

    /// `size` (set).
    ///
    /// # Errors
    /// Code 3 for a size that is not positive and finite.
    pub fn set_size(&mut self, v: f64) -> ApiResult<bool> {
        self.size = valid_text_size(v)?;
        Ok(true)
    }

    /// `formattedText` (set).
    ///
    /// # Errors
    /// Code 3 for a missing text.
    pub fn set_formatted_text(&mut self, v: Option<&str>) -> ApiResult<bool> {
        self.formatted_text = v
            .ok_or_else(|| ApiError::bad_call("the text is missing"))?
            .to_owned();
        Ok(true)
    }
}

fn valid_text_size(v: f64) -> ApiResult<f64> {
    if v.is_finite() && v > 0.0 {
        Ok(v)
    } else {
        Err(ApiError::bad_call("the text size must be positive"))
    }
}

/// `CustomGraphicsBRepBody`: a copy of the body taken when the entity was made.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyGraphics {
    body: Box<BRepBody>,
}

impl BodyGraphics {
    /// `bRepBody`: the displayed copy.
    #[must_use]
    pub fn body(&self) -> &BRepBody {
        &self.body
    }
}

/// The kind-specific part of an entity.
#[derive(Clone, Debug, PartialEq)]
pub enum Drawable {
    /// `CustomGraphicsGroup`.
    Group {
        /// Children in creation order.
        children: Vec<GraphicsId>,
        /// `isChildrenSelectable`.
        children_selectable: bool,
    },
    /// `CustomGraphicsMesh`.
    Mesh(Mesh),
    /// `CustomGraphicsLines`.
    Lines(Lines),
    /// `CustomGraphicsPointSet`.
    PointSet(PointSet),
    /// `CustomGraphicsCurve`.
    Curve(CurveGraphics),
    /// `CustomGraphicsText`.
    Text(Text),
    /// `CustomGraphicsBRepBody`.
    BRepBody(BodyGraphics),
}

#[derive(Clone, Debug, PartialEq)]
struct Node {
    parent: GraphicsParent,
    attrs: EntityAttributes,
    kind: Drawable,
}

/// `Component.customGraphicsGroups`: the custom graphics tree of one component.
#[derive(Default)]
pub struct CustomGraphicsGroups {
    nodes: BTreeMap<GraphicsId, Node>,
    top: Vec<GraphicsId>,
    next: u64,
    has_data: bool,
    host: Option<Box<dyn GraphicsHost>>,
}

impl std::fmt::Debug for CustomGraphicsGroups {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("CustomGraphicsGroups")
            .field("nodes", &self.nodes)
            .field("top", &self.top)
            .field("has_host", &self.host.is_some())
            .finish_non_exhaustive()
    }
}

/// The display class of a curve: circles and arcs share one, as do ellipses and
/// elliptical arcs; `None` for a kind the display cannot draw.
const fn curve_class(c: &Curve3D) -> Option<u8> {
    match c {
        Curve3D::Arc(_) | Curve3D::Circle(_) => Some(0),
        Curve3D::Ellipse(_) | Curve3D::EllipticalArc(_) => Some(1),
        Curve3D::Line(_) => Some(2),
        Curve3D::Nurbs(_) => Some(3),
        _ => None,
    }
}

fn is_accepted_curve(c: &Curve3D) -> bool {
    curve_class(c).is_some()
}

/// Whether a whole string matches the URI form the image check accepts:
/// `[scheme://][userinfo@]host[:port][path][?query][#fragment]`, where the scheme is a letter
/// followed by letters, digits, `+`, `.` or `-`; the user info has no `@` or `?`; the host is
/// letters, digits, `.` and `-` (possibly empty); the port is 1 to 5 digits; the path starts
/// with `/` or a backslash and has no `?` or `#`; the query has no `#`.
#[must_use]
pub fn looks_like_uri(s: &str) -> bool {
    let b = s.as_bytes();
    let mut starts = vec![0];
    let scheme_len = b
        .iter()
        .take_while(|c| c.is_ascii_alphanumeric() || matches!(c, b'+' | b'.' | b'-'))
        .count();
    if scheme_len > 0 && b[0].is_ascii_alphabetic() && b[scheme_len..].starts_with(b"://") {
        starts.push(scheme_len + 3);
    }
    starts.into_iter().any(|i| {
        let mut after_user = vec![i];
        if let Some(at) = b[i..].iter().position(|&c| c == b'@' || c == b'?')
            && b[i + at] == b'@'
        {
            after_user.push(i + at + 1);
        }
        after_user.into_iter().any(|j| uri_tail(&b[j..]))
    })
}

/// Host, port, path, query and fragment of the URI form, to the end of the string.
fn uri_tail(b: &[u8]) -> bool {
    let mut i = b
        .iter()
        .take_while(|c| c.is_ascii_alphanumeric() || matches!(c, b'.' | b'-'))
        .count();
    if b.get(i) == Some(&b':') {
        let digits = b[i + 1..].iter().take_while(|c| c.is_ascii_digit()).count();
        if !(1..=5).contains(&digits) {
            return false;
        }
        i += 1 + digits;
    }
    if matches!(b.get(i), Some(b'/' | b'\\')) {
        i += b[i..]
            .iter()
            .take_while(|&&c| c != b'?' && c != b'#')
            .count();
    }
    if b.get(i) == Some(&b'?') {
        i += b[i..].iter().take_while(|&&c| c != b'#').count();
    }
    b.get(i).is_none_or(|&c| c == b'#')
}

impl CustomGraphicsGroups {
    /// An empty tree with an optional application host.
    #[must_use]
    pub fn new(host: Option<Box<dyn GraphicsHost>>) -> Self {
        Self {
            host,
            ..Self::default()
        }
    }

    /// Attaches or detaches the application host.
    pub fn set_host(&mut self, host: Option<Box<dyn GraphicsHost>>) {
        self.host = host;
    }

    fn node(&self, id: GraphicsId) -> ApiResult<&Node> {
        self.nodes
            .get(&id)
            .ok_or_else(|| ApiError::deleted("the custom graphics entity no longer exists"))
    }

    fn node_mut(&mut self, id: GraphicsId) -> ApiResult<&mut Node> {
        self.nodes
            .get_mut(&id)
            .ok_or_else(|| ApiError::deleted("the custom graphics entity no longer exists"))
    }

    fn insert(&mut self, parent: GraphicsParent, kind: Drawable) -> ApiResult<GraphicsId> {
        self.next += 1;
        let id = GraphicsId(self.next);
        match parent {
            GraphicsParent::Component => self.top.push(id),
            GraphicsParent::Group(g) => match &mut self.node_mut(g)?.kind {
                Drawable::Group { children, .. } => children.push(id),
                _ => return Err(ApiError::bad_call("the parent is not a group")),
            },
        }
        self.has_data = true;
        self.nodes.insert(
            id,
            Node {
                parent,
                attrs: EntityAttributes::default(),
                kind,
            },
        );
        Ok(id)
    }

    /// `count`: top-level groups.
    #[must_use]
    pub fn count(&self) -> usize {
        self.top.len()
    }

    /// `item(index)`.
    ///
    /// # Errors
    /// Code 3 before the first group was ever added, or for a bad index.
    pub fn item(&self, index: i32) -> ApiResult<GraphicsId> {
        if !self.has_data {
            return Err(ApiError::bad_call("the component has no custom graphics"));
        }
        usize::try_from(index)
            .ok()
            .and_then(|i| self.top.get(i).copied())
            .ok_or_else(|| ApiError::bad_call("group index out of range"))
    }

    /// `add()`: a new empty top-level group.
    pub fn add(&mut self) -> GraphicsId {
        self.insert(
            GraphicsParent::Component,
            Drawable::Group {
                children: Vec::new(),
                children_selectable: true,
            },
        )
        .unwrap_or(GraphicsId(0))
    }

    /// The kind-specific part of an entity.
    ///
    /// # Errors
    /// Code 4 for a deleted entity.
    pub fn drawable(&self, id: GraphicsId) -> ApiResult<&Drawable> {
        Ok(&self.node(id)?.kind)
    }

    /// The kind-specific part of an entity, for its own setters.
    ///
    /// # Errors
    /// Code 4 for a deleted entity.
    pub fn drawable_mut(&mut self, id: GraphicsId) -> ApiResult<&mut Drawable> {
        Ok(&mut self.node_mut(id)?.kind)
    }

    /// The shared attributes of an entity.
    ///
    /// # Errors
    /// Code 4 for a deleted entity.
    pub fn attributes(&self, id: GraphicsId) -> ApiResult<&EntityAttributes> {
        Ok(&self.node(id)?.attrs)
    }

    /// The shared attributes, for the setters that need no validation.
    ///
    /// # Errors
    /// Code 4 for a deleted entity.
    pub fn attributes_mut(&mut self, id: GraphicsId) -> ApiResult<&mut EntityAttributes> {
        Ok(&mut self.node_mut(id)?.attrs)
    }

    /// `parent`.
    ///
    /// # Errors
    /// Code 4 for a deleted entity.
    pub fn parent(&self, id: GraphicsId) -> ApiResult<GraphicsParent> {
        Ok(self.node(id)?.parent)
    }

    /// `color` (set): `None` restores the default colour. An appearance effect needs the
    /// appearance in the design.
    ///
    /// # Errors
    /// Code 3 for an appearance not in the design (or with no application to ask).
    pub fn set_color(&mut self, id: GraphicsId, effect: Option<ColorEffect>) -> ApiResult<bool> {
        self.node(id)?;
        if let Some(ColorEffect::Appearance(a)) = &effect
            && !self
                .host
                .as_ref()
                .is_some_and(|h| h.appearance_in_design(a))
        {
            return Err(ApiError::bad_call("the appearance is not in the design"));
        }
        self.node_mut(id)?.attrs.color = effect;
        Ok(true)
    }

    fn group_children(&self, g: GraphicsId) -> ApiResult<&Vec<GraphicsId>> {
        match &self.node(g)?.kind {
            Drawable::Group { children, .. } => Ok(children),
            _ => Err(ApiError::bad_call("not a group")),
        }
    }

    /// `CustomGraphicsGroup.count`.
    ///
    /// # Errors
    /// Code 3 for a non-group, code 4 for a deleted one.
    pub fn group_count(&self, g: GraphicsId) -> ApiResult<usize> {
        Ok(self.group_children(g)?.len())
    }

    /// `CustomGraphicsGroup.item(index)`.
    ///
    /// # Errors
    /// Code 3 for a bad index or a non-group.
    pub fn group_item(&self, g: GraphicsId, index: i32) -> ApiResult<GraphicsId> {
        let children = self.group_children(g)?;
        usize::try_from(index)
            .ok()
            .and_then(|i| children.get(i).copied())
            .ok_or_else(|| ApiError::bad_call("entity index out of range"))
    }

    /// `isChildrenSelectable`.
    ///
    /// # Errors
    /// Code 3 for a non-group.
    pub fn is_children_selectable(&self, g: GraphicsId) -> ApiResult<bool> {
        match &self.node(g)?.kind {
            Drawable::Group {
                children_selectable,
                ..
            } => Ok(*children_selectable),
            _ => Err(ApiError::bad_call("not a group")),
        }
    }

    /// `isChildrenSelectable` (set).
    ///
    /// # Errors
    /// Code 3 for a non-group.
    pub fn set_children_selectable(&mut self, g: GraphicsId, v: bool) -> ApiResult<bool> {
        match &mut self.node_mut(g)?.kind {
            Drawable::Group {
                children_selectable,
                ..
            } => {
                *children_selectable = v;
                Ok(true)
            }
            _ => Err(ApiError::bad_call("not a group")),
        }
    }

    fn check_group(&self, g: GraphicsId) -> ApiResult<()> {
        self.group_children(g).map(|_| ())
    }

    /// `addGroup()`.
    ///
    /// # Errors
    /// Code 3 for a non-group parent.
    pub fn add_group(&mut self, g: GraphicsId) -> ApiResult<GraphicsId> {
        self.check_group(g)?;
        self.insert(
            GraphicsParent::Group(g),
            Drawable::Group {
                children: Vec::new(),
                children_selectable: true,
            },
        )
    }

    /// `addMesh(coordinates, coordinateIndexList, normalVectors, normalIndexList)`.
    ///
    /// # Errors
    /// Code 3 for missing coordinates or a non-empty normal index list whose length differs
    /// from the vertex index list's.
    pub fn add_mesh(
        &mut self,
        g: GraphicsId,
        coordinates: Option<&CustomGraphicsCoordinates>,
        coordinate_index_list: &[i32],
        normal_vectors: &[f64],
        normal_index_list: &[i32],
    ) -> ApiResult<GraphicsId> {
        self.check_group(g)?;
        let coordinates =
            coordinates.ok_or_else(|| ApiError::bad_call("the coordinates are missing"))?;
        if !normal_index_list.is_empty() && normal_index_list.len() != coordinate_index_list.len() {
            return Err(ApiError::bad_call(
                "the normal index list must be as long as the vertex index list",
            ));
        }
        self.insert(
            GraphicsParent::Group(g),
            Drawable::Mesh(Mesh {
                coordinates: coordinates.clone(),
                vertex_index_list: coordinate_index_list.to_vec(),
                normal_vectors: normal_vectors.to_vec(),
                normal_index_list: normal_index_list.to_vec(),
                texture_coordinates: Vec::new(),
            }),
        )
    }

    /// `addLines(coordinates, indexList, isLineStrip, lineStripLengths)`.
    ///
    /// # Errors
    /// Code 3 for missing coordinates.
    pub fn add_lines(
        &mut self,
        g: GraphicsId,
        coordinates: Option<&CustomGraphicsCoordinates>,
        index_list: &[i32],
        is_line_strip: bool,
        line_strip_lengths: &[i32],
    ) -> ApiResult<GraphicsId> {
        self.check_group(g)?;
        let coordinates =
            coordinates.ok_or_else(|| ApiError::bad_call("the coordinates are missing"))?;
        self.insert(
            GraphicsParent::Group(g),
            Drawable::Lines(Lines {
                coordinates: coordinates.clone(),
                index_list: index_list.to_vec(),
                is_line_strip,
                line_strip_lengths: line_strip_lengths.to_vec(),
                weight: DEFAULT_LINE_WEIGHT,
                line_style_scale: 1.0,
                is_screen_space_line_style: true,
                line_style_pattern: LineStylePattern::Continuous,
            }),
        )
    }

    /// `addCurve(curve)`: arcs, circles, ellipses, elliptical arcs, line segments and NURBS
    /// curves.
    ///
    /// # Errors
    /// Code 3 for a missing curve or another kind.
    pub fn add_curve(&mut self, g: GraphicsId, curve: Option<&Curve3D>) -> ApiResult<GraphicsId> {
        self.check_group(g)?;
        let curve = curve.ok_or_else(|| ApiError::bad_call("the curve is missing"))?;
        if !is_accepted_curve(curve) {
            return Err(ApiError::bad_call("this kind of curve cannot be drawn"));
        }
        self.insert(
            GraphicsParent::Group(g),
            Drawable::Curve(CurveGraphics {
                curve: curve.clone(),
                weight: DEFAULT_LINE_WEIGHT,
                line_style_pattern: LineStylePattern::Continuous,
                line_style_scale: 1.0,
            }),
        )
    }

    /// Resolves a point image the way `addPointSet` does: an empty string passes as is.
    /// Otherwise an absolute path is used as given and a relative one is joined to the
    /// running folder (the current directory without one); an existing file passes as that
    /// path. A missing file still passes, as the string given, when the whole string has the
    /// URI form of [`looks_like_uri`].
    fn resolve_image(&self, image: &str) -> ApiResult<String> {
        if image.is_empty() {
            return Ok(String::new());
        }
        let p = Path::new(image);
        let resolved = match self.host.as_ref().and_then(|h| h.resources_folder()) {
            Some(folder) if !p.is_absolute() => folder.join(p),
            _ => p.to_path_buf(),
        };
        if resolved.exists() {
            return Ok(resolved.to_string_lossy().into_owned());
        }
        if looks_like_uri(image) {
            return Ok(image.to_owned());
        }
        Err(ApiError::bad_call("the point image cannot be found"))
    }

    /// `addPointSet(coordinates, indexList, pointType, pointImage)`: the image is resolved
    /// for every point type.
    ///
    /// # Errors
    /// Code 3 for missing coordinates, a missing image or an unresolvable image.
    pub fn add_point_set(
        &mut self,
        g: GraphicsId,
        coordinates: Option<&CustomGraphicsCoordinates>,
        index_list: &[i32],
        point_type: PointType,
        point_image: Option<&str>,
    ) -> ApiResult<GraphicsId> {
        self.check_group(g)?;
        let coordinates =
            coordinates.ok_or_else(|| ApiError::bad_call("the coordinates are missing"))?;
        let image = point_image.ok_or_else(|| ApiError::bad_call("the point image is missing"))?;
        let image = self.resolve_image(image)?;
        self.insert(
            GraphicsParent::Group(g),
            Drawable::PointSet(PointSet {
                coordinates: coordinates.clone(),
                index_list: index_list.to_vec(),
                point_type,
                point_image: image,
            }),
        )
    }

    /// `pointImage` (set): the file must exist; the set becomes user-defined.
    ///
    /// # Errors
    /// Code 3 for a missing image or file, or a non-point-set entity.
    pub fn set_point_image(&mut self, id: GraphicsId, image: Option<&str>) -> ApiResult<bool> {
        let image = image.ok_or_else(|| ApiError::bad_call("the point image is missing"))?;
        let resolved = self.resolve_image(image)?;
        if !Path::new(&resolved).is_file() {
            return Err(ApiError::bad_call("the point image file does not exist"));
        }
        match &mut self.node_mut(id)?.kind {
            Drawable::PointSet(p) => {
                p.point_image = resolved;
                p.point_type = PointType::UserDefined;
                Ok(true)
            }
            _ => Err(ApiError::bad_call("not a point set")),
        }
    }

    fn check_font(&self, font: &str) -> ApiResult<()> {
        if font.is_empty() || self.host.as_ref().is_some_and(|h| !h.font_exists(font)) {
            return Err(ApiError::bad_call("the font cannot be found"));
        }
        Ok(())
    }

    /// `addText(formattedText, font, size, transform)`. Without an application host the
    /// font name is not checked beyond being non-empty.
    ///
    /// # Errors
    /// Code 3 for a missing text or font, a size that is not positive, or an unknown font.
    pub fn add_text(
        &mut self,
        g: GraphicsId,
        formatted_text: Option<&str>,
        font: Option<&str>,
        size: f64,
        transform: Matrix4,
    ) -> ApiResult<GraphicsId> {
        self.check_group(g)?;
        let text = formatted_text.ok_or_else(|| ApiError::bad_call("the text is missing"))?;
        let font = font.ok_or_else(|| ApiError::bad_call("the font is missing"))?;
        let size = valid_text_size(size)?;
        self.check_font(font)?;
        self.insert(
            GraphicsParent::Group(g),
            Drawable::Text(Text {
                formatted_text: text.to_owned(),
                font: font.to_owned(),
                size,
                text_transform: transform,
                is_bold: false,
                is_italic: false,
                is_underline: false,
                is_strike_through: false,
            }),
        )
    }

    /// `CustomGraphicsText.font` (set).
    ///
    /// # Errors
    /// Code 3 for a missing or unknown font or a non-text entity.
    pub fn set_text_font(&mut self, id: GraphicsId, font: Option<&str>) -> ApiResult<bool> {
        let font = font.ok_or_else(|| ApiError::bad_call("the font is missing"))?;
        self.check_font(font)?;
        match &mut self.node_mut(id)?.kind {
            Drawable::Text(t) => {
                font.clone_into(&mut t.font);
                Ok(true)
            }
            _ => Err(ApiError::bad_call("not a text entity")),
        }
    }

    /// `CustomGraphicsText.width` / `height` (cm), measured by the application's fonts.
    ///
    /// # Errors
    /// Code 3 for a non-text entity or without an application host.
    pub fn text_extents(&self, id: GraphicsId) -> ApiResult<(f64, f64)> {
        let Drawable::Text(t) = &self.node(id)?.kind else {
            return Err(ApiError::bad_call("not a text entity"));
        };
        let h = self
            .host
            .as_ref()
            .ok_or_else(|| ApiError::bad_call("the fonts are not available"))?;
        Ok(h.measure_text(&t.formatted_text, &t.font, t.size, t.is_bold, t.is_italic))
    }

    /// `addBRepBody(body)`: displays a copy of the body.
    ///
    /// # Errors
    /// Code 3 for a missing body.
    pub fn add_brep_body(
        &mut self,
        g: GraphicsId,
        body: Option<&BRepBody>,
    ) -> ApiResult<GraphicsId> {
        self.check_group(g)?;
        let body = body.ok_or_else(|| ApiError::bad_call("the body is missing"))?;
        self.insert(
            GraphicsParent::Group(g),
            Drawable::BRepBody(BodyGraphics {
                body: Box::new(body.clone()),
            }),
        )
    }

    /// `CustomGraphicsCurve.curve` (set): a curve of the same display class (circle or arc,
    /// ellipse or elliptical arc, line segment, NURBS) changes the entity in place; another
    /// class rebuilds it as a new entity at the end of the same group with the old
    /// attributes, and the old one is removed. Returns the entity that now shows the curve.
    ///
    /// # Errors
    /// Code 3 for a missing curve or a non-curve entity; code 2 when the rebuild fails for a
    /// curve kind the display cannot draw.
    pub fn set_curve(&mut self, id: GraphicsId, curve: Option<&Curve3D>) -> ApiResult<GraphicsId> {
        let curve = curve.ok_or_else(|| ApiError::bad_call("the curve is missing"))?;
        let node = self.node(id)?;
        let Drawable::Curve(old) = &node.kind else {
            return Err(ApiError::bad_call("not a curve entity"));
        };
        if curve_class(&old.curve).is_some() && curve_class(&old.curve) == curve_class(curve) {
            if let Drawable::Curve(c) = &mut self.node_mut(id)?.kind {
                c.curve = curve.clone();
            }
            return Ok(id);
        }
        if !is_accepted_curve(curve) {
            return Err(ApiError::internal("the curve could not be rebuilt"));
        }
        let parent = node.parent;
        let attrs = node.attrs.clone();
        let mut rebuilt = old.clone();
        rebuilt.curve = curve.clone();
        let new_id = self.insert(parent, Drawable::Curve(rebuilt))?;
        self.node_mut(new_id)?.attrs = attrs;
        self.delete(id)?;
        Ok(new_id)
    }

    /// `deleteMe()`: removes the entity from its parent; a group takes its children along.
    ///
    /// # Errors
    /// Code 4 for a deleted entity.
    pub fn delete(&mut self, id: GraphicsId) -> ApiResult<bool> {
        let parent = self.node(id)?.parent;
        match parent {
            GraphicsParent::Component => self.top.retain(|&c| c != id),
            GraphicsParent::Group(g) => {
                if let Some(Drawable::Group { children, .. }) =
                    self.nodes.get_mut(&g).map(|n| &mut n.kind)
                {
                    children.retain(|&c| c != id);
                }
            }
        }
        let mut stack = vec![id];
        while let Some(n) = stack.pop() {
            if let Some(node) = self.nodes.remove(&n)
                && let Drawable::Group { children, .. } = node.kind
            {
                stack.extend(children);
            }
        }
        Ok(true)
    }

    /// The entity a pick on `id` selects: the outermost ancestor group whose children are not
    /// selectable decides by its own flag; otherwise the entity's own flag decides. `None`
    /// when nothing is selected.
    ///
    /// # Errors
    /// Code 4 for a deleted entity.
    pub fn selection_target(&self, id: GraphicsId) -> ApiResult<Option<GraphicsId>> {
        let mut chain = vec![id];
        let mut cur = self.node(id)?.parent;
        while let GraphicsParent::Group(g) = cur {
            chain.push(g);
            cur = self.node(g)?.parent;
        }
        for &a in chain.iter().skip(1).rev() {
            let n = self.node(a)?;
            if let Drawable::Group {
                children_selectable: false,
                ..
            } = n.kind
            {
                return Ok(n.attrs.selectable.then_some(a));
            }
        }
        Ok(self.node(id)?.attrs.selectable.then_some(id))
    }

    /// The product of the transforms from the top-level group down to the entity.
    ///
    /// # Errors
    /// Code 4 for a deleted entity.
    pub fn world_transform(&self, id: GraphicsId) -> ApiResult<Matrix4> {
        let n = self.node(id)?;
        let own = n.attrs.transform;
        Ok(match n.parent {
            GraphicsParent::Component => own,
            GraphicsParent::Group(g) => self.world_transform(g)? * own,
        })
    }

    fn local_points(&self, node: &Node) -> ApiResult<Vec<Point3>> {
        Ok(match &node.kind {
            Drawable::Group { .. } => Vec::new(),
            Drawable::Mesh(m) => m.coordinates.points(),
            Drawable::Lines(l) => l.coordinates.points(),
            Drawable::PointSet(p) => {
                let pts = p.coordinates.points();
                p.point_indices().into_iter().map(|i| pts[i]).collect()
            }
            Drawable::Curve(c) => sample_curve(&c.curve),
            Drawable::Text(t) => {
                let h = self
                    .host
                    .as_ref()
                    .ok_or_else(|| ApiError::bad_call("the fonts are not available"))?;
                let (w, ht) =
                    h.measure_text(&t.formatted_text, &t.font, t.size, t.is_bold, t.is_italic);
                [(0.0, 0.0), (w, 0.0), (0.0, -ht), (w, -ht)]
                    .into_iter()
                    .map(|(x, y)| t.text_transform.transform_point(Point3::new(x, y, 0.0)))
                    .collect()
            }
            Drawable::BRepBody(b) => {
                let bb = b.body.bounding_box();
                if bb.is_empty() {
                    Vec::new()
                } else {
                    box_corners(&bb).to_vec()
                }
            }
        })
    }

    /// `boundingBox`: world-axis aligned, in cm. The extent of the entity's own geometry is
    /// taken first and its eight corners are then carried through the transform; a view
    /// placement or view scale does not change it. A group bounds its children. Empty
    /// geometry gives a zero box at the origin.
    ///
    /// # Errors
    /// Code 4 for a deleted entity; code 3 for text without an application host.
    pub fn bounding_box(&self, id: GraphicsId) -> ApiResult<BoundingBox3> {
        Ok(self
            .geometry_box(id)?
            .unwrap_or_else(|| BoundingBox3::new(Point3::ORIGIN, Point3::ORIGIN)))
    }

    fn geometry_box(&self, id: GraphicsId) -> ApiResult<Option<BoundingBox3>> {
        let node = self.node(id)?;
        if let Drawable::Group { children, .. } = &node.kind {
            let mut acc: Option<BoundingBox3> = None;
            for c in children {
                if let Ok(Some(b)) = self.geometry_box(*c) {
                    acc = Some(acc.map_or(b, |mut a| {
                        a.combine(&b);
                        a
                    }));
                }
            }
            return Ok(acc);
        }
        let Some(local) = BoundingBox3::from_points(&self.local_points(node)?) else {
            return Ok(None);
        };
        let world = self.world_transform(id)?;
        let corners: Vec<Point3> = box_corners(&local)
            .into_iter()
            .map(|p| world.transform_point(p))
            .collect();
        Ok(BoundingBox3::from_points(&corners))
    }
}

fn box_corners(b: &BoundingBox3) -> [Point3; 8] {
    let (lo, hi) = (b.min, b.max);
    std::array::from_fn(|i| {
        Point3::new(
            if i & 1 == 0 { lo.x } else { hi.x },
            if i & 2 == 0 { lo.y } else { hi.y },
            if i & 4 == 0 { lo.z } else { hi.z },
        )
    })
}

fn sample_curve(c: &Curve3D) -> Vec<Point3> {
    let Some((a, b)) = c.parameter_extents() else {
        return Vec::new();
    };
    (0..=CURVE_BOX_SAMPLES)
        .filter_map(|i| {
            let t = a + (b - a) * (i as f64 / CURVE_BOX_SAMPLES as f64);
            c.point_at(t).ok()
        })
        .collect()
}

#[cfg(test)]
mod tests;

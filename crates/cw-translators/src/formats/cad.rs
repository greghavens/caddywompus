//! A format-neutral drawing database: what the DXF and DWG writers serialise.
//!
//! The database holds the few header values the translators set, the layer table, block
//! definitions and the model-space entities. Coordinates are in drawing units (already
//! scaled from the model's centimetres). Planar entities (circles, arcs, lightweight
//! polylines) are stored in their object coordinate system (OCS) as both formats record
//! them: the plane's normal is the extrusion direction, and positions are expressed in
//! the frame the arbitrary-axis rule builds from that normal ([`ocs_axes`]).

use cw_math::{Point3, Vector3};

/// The DXF/DWG release a database is written as.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CadVersion {
    /// AutoCAD 2007 (`AC1021`, release code 0x1b).
    R2007,
    /// AutoCAD 2010 (`AC1024`, release code 0x1d).
    R2010,
    /// AutoCAD 2013 (`AC1027`, release code 0x1f).
    R2013,
    /// AutoCAD 2018 (`AC1032`, release code 0x21).
    R2018,
}

impl CadVersion {
    /// The `$ACADVER` string.
    #[must_use]
    pub fn acadver(self) -> &'static str {
        match self {
            Self::R2007 => "AC1021",
            Self::R2010 => "AC1024",
            Self::R2013 => "AC1027",
            Self::R2018 => "AC1032",
        }
    }

    /// The release code (`0x1b`, `0x1d`, `0x1f`, `0x21`).
    #[must_use]
    pub fn code(self) -> u8 {
        match self {
            Self::R2007 => 0x1b,
            Self::R2010 => 0x1d,
            Self::R2013 => 0x1f,
            Self::R2018 => 0x21,
        }
    }

    /// The release of a DWG export-version option: 1, 2 and 3 select 2007, 2010 and 2013;
    /// 0 and anything else 2018.
    #[must_use]
    pub fn from_export_version(v: i32) -> Self {
        match v {
            1 => Self::R2007,
            2 => Self::R2010,
            3 => Self::R2013,
            _ => Self::R2018,
        }
    }
}

/// An entity's colour.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum CadColor {
    /// The layer's colour.
    #[default]
    ByLayer,
    /// The block reference's colour.
    ByBlock,
    /// A colour index 1–255.
    Index(i16),
    /// A true colour.
    Rgb([u8; 3]),
}

/// A layer table record.
#[derive(Clone, Debug, PartialEq)]
pub struct CadLayer {
    /// The name.
    pub name: String,
    /// The colour index (1–255).
    pub color: i16,
    /// An optional true colour.
    pub true_color: Option<[u8; 3]>,
    /// The linetype name (`Continuous` unless set).
    pub linetype: String,
    /// The line weight in hundredths of a millimetre, or −3 for the default.
    pub line_weight: i16,
    /// Shown (an off layer records its colour negated).
    pub on: bool,
    /// Frozen.
    pub frozen: bool,
    /// Plotted.
    pub plot: bool,
}

impl CadLayer {
    /// A layer with the defaults: colour 7, Continuous, default weight, on, thawed,
    /// plotted.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            color: 7,
            true_color: None,
            linetype: "Continuous".into(),
            line_weight: -3,
            on: true,
            frozen: false,
            plot: true,
        }
    }
}

/// One vertex of a lightweight polyline: the OCS position and the bulge of the segment
/// that leaves it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LwVertex {
    /// X in the OCS.
    pub x: f64,
    /// Y in the OCS.
    pub y: f64,
    /// The tangent of a quarter of the segment's included angle (positive anticlockwise
    /// about the normal; 0 for a straight segment).
    pub bulge: f64,
}

/// A face of a polyface mesh: 1-based vertex indices, three or four of them (a fourth of
/// 0 marks a triangle).
pub type PolyfaceFace = [u32; 4];

/// The fit data a spline keeps: the points it was fitted through (or, for a spline given by
/// control points, the points at its distinct knots) and how they were fitted.
#[derive(Clone, Debug, PartialEq)]
pub struct SplineFit {
    /// The fit points.
    pub points: Vec<Point3>,
    /// The start tangent (zero when none is kept).
    pub start_tangent: Vector3,
    /// The end tangent (zero when none is kept).
    pub end_tangent: Vector3,
    /// The fit tolerance.
    pub tolerance: f64,
    /// How the fit points are parameterized: 0 chord length, 1 square root of the chord
    /// length, 2 uniform, 15 custom.
    pub parameterization: i32,
}

/// The geometry of an entity.
#[derive(Clone, Debug, PartialEq)]
pub enum CadKind {
    /// A line (WCS).
    Line {
        /// The start.
        start: Point3,
        /// The end.
        end: Point3,
    },
    /// A circle.
    Circle {
        /// The centre in the OCS.
        center: Point3,
        /// The radius.
        radius: f64,
        /// The plane's unit normal.
        normal: Vector3,
    },
    /// An arc running anticlockwise about its normal from the start to the end angle.
    Arc {
        /// The centre in the OCS.
        center: Point3,
        /// The radius.
        radius: f64,
        /// The start angle (radians, from the OCS X axis).
        start_angle: f64,
        /// The end angle (radians).
        end_angle: f64,
        /// The plane's unit normal.
        normal: Vector3,
    },
    /// An ellipse or elliptical arc (WCS).
    Ellipse {
        /// The centre.
        center: Point3,
        /// The end of the major axis relative to the centre.
        major_axis: Vector3,
        /// The plane's unit normal.
        normal: Vector3,
        /// Minor over major radius (0 < ratio ≤ 1).
        ratio: f64,
        /// The start parameter (0 for a whole ellipse).
        start: f64,
        /// The end parameter (2π for a whole ellipse).
        end: f64,
    },
    /// A NURBS curve (WCS).
    Spline {
        /// The degree.
        degree: u32,
        /// The knots: control points + degree + 1 of them, or, for a periodic curve, kept
        /// in the compact form the CAD geometry library keeps one in, one more than its
        /// control points (which wrap round).
        knots: Vec<f64>,
        /// The control points.
        control_points: Vec<Point3>,
        /// For a rational curve read from a file, its control points multiplied by their
        /// weights as the curve keeps them (dividing them by the weights gives
        /// `control_points`); empty otherwise, when they are those products.
        weighted_points: Vec<Point3>,
        /// The weights (empty for a non-rational curve).
        weights: Vec<f64>,
        /// Rational: a weight with each control point (a rational curve read from a file
        /// may have no control points, and so no weights).
        rational: bool,
        /// The tolerance two knots are one value within.
        knot_tolerance: f64,
        /// Closed.
        closed: bool,
        /// Periodic: the curve's own stored flag.
        periodic: bool,
        /// Closed with the same first derivative at both ends: such a spline reports itself
        /// periodic where a file has no separate stored flag for it (DXF, and DWG before
        /// release 2013).
        ends_match: bool,
        /// The fit data the curve keeps, if any.
        fit: Option<SplineFit>,
        /// The control hull shown: kept through DWG files (the flag word from release
        /// 2013, extended data before it) and written to DXF, which reads it as off.
        control_hull: bool,
    },
    /// A lightweight polyline in one plane.
    LwPolyline {
        /// The vertices.
        vertices: Vec<LwVertex>,
        /// The plane's height along the normal.
        elevation: f64,
        /// The plane's unit normal.
        normal: Vector3,
        /// Closed (the last vertex's bulge leads back to the first).
        closed: bool,
    },
    /// A 3D polyline (WCS).
    Polyline3d {
        /// The vertices.
        points: Vec<Point3>,
        /// Closed.
        closed: bool,
    },
    /// A polyface mesh (WCS).
    PolyfaceMesh {
        /// The vertices.
        vertices: Vec<Point3>,
        /// The faces.
        faces: Vec<PolyfaceFace>,
    },
    /// A point (WCS).
    Point(Point3),
    /// A block reference.
    Insert {
        /// The index of the block in [`CadDatabase::blocks`].
        block: usize,
        /// The insertion point in the OCS.
        position: Point3,
        /// The scale factors.
        scale: [f64; 3],
        /// The rotation about the normal (radians).
        rotation: f64,
        /// The unit normal.
        normal: Vector3,
    },
    /// A single-line text in the XY plane.
    Text {
        /// The insertion point (the left end of the baseline).
        position: Point3,
        /// The cap height.
        height: f64,
        /// The rotation about Z (radians).
        rotation: f64,
        /// The characters.
        text: String,
        /// The horizontal alignment: 0 left, 1 centre, 2 right.
        halign: i16,
        /// The alignment point (used when the alignment is not left).
        align: Point3,
    },
    /// A filled quadrilateral (a solid) in the XY plane; the corners are in the entity's
    /// Z order (the third and fourth corners are swapped against the outline order), and a
    /// triangle repeats its third corner.
    Solid {
        /// The four corners.
        corners: [Point3; 4],
    },
    /// A raster image placed on a parallelogram.
    Image {
        /// The index of the definition in [`CadDatabase::images`].
        definition: usize,
        /// The lower-left corner of the image.
        origin: Point3,
        /// One pixel's step along the image's width.
        u: Vector3,
        /// One pixel's step along the image's height.
        v: Vector3,
    },
}

/// A linetype definition: its name, description and dash pattern (positive lengths
/// are dashes, negative ones gaps, 0 a dot), in drawing units.
#[derive(Clone, Debug, PartialEq)]
pub struct CadLinetype {
    /// The name.
    pub name: String,
    /// The description.
    pub description: String,
    /// The pattern.
    pub pattern: Vec<f64>,
}

/// The definition of a raster image an image entity shows: the file it references by
/// name, and its size in pixels.
#[derive(Clone, Debug, PartialEq)]
pub struct CadImageDef {
    /// The file name (or path) the drawing references.
    pub file_name: String,
    /// The width and height in pixels.
    pub size: [f64; 2],
    /// Whether the image's transparent pixels are shown as transparent (display flag 8).
    pub transparent: bool,
}

/// A paper-space layout: a sheet with its name, its paper size (in drawing units) and the
/// entities drawn on it.
#[derive(Clone, Debug, PartialEq)]
pub struct CadLayout {
    /// The name (the layout's tab).
    pub name: String,
    /// The paper's width and height.
    pub paper: [f64; 2],
    /// The entities on the sheet.
    pub entities: Vec<CadEntity>,
}

/// An entity on a layer.
#[derive(Clone, Debug, PartialEq)]
pub struct CadEntity {
    /// The index of the layer in [`CadDatabase::layers`].
    pub layer: usize,
    /// The colour.
    pub color: CadColor,
    /// Invisible.
    pub invisible: bool,
    /// The linetype name, `None` for the layer's.
    pub linetype: Option<String>,
    /// The line weight in hundredths of a millimetre, `None` for the layer's.
    pub line_weight: Option<i16>,
    /// The entity's linetype scale (1 unless set).
    pub linetype_scale: f64,
    /// The geometry.
    pub kind: CadKind,
}

impl CadEntity {
    /// A visible entity in the layer's colour.
    #[must_use]
    pub fn new(layer: usize, kind: CadKind) -> Self {
        Self {
            layer,
            color: CadColor::ByLayer,
            invisible: false,
            linetype: None,
            line_weight: None,
            linetype_scale: 1.0,
            kind,
        }
    }
}

/// A block definition.
#[derive(Clone, Debug, PartialEq)]
pub struct CadBlock {
    /// The name.
    pub name: String,
    /// The base point.
    pub base: Point3,
    /// The entities.
    pub entities: Vec<CadEntity>,
}

/// A drawing database.
#[derive(Clone, Debug, PartialEq)]
pub struct CadDatabase {
    /// `$INSUNITS`.
    pub insunits: i16,
    /// `$SURFU`.
    pub surfu: i16,
    /// `$SURFV`.
    pub surfv: i16,
    /// `$MEASUREMENT`: 0 imperial, 1 metric.
    pub measurement: i16,
    /// The layers; the first is always `0`.
    pub layers: Vec<CadLayer>,
    /// The block definitions (model and paper space are implicit).
    pub blocks: Vec<CadBlock>,
    /// The raster image definitions the image entities refer to.
    pub images: Vec<CadImageDef>,
    /// The definitions of linetypes beyond the three every drawing has; a linetype a
    /// layer or entity names without a definition is written with an empty pattern.
    pub linetypes: Vec<CadLinetype>,
    /// `$LTSCALE`.
    pub ltscale: f64,
    /// The font file of the text styles (a shape font name or a TrueType file).
    pub text_font: String,
    /// The model-space entities.
    pub entities: Vec<CadEntity>,
    /// The paper-space layouts in tab order. None: the drawing has the one empty layout
    /// `Layout1` and opens in model space; otherwise it opens on the active layout.
    pub layouts: Vec<CadLayout>,
    /// The index of the active layout in [`CadDatabase::layouts`] (the one held by the
    /// paper-space block).
    pub active_layout: usize,
}

impl Default for CadDatabase {
    fn default() -> Self {
        Self::new()
    }
}

impl CadDatabase {
    /// An empty database as a fresh drawing has it: layer `0`, no units, surface
    /// densities 6, imperial measurement.
    #[must_use]
    pub fn new() -> Self {
        Self {
            insunits: 0,
            surfu: 6,
            surfv: 6,
            measurement: 0,
            layers: vec![CadLayer::new("0")],
            blocks: Vec::new(),
            images: Vec::new(),
            linetypes: Vec::new(),
            ltscale: 1.0,
            text_font: "txt".into(),
            entities: Vec::new(),
            layouts: Vec::new(),
            active_layout: 0,
        }
    }

    /// The index of a layer by name (layer names compare without regard to case), added
    /// with the defaults when missing.
    pub fn layer(&mut self, name: &str) -> usize {
        if let Some(i) = self.find_layer(name) {
            return i;
        }
        self.layers.push(CadLayer::new(name));
        self.layers.len() - 1
    }

    /// The index of a layer by name, compared without regard to case.
    #[must_use]
    pub fn find_layer(&self, name: &str) -> Option<usize> {
        self.layers
            .iter()
            .position(|l| l.name.eq_ignore_ascii_case(name))
    }

    /// The linetype names the entities and layers use, beyond the three every drawing has
    /// (`ByBlock`, `ByLayer`, `Continuous`).
    #[must_use]
    pub fn extra_linetypes(&self) -> Vec<String> {
        let mut out: Vec<String> = Vec::new();
        let names = self
            .layers
            .iter()
            .map(|l| &l.linetype)
            .chain(self.linetypes.iter().map(|l| &l.name))
            .chain(self.all_entities().filter_map(|e| e.linetype.as_ref()));
        for n in names {
            let builtin = ["ByBlock", "ByLayer", "Continuous"]
                .iter()
                .any(|b| b.eq_ignore_ascii_case(n));
            if !builtin && !out.iter().any(|o| o.eq_ignore_ascii_case(n)) {
                out.push(n.clone());
            }
        }
        out
    }

    /// Every entity: model space, then each block, then each layout, in order.
    pub fn all_entities(&self) -> impl Iterator<Item = &CadEntity> {
        self.entities
            .iter()
            .chain(self.blocks.iter().flat_map(|b| &b.entities))
            .chain(self.layouts.iter().flat_map(|l| &l.entities))
    }

    /// Whether any entity is a raster image.
    #[must_use]
    pub fn has_images(&self) -> bool {
        self.all_entities()
            .any(|e| matches!(e.kind, CadKind::Image { .. }))
    }

    /// The image entities, in [`CadDatabase::all_entities`] order.
    pub fn image_entities(&self) -> impl Iterator<Item = &CadEntity> {
        self.all_entities()
            .filter(|e| matches!(e.kind, CadKind::Image { .. }))
    }

    /// The names of the image definitions in the image dictionary, in
    /// [`CadDatabase::images`] order (see [`cw_drawing::image::image_dictionary_keys`]).
    #[must_use]
    pub fn image_names(&self) -> Vec<String> {
        let files: Vec<&str> = self.images.iter().map(|d| d.file_name.as_str()).collect();
        cw_drawing::image::image_dictionary_keys(&files)
    }

    /// The definition of a linetype by name (compared without regard to case).
    #[must_use]
    pub fn linetype_def(&self, name: &str) -> Option<&CadLinetype> {
        self.linetypes
            .iter()
            .find(|l| l.name.eq_ignore_ascii_case(name))
    }
}

/// The OCS axes of a plane normal by the arbitrary-axis rule: when the normal is within
/// 1/64 of the Z axis in both X and Y, the OCS X axis is Wy × N, otherwise Wz × N;
/// Y = N × X. Returns (X, Y, N), all unit length.
#[must_use]
pub fn ocs_axes(normal: Vector3) -> (Vector3, Vector3, Vector3) {
    let n = normal.normalized();
    let ax = if n.x.abs() < 1.0 / 64.0 && n.y.abs() < 1.0 / 64.0 {
        Vector3::new(0.0, 1.0, 0.0).cross(n)
    } else {
        Vector3::new(0.0, 0.0, 1.0).cross(n)
    }
    .normalized();
    let ay = n.cross(ax).normalized();
    (ax, ay, n)
}

/// A world point in the OCS of a normal.
#[must_use]
pub fn to_ocs(p: Point3, normal: Vector3) -> Point3 {
    let (ax, ay, n) = ocs_axes(normal);
    let v = Vector3::new(p.x, p.y, p.z);
    Point3::new(v.dot(ax), v.dot(ay), v.dot(n))
}

/// An OCS point back in the world.
#[must_use]
pub fn from_ocs(p: Point3, normal: Vector3) -> Point3 {
    let (ax, ay, n) = ocs_axes(normal);
    let v = ax * p.x + ay * p.y + n * p.z;
    Point3::new(v.x, v.y, v.z)
}

// ---------------------------------------------------------------------------------------
// The classes of the objects without a fixed type number, shared by the DXF and DWG
// writers.

/// A class a drawing declares: its DXF name, C++ class name, application name, proxy
/// capability flags, whether its objects are entities, and the release and maintenance
/// number in which its record last changed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CadClass {
    /// The DXF record name.
    pub dxf: &'static str,
    /// The C++ class name.
    pub cpp: &'static str,
    /// The application that defines the class.
    pub app: &'static str,
    /// What a proxy of the class may do.
    pub proxy_flags: i16,
    /// Whether the class makes entities.
    pub entity: bool,
    /// The binary release code in which the class's record last changed.
    pub dwg_version: u32,
    /// The maintenance number of that release.
    pub maint_version: u32,
}

const fn object_class(
    dxf: &'static str,
    cpp: &'static str,
    proxy_flags: i16,
    (dwg_version, maint_version): (u32, u32),
) -> CadClass {
    CadClass {
        dxf,
        cpp,
        app: "ObjectDBX Classes",
        proxy_flags,
        entity: false,
        dwg_version,
        maint_version,
    }
}

/// The classes the writers declare, in the order the DWG writer numbers them from 500.
pub const DRAWING_CLASSES: [CadClass; 11] = [
    object_class(
        "ACDBDICTIONARYWDFLT",
        "AcDbDictionaryWithDefault",
        0,
        (22, 42),
    ),
    object_class("ACDBPLACEHOLDER", "AcDbPlaceHolder", 0, (22, 42)),
    object_class("LAYOUT", "AcDbLayout", 0, (22, 42)),
    object_class("MATERIAL", "AcDbMaterial", 1153, (23, 14)),
    object_class("VISUALSTYLE", "AcDbVisualStyle", 4095, (26, 0)),
    object_class("SCALE", "AcDbScale", 1153, (27, 1)),
    object_class("TABLESTYLE", "AcDbTableStyle", 4095, (25, 20)),
    CadClass {
        dxf: "MLEADERSTYLE",
        cpp: "AcDbMLeaderStyle",
        app: "ACDB_MLEADERSTYLE_CLASS",
        proxy_flags: 4095,
        entity: false,
        dwg_version: 33,
        maint_version: 421,
    },
    object_class("DICTIONARYVAR", "AcDbDictionaryVar", 0, (20, 0)),
    object_class(
        "ACDBDETAILVIEWSTYLE",
        "AcDbDetailViewStyle",
        1025,
        (33, 421),
    ),
    object_class(
        "ACDBSECTIONVIEWSTYLE",
        "AcDbSectionViewStyle",
        1025,
        (27, 50),
    ),
];

const fn image_class(dxf: &'static str, cpp: &'static str, proxy_flags: i16) -> CadClass {
    CadClass {
        dxf,
        cpp,
        app: "ISM",
        proxy_flags,
        entity: false,
        dwg_version: 0,
        maint_version: 0,
    }
}

/// The raster-image classes, declared after [`DRAWING_CLASSES`] by a drawing that has
/// images (the DWG writer numbers them on from the last drawing class).
pub const IMAGE_CLASSES: [CadClass; 4] = [
    CadClass {
        entity: true,
        ..image_class("IMAGE", "AcDbRasterImage", 127)
    },
    image_class("IMAGEDEF", "AcDbRasterImageDef", 0),
    image_class("IMAGEDEF_REACTOR", "AcDbRasterImageDefReactor", 1),
    image_class("RASTERVARIABLES", "AcDbRasterVariables", 0),
];

/// The classes a database declares: [`DRAWING_CLASSES`], then [`IMAGE_CLASSES`] when it
/// has images.
#[must_use]
pub fn classes_of(db: &CadDatabase) -> Vec<CadClass> {
    let mut out = DRAWING_CLASSES.to_vec();
    if db.has_images() {
        out.extend_from_slice(&IMAGE_CLASSES);
    }
    out
}

// ---------------------------------------------------------------------------------------
// The style objects of a new drawing, shared by the DXF and DWG writers.

/// The materials every drawing has.
pub const DEFAULT_MATERIALS: [&str; 3] = ["ByBlock", "ByLayer", "Global"];

/// The properties of a default material: ambient colour from the object, a white
/// diffuse colour, specular gloss 0.5, opaque, refraction index 1, and every map a file
/// map without a file at blend 1 with planar projection, tiling and no transform.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MaterialDef {
    /// The ambient colour's factor (its colour comes from the object).
    pub ambient_factor: f64,
    /// The diffuse colour as a colour value (method 0xc2 and RGB).
    pub diffuse_color: u32,
    /// The diffuse colour's factor.
    pub diffuse_factor: f64,
    /// The specular colour's factor (its colour comes from the object).
    pub specular_factor: f64,
    /// The specular gloss.
    pub gloss: f64,
    /// The opacity (1 opaque).
    pub opacity: f64,
    /// The refraction index.
    pub refraction_index: f64,
    /// Each map's blend factor.
    pub map_blend: f64,
    /// The channels in use (diffuse, specular, reflection, opacity, bump, refraction).
    pub channel_flags: u32,
}

/// The values of the default materials.
pub const DEFAULT_MATERIAL: MaterialDef = MaterialDef {
    ambient_factor: 1.0,
    diffuse_color: 0xc2ff_ffff,
    diffuse_factor: 1.0,
    specular_factor: 1.0,
    gloss: 0.5,
    opacity: 1.0,
    refraction_index: 1.0,
    map_blend: 1.0,
    channel_flags: 63,
};

/// An annotation scale: paper units to drawing units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScaleDef {
    /// The name shown to the user.
    pub name: &'static str,
    /// Paper units.
    pub paper_units: f64,
    /// Drawing units.
    pub drawing_units: f64,
    /// Whether the scale is the unit scale.
    pub unit_scale: bool,
}

/// The scale list of a new imperial drawing (measurement 0), in list order.
pub const IMPERIAL_SCALES: &[ScaleDef] = &[
    ScaleDef {
        name: "1:1",
        paper_units: 1.0,
        drawing_units: 1.0,
        unit_scale: true,
    },
    ScaleDef {
        name: "1/128\" = 1'-0\"",
        paper_units: 0.0078125,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1/64\" = 1'-0\"",
        paper_units: 0.015625,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1/32\" = 1'-0\"",
        paper_units: 0.03125,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1/16\" = 1'-0\"",
        paper_units: 0.0625,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "3/32\" = 1'-0\"",
        paper_units: 0.09375,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1/8\" = 1'-0\"",
        paper_units: 0.125,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "3/16\" = 1'-0\"",
        paper_units: 0.1875,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1/4\" = 1'-0\"",
        paper_units: 0.25,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "3/8\" = 1'-0\"",
        paper_units: 0.375,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1/2\" = 1'-0\"",
        paper_units: 0.5,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "3/4\" = 1'-0\"",
        paper_units: 0.75,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1\" = 1'-0\"",
        paper_units: 1.0,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1-1/2\" = 1'-0\"",
        paper_units: 1.5,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "3\" = 1'-0\"",
        paper_units: 3.0,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "6\" = 1'-0\"",
        paper_units: 6.0,
        drawing_units: 12.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1'-0\" = 1'-0\"",
        paper_units: 12.0,
        drawing_units: 12.0,
        unit_scale: false,
    },
];

/// The scale list of a new metric drawing (measurement 1), in list order.
pub const METRIC_SCALES: &[ScaleDef] = &[
    ScaleDef {
        name: "1:1",
        paper_units: 1.0,
        drawing_units: 1.0,
        unit_scale: true,
    },
    ScaleDef {
        name: "1:2",
        paper_units: 1.0,
        drawing_units: 2.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1:4",
        paper_units: 1.0,
        drawing_units: 4.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1:5",
        paper_units: 1.0,
        drawing_units: 5.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1:8",
        paper_units: 1.0,
        drawing_units: 8.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1:10",
        paper_units: 1.0,
        drawing_units: 10.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1:16",
        paper_units: 1.0,
        drawing_units: 16.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1:20",
        paper_units: 1.0,
        drawing_units: 20.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1:30",
        paper_units: 1.0,
        drawing_units: 30.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1:40",
        paper_units: 1.0,
        drawing_units: 40.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1:50",
        paper_units: 1.0,
        drawing_units: 50.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "1:100",
        paper_units: 1.0,
        drawing_units: 100.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "2:1",
        paper_units: 2.0,
        drawing_units: 1.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "4:1",
        paper_units: 4.0,
        drawing_units: 1.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "8:1",
        paper_units: 8.0,
        drawing_units: 1.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "10:1",
        paper_units: 10.0,
        drawing_units: 1.0,
        unit_scale: false,
    },
    ScaleDef {
        name: "100:1",
        paper_units: 100.0,
        drawing_units: 1.0,
        unit_scale: false,
    },
];

/// The scale list of a new drawing: it follows the drawing's measurement.
#[must_use]
pub fn default_scales(metric: bool) -> &'static [ScaleDef] {
    if metric {
        METRIC_SCALES
    } else {
        IMPERIAL_SCALES
    }
}

/// The number of drawing variables a new drawing keeps.
pub const DEFAULT_VARIABLE_COUNT: usize = 5;

/// The drawing variables kept in the variables dictionary of a drawing with the given
/// measurement: the current annotation scale, multileader style, table style, detail view
/// style and section view style.
#[must_use]
pub fn default_variables(metric: bool) -> [(&'static str, &'static str); DEFAULT_VARIABLE_COUNT] {
    let view = super::view_styles::view_style_name(metric);
    [
        ("CANNOSCALE", "1:1"),
        ("CMLEADERSTYLE", "Standard"),
        ("CTABLESTYLE", "Standard"),
        ("CVIEWDETAILSTYLE", view),
        ("CVIEWSECTIONSTYLE", view),
    ]
}

/// The values of a multileader style.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MLeaderStyleDef {
    /// The name (also its description).
    pub name: &'static str,
    /// Content type: 2 multiline text.
    pub content_type: i16,
    /// Draw order of the multileader: 1 leader first.
    pub mleader_order: i16,
    /// Draw order of the leader: 0 head first.
    pub leader_order: i16,
    /// The most points a leader takes.
    pub max_points: i32,
    /// Leader type: 1 straight lines.
    pub leader_type: i16,
    /// Leader line weight (−2 ByBlock).
    pub line_weight: i32,
    /// Landing on.
    pub landing: bool,
    /// Landing gap.
    pub landing_gap: f64,
    /// Dog-leg on.
    pub dogleg: bool,
    /// Landing distance.
    pub landing_distance: f64,
    /// Arrow head size.
    pub arrow_size: f64,
    /// Text attachment on the left and right: 1 middle of the top line.
    pub attachment: i16,
    /// Text angle type: 1 horizontal.
    pub text_angle_type: i16,
    /// Text height.
    pub text_height: f64,
    /// Alignment space.
    pub align_space: f64,
    /// Overall scale.
    pub scale: f64,
    /// Break gap size.
    pub break_size: f64,
    /// Top and bottom attachment for vertical attachment: 9 centre.
    pub vertical_attachment: i16,
}

/// The multileader style of a new drawing.
pub const STANDARD_MLEADER_STYLE: MLeaderStyleDef = MLeaderStyleDef {
    name: "Standard",
    content_type: 2,
    mleader_order: 1,
    leader_order: 0,
    max_points: 2,
    leader_type: 1,
    line_weight: -2,
    landing: true,
    landing_gap: 2.0,
    dogleg: true,
    landing_distance: 8.0,
    arrow_size: 4.0,
    attachment: 1,
    text_angle_type: 1,
    text_height: 4.0,
    align_space: 4.0,
    scale: 1.0,
    break_size: 3.75,
    vertical_attachment: 9,
};

/// The values of a table style.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TableStyleDef {
    /// The name.
    pub name: &'static str,
    /// Horizontal cell margin.
    pub horizontal_margin: f64,
    /// Vertical cell margin.
    pub vertical_margin: f64,
    /// Text height of the data rows.
    pub data_height: f64,
    /// Text height of the title row.
    pub title_height: f64,
    /// Cell alignment of the data rows (2 top centre).
    pub data_alignment: i16,
    /// Cell alignment of the title and header rows (5 middle centre).
    pub label_alignment: i16,
}

/// The table style of a new drawing, metric or imperial.
#[must_use]
pub fn standard_table_style(metric: bool) -> TableStyleDef {
    if metric {
        TableStyleDef {
            name: "Standard",
            horizontal_margin: 1.5,
            vertical_margin: 1.5,
            data_height: 4.5,
            title_height: 6.0,
            data_alignment: 2,
            label_alignment: 5,
        }
    } else {
        TableStyleDef {
            name: "Standard",
            horizontal_margin: 0.06,
            vertical_margin: 0.06,
            data_height: 0.18,
            title_height: 0.25,
            data_alignment: 2,
            label_alignment: 5,
        }
    }
}

pub use super::visual_styles::{DEFAULT_VISUAL_STYLES, StyleColor, StyleValue, VisualStyleDef};

/// A sheet-like database for the writers' tests: texts (left, centred and right, one
/// rotated), solids, two images of one definition and one of another, a patterned
/// linetype and entities with their own linetype, line weight and linetype scale.
#[cfg(test)]
#[must_use]
pub(crate) fn drawing_sample() -> CadDatabase {
    let mut db = CadDatabase::new();
    db.ltscale = 2.0;
    db.linetypes.push(CadLinetype {
        name: "HIDDEN2".into(),
        description: "Hidden (.5x) __ __ __".into(),
        pattern: vec![3.175, -1.5875],
    });
    let mut hidden = CadLayer::new("Hidden");
    hidden.linetype = "HIDDEN2".into();
    hidden.line_weight = 25;
    db.layers.push(hidden);
    db.images = vec![
        CadImageDef {
            file_name: "logo.png".into(),
            size: [4.0, 2.0],
            transparent: false,
        },
        CadImageDef {
            file_name: "photos/logo.jpg".into(),
            size: [640.0, 480.0],
            transparent: false,
        },
    ];
    let p = Point3::new;
    let mut line = CadEntity::new(
        1,
        CadKind::Line {
            start: p(0.0, 0.0, 0.0),
            end: p(100.0, 0.0, 0.0),
        },
    );
    line.linetype = Some("HIDDEN2".into());
    line.line_weight = Some(35);
    line.linetype_scale = 0.5;
    line.color = CadColor::Rgb([0, 0, 0]);
    let mut continuous = CadEntity::new(
        1,
        CadKind::Line {
            start: p(0.0, 10.0, 0.0),
            end: p(100.0, 10.0, 0.0),
        },
    );
    continuous.linetype = Some("Continuous".into());
    let text = |s: &str, halign: i16, rotation: f64| {
        CadEntity::new(
            0,
            CadKind::Text {
                position: p(10.0, 20.0, 0.0),
                height: 3.5,
                rotation,
                text: s.into(),
                halign,
                align: p(10.0, 20.0, 0.0),
            },
        )
    };
    let image = |definition: usize, x: f64| {
        CadEntity::new(
            0,
            CadKind::Image {
                definition,
                origin: p(x, 50.0, 0.0),
                u: Vector3::new(0.25, 0.0, 0.0),
                v: Vector3::new(0.0, 0.25, 0.0),
            },
        )
    };
    db.entities = vec![
        line,
        continuous,
        text("Left", 0, 0.0),
        text("Centred Ø 10", 1, 0.0),
        text("Right, turned", 2, std::f64::consts::FRAC_PI_2),
        CadEntity::new(
            0,
            CadKind::Solid {
                corners: [
                    p(0.0, 0.0, 0.0),
                    p(5.0, 0.0, 0.0),
                    p(0.0, 5.0, 0.0),
                    p(5.0, 5.0, 0.0),
                ],
            },
        ),
        CadEntity::new(
            0,
            CadKind::Solid {
                corners: [
                    p(0.0, 0.0, 0.0),
                    p(5.0, 0.0, 0.0),
                    p(0.0, 5.0, 0.0),
                    p(0.0, 5.0, 0.0),
                ],
            },
        ),
        image(0, 0.0),
        image(0, 10.0),
        image(1, 20.0),
    ];
    db
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-12
    }

    #[test]
    fn arbitrary_axis_rule() {
        // Along +Z the OCS is the world frame.
        let (x, y, n) = ocs_axes(Vector3::new(0.0, 0.0, 1.0));
        assert_eq!(
            (x, y, n),
            (
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0)
            )
        );
        // Along −Z, X flips.
        let (x, y, _) = ocs_axes(Vector3::new(0.0, 0.0, -1.0));
        assert!((x - Vector3::new(-1.0, 0.0, 0.0)).length() < 1e-15);
        assert!((y - Vector3::new(0.0, 1.0, 0.0)).length() < 1e-15);
        // Along +X: X = Wz × N = +Y.
        let (x, y, _) = ocs_axes(Vector3::new(1.0, 0.0, 0.0));
        assert!((x - Vector3::new(0.0, 1.0, 0.0)).length() < 1e-15);
        assert!((y - Vector3::new(0.0, 0.0, 1.0)).length() < 1e-15);
        let p = Point3::new(1.5, -2.0, 3.25);
        for n in [
            Vector3::new(0.3, -0.4, 0.8),
            Vector3::new(0.001, 0.002, -1.0),
        ] {
            assert!(close(from_ocs(to_ocs(p, n), n), p));
        }
    }

    #[test]
    fn database_defaults_and_layers() {
        let mut db = CadDatabase::new();
        assert_eq!(db.layers.len(), 1);
        assert_eq!(db.layer("0"), 0);
        let a = db.layer("Bend");
        assert_eq!(db.layer("BEND"), a);
        assert_eq!(db.layers[a].color, 7);
        db.layers[a].linetype = "CENTER".into();
        db.layer("x");
        assert_eq!(db.extra_linetypes(), vec!["CENTER".to_string()]);
        assert_eq!(CadVersion::from_export_version(1).acadver(), "AC1021");
        assert_eq!(CadVersion::from_export_version(0), CadVersion::R2018);
        assert_eq!(CadVersion::from_export_version(7).code(), 0x21);
    }
}

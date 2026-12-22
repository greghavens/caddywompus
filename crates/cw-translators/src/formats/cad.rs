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
        /// The knots (control points + degree + 1 of them).
        knots: Vec<f64>,
        /// The control points.
        control_points: Vec<Point3>,
        /// The weights (empty for a non-rational curve).
        weights: Vec<f64>,
        /// Closed.
        closed: bool,
        /// Periodic.
        periodic: bool,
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
    /// The model-space entities.
    pub entities: Vec<CadEntity>,
}

impl Default for CadDatabase {
    fn default() -> Self {
        Self::new()
    }
}

impl CadDatabase {
    /// An empty database as a fresh drawing has it: layer `0`, no units, surface
    /// densities 6, metric measurement.
    #[must_use]
    pub fn new() -> Self {
        Self {
            insunits: 0,
            surfu: 6,
            surfv: 6,
            measurement: 1,
            layers: vec![CadLayer::new("0")],
            blocks: Vec::new(),
            entities: Vec::new(),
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
        for l in &self.layers {
            let n = &l.linetype;
            let builtin = ["ByBlock", "ByLayer", "Continuous"]
                .iter()
                .any(|b| b.eq_ignore_ascii_case(n));
            if !builtin && !out.iter().any(|o| o.eq_ignore_ascii_case(n)) {
                out.push(n.clone());
            }
        }
        out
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

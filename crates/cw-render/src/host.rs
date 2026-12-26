//! The integration seam to the design layer and the application.
//!
//! This crate models presentation and annotation state; it does not own the design. The
//! design layer (components, occurrences, bodies, faces, construction planes, the parametric
//! timeline) refers to its objects through the opaque ids below and answers the questions
//! this crate needs through [`AssemblyView`]. The application's graphics layer answers the
//! viewport questions through [`ViewHost`]. Until the design crate implements these traits,
//! [`StaticAssembly`] is a complete in-memory implementation used by tests and tools.
//!
//! The small value types shared by every module (colours, bounding blocks, random ids) live
//! here too.

use std::collections::BTreeMap;
use std::collections::hash_map::RandomState;
use std::hash::{BuildHasher, Hasher};

use cw_math::{Matrix4, Point3, Vector3};

/// An occurrence path from the root component: the chain of occurrence ids. The empty path
/// is the root component itself.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct OccurrencePath(pub Vec<u64>);

impl OccurrencePath {
    /// The root component.
    #[must_use]
    pub const fn root() -> Self {
        Self(Vec::new())
    }

    /// Whether this is the root component.
    #[must_use]
    pub fn is_root(&self) -> bool {
        self.0.is_empty()
    }

    /// The path of a child occurrence.
    #[must_use]
    pub fn child(&self, id: u64) -> Self {
        let mut v = self.0.clone();
        v.push(id);
        Self(v)
    }

    /// The parent path, or `None` for the root.
    #[must_use]
    pub fn parent(&self) -> Option<Self> {
        if self.0.is_empty() {
            None
        } else {
            Some(Self(self.0[..self.0.len() - 1].to_vec()))
        }
    }
}

/// A reference to a design entity owned by the design layer. The ids are the design layer's
/// own; this crate only stores and compares them.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum EntityRef {
    /// A B-Rep face.
    Face(u64),
    /// A B-Rep edge.
    Edge(u64),
    /// A B-Rep vertex.
    Vertex(u64),
    /// A B-Rep body.
    Body(u64),
    /// A mesh body.
    MeshBody(u64),
    /// A construction plane.
    ConstructionPlane(u64),
    /// A sketch profile.
    Profile(u64),
    /// A sketch.
    Sketch(u64),
    /// An occurrence.
    Occurrence(OccurrencePath),
    /// A component.
    Component(u64),
}

/// An RGBA colour with 8-bit channels (`core::Color`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Color {
    /// Red, 0..255.
    pub red: u8,
    /// Green, 0..255.
    pub green: u8,
    /// Blue, 0..255.
    pub blue: u8,
    /// Opacity, 0..255.
    pub opacity: u8,
}

impl Color {
    /// Opaque white.
    pub const WHITE: Color = Color::new(255, 255, 255, 255);
    /// Opaque black.
    pub const BLACK: Color = Color::new(0, 0, 0, 255);

    /// A colour from its four channels.
    #[must_use]
    pub const fn new(red: u8, green: u8, blue: u8, opacity: u8) -> Self {
        Self {
            red,
            green,
            blue,
            opacity,
        }
    }

    /// The same colour with the alpha channel forced opaque: the members that "use only RGB"
    /// store the colour this way.
    #[must_use]
    pub const fn rgb_only(self) -> Self {
        Self::new(self.red, self.green, self.blue, 255)
    }
}

/// A floating-point RGBA colour in 0..1 (the model's colour storage).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ColorF {
    /// Red.
    pub r: f32,
    /// Green.
    pub g: f32,
    /// Blue.
    pub b: f32,
    /// Alpha.
    pub a: f32,
}

impl ColorF {
    /// A colour from its four channels.
    #[must_use]
    pub const fn new(r: f32, g: f32, b: f32, a: f32) -> Self {
        Self { r, g, b, a }
    }

    /// From an 8-bit colour, each channel divided by 255.
    #[must_use]
    pub fn from_color(c: Color) -> Self {
        Self::new(
            f32::from(c.red) / 255.0,
            f32::from(c.green) / 255.0,
            f32::from(c.blue) / 255.0,
            f32::from(c.opacity) / 255.0,
        )
    }

    /// To an 8-bit colour, each channel scaled by 255 and rounded to nearest, saturating.
    #[must_use]
    pub fn to_color(self) -> Color {
        let q = |v: f32| -> u8 {
            let s = (f64::from(v) * 255.0).round();
            if s.is_nan() {
                0
            } else {
                s.clamp(0.0, 255.0) as u8
            }
        };
        Color::new(q(self.r), q(self.g), q(self.b), q(self.a))
    }
}

/// A bounding block: a base point and three edge vectors. Axis-aligned and oriented blocks
/// have the same form.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoundingBlock {
    /// The base corner.
    pub base: Point3,
    /// The three edge vectors from the base corner.
    pub edges: [Vector3; 3],
}

impl BoundingBlock {
    /// An axis-aligned block between two corners.
    #[must_use]
    pub fn axis_aligned(min: Point3, max: Point3) -> Self {
        Self {
            base: min,
            edges: [
                Vector3::new(max.x - min.x, 0.0, 0.0),
                Vector3::new(0.0, max.y - min.y, 0.0),
                Vector3::new(0.0, 0.0, max.z - min.z),
            ],
        }
    }

    /// The centre: base point plus half the sum of the three edge vectors.
    #[must_use]
    pub fn center(&self) -> Point3 {
        let half = (self.edges[0] + self.edges[1] + self.edges[2]) * 0.5;
        self.base + half
    }

    /// The eight corners: the base point plus every 0/1 combination of the edges, in binary
    /// order of (edge 0, edge 1, edge 2).
    #[must_use]
    pub fn corners(&self) -> [Point3; 8] {
        let mut out = [self.base; 8];
        for (i, corner) in out.iter_mut().enumerate() {
            let mut p = self.base;
            for (bit, edge) in self.edges.iter().enumerate() {
                if i & (1 << bit) != 0 {
                    p += *edge;
                }
            }
            *corner = p;
        }
        out
    }

    /// The block transformed by a matrix.
    #[must_use]
    pub fn transformed(&self, m: &Matrix4) -> Self {
        Self {
            base: m.transform_point(self.base),
            edges: self.edges.map(|e| m.transform_vector(e)),
        }
    }
}

/// What the animation and arrange models need to know about the assembly. The design layer
/// implements it; [`StaticAssembly`] is the in-memory implementation.
pub trait AssemblyView {
    /// Whether a path names an existing occurrence (or the root).
    fn resolves(&self, path: &OccurrencePath) -> bool;
    /// The child occurrences of a path, in browser order.
    fn children(&self, path: &OccurrencePath) -> Vec<OccurrencePath>;
    /// The user-visible name.
    fn display_name(&self, path: &OccurrencePath) -> String;
    /// The design (pre-animation) transform of the occurrence.
    fn original_transform(&self, path: &OccurrencePath) -> Matrix4;
    /// The design (pre-animation) visibility of the occurrence.
    fn original_visibility(&self, path: &OccurrencePath) -> bool;
    /// The bounding block of the occurrence's geometry in world space, or `None` when it has
    /// no geometry.
    fn bounding_block(&self, path: &OccurrencePath) -> Option<BoundingBlock>;
    /// The design's active camera (its default camera parameters), or `None` when the design
    /// has no active camera.
    fn active_camera(&self) -> Option<crate::animation::CameraPose>;
    /// The design visibility of an annotation.
    fn original_annotation_visibility(&self, annotation: u64) -> bool;
}

/// One occurrence of a [`StaticAssembly`].
#[derive(Clone, Debug, PartialEq)]
pub struct StaticOccurrence {
    /// User-visible name.
    pub name: String,
    /// Design transform.
    pub transform: Matrix4,
    /// Design visibility.
    pub visible: bool,
    /// World-space bounding block, `None` for an occurrence without geometry.
    pub block: Option<BoundingBlock>,
}

/// An in-memory assembly: every occurrence keyed by path, children in insertion order.
#[derive(Clone, Debug, Default)]
pub struct StaticAssembly {
    occurrences: BTreeMap<OccurrencePath, StaticOccurrence>,
    order: BTreeMap<OccurrencePath, Vec<OccurrencePath>>,
    /// The active camera, `None` for a design without one.
    pub camera: Option<crate::animation::CameraPose>,
    /// Annotations that are hidden in the design (every other annotation is shown).
    pub hidden_annotations: Vec<u64>,
}

impl StaticAssembly {
    /// An assembly holding only the root component.
    #[must_use]
    pub fn new(root_name: &str) -> Self {
        let mut s = Self::default();
        s.occurrences.insert(
            OccurrencePath::root(),
            StaticOccurrence {
                name: root_name.to_owned(),
                transform: Matrix4::IDENTITY,
                visible: true,
                block: None,
            },
        );
        s
    }

    /// Adds an occurrence below `parent` and returns its path. Returns `None` when the
    /// parent does not exist or the id is taken.
    pub fn add(
        &mut self,
        parent: &OccurrencePath,
        id: u64,
        occurrence: StaticOccurrence,
    ) -> Option<OccurrencePath> {
        if !self.occurrences.contains_key(parent) {
            return None;
        }
        let path = parent.child(id);
        if self.occurrences.contains_key(&path) {
            return None;
        }
        self.occurrences.insert(path.clone(), occurrence);
        self.order
            .entry(parent.clone())
            .or_default()
            .push(path.clone());
        Some(path)
    }

    /// Mutable access to one occurrence.
    pub fn get_mut(&mut self, path: &OccurrencePath) -> Option<&mut StaticOccurrence> {
        self.occurrences.get_mut(path)
    }
}

impl AssemblyView for StaticAssembly {
    fn active_camera(&self) -> Option<crate::animation::CameraPose> {
        self.camera
    }

    fn original_annotation_visibility(&self, annotation: u64) -> bool {
        !self.hidden_annotations.contains(&annotation)
    }

    fn resolves(&self, path: &OccurrencePath) -> bool {
        self.occurrences.contains_key(path)
    }

    fn children(&self, path: &OccurrencePath) -> Vec<OccurrencePath> {
        self.order.get(path).cloned().unwrap_or_default()
    }

    fn display_name(&self, path: &OccurrencePath) -> String {
        self.occurrences
            .get(path)
            .map(|o| o.name.clone())
            .unwrap_or_default()
    }

    fn original_transform(&self, path: &OccurrencePath) -> Matrix4 {
        self.occurrences
            .get(path)
            .map_or(Matrix4::IDENTITY, |o| o.transform)
    }

    fn original_visibility(&self, path: &OccurrencePath) -> bool {
        self.occurrences.get(path).is_some_and(|o| o.visible)
    }

    fn bounding_block(&self, path: &OccurrencePath) -> Option<BoundingBlock> {
        self.occurrences.get(path).and_then(|o| o.block)
    }
}

/// What the models need from the application's user interface. A headless process (no UI)
/// is represented by `None` wherever a `&dyn ViewHost` is optional, and reproduces the
/// original's server-mode failures.
pub trait ViewHost {
    /// The active viewport's size in pixels, or `None` when there is no active viewport.
    fn viewport_size(&self) -> Option<(i32, i32)>;
}

/// A fixed viewport size, for tests and offscreen use.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FixedView {
    /// Width in pixels.
    pub width: i32,
    /// Height in pixels.
    pub height: i32,
}

impl ViewHost for FixedView {
    fn viewport_size(&self) -> Option<(i32, i32)> {
        Some((self.width, self.height))
    }
}

/// Sixteen random bytes from the process's hash-key entropy (seeded from the operating
/// system), without an extra dependency.
fn random_bytes() -> [u8; 16] {
    let mut out = [0u8; 16];
    for (i, chunk) in out.chunks_mut(8).enumerate() {
        let mut h = RandomState::new().build_hasher();
        h.write_usize(i);
        chunk.copy_from_slice(&h.finish().to_le_bytes());
    }
    out
}

/// Formats sixteen bytes as an id: lower-case hex pairs in byte order, hyphens after bytes
/// 4, 6, 8 and 10 (8-4-4-4-12), no braces.
#[must_use]
pub fn format_uuid(bytes: &[u8; 16]) -> String {
    let mut s = String::with_capacity(36);
    for (i, b) in bytes.iter().enumerate() {
        if matches!(i, 4 | 6 | 8 | 10) {
            s.push('-');
        }
        s.push_str(&format!("{b:02x}"));
    }
    s
}

/// A fresh random (version 4) UUID in the spelling of [`format_uuid`].
#[must_use]
pub fn random_uuid() -> String {
    let mut b = random_bytes();
    b[6] = (b[6] & 0x0f) | 0x40;
    b[8] = (b[8] & 0x3f) | 0x80;
    format_uuid(&b)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uuid_spelling() {
        let bytes: [u8; 16] = core::array::from_fn(|i| (i as u8) * 17);
        assert_eq!(format_uuid(&bytes), "00112233-4455-6677-8899-aabbccddeeff");
        let a = random_uuid();
        let b = random_uuid();
        assert_eq!(a.len(), 36);
        assert_ne!(a, b);
        assert!(a.chars().all(|c| c == '-' || c.is_ascii_hexdigit()));
        assert!(!a.chars().any(|c| c.is_ascii_uppercase()));
        assert_eq!(&a[14..15], "4");
    }

    #[test]
    fn block_center_and_corners() {
        let b = BoundingBlock::axis_aligned(Point3::new(0.0, 0.0, 0.0), Point3::new(2.0, 4.0, 6.0));
        assert_eq!(b.center(), Point3::new(1.0, 2.0, 3.0));
        let c = b.corners();
        assert_eq!(c[0], Point3::new(0.0, 0.0, 0.0));
        assert_eq!(c[7], Point3::new(2.0, 4.0, 6.0));
        assert_eq!(c[5], Point3::new(2.0, 0.0, 6.0));
    }

    #[test]
    fn static_assembly_tree() {
        let mut a = StaticAssembly::new("root");
        let occ = StaticOccurrence {
            name: "A:1".into(),
            transform: Matrix4::IDENTITY,
            visible: true,
            block: None,
        };
        let p = a.add(&OccurrencePath::root(), 1, occ.clone()).unwrap();
        assert!(a.add(&OccurrencePath::root(), 1, occ.clone()).is_none());
        let q = a.add(&p, 7, occ).unwrap();
        assert_eq!(q.0, vec![1, 7]);
        assert_eq!(q.parent(), Some(p.clone()));
        assert_eq!(a.children(&OccurrencePath::root()), vec![p]);
        assert!(a.resolves(&q));
        assert!(!a.resolves(&OccurrencePath(vec![9])));
    }

    #[test]
    fn color_conversions() {
        let c = Color::new(178, 178, 178, 10);
        assert_eq!(c.rgb_only().opacity, 255);
        assert_eq!(ColorF::from_color(c).to_color(), c);
    }
}

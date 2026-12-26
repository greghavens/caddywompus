//! USD output (translators-and-derivatives.md §6.5, ui-commands-file-io.md §10.6): the
//! suffix dispatch, the export path checks, a USDA stage writer and the USDZ packager.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use cw_math::Matrix4;

use super::mesh::{MeshCollector, MeshItem};
use crate::atf::materialx::{self, Address, Channel, Surface};
use crate::atf::model::{AtfData, AtfMesh, NodeId, RenderStyle, Universe};
use crate::atf::processor::{ConsumeContext, Consumer, ConsumptionReturn, EventManager};
use crate::error::{FileErrorCode, Result, TranslatorError};
use crate::options::UsdConsumerOptions;
use crate::units::AtfUnit;

/// Posted when the target path has a forbidden character or a missing parent folder.
pub const NON_ALNUM_PATH_MESSAGE: &str = "NonAlnumStringForExportUsdError";
/// Posted when the USD runtime folder fails the same check.
pub const NON_ALNUM_INSTALL_PATH_MESSAGE: &str = "NonAlnumStringInstallPathForExportUsdError";
/// Posted for any later export failure.
pub const USD_EXPORT_ERROR: &str = "CollectComponentsForExportUsdError";

/// The reporter number of the unknown-suffix file error.
pub const UNKNOWN_SUFFIX_REPORTER: u32 = 3;

/// The output format selected by the target suffix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UsdFormat {
    /// `.usdz` (0): a package.
    Usdz = 0,
    /// `.usda` (1): text.
    Usda = 1,
    /// `.usdc` (2): crate (binary).
    Usdc = 2,
    /// `.usd` (3).
    Usd = 3,
}

/// The suffix dispatch: the lower-cased suffix selects the format; anything else is
/// file error 9.
///
/// # Errors
/// An unknown suffix.
pub fn format_for(path: &Path) -> Result<UsdFormat> {
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_lowercase())
        .unwrap_or_default();
    match ext.as_str() {
        "usdz" => Ok(UsdFormat::Usdz),
        "usda" => Ok(UsdFormat::Usda),
        "usdc" => Ok(UsdFormat::Usdc),
        "usd" => Ok(UsdFormat::Usd),
        _ => Err(TranslatorError::file(
            FileErrorCode::UnsupportedSuffix,
            format!(
                "unsupported USD suffix (reporter {UNKNOWN_SUFFIX_REPORTER}): {}",
                path.display()
            ),
        )),
    }
}

/// The nine bytes the file-name check rejects.
pub const FORBIDDEN: [char; 9] = ['<', '>', ':', '"', '/', '\\', '|', '?', '*'];

/// `hasFileNameValidAsciiChars`: false for an empty input; otherwise the final path
/// component (after the last `/` or `\`) must not contain a forbidden character; an
/// empty final component passes.
#[must_use]
pub fn has_file_name_valid_ascii_chars(path: &str) -> bool {
    if path.is_empty() {
        return false;
    }
    let last = path.rsplit(['/', '\\']).next().unwrap_or("");
    !last.chars().any(|c| FORBIDDEN.contains(&c))
}

/// `isValidPathName`: a parent folder that does not exist fails; then the file-name
/// check of the whole path.
#[must_use]
pub fn is_valid_path_name(path: &Path) -> bool {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
        && !parent.is_dir()
    {
        return false;
    }
    has_file_name_valid_ascii_chars(&path.to_string_lossy())
}

/// A valid USD prim name from `name`: letters, digits and `_`, not starting with a
/// digit; empty names become `_`.
#[must_use]
pub fn prim_name(name: &str) -> String {
    let mut s: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if s.is_empty() || s.starts_with(|c: char| c.is_ascii_digit()) {
        s.insert(0, '_');
    }
    s
}

/// A USD attribute value.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// `token`.
    Token(String),
    /// `asset`.
    Asset(String),
    /// `bool`.
    Bool(bool),
    /// Signed scalar integer.
    Int(i32),
    /// Texture scale or bias.
    Float4([f32; 4]),
    /// `float`.
    Float(f32),
    /// `double`.
    Double(f64),
    /// `color3f`.
    Color3f([f32; 3]),
    /// `int[]`.
    IntArray(Vec<i32>),
    /// `float3[]`.
    Float3Array(Vec<[f32; 3]>),
    /// `point3f[]`.
    Point3fArray(Vec<[f32; 3]>),
    /// `normal3f[]`.
    Normal3fArray(Vec<[f32; 3]>),
    /// `texCoord2f[]`.
    TexCoord2fArray(Vec<[f32; 2]>),
    /// `token[]`.
    TokenArray(Vec<String>),
    /// `matrix4d`, rows in USD's row-vector convention (translation in the last row).
    Matrix4d([[f64; 4]; 4]),
}

impl Value {
    /// The USD type name of the value.
    #[must_use]
    pub const fn type_name(&self) -> &'static str {
        match self {
            Self::Token(_) => "token",
            Self::Asset(_) => "asset",
            Self::Bool(_) => "bool",
            Self::Int(_) => "int",
            Self::Float4(_) => "float4",
            Self::Float(_) => "float",
            Self::Double(_) => "double",
            Self::Color3f(_) => "color3f",
            Self::IntArray(_) => "int[]",
            Self::Float3Array(_) => "float3[]",
            Self::Point3fArray(_) => "point3f[]",
            Self::Normal3fArray(_) => "normal3f[]",
            Self::TexCoord2fArray(_) => "texCoord2f[]",
            Self::TokenArray(_) => "token[]",
            Self::Matrix4d(_) => "matrix4d",
        }
    }
}

/// An attribute: a typed value, a connection, or a bare declaration (shader outputs).
#[derive(Clone, Debug, PartialEq)]
pub struct Attribute {
    /// The property name (namespaced with `:`).
    pub name: String,
    /// The USD type name.
    pub type_name: &'static str,
    /// True for `uniform` variability.
    pub uniform: bool,
    /// The default value.
    pub value: Option<Value>,
    /// The connection source (a property path).
    pub connection: Option<String>,
    /// The `interpolation` metadata of a primvar.
    pub interpolation: Option<&'static str>,
}

impl Attribute {
    /// A varying attribute with a value.
    #[must_use]
    pub fn new(name: &str, value: Value) -> Self {
        Self {
            name: name.into(),
            type_name: value.type_name(),
            uniform: false,
            value: Some(value),
            connection: None,
            interpolation: None,
        }
    }

    /// A uniform attribute with a value.
    #[must_use]
    pub fn uniform(name: &str, value: Value) -> Self {
        Self {
            uniform: true,
            ..Self::new(name, value)
        }
    }

    /// A declaration without a value (a shader output).
    #[must_use]
    pub fn declared(name: &str, type_name: &'static str) -> Self {
        Self {
            name: name.into(),
            type_name,
            uniform: false,
            value: None,
            connection: None,
            interpolation: None,
        }
    }

    /// A connection to `source`.
    #[must_use]
    pub fn connected(name: &str, type_name: &'static str, source: String) -> Self {
        Self {
            connection: Some(source),
            ..Self::declared(name, type_name)
        }
    }
}

/// The specifier of a prim.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Specifier {
    /// `def`.
    Def,
    /// `class`.
    Class,
}

/// A prim with its properties and children.
#[derive(Clone, Debug, PartialEq)]
pub struct Prim {
    /// The specifier.
    pub specifier: Specifier,
    /// The schema type (`Xform`, `Mesh`, ...).
    pub type_name: &'static str,
    /// The prim name.
    pub name: String,
    /// The `kind` metadata.
    pub kind: Option<&'static str>,
    /// Prepended API schemas.
    pub api_schemas: Vec<&'static str>,
    /// Prepended internal references (prim paths).
    pub references: Vec<String>,
    /// Attributes, in order.
    pub attributes: Vec<Attribute>,
    /// Relationships (name, target path), in order.
    pub relationships: Vec<(String, String)>,
    /// Child prims, in order.
    pub children: Vec<Prim>,
}

impl Prim {
    /// A `def` prim of `type_name` with nothing in it.
    #[must_use]
    pub fn def(type_name: &'static str, name: impl Into<String>) -> Self {
        Self {
            specifier: Specifier::Def,
            type_name,
            name: name.into(),
            kind: None,
            api_schemas: Vec::new(),
            references: Vec::new(),
            attributes: Vec::new(),
            relationships: Vec::new(),
            children: Vec::new(),
        }
    }
}

/// One USD layer: the stage metadata and the root prims.
#[derive(Clone, Debug, PartialEq)]
pub struct Layer {
    /// `defaultPrim`.
    pub default_prim: String,
    /// `metersPerUnit`.
    pub meters_per_unit: f64,
    /// `upAxis`: `Y` or `Z`, or not stated.
    pub up_axis: Option<&'static str>,
    /// The root prims.
    pub prims: Vec<Prim>,
}

/// Hands out names unique within one namespace: the first use keeps the name, repeats get
/// `_1`, `_2`, ...
#[derive(Debug, Default)]
struct Names(Vec<String>);

impl Names {
    fn take(&mut self, base: &str) -> String {
        let mut name = base.to_string();
        let mut n = 0;
        while self.0.contains(&name) {
            n += 1;
            name = format!("{base}_{n}");
        }
        self.0.push(name.clone());
        name
    }
}

/// The stage up axis from the universe's viewing data: `Y` when its up vector's Y
/// component is 1, else `Z` when its Z component is 1 (each within 1e-13), and no up axis
/// at all for any other up vector. With no viewing data or no up vector in it, `Z`.
#[must_use]
pub fn up_axis(u: &Universe) -> Option<&'static str> {
    const ZERO_TOLERANCE: f64 = 1e-13;
    let Some(up) = u.viewing.and_then(|v| v.up) else {
        return Some("Z");
    };
    if (up.y - 1.0).abs() <= ZERO_TOLERANCE {
        Some("Y")
    } else if (up.z - 1.0).abs() <= ZERO_TOLERANCE {
        Some("Z")
    } else {
        None
    }
}

fn f3(p: [f64; 3]) -> [f32; 3] {
    p.map(|c| c as f32)
}

/// The `Mesh` prim of `mesh`, its points scaled by `scale`.
fn mesh_prim(name: String, specifier: Specifier, mesh: &AtfMesh, scale: f64) -> Prim {
    let mut p = Prim::def("Mesh", name);
    p.specifier = specifier;
    let pts: Vec<[f32; 3]> = mesh
        .positions
        .iter()
        .map(|q| f3([q.x * scale, q.y * scale, q.z * scale]))
        .collect();
    let mut lo = [f32::MAX; 3];
    let mut hi = [f32::MIN; 3];
    for q in &pts {
        for k in 0..3 {
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
        }
    }
    p.attributes
        .push(Attribute::uniform("doubleSided", Value::Bool(true)));
    p.attributes
        .push(Attribute::new("extent", Value::Float3Array(vec![lo, hi])));
    p.attributes.push(Attribute::new(
        "faceVertexCounts",
        Value::IntArray(vec![3; mesh.triangles.len()]),
    ));
    p.attributes.push(Attribute::new(
        "faceVertexIndices",
        Value::IntArray(
            mesh.triangles
                .iter()
                .flat_map(|t| t.iter().map(|&i| i as i32))
                .collect(),
        ),
    ));
    if !mesh.normals.is_empty() && mesh.normals.len() == mesh.positions.len() {
        let mut a = Attribute::new(
            "normals",
            Value::Normal3fArray(mesh.normals.iter().map(|n| f3([n.x, n.y, n.z])).collect()),
        );
        a.interpolation = Some("vertex");
        p.attributes.push(a);
    }
    p.attributes.push(Attribute::uniform(
        "orientation",
        Value::Token("rightHanded".into()),
    ));
    p.attributes
        .push(Attribute::new("points", Value::Point3fArray(pts)));
    if !mesh.uvs.is_empty() && mesh.uvs.len() == mesh.positions.len() {
        let mut a = Attribute::new(
            "primvars:st",
            Value::TexCoord2fArray(
                mesh.uvs
                    .iter()
                    .map(|t| [t[0] as f32, t[1] as f32])
                    .collect(),
            ),
        );
        a.interpolation = Some("vertex");
        p.attributes.push(a);
    }
    p.attributes.push(Attribute::uniform(
        "subdivisionScheme",
        Value::Token("none".into()),
    ));
    p
}

/// The material of one render style: a `UsdPreviewSurface` shader named `Main` (index of
/// refraction 1.5, clear-coat roughness 0.1, the diffuse colour, the opacity when the
/// colour is not opaque) and, for a textured style, a `UsdUVTexture` reading `st`.
fn material_prim(name: &str, path: &str, surface: &Surface) -> Prim {
    let mut m = Prim::def("Material", name);
    m.attributes.push(Attribute::connected(
        "outputs:surface",
        "token",
        format!("{path}/Main.outputs:surface"),
    ));
    let mut sh = Prim::def("Shader", "Main");
    sh.attributes.push(Attribute::uniform(
        "info:id",
        Value::Token("UsdPreviewSurface".into()),
    ));
    sh.attributes.push(Attribute::new(
        "inputs:clearcoatRoughness",
        Value::Float(0.1),
    ));
    sh.attributes
        .push(Attribute::new("inputs:ior", Value::Float(1.5)));
    if let Some(gloss) = surface.glossiness {
        sh.attributes
            .push(Attribute::new("inputs:roughness", Value::Float(1. - gloss)));
    }
    let specular = surface.specular != 0. || surface.textures.contains_key(&Channel::Specular);
    if specular {
        sh.attributes
            .push(Attribute::new("inputs:useSpecularWorkflow", Value::Int(1)));
    }
    let opacity = surface.opacity.iter().sum::<f32>() / 3. * (1. - surface.transmission);
    let mut textures = Vec::new();
    for (channel, node, input, constant) in [
        (
            Channel::Diffuse,
            "DiffuseTexture",
            "inputs:diffuseColor",
            Some(Value::Color3f(surface.diffuse)),
        ),
        (
            Channel::Emission,
            "EmissionTexture",
            "inputs:emissiveColor",
            (surface.emission != [0.; 3]).then_some(Value::Color3f(surface.emission)),
        ),
        (
            Channel::Specular,
            "SpecularTexture",
            "inputs:specularColor",
            specular.then_some(Value::Color3f(
                surface.specular_color.map(|c| c * surface.specular),
            )),
        ),
        (
            Channel::Opacity,
            "OpacityTexture",
            "inputs:opacity",
            (opacity < 1.).then_some(Value::Float(opacity)),
        ),
        (Channel::Normal, "NormalTexture", "inputs:normal", None),
    ] {
        let Some(tex) = surface.textures.get(&channel) else {
            if let Some(v) = constant {
                sh.attributes.push(Attribute::new(input, v));
            }
            continue;
        };
        let (ty, output, output_ty) = match channel {
            Channel::Normal => ("normal3f", "rgb", "float3"),
            Channel::Opacity => ("float", "r", "float"),
            _ => ("color3f", "rgb", "float3"),
        };
        sh.attributes.push(Attribute::connected(
            input,
            ty,
            format!("{path}/{node}.outputs:{output}"),
        ));
        let mut t = Prim::def("Shader", node);
        t.attributes.push(Attribute::uniform(
            "info:id",
            Value::Token("UsdUVTexture".into()),
        ));
        t.attributes.push(Attribute::new(
            "inputs:file",
            Value::Asset(texture_member(&tex.file)),
        ));
        t.attributes.push(Attribute::connected(
            "inputs:st",
            "float2",
            format!("{path}/PrimvarReader.outputs:result"),
        ));
        if channel == Channel::Normal {
            t.attributes.push(Attribute::new(
                "inputs:sourceColorSpace",
                Value::Token("raw".into()),
            ));
            t.attributes.push(Attribute::new(
                "inputs:scale",
                Value::Float4([2., 2., 2., 1.]),
            ));
            t.attributes.push(Attribute::new(
                "inputs:bias",
                Value::Float4([-1., -1., -1., 0.]),
            ));
        }
        for (name, mode) in [("inputs:wrapS", tex.u), ("inputs:wrapT", tex.v)] {
            let token = match mode {
                Address::Periodic => "repeat",
                Address::Mirror => "mirror",
                Address::Clamp => "clamp",
            };
            t.attributes
                .push(Attribute::new(name, Value::Token(token.into())));
        }
        t.attributes.push(Attribute::declared(
            if channel == Channel::Opacity {
                "outputs:r"
            } else {
                "outputs:rgb"
            },
            output_ty,
        ));
        textures.push(t);
    }
    sh.attributes
        .push(Attribute::declared("outputs:surface", "token"));
    m.children.push(sh);
    if !textures.is_empty() {
        m.children.extend(textures);
        let mut rd = Prim::def("Shader", "PrimvarReader");
        rd.attributes.push(Attribute::uniform(
            "info:id",
            Value::Token("UsdPrimvarReader_float2".into()),
        ));
        rd.attributes
            .push(Attribute::new("inputs:varname", Value::Token("st".into())));
        rd.attributes
            .push(Attribute::declared("outputs:result", "float2"));
        m.children.push(rd);
    }
    m
}

/// The package-relative path a texture file is stored under.
#[must_use]
pub fn texture_member(file: &str) -> String {
    let name = file.rsplit(['/', '\\']).next().unwrap_or(file);
    format!("textures/{name}")
}

/// The render style of an item, when it has one.
fn item_style<'a>(u: &'a Universe, it: &MeshItem) -> Option<(&'a str, &'a RenderStyle)> {
    let id = it.style?;
    match &u.node(id).data {
        AtfData::RenderStyle(r) => Some((u.node(id).name.as_str(), r)),
        _ => None,
    }
}

fn usd_matrix(m: &Matrix4, scale: f64) -> [[f64; 4]; 4] {
    // Column-vector cells to USD's row-vector layout, translation scaled to the unit.
    let mut out = [[0.0; 4]; 4];
    for (r, row) in out.iter_mut().enumerate() {
        for (c, cell) in row.iter_mut().enumerate() {
            *cell = m.m[c][r];
        }
    }
    for cell in &mut out[3][..3] {
        *cell *= scale;
    }
    out
}

/// The stage of a run. The root `Xform` is named after the file stem and is the default
/// prim; `metersPerUnit` follows `unit` and the points are written in it; the up axis
/// comes from the view data.
///
/// A source whose root is a single part gets an `Xform` of kind `component` for the part
/// with its meshes in it. Anything else is flattened: one `MeshInstance` `Xform` per body
/// under the root, carrying the body's world placement and referencing a top-level
/// prototype `MeshPrimDef` (an abstract `Xform`) whose `Mesh` child, named after the body,
/// holds the mesh in the body's own coordinates.
///
/// Materials live under the root, named after the render style (unique with `_n`), or
/// `RGBMaterial_R_G_B_A` for an unnamed style.
#[must_use]
pub fn build_stage(u: &Universe, items: &[MeshItem], stem: &str, unit: AtfUnit) -> Layer {
    stage(u, items, stem, unit, |_, _, _| {})
}
fn stage(
    u: &Universe,
    items: &[MeshItem],
    stem: &str,
    unit: AtfUnit,
    mut prepare: impl FnMut(NodeId, &RenderStyle, &mut Surface),
) -> Layer {
    let scale = super::mesh::cm_to(unit);
    let root_name = prim_name(stem);
    let mut root = Prim::def("Xform", root_name.clone());
    let mut root_names = Names::default();
    let mut top_names = Names::default();
    top_names.take(&root_name);
    // One material per distinct style node.
    let mut materials: Vec<(NodeId, String)> = Vec::new();
    let mut material_prims = Vec::new();
    for it in items {
        let Some((sname, style)) = item_style(u, it) else {
            continue;
        };
        let id = it.style.unwrap_or_default();
        if materials.iter().any(|(s, _)| *s == id) {
            continue;
        }
        let base = if sname.is_empty() {
            let c = style.color;
            format!("RGBMaterial_{}_{}_{}_{}", c.r, c.g, c.b, c.a)
        } else {
            prim_name(sname)
        };
        let name = root_names.take(&base);
        let path = format!("/{root_name}/{name}");
        let mut surface = u
            .node(id)
            .extension(materialx::TYPE_ID)
            .and_then(|e| Surface::read(&e.data).ok())
            .unwrap_or_else(|| Surface::from(style));
        prepare(id, style, &mut surface);
        material_prims.push(material_prim(&name, &path, &surface));
        materials.push((id, path));
    }
    let binding = |p: &mut Prim, it: &MeshItem| {
        if let Some((_, path)) = materials.iter().find(|(s, _)| Some(*s) == it.style) {
            p.api_schemas.push("MaterialBindingAPI");
            p.relationships
                .push(("material:binding".into(), path.clone()));
        }
    };
    let mut top = Vec::new();
    let root_node = u.node(u.root());
    if matches!(root_node.data, AtfData::Part { .. }) {
        let mut part = Prim::def("Xform", root_names.take(&prim_name(&root_node.name)));
        part.kind = Some("component");
        let mut names = Names::default();
        for it in items {
            let mut m = mesh_prim(
                names.take(&prim_name(&it.name)),
                Specifier::Def,
                &it.mesh,
                scale,
            );
            binding(&mut m, it);
            part.children.push(m);
        }
        root.children.push(part);
    } else {
        for it in items {
            let local = super::invert(&it.world)
                .map_or_else(|| it.mesh.clone(), |inv| it.mesh.transformed(&inv));
            let proto_name = top_names.take("MeshPrimDef");
            let mut proto = Prim::def("Xform", proto_name.clone());
            proto.specifier = Specifier::Class;
            let mut m = mesh_prim(prim_name(&it.name), Specifier::Def, &local, scale);
            binding(&mut m, it);
            proto.children.push(m);
            top.push(proto);
            let proto = proto_name;
            let mut inst = Prim::def("Xform", root_names.take("MeshInstance"));
            inst.references.push(format!("/{proto}"));
            inst.attributes.push(Attribute::new(
                "xformOp:transform",
                Value::Matrix4d(usd_matrix(&it.world, scale)),
            ));
            inst.attributes.push(Attribute::uniform(
                "xformOpOrder",
                Value::TokenArray(vec!["xformOp:transform".into()]),
            ));
            root.children.push(inst);
        }
    }
    root.children.extend(material_prims);
    let mut prims = vec![root];
    prims.extend(top);
    Layer {
        default_prim: root_name,
        meters_per_unit: unit.meters_per_unit(),
        up_axis: up_axis(u),
        prims,
    }
}

fn usda_string(s: &str) -> String {
    let mut o = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            _ => o.push(c),
        }
    }
    o.push('"');
    o
}

fn tuple<T: std::fmt::Display>(v: &[T]) -> String {
    let parts: Vec<String> = v.iter().map(ToString::to_string).collect();
    format!("({})", parts.join(", "))
}

fn usda_value(v: &Value) -> String {
    let list = |items: Vec<String>| format!("[{}]", items.join(", "));
    match v {
        Value::Token(t) => usda_string(t),
        Value::Asset(a) => format!("@{a}@"),
        Value::Bool(b) => b.to_string(),
        Value::Int(i) => i.to_string(),
        Value::Float4(v) => tuple(v),
        Value::Float(f) => f.to_string(),
        Value::Double(d) => d.to_string(),
        Value::Color3f(c) => tuple(c),
        Value::IntArray(a) => list(a.iter().map(ToString::to_string).collect()),
        Value::Float3Array(a) | Value::Point3fArray(a) | Value::Normal3fArray(a) => {
            list(a.iter().map(|p| tuple(p)).collect())
        }
        Value::TexCoord2fArray(a) => list(a.iter().map(|p| tuple(p)).collect()),
        Value::TokenArray(a) => list(a.iter().map(|t| usda_string(t)).collect()),
        Value::Matrix4d(m) => tuple(&m.iter().map(|r| tuple(r)).collect::<Vec<_>>()),
    }
}

fn write_prim(s: &mut String, p: &Prim, depth: usize, parent: &str) {
    let ind = "    ".repeat(depth);
    let spec = match p.specifier {
        Specifier::Def => "def",
        Specifier::Class => "class",
    };
    let _ = write!(s, "{ind}{spec} {} \"{}\"", p.type_name, p.name);
    let mut meta = Vec::new();
    if let Some(k) = p.kind {
        meta.push(format!("kind = \"{k}\""));
    }
    if !p.api_schemas.is_empty() {
        let l: Vec<String> = p.api_schemas.iter().map(|a| format!("\"{a}\"")).collect();
        meta.push(format!("prepend apiSchemas = [{}]", l.join(", ")));
    }
    if !p.references.is_empty() {
        let l: Vec<String> = p.references.iter().map(|r| format!("<{r}>")).collect();
        meta.push(format!("prepend references = [{}]", l.join(", ")));
    }
    if meta.is_empty() {
        s.push('\n');
    } else {
        let _ = write!(s, "\n{ind}(\n");
        for m in meta {
            let _ = writeln!(s, "{ind}    {m}");
        }
        let _ = writeln!(s, "{ind})");
    }
    let _ = writeln!(s, "{ind}{{");
    let path = format!("{parent}/{}", p.name);
    for a in &p.attributes {
        let var = if a.uniform { "uniform " } else { "" };
        let _ = write!(s, "{ind}    {var}{} {}", a.type_name, a.name);
        if let Some(c) = &a.connection {
            let _ = write!(s, ".connect = <{c}>");
        } else if let Some(v) = &a.value {
            let _ = write!(s, " = {}", usda_value(v));
        }
        if let Some(i) = a.interpolation {
            let _ = write!(s, " (\n{ind}        interpolation = \"{i}\"\n{ind}    )");
        }
        s.push('\n');
    }
    for (name, target) in &p.relationships {
        let _ = writeln!(s, "{ind}    rel {name} = <{target}>");
    }
    for c in &p.children {
        s.push('\n');
        write_prim(s, c, depth + 1, &path);
    }
    let _ = writeln!(s, "{ind}}}");
}

/// The layer as USDA text.
#[must_use]
pub fn write_usda(layer: &Layer) -> String {
    let mut s = String::from("#usda 1.0\n(\n");
    let _ = writeln!(s, "    defaultPrim = {}", usda_string(&layer.default_prim));
    let _ = writeln!(s, "    metersPerUnit = {}", layer.meters_per_unit);
    if let Some(axis) = layer.up_axis {
        let _ = writeln!(s, "    upAxis = \"{axis}\"");
    }
    s.push_str(")\n");
    for p in &layer.prims {
        s.push('\n');
        write_prim(&mut s, p, 0, "");
    }
    s
}

/// A USDZ package: stored (uncompressed) ZIP members whose data starts on a 64-byte
/// boundary (the local header's extra field pads it), the root layer first.
#[must_use]
pub fn package_usdz(members: &[(&str, &[u8])]) -> Vec<u8> {
    let mut out: Vec<u8> = Vec::new();
    let mut central: Vec<u8> = Vec::new();
    for (name, data) in members {
        let offset = out.len() as u32;
        let crc = crc32fast::hash(data);
        let header_len = 30 + name.len();
        let mut pad = (64 - (out.len() + header_len + 4) % 64) % 64;
        // An extra-field record needs at least its 4-byte header.
        let extra_len = 4 + pad;
        if extra_len > u16::MAX as usize {
            pad = 0;
        }
        let le16 = |v: u16| v.to_le_bytes();
        let le32 = |v: u32| v.to_le_bytes();
        out.extend_from_slice(&le32(0x0403_4b50));
        out.extend_from_slice(&le16(10));
        out.extend_from_slice(&le16(0));
        out.extend_from_slice(&le16(0)); // stored
        out.extend_from_slice(&le16(0));
        out.extend_from_slice(&le16(0x21)); // 1980-01-01
        out.extend_from_slice(&le32(crc));
        out.extend_from_slice(&le32(data.len() as u32));
        out.extend_from_slice(&le32(data.len() as u32));
        out.extend_from_slice(&le16(name.len() as u16));
        out.extend_from_slice(&le16((4 + pad) as u16));
        out.extend_from_slice(name.as_bytes());
        // A private padding record (id 0x1986).
        out.extend_from_slice(&le16(0x1986));
        out.extend_from_slice(&le16(pad as u16));
        out.extend(std::iter::repeat_n(0u8, pad));
        out.extend_from_slice(data);
        central.extend_from_slice(&le32(0x0201_4b50));
        central.extend_from_slice(&le16(20));
        central.extend_from_slice(&le16(10));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0x21));
        central.extend_from_slice(&le32(crc));
        central.extend_from_slice(&le32(data.len() as u32));
        central.extend_from_slice(&le32(data.len() as u32));
        central.extend_from_slice(&le16(name.len() as u16));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le16(0));
        central.extend_from_slice(&le32(0));
        central.extend_from_slice(&le32(offset));
        central.extend_from_slice(name.as_bytes());
    }
    let cd_offset = out.len() as u32;
    let n = members.len() as u16;
    out.extend_from_slice(&central);
    out.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    out.extend_from_slice(&[0, 0, 0, 0]);
    out.extend_from_slice(&n.to_le_bytes());
    out.extend_from_slice(&n.to_le_bytes());
    out.extend_from_slice(&(central.len() as u32).to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&[0, 0]);
    out
}

/// `ATF::USDConsumer`: collects the bodies as meshes and writes the stage in the format
/// the suffix selects.
#[derive(Debug)]
pub struct UsdConsumer {
    path: PathBuf,
    options: UsdConsumerOptions,
    collector: MeshCollector,
}

impl UsdConsumer {
    /// A consumer writing to `path`.
    ///
    /// # Errors
    /// An unknown suffix (file error 9).
    pub fn new(path: impl Into<PathBuf>, options: UsdConsumerOptions) -> Result<Self> {
        let path = path.into();
        format_for(&path)?;
        let settings = options.tessellation;
        Ok(Self {
            path,
            options,
            collector: MeshCollector::new(settings),
        })
    }

    fn unit(&self, u: &Universe) -> AtfUnit {
        self.options
            .unit_scale
            .output_unit(u.file.length_unit)
            .or(u.file.length_unit)
            .unwrap_or(AtfUnit::Centimeter)
    }
}

/// Reuse identical sources and make member names unique before writing the shader paths.
#[derive(Default)]
struct PackageTextures {
    sources: std::collections::BTreeMap<(String, bool), String>,
    files: Vec<(String, Vec<u8>)>,
}

fn bake_normal(bytes: &[u8]) -> Result<Vec<u8>> {
    use super::raster::{Raster, decode, encode_png};
    use cw_materials::mtlx::bake::{FloatImage, normal_from_height};
    let raster = decode(bytes)?;
    let height = FloatImage {
        width: raster.width,
        height: raster.height,
        channels: 1,
        data: raster
            .rgba
            .chunks_exact(4)
            .map(|p| f32::from(p[0]) / 255.)
            .collect(),
    };
    let normal = normal_from_height(&height, 0., [1.; 2], [1.; 2]);
    let mut rgba = Vec::with_capacity(raster.rgba.len());
    for rgb in normal.data.chunks_exact(3) {
        rgba.extend(rgb.iter().map(|v| (v.clamp(0., 1.) * 255.).round() as u8));
        rgba.push(255);
    }
    Ok(encode_png(&Raster { rgba, ..raster }))
}
impl PackageTextures {
    fn prepare(
        &mut self,
        surface: &mut Surface,
        allowed: impl Fn(&str) -> bool,
        events: &mut EventManager,
    ) {
        for (channel, mut tex) in std::mem::take(&mut surface.textures) {
            let bump = channel == Channel::Bump;
            let source = (tex.file.clone(), bump);
            if !allowed(&tex.file) {
                events.warning(format!("undeclared texture {}", tex.file));
                continue;
            }
            if let Some(name) = self.sources.get(&source) {
                tex.file.clone_from(name);
            } else {
                let data = match std::fs::read(&tex.file) {
                    Ok(data) => data,
                    Err(e) => {
                        events.warning(format!("texture {} could not be read: {e}", tex.file));
                        continue;
                    }
                };
                let mut member = texture_member(&tex.file);
                let data = if bump {
                    member.push_str("_normal.png");
                    match bake_normal(&data) {
                        Ok(bytes) => bytes,
                        Err(e) => {
                            events.warning(format!("bump texture {}: {e}", tex.file));
                            continue;
                        }
                    }
                } else {
                    data
                };
                let base = member.clone();
                let mut n = 1;
                while self.files.iter().any(|(k, _)| k == &member) {
                    member = format!("textures/{n}_{}", &base["textures/".len()..]);
                    n += 1;
                }
                self.files.push((member.clone(), data));
                self.sources.insert(source, member.clone());
                tex.file = member;
            }
            surface
                .textures
                .insert(if bump { Channel::Normal } else { channel }, tex);
        }
    }
}

impl Consumer for UsdConsumer {
    fn supported_extensions(&self) -> crate::atf::ExtensionIdSet {
        [materialx::TYPE_ID].into_iter().collect()
    }

    fn begin_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
        self.collector.items.clear();
        Ok(())
    }

    fn consume(
        &mut self,
        u: &Universe,
        ctx: &ConsumeContext,
        events: &mut EventManager,
    ) -> ConsumptionReturn {
        self.collector.consume(u, ctx, events);
        ConsumptionReturn::Release
    }

    fn end_process(&mut self, u: &Universe, events: &mut EventManager) -> Result<()> {
        let items = std::mem::take(&mut self.collector.items);
        let stem = self
            .path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_else(|| "model".into());
        let format = format_for(&self.path)?;
        let mut textures = PackageTextures::default();
        let layer = stage(u, &items, &stem, self.unit(u), |id, style, surface| {
            if format == UsdFormat::Usdz {
                let extension = u.node(id).extension(materialx::TYPE_ID);
                textures.prepare(
                    surface,
                    |file| {
                        style.texture.as_deref() == Some(file)
                            || extension
                                .is_some_and(|e| e.file_references.iter().any(|r| r == file))
                    },
                    events,
                );
            }
        });
        let bytes = match format {
            UsdFormat::Usdz => {
                let root = format!("{stem}.usdc");
                let mut members = vec![(root, super::usdc::write_usdc(&layer))];
                members.extend(textures.files);
                let refs: Vec<(&str, &[u8])> = members
                    .iter()
                    .map(|(n, d)| (n.as_str(), d.as_slice()))
                    .collect();
                package_usdz(&refs)
            }
            UsdFormat::Usda => write_usda(&layer).into_bytes(),
            UsdFormat::Usdc | UsdFormat::Usd => super::usdc::write_usdc(&layer),
        };
        std::fs::write(&self.path, bytes).map_err(|e| {
            TranslatorError::io(&self.path, &e, true).with_message_id(USD_EXPORT_ERROR)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atf::filter::ProcessorOptions;
    use crate::atf::model::{AtfNode, Camera, Rgba};
    use crate::atf::processor::{HostProductInfo, Producer, TranslationProcessor};
    use cw_math::{Point3, Vector3};

    /// The up axis follows the viewing data's up vector only: a view node's camera does
    /// not set it, an up vector that is neither +Y nor +Z states none, and no viewing
    /// data gives `Z`.
    #[test]
    fn up_axis_from_viewing_data() {
        let mut u = Universe::new("a", Some(AtfUnit::Centimeter), false);
        assert_eq!(up_axis(&u), Some("Z"));
        let with = |x: f64, y: f64, z: f64| crate::atf::model::ViewingData {
            up: Some(Vector3::new(x, y, z)),
            ..Default::default()
        };
        u.viewing = Some(crate::atf::model::ViewingData::default());
        assert_eq!(up_axis(&u), Some("Z"));
        u.viewing = Some(with(0.0, 1.0, 0.0));
        assert_eq!(up_axis(&u), Some("Y"));
        u.viewing = Some(with(0.0, 0.0, 1.0));
        assert_eq!(up_axis(&u), Some("Z"));
        u.viewing = Some(with(0.0, 0.0, -1.0));
        assert_eq!(up_axis(&u), None);
        u.viewing = Some(with(1.0, 0.0, 0.0));
        assert_eq!(up_axis(&u), None);
        let layer = Layer {
            default_prim: "a".into(),
            meters_per_unit: 0.01,
            up_axis: None,
            prims: Vec::new(),
        };
        let text = write_usda(&layer);
        assert!(!text.contains("upAxis") && text.contains("metersPerUnit = 0.01\n)\n"));
    }

    #[test]
    fn suffixes_and_path_checks() {
        assert_eq!(format_for(Path::new("a.USDZ")).unwrap(), UsdFormat::Usdz);
        assert_eq!(format_for(Path::new("a.usd")).unwrap() as i32, 3);
        let e = format_for(Path::new("a.obj")).unwrap_err();
        assert_eq!(
            e.kind,
            crate::error::ErrorKind::File(FileErrorCode::UnsupportedSuffix)
        );
        assert!(!has_file_name_valid_ascii_chars(""));
        assert!(has_file_name_valid_ascii_chars("dir/"));
        assert!(has_file_name_valid_ascii_chars("d:/x/my model-1_ä.v2.usdz"));
        for c in FORBIDDEN {
            if c == '/' || c == '\\' {
                continue;
            }
            assert!(
                !has_file_name_valid_ascii_chars(&format!("dir/a{c}b.usdz")),
                "{c}"
            );
        }
        assert!(!is_valid_path_name(Path::new(
            "/definitely/not/here/x.usdz"
        )));
        assert_eq!(prim_name("Body 1"), "Body_1");
        assert_eq!(prim_name("1x"), "_1x");
    }

    fn tri() -> AtfMesh {
        AtfMesh {
            positions: vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
            ],
            normals: vec![Vector3::new(0.0, 0.0, 1.0); 3],
            triangles: vec![[0, 1, 2]],
            ..AtfMesh::default()
        }
    }

    fn style(u: &mut Universe, name: &str, a: u8) -> NodeId {
        u.add(AtfNode::new(
            name,
            AtfData::RenderStyle(RenderStyle {
                color: Rgba {
                    r: 255,
                    g: 0,
                    b: 0,
                    a,
                },
                texture: None,
            }),
        ))
    }

    struct Once(Option<Universe>);
    impl Producer for Once {
        fn load_universe(&mut self, _: &mut EventManager) -> Result<Universe> {
            self.0.take().ok_or_else(|| TranslatorError::failed("once"))
        }
    }

    fn run(u: Universe, path: &Path) {
        let mut c = UsdConsumer::new(path, UsdConsumerOptions::default()).unwrap();
        let mut p = Once(Some(u));
        let mut proc = TranslationProcessor::new(
            HostProductInfo::new("t"),
            &mut p,
            &mut c,
            ProcessorOptions::default(),
        );
        assert!(proc.process());
    }

    #[test]
    fn materialx_texture_graph_and_package() {
        use crate::atf::materialx::Texture;
        use crate::formats::raster::{Raster, encode_png};
        let dir = std::env::temp_dir().join(format!("cw-usd-graph-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut u = Universe::new("model", Some(AtfUnit::Centimeter), false);
        let id = style(&mut u, "Paint", 255);
        let mut surface = Surface::from(&RenderStyle {
            color: Rgba::rgb(45, 64, 87),
            texture: None,
        });
        surface.specular = 0.25;
        surface.glossiness = Some(0.75);
        let bytes = encode_png(&Raster {
            width: 1,
            height: 1,
            rgba: vec![128, 128, 255, 255],
        });
        for channel in [
            Channel::Diffuse,
            Channel::Normal,
            Channel::Opacity,
            Channel::Emission,
            Channel::Specular,
        ] {
            let file = dir.join(format!("{channel:?}.png"));
            std::fs::write(&file, &bytes).unwrap();
            surface.textures.insert(
                channel,
                Texture {
                    file: file.to_string_lossy().into_owned(),
                    u: Address::Mirror,
                    v: Address::Clamp,
                },
            );
        }
        let content = surface.content().unwrap();
        let read = Surface::read(&content.data).unwrap();
        assert_eq!(read.textures, surface.textures);
        u.node_mut(id).extensions.push(content);
        let mut body = AtfNode::new("body", AtfData::PolygonMesh(tri()));
        body.style = Some(id);
        u.add_child(u.root(), body);
        let path = dir.join("graph.usdz");
        run(u.clone(), &path);
        let data = std::fs::read(&path).unwrap();
        let package = cw_zip::ZipArchive::new(&data).unwrap();
        assert_eq!(package.len(), 6);
        let normal = package.by_name("textures/Normal.png").unwrap();
        assert_eq!(&*package.read(normal).unwrap(), bytes);
        let normal = surface.textures.remove(&Channel::Normal).unwrap();
        surface.textures.insert(Channel::Bump, normal);
        assert_eq!(
            Surface::read(&surface.content().unwrap().data)
                .unwrap()
                .textures,
            surface.textures
        );
        let other = dir.join("other");
        std::fs::create_dir_all(&other).unwrap();
        let duplicate = other.join("Diffuse.png");
        std::fs::write(&duplicate, &bytes).unwrap();
        surface.textures.get_mut(&Channel::Opacity).unwrap().file =
            duplicate.to_string_lossy().into_owned();
        u.node_mut(id).extensions[0] = surface.content().unwrap();
        let path = dir.join("bump.usdz");
        run(u, &path);
        let data = std::fs::read(path).unwrap();
        let archive = cw_zip::ZipArchive::new(&data).unwrap();
        assert_eq!(archive.len(), 6);
        assert!(archive.by_name("textures/1_Diffuse.png").is_some());
        let entry = archive.by_name("textures/Normal.png_normal.png").unwrap();
        let image = crate::formats::raster::decode_png(&archive.read(entry).unwrap()).unwrap();
        assert_eq!(image.rgba, [128, 128, 255, 255]);
    }

    #[test]
    fn stage_uses_materialx_surface_when_available() {
        let mut u = Universe::new("model", Some(AtfUnit::Centimeter), false);
        let id = style(&mut u, "Red", 255);
        let mut surface = Surface::from(&RenderStyle {
            color: Rgba::rgb(0, 255, 0),
            texture: None,
        });
        surface.glossiness = Some(0.75);
        surface.emission = [1., 0., 0.];
        u.node_mut(id).extensions.push(surface.content().unwrap());
        let mut body = AtfNode::new("body", AtfData::PolygonMesh(tri()));
        body.style = Some(id);
        u.add_child(u.root(), body);
        let dir = std::env::temp_dir().join(format!("cw-usd-mtlx-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("part.usda");
        run(u.clone(), &path);
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("inputs:diffuseColor = (0, 1, 0)"));
        assert!(text.contains("inputs:roughness = 0.25"));
        assert!(text.contains("inputs:emissiveColor = (1, 0, 0)"));
        u.node_mut(id).extensions[0].data.clear();
        run(u, &path);
        assert!(
            std::fs::read_to_string(path)
                .unwrap()
                .contains("inputs:diffuseColor = (1, 0, 0)")
        );
    }

    #[test]
    fn single_part_stage() {
        let mut u = Universe::new("Doc", Some(AtfUnit::Millimeter), false);
        let s = style(&mut u, "Paint - Red", 128);
        let mut body = AtfNode::new("Body 1", AtfData::PolygonMesh(tri()));
        body.style = Some(s);
        u.add_child(u.root(), body);
        u.add_child(
            u.root(),
            AtfNode::new("Body 1", AtfData::PolygonMesh(tri())),
        );
        let dir = std::env::temp_dir().join(format!("cw-usd-a-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("my part.usda");
        run(u, &path);
        let s = std::fs::read_to_string(&path).unwrap();
        assert!(s.starts_with("#usda 1.0\n(\n    defaultPrim = \"my_part\"\n"));
        assert!(s.contains("metersPerUnit = 0.001") && s.contains("upAxis = \"Z\""));
        assert!(s.contains("def Xform \"Doc\"\n    (\n        kind = \"component\"\n    )"));
        assert!(s.contains("def Mesh \"Body_1\"") && s.contains("def Mesh \"Body_1_1\""));
        // 1 cm written as 10 mm.
        assert!(s.contains("point3f[] points = [(0, 0, 0), (10, 0, 0), (0, 10, 0)]"));
        assert!(s.contains("float3[] extent = [(0, 0, 0), (10, 10, 0)]"));
        assert!(s.contains("normal3f[] normals = [(0, 0, 1), (0, 0, 1), (0, 0, 1)] (\n                interpolation = \"vertex\""));
        assert!(s.contains("rel material:binding = </my_part/Paint___Red>"));
        assert!(s.contains(
            "token outputs:surface.connect = </my_part/Paint___Red/Main.outputs:surface>"
        ));
        assert!(
            s.contains("float inputs:ior = 1.5")
                && s.contains("float inputs:clearcoatRoughness = 0.1")
        );
        assert!(s.contains("color3f inputs:diffuseColor = (1, 0, 0)"));
        assert!(s.contains("float inputs:opacity = 0.5019608"));
        assert!(s.contains("uniform bool doubleSided = true"));
        assert!(s.contains("uniform token orientation = \"rightHanded\""));
        assert_eq!(
            s.matches("prepend apiSchemas = [\"MaterialBindingAPI\"]")
                .count(),
            1
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn assembly_is_flattened_to_instances_of_prototypes() {
        let mut u = Universe::new("Asm", Some(AtfUnit::Centimeter), true);
        let part = u.add(AtfNode::new("P", AtfData::Part { children: vec![] }));
        let s = style(&mut u, "", 255);
        let mut body = AtfNode::new("B", AtfData::PolygonMesh(tri()));
        body.style = Some(s);
        u.add_child(part, body);
        for x in [5.0, 7.0] {
            let mut m = Matrix4::IDENTITY;
            m.m[0][3] = x;
            u.add_child(
                u.root(),
                AtfNode::new(
                    "i",
                    AtfData::Instance {
                        target: part,
                        transform: m,
                    },
                ),
            );
        }
        let up = Camera {
            eye: Point3::new(0.0, 0.0, 10.0),
            target: Point3::new(0.0, 0.0, 0.0),
            up: Vector3::new(0.0, 1.0, 0.0),
            perspective: false,
            field_of_view: 0.5,
        };
        u.add_child(
            u.root(),
            AtfNode::new(
                "v",
                AtfData::View {
                    camera: up,
                    active: true,
                },
            ),
        );
        u.viewing = Some(crate::atf::model::ViewingData {
            up: Some(Vector3::new(0.0, 1.0, 0.0)),
            ..Default::default()
        });
        let dir = std::env::temp_dir().join(format!("cw-usd-b-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("a.usdz");
        run(u.clone(), &path);
        let pkg = std::fs::read(&path).unwrap();
        let z = cw_zip::ZipArchive::new(&pkg).unwrap();
        let first = &z.entries()[0];
        assert_eq!(first.name(), Some("a.usdc"));
        let raw = z.raw_data(first).unwrap();
        assert_eq!((raw.as_ptr() as usize - pkg.as_ptr() as usize) % 64, 0);
        assert!(raw.starts_with(b"PXR-USDC\0\x08\0"));
        let text = dir.join("a.usda");
        run(u, &text);
        let s = std::fs::read_to_string(&text).unwrap();
        assert!(s.contains("upAxis = \"Y\"") && s.contains("metersPerUnit = 0.01"));
        assert!(s.contains(
            "def Xform \"MeshInstance\"\n    (\n        prepend references = [</MeshPrimDef>]"
        ));
        assert!(s.contains("prepend references = [</MeshPrimDef_1>]"));
        assert!(s.contains("def Xform \"MeshInstance_1\""));
        assert!(s.contains(
            "matrix4d xformOp:transform = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (7, 0, 0, 1))"
        ));
        assert!(s.contains("uniform token[] xformOpOrder = [\"xformOp:transform\"]"));
        // The prototypes hold the body in its own coordinates.
        assert!(s.contains("\nclass Xform \"MeshPrimDef\"\n{\n\n    def Mesh \"B\"\n"));
        assert!(s.contains("\nclass Xform \"MeshPrimDef_1\"\n"));
        assert!(s.contains("point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]"));
        assert!(s.contains("def Material \"RGBMaterial_255_0_0_255\""));
        assert!(!s.contains("inputs:opacity"));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn aligned_package() {
        let data = b"abc".to_vec();
        let pkg = package_usdz(&[("model.usda", b"#usda 1.0\n"), ("tex/a.png", &data)]);
        let z = cw_zip::ZipArchive::new(&pkg).unwrap();
        assert_eq!(z.len(), 2);
        for e in z.entries() {
            let raw = z.raw_data(e).unwrap();
            let off = raw.as_ptr() as usize - pkg.as_ptr() as usize;
            assert_eq!(off % 64, 0);
        }
        assert_eq!(&*z.read(z.by_name("tex/a.png").unwrap()).unwrap(), b"abc");
    }
}

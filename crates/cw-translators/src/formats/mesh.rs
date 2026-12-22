//! The shared half of the mesh writers (STL, OBJ, 3MF): collecting world-space triangle
//! meshes from the consumed objects, faceting B-Rep bodies on the way.

use std::path::{Path, PathBuf};

use crate::atf::model::{AtfData, AtfMesh, NodeId, Rgba, Universe};
use crate::atf::processor::{ConsumeContext, EventManager, Severity};
use crate::atf::settings::TessellationSettings;
use crate::error::Result;
use crate::tess;
use crate::units::AtfUnit;

/// One body ready for a mesh writer: world-space triangles in centimetres.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshItem {
    /// The body (node) name.
    pub name: String,
    /// The names of the instances above the body, root first.
    pub instance_names: Vec<String>,
    /// The source node.
    pub node: NodeId,
    /// The triangles, world space, centimetres.
    pub mesh: AtfMesh,
    /// The body colour, when the node has a render style.
    pub color: Option<Rgba>,
}

/// Turns a consumed geometry node into a mesh item: B-Rep bodies are faceted with
/// `settings`, polygon meshes are taken as they are, and both are moved to world space.
/// Other kinds give `None`.
///
/// # Errors
/// A faceting failure.
pub fn mesh_item(
    u: &Universe,
    ctx: &ConsumeContext,
    settings: &TessellationSettings,
) -> Result<Option<MeshItem>> {
    let node = u.node(ctx.node);
    let mesh = match &node.data {
        AtfData::Brep { body, .. } => tess::tessellate_body(body, settings)?,
        AtfData::PolygonMesh(m) => m.clone(),
        _ => return Ok(None),
    };
    let color = node.style.and_then(|s| match &u.node(s).data {
        AtfData::RenderStyle(r) => Some(r.color),
        _ => None,
    });
    Ok(Some(MeshItem {
        name: node.name.clone(),
        instance_names: ctx
            .instance_path
            .iter()
            .map(|&i| u.node(i).name.clone())
            .collect(),
        node: ctx.node,
        mesh: mesh.transformed(&ctx.world),
        color,
    }))
}

/// Collects mesh items during a run; faceting failures become error events.
#[derive(Clone, Debug, Default)]
pub struct MeshCollector {
    /// The faceting settings for B-Rep bodies.
    pub settings: TessellationSettings,
    /// The collected items.
    pub items: Vec<MeshItem>,
}

impl MeshCollector {
    /// A collector with the given faceting settings.
    #[must_use]
    pub fn new(settings: TessellationSettings) -> Self {
        Self {
            settings,
            items: Vec::new(),
        }
    }

    /// Takes the node of `ctx` when it is a body.
    pub fn consume(&mut self, u: &Universe, ctx: &ConsumeContext, events: &mut EventManager) {
        match mesh_item(u, ctx, &self.settings) {
            Ok(Some(item)) if !item.mesh.triangles.is_empty() => self.items.push(item),
            Ok(_) => {}
            Err(e) => events.object(Severity::Error, Some(ctx.node), e.to_string()),
        }
    }
}

/// The scale from centimetres to `unit` (1 for a non-length unit).
#[must_use]
pub fn cm_to(unit: AtfUnit) -> f64 {
    if unit.is_length() {
        AtfUnit::Centimeter.factor_to(unit)
    } else {
        1.0
    }
}

/// The path of one body's file in one-file-per-body mode: `<stem><sep><name>.<ext>` next
/// to `path`, with characters that are not allowed in file names replaced by `_`.
#[must_use]
pub fn per_body_path(path: &Path, name: &str, separator: &str) -> PathBuf {
    let stem = path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    let ext = path
        .extension()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    let clean: String = name
        .chars()
        .map(|c| {
            if matches!(c, '<' | '>' | ':' | '"' | '/' | '\\' | '|' | '?' | '*') {
                '_'
            } else {
                c
            }
        })
        .collect();
    let file = if ext.is_empty() {
        format!("{stem}{separator}{clean}")
    } else {
        format!("{stem}{separator}{clean}.{ext}")
    };
    path.with_file_name(file)
}

/// Gives every item a distinct name by appending ` (n)` to repeats.
#[must_use]
pub fn unique_names(items: &[MeshItem]) -> Vec<String> {
    let mut out: Vec<String> = Vec::with_capacity(items.len());
    for it in items {
        let mut name = it.name.clone();
        let mut n = 1;
        while out.contains(&name) {
            n += 1;
            name = format!("{} ({n})", it.name);
        }
        out.push(name);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn per_body_paths_and_unique_names() {
        let p = per_body_path(Path::new("out/model.stl"), "Body:1", "_");
        assert_eq!(p, PathBuf::from("out/model_Body_1.stl"));
        let item = |n: &str| MeshItem {
            name: n.into(),
            instance_names: Vec::new(),
            node: 0,
            mesh: AtfMesh::default(),
            color: None,
        };
        assert_eq!(
            unique_names(&[item("a"), item("a"), item("b")]),
            vec!["a", "a (2)", "b"]
        );
        assert!((cm_to(AtfUnit::Millimeter) - 10.0).abs() < 1e-12);
    }
}

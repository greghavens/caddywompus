//! The shared half of the mesh writers (STL, OBJ, 3MF): collecting world-space triangle
//! meshes from the consumed objects, faceting B-Rep bodies on the way.

use std::path::{Path, PathBuf};

use cw_math::Matrix4;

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
    /// The world placement of the body (`mesh` already has it applied).
    pub world: Matrix4,
    /// The render-style node of the body, when it has one.
    pub style: Option<NodeId>,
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
        world: ctx.world,
        style: node.style,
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

/// The path of one body's file in one-file-per-body mode: the target path with its
/// extension (the last one) replaced by `_`, then the root component name, `_`, the
/// occurrence name and `_` when there is an occurrence, the body name and `.<ext>`. The
/// nine characters not allowed in file names are replaced by `_` in the occurrence name;
/// the body name is used as it is, and equal names are not made unique.
#[must_use]
pub fn per_body_file(path: &Path, root: &str, occurrence: &str, body: &str, ext: &str) -> PathBuf {
    let s = path.to_string_lossy();
    let base = match (s.rfind('.'), s.rfind(['/', '\\'])) {
        (Some(dot), Some(sep)) if dot > sep => &s[..dot],
        (Some(dot), None) => &s[..dot],
        _ => &s[..],
    };
    let occ: String = occurrence
        .chars()
        .map(|c| {
            if matches!(c, '<' | '>' | ':' | '"' | '/' | '\\' | '|' | '?' | '*') {
                '_'
            } else {
                c
            }
        })
        .collect();
    let occ = if occ.is_empty() {
        String::new()
    } else {
        format!("{occ}_")
    };
    PathBuf::from(format!("{base}_{root}_{occ}{body}.{ext}"))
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
        let p = per_body_file(
            Path::new("out/model.stl"),
            "Design",
            "Part:1",
            "Body:1",
            "stl",
        );
        assert_eq!(p, PathBuf::from("out/model_Design_Part_1_Body:1.stl"));
        let p = per_body_file(Path::new("out/model.v2.3mf"), "Design", "", "Body1", "3mf");
        assert_eq!(p, PathBuf::from("out/model.v2_Design_Body1.3mf"));
        let item = |n: &str| MeshItem {
            name: n.into(),
            instance_names: Vec::new(),
            node: 0,
            world: cw_math::Matrix4::IDENTITY,
            style: None,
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

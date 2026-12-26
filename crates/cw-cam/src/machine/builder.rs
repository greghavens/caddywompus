//! Machine model selections and local machine assets. All placements are in millimetres.
use super::{
    MachineDefinition,
    attach::{AttachFrameInputs, compose_attach_frame},
    mch::PartType,
    solver::Rigid,
};
use crate::{
    model::{DesignModel, EntityKind, EntityRef},
    sim::Frame,
    spun_profile::{SpunProfileOptions, SpunProfiles, spun_profile_of_facets},
};
use serde_json::Value;
use std::{
    collections::{BTreeMap, BTreeSet},
    path::{Path, PathBuf},
};

/// Failure of a machine builder request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BuilderError {
    /// Missing, ambiguous or inconsistent machine part.
    Machine,
    /// Missing design reference or invalid geometry.
    Component,
    /// Invalid snap axes.
    Frame,
    /// Invalid local filename or failed write.
    Write,
}
type Result<T> = std::result::Result<T, BuilderError>;

/// Machine definition with its document-local model placement and part map.
/// Clone before editing to retain a snapshot for undo.
#[derive(Clone, Debug, PartialEq)]
pub struct MachineAsset {
    definition: MachineDefinition,
    placement: Rigid,
    selections: BTreeMap<String, Vec<EntityRef>>,
}

fn frame(origin: [f64; 3], x: [f64; 3], z: [f64; 3]) -> Result<Frame> {
    Frame::make(origin, x, z)
        .filter(|f| {
            f.origin
                .iter()
                .chain(&f.x)
                .chain(&f.z)
                .all(|v| v.is_finite())
                && f.y().iter().map(|a| a * a).sum::<f64>() > 0.999999999
        })
        .ok_or(BuilderError::Frame)
}

fn part_mut<'a>(parts: &'a mut Value, id: &str) -> Option<&'a mut Value> {
    for p in parts.as_array_mut()? {
        if p.get("id")?.as_str()? == id {
            return Some(p);
        }
        if let Some(child) = p.get_mut("parts").and_then(|a| part_mut(a, id)) {
            return Some(child);
        }
    }
    None
}

impl MachineAsset {
    /// Start with the machine coordinate system aligned to the design.
    pub fn new(definition: MachineDefinition) -> Result<Self> {
        let mut ids = BTreeSet::new();
        if definition.parts.is_empty()
            || definition
                .all_parts()
                .iter()
                .any(|p| p.id.is_empty() || !ids.insert(&p.id))
        {
            return Err(BuilderError::Machine);
        }
        Ok(Self {
            definition,
            placement: Rigid::IDENTITY,
            selections: BTreeMap::new(),
        })
    }
    /// The current kinematics and settings.
    pub fn definition(&self) -> &MachineDefinition {
        &self.definition
    }
    /// Machine to design transform.
    pub fn placement(&self) -> Rigid {
        self.placement
    }
    /// Set the absolute machine frame in the design.
    pub fn orient(&mut self, mode: i32, input: &AttachFrameInputs) -> Result<()> {
        let f = compose_attach_frame(mode, input).ok_or(BuilderError::Frame)?;
        self.placement = Rigid::from_frame(&frame(f.origin, f.x, f.z)?);
        Ok(())
    }
    /// The stable paths assigned to this part.
    pub fn selection(&self, id: &str) -> &[EntityRef] {
        self.selections.get(id).map_or(&[], Vec::as_slice)
    }
    /// Replace a part's assigned bodies and components. Empty selection clears it.
    pub fn select(
        &mut self,
        id: &str,
        mut paths: Vec<EntityRef>,
        model: &dyn DesignModel,
    ) -> Result<()> {
        if !self.definition.all_parts().iter().any(|p| p.id == id) {
            return Err(BuilderError::Machine);
        }
        if paths.iter().any(|r| {
            !matches!(
                r.kind,
                EntityKind::BRepBody
                    | EntityKind::MeshBody
                    | EntityKind::Occurrence
                    | EntityKind::Component
            ) || !model.contains(r)
        }) {
            return Err(BuilderError::Component);
        }
        let mut seen = BTreeSet::new();
        paths.retain(|r| seen.insert(r.clone()));
        if paths.is_empty() {
            self.selections.remove(id);
        } else {
            self.selections.insert(id.into(), paths);
        }
        Ok(())
    }
    /// Reject deleted entities before saving a document asset.
    pub fn validate_model(&self, model: &dyn DesignModel) -> Result<()> {
        if self
            .selections
            .values()
            .flatten()
            .all(|r| model.contains(r))
        {
            Ok(())
        } else {
            Err(BuilderError::Component)
        }
    }
    /// Set a head or table snap frame from design coordinates. Mode 3 keeps the baseline.
    pub fn attach(&mut self, id: &str, mode: i32, input: &AttachFrameInputs) -> Result<()> {
        let mut raw = self.definition.raw.clone();
        let instances = raw
            .get_mut("kinematics")
            .and_then(Value::as_object_mut)
            .ok_or(BuilderError::Machine)?;
        let instance = if instances.contains_key("default") {
            instances.get_mut("default")
        } else {
            instances.values_mut().next()
        };
        let part = instance
            .and_then(|k| k.get_mut("parts"))
            .and_then(|a| part_mut(a, id))
            .ok_or(BuilderError::Machine)?;
        if mode == 3 {
            return Ok(());
        }
        let f = compose_attach_frame(mode, input).ok_or(BuilderError::Frame)?;
        let local = self.placement.inverse();
        let f = frame(
            local.apply(f.origin),
            local.apply_vector(f.x),
            local.apply_vector(f.z),
        )?;
        let a = &mut part["attach_frame"];
        if !a.is_object() {
            *a = serde_json::json!({})
        }
        a["point"] = serde_json::json!(f.origin);
        a["x_direction"] = serde_json::json!(f.x);
        a["z_direction"] = serde_json::json!(f.z);
        let mut parsed = MachineDefinition::from_json(raw).map_err(|_| BuilderError::Machine)?;
        parsed.vendor.clone_from(&self.definition.vendor);
        parsed.description.clone_from(&self.definition.description);
        parsed.model.clone_from(&self.definition.model);
        self.definition = parsed;
        Ok(())
    }

    /// Compute the spindle envelope from the selected entities' design-space facets.
    pub fn spindle_profile(
        &self,
        id: &str,
        tolerance: f64,
        mut facets: impl FnMut(&EntityRef) -> Option<Vec<[[f64; 3]; 3]>>,
    ) -> Result<SpunProfiles> {
        let p = self
            .definition
            .all_parts()
            .into_iter()
            .find(|p| p.id == id && (p.spindle.is_some() || p.kind == PartType::Spindle))
            .ok_or(BuilderError::Machine)?;
        let mut tris = Vec::new();
        for r in self.selection(id) {
            let data = facets(r)
                .filter(|t| !t.is_empty())
                .ok_or(BuilderError::Component)?;
            tris.extend(data);
        }
        if tris.is_empty()
            || !tolerance.is_finite()
            || tolerance <= 0.
            || tris
                .iter()
                .flatten()
                .flatten()
                .any(|x| !(*x as f32).is_finite())
        {
            return Err(BuilderError::Component);
        }
        let f = p.attach_frame.unwrap_or(Frame::IDENTITY);
        Ok(spun_profile_of_facets(
            &tris,
            self.placement.apply(f.origin),
            self.placement.apply_vector(f.z),
            self.placement.apply_vector(f.x),
            tolerance,
            SpunProfileOptions {
                fit_arcs: true,
                half_profile: true,
            },
        ))
    }
    /// Write the library definition, replacing the supplied extension with .mch.
    pub fn save_disk(&self, folder: &Path, name: &str) -> Result<PathBuf> {
        if name.contains(['/', '\\', ':']) || Path::new(name).file_name().is_none() {
            return Err(BuilderError::Write);
        }
        let path = folder.join(name).with_extension("mch");
        let stage = folder.join(format!(".{}.mch", uuid::Uuid::new_v4()));
        let mut file = std::fs::File::create_new(&stage).map_err(|_| BuilderError::Write)?;
        let result =
            std::io::Write::write_all(&mut file, self.definition.to_json_text().as_bytes());
        drop(file);
        if result
            .and_then(|()| std::fs::rename(&stage, &path))
            .is_err()
        {
            let _ = std::fs::remove_file(stage);
            return Err(BuilderError::Write);
        }
        Ok(path)
    }
}

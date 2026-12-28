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
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        document::CamDocument,
        enums::OperationTypes,
        machine::mch::tests::SAMPLE,
        model::InMemoryModel,
        tool::{Tool, ToolType},
    };
    use cw_math::Point3;
    fn snap(origin: [f64; 3]) -> AttachFrameInputs {
        AttachFrameInputs {
            origin,
            z: [0., 0., 1.],
            x_selected: Some([0., 1., 0.]),
            x_hint: [1., 0., 0.],
            y_selected: None,
            flip_x: false,
            flip_y: false,
            flip_z: false,
        }
    }
    #[test]
    fn placed_head_and_spindle_survive_library_save() {
        let mut asset =
            MachineAsset::new(MachineDefinition::from_json_text(SAMPLE).unwrap()).unwrap();
        asset.orient(0, &snap([1., 2., 3.])).unwrap();
        asset.attach("head", 0, &snap([1., 4., 3.])).unwrap();
        asset.attach("head", 3, &snap([0.; 3])).unwrap();
        let folder = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        std::fs::create_dir(&folder).unwrap();
        assert_eq!(asset.save_disk(&folder, "../bad"), Err(BuilderError::Write));
        let file = asset.save_disk(&folder, "mill.machine").unwrap();
        assert_eq!(file, folder.join("mill.mch"));
        let saved = MachineDefinition::read(&file).unwrap();
        std::fs::remove_file(file).unwrap();
        std::fs::remove_dir(folder).unwrap();
        assert_eq!(saved.parts, asset.definition().parts);
        let head = saved
            .all_parts()
            .into_iter()
            .find(|p| p.id == "head")
            .unwrap();
        assert_eq!(
            head.attach_frame.unwrap(),
            Frame {
                origin: [2., 0., 0.],
                ..Frame::IDENTITY
            }
        );
        assert_eq!(head.spindle.as_ref().unwrap().max_speed, 12000.);
        let mut model = InMemoryModel::new();
        let body = model.add_box_body("holder", Point3::new(0., 0., 0.), Point3::new(1., 1., 1.));
        asset
            .select("head", vec![body.clone(), body.clone()], &model)
            .unwrap();
        assert_eq!(asset.selection("head"), &[body]);
        let profile = asset
            .spindle_profile("head", 0.01, |_| {
                let a = [1., 4., 3.];
                let b = [1., 6., 3.];
                let c = [1., 6., 9.];
                let d = [1., 4., 9.];
                Some(vec![[a, b, c], [a, c, d]])
            })
            .unwrap();
        assert!(!profile.profiles.is_empty());
    }
    #[test]
    fn failed_replacement_preserves_bindings_and_toolpaths() {
        let mut doc = CamDocument::new();
        let mut model = InMemoryModel::new();
        let body = model.add_box_body("part", Point3::new(0., 0., 0.), Point3::new(10., 6., 2.));
        let mut setup = doc.create_setup_input(OperationTypes::MillingOperation);
        setup.machine = Some(MachineDefinition::from_json_text(SAMPLE).unwrap());
        setup.models = vec![body];
        let s = doc.add_setup(setup).unwrap();
        let id = doc.object(s).unwrap().machine.unwrap();
        let mut op = doc.create_operation_input("face").unwrap();
        op.set_tool(Tool::new("tool", ToolType::FlatEndMill));
        let op = doc.add_operation(s, op, &model).unwrap();
        doc.generate_toolpath(&[s], &model).unwrap();
        let before = doc.machine_asset(id).unwrap();
        let mut edited = before.clone();
        let holder = model.add_box_body("head", Point3::new(0., 0., 0.), Point3::new(1., 1., 1.));
        edited.select("head", vec![holder.clone()], &model).unwrap();
        edited.attach("head", 0, &snap([1., 4., 3.])).unwrap();
        let mut missing = model.clone();
        missing.remove(&holder);
        assert_eq!(
            doc.save_machine_asset(Some(id), edited.clone(), &missing),
            Err(BuilderError::Component)
        );
        assert_eq!(before, doc.machine_asset(id).unwrap());
        assert!(doc.is_toolpath_valid(op));
        doc.save_machine_asset(Some(id), edited.clone(), &model)
            .unwrap();
        assert_eq!(doc.machine_asset(id).unwrap(), edited);
        assert!(!doc.is_toolpath_valid(op));
        doc.save_machine_asset(Some(id), before.clone(), &model)
            .unwrap();
        assert_eq!(doc.machine_asset(id).unwrap(), before);
    }
}

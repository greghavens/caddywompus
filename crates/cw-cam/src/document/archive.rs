//! Versioned native manufacturing section. Save the process definitions,
//! including imported cutter locations. Generated paths and diagnostics
//! belong to the geometry revision that produced them and are rebuilt.
use super::{CamDocument, CamResult, ObjectKind, bad};
use std::collections::BTreeSet;
use std::io::Cursor;
const FORMAT: &[u8] = b"CAM1";

impl CamDocument {
    /// Encode one local manufacturing product in the native document units.
    ///
    /// # Errors
    /// A stored value cannot be encoded.
    pub fn to_native(&self) -> CamResult<Vec<u8>> {
        let mut bytes = FORMAT.to_vec();
        ciborium::into_writer(self, &mut bytes).map_err(|e| bad(e.to_string()))?;
        Ok(bytes)
    }

    /// Restore the tree, reparse parameter expressions and mark operations
    /// for generation against the opened design.
    ///
    /// # Errors
    /// The section has an unsupported version, malformed data or a broken
    /// container, program or machine reference.
    pub fn from_native(bytes: &[u8]) -> CamResult<Self> {
        let mut reader = Cursor::new(
            bytes
                .strip_prefix(FORMAT)
                .ok_or_else(|| bad("unknown manufacturing data version"))?,
        );
        let mut product: Self =
            ciborium::from_reader(&mut reader).map_err(|e| bad(e.to_string()))?;
        if reader.position() != reader.get_ref().len() as u64 {
            return Err(bad("extra manufacturing data"));
        }
        product.restore()?;
        Ok(product)
    }

    fn restore(&mut self) -> CamResult<()> {
        let invalid = || bad("invalid manufacturing object tree");
        if self.next_id < 1
            || self.next_id == i32::MAX
            || self
                .active_setup
                .is_some_and(|id| !self.objects.get(&id).is_some_and(|o| o.kind.is_container()))
            || self
                .machine_assets
                .keys()
                .any(|id| *id >= self.machines.len())
        {
            return Err(invalid());
        }
        let mut seen = BTreeSet::new();
        let mut pending: Vec<_> = self
            .roots
            .iter()
            .chain(&self.nc_programs)
            .map(|&id| (id, None, 0usize))
            .collect();
        while let Some((id, parent, depth)) = pending.pop() {
            if !seen.insert(id) || id <= 0 || id >= self.next_id || depth > 256 {
                return Err(invalid());
            }
            let o = self.objects.get(&id).ok_or_else(invalid)?;
            if o.id != id
                || o.parent != parent
                || (!o.kind.is_container() && !o.children.is_empty())
                || o.machine.is_some_and(|x| x >= self.machines.len())
                || o.nc_operations
                    .iter()
                    .any(|x| !self.objects.contains_key(x))
                || (o.kind == ObjectKind::NcProgram) != self.nc_programs.contains(&id)
            {
                return Err(invalid());
            }
            match parent.map(|p| self.objects[&p].kind) {
                None if !matches!(
                    o.kind,
                    ObjectKind::Setup(_) | ObjectKind::SetupGroup(_) | ObjectKind::NcProgram
                ) =>
                {
                    return Err(invalid());
                }
                Some(ObjectKind::SetupGroup(group)) if o.kind != ObjectKind::Setup(group) => {
                    return Err(invalid());
                }
                Some(_) if matches!(o.kind, ObjectKind::SetupGroup(_) | ObjectKind::NcProgram) => {
                    return Err(invalid());
                }
                _ => {}
            }
            pending.extend(o.children.iter().map(|&key| (key, Some(id), depth + 1)));
        }
        if seen.len() != self.objects.len() {
            return Err(invalid());
        }
        for o in self.objects.values_mut() {
            o.parameters.rebuild_table();
            o.parameters.attach();
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        enums::OperationTypes,
        model::{EntityKind, EntityRef, InMemoryModel},
        params::GeometryValue,
        tool::{Tool, ToolType},
    };
    use cw_math::Point3;
    #[test]
    fn native_product_preserves_inputs_and_regenerates_from_selections() -> CamResult<()> {
        let mut doc = CamDocument::new();
        let mut model = InMemoryModel::new();
        let body = model.add_box_body("base", Point3::ORIGIN, Point3::new(4., 6., 2.));
        let mut input = doc.create_setup_input(OperationTypes::MillingOperation);
        input.models.push(body);
        let setup = doc.add_setup(input)?;
        let folder = doc.add_folder(setup, "Internal")?;
        let mut input = doc.create_operation_input("pocket2d")?;
        input.set_tool(Tool::new("test-tool", ToolType::FlatEndMill));
        let GeometryValue::Contours(curves) = input.parameters.geometry_mut("contours")? else {
            panic!()
        };
        curves
            .create_new_face_contour_selection()
            .set_input_geometry(vec![EntityRef::new(EntityKind::BRepFace, "base/top")])?;
        let id = doc.add_operation(folder, input, &model)?;
        doc.set_parameter_expression(id, "stepover", "tool_diameter / 3")?;
        doc.generate_toolpath(&[id], &model)?;
        let expected = doc.toolpath(id).cloned().unwrap();
        let bytes = doc.to_native()?;
        let mut reopened = CamDocument::from_native(&bytes)?;
        assert_eq!(reopened.to_native()?, bytes);
        assert_eq!(reopened.parent_setup(id)?, Some(setup));
        assert_eq!(reopened.object(id)?.tool, doc.object(id)?.tool);
        assert_eq!(reopened.tool_library, doc.tool_library);
        assert!(reopened.events.is_empty());
        assert!(!reopened.is_toolpath_valid(id));
        reopened.generate_toolpath(&[id], &model)?;
        assert_eq!(reopened.toolpath(id), Some(&expected));
        assert_eq!(reopened.to_native()?, bytes);
        Ok(())
    }

    #[test]
    fn active_nested_folder_is_legal_and_a_missing_active_container_is_rejected() -> CamResult<()> {
        let mut cam = CamDocument::new();
        let setup = cam.add_setup(cam.create_setup_input(OperationTypes::MillingOperation))?;
        let parent = cam.add_folder(setup, "Finishing")?;
        let child = cam.add_folder(parent, "Final wall")?;
        cam.activate(child)?;
        let reopened = CamDocument::from_native(&cam.to_native()?)?;
        assert_eq!(reopened.active(), Some(child));
        assert_eq!(reopened.parent_setup(child)?, Some(setup));
        cam.active_setup = Some(i32::MAX);
        assert!(CamDocument::from_native(&cam.to_native()?).is_err());
        Ok(())
    }

    #[test]
    fn a_broken_tree_is_rejected_before_use() -> CamResult<()> {
        let mut doc = CamDocument::new();
        let setup = doc.add_setup(doc.create_setup_input(OperationTypes::MillingOperation))?;
        let bytes = doc.to_native()?;
        assert!(CamDocument::from_native(&bytes[..bytes.len() - 1]).is_err());
        let mut extra = bytes;
        extra.push(0);
        assert!(CamDocument::from_native(&extra).is_err());
        doc.objects.get_mut(&setup).unwrap().children.push(setup);
        assert!(CamDocument::from_native(&doc.to_native()?).is_err());
        Ok(())
    }
    #[test]
    fn nest_studies_are_kept_and_older_data_opens_without_them() -> CamResult<()> {
        use crate::nesting::model::{NestSource, SourceKind};
        let mut doc = CamDocument::new();
        doc.nesting.manufacture_ready = true;
        doc.nesting.sources.push(NestSource {
            label: String::new(),
            url: "D:1+P:1".into(),
            occurrence: Some("P:1".into()),
            data_file: None,
            material_id: "Steel".into(),
            kind: SourceKind::Body,
            outline: vec![(0., 0.), (4., 0.), (4., 3.)],
            segments: Vec::new(),
            quantity: 2,
            grain: 0.0,
        });
        doc.nesting.create_study().unwrap();
        doc.nesting.create_study().unwrap();
        doc.nesting.studies.pop();
        let bytes = doc.to_native()?;
        let mut reopened = CamDocument::from_native(&bytes)?;
        assert_eq!(reopened.nesting.studies, doc.nesting.studies);
        assert_eq!(reopened.nesting.sources, doc.nesting.sources);
        // the undo history is not part of the document
        assert!(reopened.nesting.transactions.is_empty());
        assert_eq!(reopened.nesting.undo_depth(), 0);
        // the label counters are: a number given before saving is not given again
        reopened.nesting.create_study().unwrap();
        assert_eq!(reopened.nesting.studies[1].label, "Nesting Study.3");
        // data written before nesting was stored
        let mut value: ciborium::Value =
            ciborium::from_reader(bytes.strip_prefix(FORMAT).unwrap()).unwrap();
        let ciborium::Value::Map(fields) = &mut value else {
            panic!()
        };
        fields.retain(|(k, _)| k.as_text() != Some("nesting"));
        let mut older = FORMAT.to_vec();
        ciborium::into_writer(&value, &mut older).unwrap();
        let opened = CamDocument::from_native(&older)?;
        assert!(opened.nesting.studies.is_empty() && !opened.nesting.prepared);
        Ok(())
    }
}

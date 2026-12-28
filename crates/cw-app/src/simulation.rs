//! The study product belongs to one open document. Geometry is evaluated
//! only when a simulation command needs it.
use crate::{
    documents::OpenDocument,
    error::{AppError, AppResult},
};
use cw_brep::TemporaryBRepManager;
use cw_design::{Design, Document};
use cw_math::Matrix4;
use cw_simulation::{Simulations, design::DesignSolid, persist, reference::BrepEntities};
use std::{borrow::Cow, collections::BTreeMap};

#[derive(Default)]
pub(crate) struct Product {
    state: Option<Box<Simulations>>,
    revision: Option<u64>,
    pub(crate) tables: Vec<(usize, BrepEntities)>,
    pub(crate) edited: bool,
}

fn fail(err: impl std::fmt::Display) -> AppError {
    AppError::failed(err.to_string())
}

fn placed_solids(design: &Design) -> AppResult<Vec<(usize, DesignSolid)>> {
    let mut instances = BTreeMap::new();
    let root = design.root_component_key();
    instances.insert(root, vec![(Vec::new(), Matrix4::IDENTITY)]);
    for path in design.component_all_occurrences(root)? {
        let component = design.occurrence_component(&path)?;
        let matrix = Matrix4::from_array(&design.occurrence_transform2(&path)?).map_err(fail)?;
        instances
            .entry(component)
            .or_default()
            .push((path.indices().to_vec(), matrix));
    }
    let solids = design.solid_bodies();
    let keys = design.solid_body_keys();
    let owners = design.solid_body_components();
    let mut out = vec![];
    for (n, shape) in solids.iter().enumerate() {
        let Some(component) = owners.get(n) else {
            continue;
        };
        let (source, name) = if let Some(&k) = keys.get(&n) {
            (
                format!("{}-{}", k.source(), k.ordinal()),
                design.body_material(k)?,
            )
        } else {
            (format!("solid-{n}"), design.component_material(*component)?)
        };
        let material = crate::materials::simulation_material(&name);
        for (indices, pose) in instances.get(component).into_iter().flatten() {
            let mut body = shape.clone();
            if *pose != Matrix4::IDENTITY {
                body.set_is_transient(true);
                TemporaryBRepManager::get()
                    .transform(Some(&mut body), Some(*pose))
                    .map_err(fail)?;
            }
            let mut revision = cw_brep::geometry_revision(&body).map_err(fail)?;
            for b in name.bytes() {
                revision = (revision ^ u64::from(b)).wrapping_mul(0x100_0000_01b3);
            }
            out.push((
                n,
                DesignSolid {
                    key: format!("{indices:?}/{source}"),
                    revision,
                    body,
                    material: material.clone(),
                },
            ));
        }
    }
    Ok(out)
}

impl Product {
    fn refresh(&mut self, doc: &Document) -> AppResult<()> {
        let design = doc.design();
        let rev = design.state_revision();
        if self.revision == Some(rev) {
            return Ok(());
        }
        let (indices, solids): (Vec<_>, Vec<_>) = placed_solids(design)?.into_iter().unzip();
        if self.state.is_none() {
            let restored = doc
                .simulation_data()
                .map(persist::load_product)
                .transpose()
                .map_err(fail)?
                .unwrap_or_default();
            self.state = Some(Box::new(restored));
        }
        let sim = self.state.as_mut().expect("loaded");
        let tables = sim.attach_design(solids).map_err(fail)?;
        self.tables = indices.into_iter().zip(tables).collect();
        self.revision = Some(rev);
        Ok(())
    }

    pub(crate) fn data<'a>(&self, doc: &'a Document) -> AppResult<Option<Cow<'a, [u8]>>> {
        if !self.edited {
            return Ok(doc.simulation_data().map(Cow::Borrowed));
        }
        let sim = self.state.as_ref().expect("edited study");
        Ok(Some(Cow::Owned(persist::save_product(sim).map_err(fail)?)))
    }
    pub(crate) fn stage(&mut self, doc: &mut Document) -> AppResult<()> {
        if self.state.is_some() {
            self.refresh(doc)?;
        }
        if let Some(Cow::Owned(data)) = self.data(doc)? {
            doc.set_simulation_data(Some(data));
            self.edited = false;
        }
        Ok(())
    }
}

impl OpenDocument {
    /// Evaluate the simulation product against the live design.
    ///
    /// # Errors
    /// Incompatible setup data or invalid solid geometry.
    pub fn simulations(&mut self) -> AppResult<&Simulations> {
        self.simulation.refresh(&self.doc)?;
        Ok(self.simulation.state.as_deref().expect("loaded"))
    }

    /// Edit studies of the current solids, including their local results.
    ///
    /// # Errors
    /// The product cannot be resolved or the study rejects the edit.
    pub fn edit_simulations<R>(
        &mut self,
        edit: impl FnOnce(
            &mut Simulations,
            &[(usize, BrepEntities)],
        ) -> Result<R, cw_simulation::SimError>,
    ) -> AppResult<R> {
        self.simulation.refresh(&self.doc)?;
        let product = &mut self.simulation;
        let sims = product.state.as_deref_mut().expect("loaded");
        let result = edit(sims, &product.tables);
        product.edited = true;
        result.map_err(fail)
    }

    pub(crate) fn simulation_data(&self) -> AppResult<Option<Cow<'_, [u8]>>> {
        self.simulation.data(&self.doc)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::documents::Documents;
    use cw_design::{
        Design,
        geometry::{PrimitiveShape, SketchPlane},
    };
    use cw_simulation::StudyTypes;

    #[test]
    fn studies_follow_document_revisions_and_recovery_archives() {
        let temp = tempfile::tempdir().unwrap();
        let mut design = Design::new_parametric();
        design
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["2 cm", "1 cm", "1 cm"],
                3,
            )
            .unwrap();
        let mut docs = Documents::new();
        let id = docs.add(design);
        let path = temp.path().join("beam.c3d");
        docs.save_as(id, &path, "blank").unwrap();
        let doc = docs.active_mut().unwrap();
        assert!(doc.simulations().unwrap().active_index().is_none());
        assert!(!doc.is_modified());
        doc.edit_simulations(|s, parts| {
            assert_eq!(parts.len(), 1);
            assert_eq!(parts[0].1.faces.len(), 6);
            let m = s.entities().design_material(parts[0].1.body).unwrap();
            assert!((m.density() - 0.00785).abs() < 0.00001);
            assert!((m.youngs_modulus() - 2.1e9).abs() < 1e6);
            s.add_design_study(StudyTypes::LinearStaticStressStudyType)?;
            Ok(())
        })
        .unwrap();
        assert!(doc.is_modified());
        let data = doc.simulation_data().unwrap();
        let archive =
            cw_design::document::export_product_bytes(doc.design(), None, data.as_deref()).unwrap();
        let file = temp.path().join("recovery.f3d");
        std::fs::write(&file, archive).unwrap();
        docs.save(id, "study").unwrap();
        assert!(!docs.active().unwrap().is_modified());
        drop(docs);
        assert!(
            Document::open_version(&path, 1)
                .unwrap()
                .simulation_data()
                .is_none()
        );
        for stored in [
            Document::open(&path).unwrap(),
            Document::import_f3d(&file).unwrap(),
        ] {
            assert!(stored.simulation_data().is_some());
            let mut product = Product::default();
            product.refresh(&stored).unwrap();
            let s = product.state.unwrap();
            assert_eq!(s.active_index(), Some(0));
            assert_eq!(s.studies().count(&s), 1);
        }
    }
}

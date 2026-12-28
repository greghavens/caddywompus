//! The desktop and the script hosts share a document's native study model.
use cw_brep::TemporaryBRepManager;
use cw_design::{Design, Document};
use cw_math::Matrix4;
use cw_simulation::{Simulations, design::DesignSolid, persist, reference::BrepEntities};
use std::collections::BTreeMap;

/// Resolve a design material in the host's active material catalogue.
pub type MaterialLookup = fn(&str) -> Option<cw_simulation::Material>;

/// One in-memory simulation product, loaned with the active design.
#[derive(Default)]
pub struct Product {
    /// Native model, loaded lazily on first use.
    pub state: Option<Box<Simulations>>,
    /// Last design revision attached to the model.
    pub revision: Option<u64>,
    /// Design slots and the corresponding simulation body entity maps.
    pub tables: Vec<(usize, BrepEntities)>,
    /// Changes pending archival by the document host.
    pub edited: bool,
    /// Plot invalidation when scripts modify the model during a loan.
    pub invalidate_plot: bool,
}
fn fail(err: impl std::fmt::Display) -> String {
    err.to_string()
}
fn placed_solids(
    design: &Design,
    lookup: MaterialLookup,
) -> Result<Vec<(usize, DesignSolid)>, String> {
    let mut instances = BTreeMap::new();
    let root = design.root_component_key();
    instances.insert(root, vec![(Vec::new(), Matrix4::IDENTITY)]);
    for path in design.component_all_occurrences(root).map_err(fail)? {
        let component = design.occurrence_component(&path).map_err(fail)?;
        let matrix = Matrix4::from_array(&design.occurrence_transform2(&path).map_err(fail)?)
            .map_err(fail)?;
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
                design.body_material(k).map_err(fail)?,
            )
        } else {
            (
                format!("solid-{n}"),
                design.component_material(*component).map_err(fail)?,
            )
        };
        let material = lookup(&name);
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
    /// Rebind entities when design geometry or material assignments change.
    ///
    /// # Errors
    /// Returns any failure reading the saved setup or resolving model geometry.
    pub fn refresh(&mut self, doc: &Document, lookup: MaterialLookup) -> Result<bool, String> {
        let design = doc.design();
        let rev = design.state_revision();
        if self.revision == Some(rev) {
            return Ok(false);
        }
        let (indices, solids): (Vec<_>, Vec<_>) =
            placed_solids(design, lookup)?.into_iter().unzip();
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
        Ok(true)
    }
}

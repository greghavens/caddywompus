//! Control nets in the native timeline. An edit operates on a detached
//! collection, then replaces the whole form in a single document operation.

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::FeatureGeometry;
use crate::journal::Op;
use crate::types::EntryKey;
use cw_features::FeatureClass;
use cw_tspline::{BodiesOwner, FormFeatureHandle, TsplineBodies};
use serde::{Deserialize, Serialize};

/// Stored control-net data and per-body presentation of a form feature.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FormBodyData {
    text: String,
    name: String,
    visible: bool,
    display: i32,
}

pub(crate) fn load_form(id: u64, stored: &[FormBodyData]) -> DesignResult<TsplineBodies> {
    let handle = FormFeatureHandle::new(
        u32::try_from(id).map_err(|_| DesignError::bad_call("form index out of range"))?,
    );
    let mut collection = TsplineBodies::new(
        cw_tspline::Design::new(false),
        BodiesOwner::FormFeature(handle),
    );
    for record in stored {
        collection
            .add_by_tsm_description(Some(&record.text))
            .map_err(|e| DesignError::bad_call(e.message()))?;
    }
    for (body, record) in collection.bodies_mut().iter_mut().zip(stored) {
        body.set_display_mode(cw_tspline::DisplayMode::from_raw(record.display));
        body.set_is_light_bulb_on(record.visible);
        if body.name() != record.name
            && let (_, Some(e)) = body.set_name(Some(&record.name))
        {
            return Err(DesignError::bad_call(e.message()));
        }
    }
    Ok(collection)
}

fn prepare(id: u64, collection: &TsplineBodies) -> DesignResult<Vec<FormBodyData>> {
    let stored: Vec<_> = collection
        .bodies()
        .iter()
        .map(|b| {
            Ok(FormBodyData {
                name: b.name().to_owned(),
                visible: b.is_light_bulb_on(),
                display: b.display_mode() as i32,
                text: b
                    .get_tsm_description()
                    .map_err(|e| DesignError::bad_call(e.message()))?,
            })
        })
        .collect::<DesignResult<_>>()?;
    // Validate the exact serialised forms that the history will rebuild.
    for b in load_form(id, &stored)?.bodies() {
        b.cage()
            .limit_brep()
            .map_err(|e| DesignError::bad_call(e.message()))?;
    }
    Ok(stored)
}

impl Design {
    /// Place a form at the timeline marker. The collection may be empty when
    /// entering the editor for the first time.
    ///
    /// # Errors
    /// Direct modelling or invalid limit surfaces.
    pub fn add_form(&mut self, forms: &TsplineBodies) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let data = prepare(self.state.next_index, forms)?;
            self.add_feature_with_geometry(
                FeatureClass::Form,
                &[],
                &[],
                FeatureGeometry::Form(data),
            )
        })
    }

    /// Open the control nets for editing independently of the derived solids.
    ///
    /// # Errors
    /// A stale entry, another feature class or damaged cage data.
    pub fn form_bodies(&self, feature: EntryKey) -> DesignResult<TsplineBodies> {
        api(|| {
            let id = self.entry_index(feature)?;
            let Some(FeatureGeometry::Form(bodies)) = self.state.feature_geometry.get(&id) else {
                return Err(DesignError::bad_call("expected a form feature"));
            };
            load_form(id, bodies)
        })
    }

    /// Close a form edit as one undo step. A rejected edit leaves its
    /// previously computed solids intact.
    ///
    /// # Errors
    /// Stale or inactive feature or a cage whose boundaries cannot be sewn.
    pub fn update_form(&mut self, feature: EntryKey, forms: &TsplineBodies) -> DesignResult<bool> {
        api(|| {
            self.timeline_check()?;
            let id = self.entry_index(feature)?;
            if !self
                .component_entries(self.active_component())?
                .contains(&feature)
            {
                return Err(DesignError::bad_call(
                    "the form must belong to the active component",
                ));
            }
            let Some(FeatureGeometry::Form(prior)) = self.state.feature_geometry.get(&id) else {
                return Err(DesignError::bad_call("expected a form feature"));
            };
            let contents = prepare(id, forms)?;
            if prior != &contents {
                self.commit(
                    "edit form",
                    true,
                    vec![Op::ChangeForm {
                        entry: id,
                        contents,
                    }],
                )?;
            }
            Ok(true)
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::{Matrix4, Point3, Vector3};
    #[test]
    fn form_edits_rebuild_native_geometry_and_round_trip_the_cage() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        let source = load_form(1, &[])?;
        let form = d.add_form(&source)?;
        assert!(d.component_bodies(root)?.is_empty());
        let mut edit = d.form_bodies(form)?;
        let box_input = edit
            .create_box_input(
                Some(Point3::ORIGIN),
                Some(Vector3::X),
                Some(Vector3::Y),
                2.,
                3.,
                4.,
            )
            .unwrap();
        edit.add_by_shape_input(Some(&cw_tspline::ShapeInput::Box(box_input)))
            .unwrap();
        let first = &mut edit.bodies_mut()[0];
        assert!(first.set_name(Some("Housing")).0);
        for edge in first.cage().edges().map(|e| e.id()).collect::<Vec<_>>() {
            assert!(first.set_edge_is_creased(edge, true).0);
        }
        d.update_form(form, &edit)?;
        let keys = d.component_bodies(root)?;
        assert_eq!(d.feature_bodies(form)?, keys);
        let check = |d: &Design, x: f64| {
            let parts = d.solid_bodies();
            assert_eq!(parts.len(), 1);
            assert!((parts[0].volume(1e-5).unwrap() - 24.).abs() < 1e-4);
            assert!((parts[0].bounding_box().min.x - x).abs() < 1e-5);
        };
        let before = d.solid_bodies()[0].bounding_box().min.x;
        let mut request = d.form_bodies(form)?;
        assert_eq!(request.bodies()[0].name(), "Housing");
        let matrix = Matrix4::from_translation(Vector3::new(3., 0., 0.));
        assert!(request.bodies_mut()[0].transform(&matrix).0);
        d.update_form(form, &request)?;
        assert_eq!(d.component_bodies(root)?, keys);
        check(&d, before + 3.);
        d.undo()?;
        check(&d, before);
        d.redo()?;
        let restored = crate::document::import_f3d_bytes(&crate::document::export_f3d_bytes(&d)?)?;
        assert_eq!(
            restored
                .form_bodies(restored.component_entries(restored.root_component_key())?[0])?
                .bodies()[0]
                .name(),
            "Housing"
        );
        check(&restored, before + 3.);
        Ok(())
    }
}

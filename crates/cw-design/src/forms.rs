//! Control nets in the native timeline. An edit operates on a detached
//! collection, then replaces the whole form in a single document operation.

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::FeatureGeometry;
use crate::journal::Op;
use crate::types::{ComponentKey, EntryKey};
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
    load_collection(Some(id), stored)
}
fn load_collection(id: Option<u64>, stored: &[FormBodyData]) -> DesignResult<TsplineBodies> {
    let mut collection = if let Some(id) = id {
        let handle = FormFeatureHandle::new(
            u32::try_from(id).map_err(|_| DesignError::bad_call("form index out of range"))?,
        );
        TsplineBodies::new(
            cw_tspline::Design::new(false),
            BodiesOwner::FormFeature(handle),
        )
    } else {
        TsplineBodies::new(cw_tspline::Design::new(true), BodiesOwner::Component)
    };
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

impl crate::state::State {
    fn direct_nets(&self, c: u64) -> Vec<FormBodyData> {
        self.direct_bodies
            .iter()
            .filter(|b| b.component == c)
            .filter_map(|b| self.frozen_forms.get(&(b.source, b.ordinal)).cloned())
            .collect()
    }
    pub(crate) fn apply_direct_forms(
        &mut self,
        c: u64,
        stored: &[FormBodyData],
    ) -> DesignResult<()> {
        if self.parametric() || !self.component_live(c) {
            return Err(DesignError::bad_call("expected a direct component"));
        }
        let nets = load_collection(None, stored)?;
        let mut shapes = nets
            .bodies()
            .iter()
            .map(|b| {
                b.cage()
                    .limit_brep()
                    .map_err(|e| DesignError::bad_call(e.message()))
            })
            .collect::<DesignResult<Vec<_>>>()?
            .into_iter()
            .zip(stored);
        self.direct_bodies.retain(|r| {
            let key = (r.source, r.ordinal);
            if r.component != c || !self.frozen_forms.contains_key(&key) {
                return true;
            }
            if let Some((solid, definition)) = shapes.next() {
                self.frozen.insert(key, solid);
                self.frozen_forms.insert(key, definition.clone());
                true
            } else {
                self.baked_bodies = self.baked_bodies.saturating_sub(1);
                self.frozen.remove(&key);
                self.frozen_forms.remove(&key);
                self.body_bulbs.remove(&key);
                false
            }
        });
        for (solid, definition) in shapes {
            let source = self.alloc();
            self.frozen.insert((source, 0), solid);
            self.frozen_forms.insert((source, 0), definition.clone());
            self.direct_bodies.push(crate::state::DirectBody {
                source,
                ordinal: 0,
                component: c,
                extent: None,
            });
            self.baked_bodies += 1;
        }
        Ok(())
    }
}
impl Design {
    /// Body handles corresponding to the active direct control nets in component order.
    ///
    /// # Errors
    /// The component belongs to a different document or no longer exists.
    pub fn component_form_keys(
        &self,
        component: ComponentKey,
    ) -> DesignResult<Vec<crate::BodyKey>> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self
                .state
                .direct_bodies
                .iter()
                .filter(|r| {
                    r.component == c && self.state.frozen_forms.contains_key(&(r.source, r.ordinal))
                })
                .map(|r| self.body_key(r.source, r.ordinal))
                .collect())
        })
    }

    /// Direct control cages belonging to a component. The collection is read-only in history mode.
    ///
    /// # Errors
    /// Unknown component or unreadable control net.
    pub fn component_forms(&self, component: ComponentKey) -> DesignResult<TsplineBodies> {
        api(|| {
            let c = self.component_index(component)?;
            if self.state.parametric() {
                return Ok(TsplineBodies::new(
                    cw_tspline::Design::new(false),
                    BodiesOwner::Component,
                ));
            }
            load_collection(None, &self.state.direct_nets(c))
        })
    }
    /// Replace the direct component control nets in one undoable change.
    ///
    /// # Errors
    /// Unknown component, parametric design or invalid control net.
    pub fn update_component_forms(
        &mut self,
        component: ComponentKey,
        forms: &TsplineBodies,
    ) -> DesignResult<bool> {
        api(|| {
            let c = self.component_index(component)?;
            if self.state.parametric() {
                return Err(DesignError::bad_call("expected a direct design"));
            }
            let contents = prepare(0, forms)?;
            if self.state.direct_nets(c) != contents {
                self.commit(
                    "edit form",
                    true,
                    vec![Op::SetDirectForms {
                        component: c,
                        contents,
                    }],
                )?;
            }
            Ok(true)
        })
    }

    /// Apply the active component's pending control nets as one edit.
    ///
    /// # Errors
    /// The target component changed, the feature is stale or the nets are invalid.
    pub fn finish_form_edit(
        &mut self,
        owner: ComponentKey,
        feature: Option<EntryKey>,
        forms: &TsplineBodies,
    ) -> DesignResult<()> {
        if owner != self.active_component() {
            return Err(DesignError::bad_call("Activate the component being edited"));
        }
        if forms.owner() == BodiesOwner::Component {
            self.update_component_forms(owner, forms)?;
        } else if let Some(key) = feature {
            self.update_form(key, forms)?;
        } else if forms.count() > 0 {
            self.add_form(forms)?;
        }
        Ok(())
    }

    /// Build a recovery revision without closing the live form editor.
    ///
    /// # Errors
    /// History cannot be replayed or the pending edit cannot be applied.
    pub fn snapshot_with_form(
        &self,
        owner: ComponentKey,
        feature: Option<EntryKey>,
        forms: &TsplineBodies,
    ) -> DesignResult<Self> {
        let component = self.component_index(owner)?;
        let entry = feature.map(|key| self.entry_index(key)).transpose()?;
        let mut copy = Self::from_history(*self.seed(), self.history().to_vec())?;
        copy.set_root_id(self.root_id());
        // Keys belong to one live design. Rebind their journal indices after replay.
        let target = entry.map(|index| copy.state.entry_key(index));
        copy.finish_form_edit(copy.component_key(component), target, forms)?;
        Ok(copy)
    }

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
    fn a_base_feature_retains_a_solid_after_history_is_baked() -> DesignResult<()> {
        use crate::geometry::{PrimitiveShape, SketchPlane};
        use crate::types::DesignType;
        let mut d = Design::new_parametric();
        let root = d.root_component_key();
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["4 cm", "3 cm", "2 cm"],
            3,
        )?;
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["1 cm", "1 cm", "4 cm"],
            1,
        )?;
        let expected = d.solid_bodies()[0].volume(1e-6).unwrap();
        assert!((expected - 22.).abs() < 1e-5);
        for _ in 0..2 {
            d.set_design_type(DesignType::Direct)?;
            assert_eq!(d.component_bodies(root)?.len(), 1);
            assert_eq!(d.component_forms(root)?.count(), 0);
            let working = d.create_working_model(root)?;
            let parts = working.solid_bodies();
            assert_eq!(parts.len(), 1);
            assert!((parts[0].volume(1e-6).unwrap() - expected).abs() < 1e-5);
            let body = d.component_bodies(root)?[0];
            assert!((d.computed_brep(body).unwrap().volume(1e-6).unwrap() - expected).abs() < 1e-5);
            d.set_design_type(DesignType::Parametric)?;
            assert_eq!(d.component_bodies(root)?.len(), 1);
            assert_eq!(d.solid_bodies().len(), 1);
            assert!((d.solid_bodies()[0].volume(1e-6).unwrap() - expected).abs() < 1e-5);
            d.set_marker_position(0)?;
            assert!(d.solid_bodies().is_empty());
            d.set_marker_position(1)?;
            let working = d.create_working_model(root)?;
            assert_eq!(working.solid_bodies().len(), 1);
        }
        Ok(())
    }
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
        use crate::types::DesignType;
        d.set_design_type(DesignType::Direct)?;
        check(&d, before + 3.);
        let mut nets = d.component_forms(root)?;
        assert_eq!(nets.count(), 1);
        let keys = d.component_bodies(root)?;
        assert!(nets.bodies_mut()[0].transform(&matrix).0);
        d.update_component_forms(root, &nets)?;
        check(&d, before + 6.);
        assert_eq!(d.component_bodies(root)?, keys);
        d.undo()?;
        check(&d, before + 3.);
        d.redo()?;
        d.set_design_type(DesignType::Parametric)?;
        check(&d, before + 6.);
        assert_eq!(d.component_bodies(root)?.len(), 1);
        let reopened = crate::document::import_f3d_bytes(&crate::document::export_f3d_bytes(&d)?)?;
        check(&reopened, before + 6.);

        Ok(())
    }
}

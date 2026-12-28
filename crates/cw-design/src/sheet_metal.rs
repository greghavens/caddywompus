//! Associative sheet-metal designs. Timeline entries store sketch and edge
//! selections plus model parameters. The folded and flat solids share one
//! sheet-metal history rebuilt from these inputs.
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::{FeatureGeometry, SketchPlane, SketchProfile, profiles_of};
use crate::types::EntryKey;
use cw_brep::BRepBody;
use cw_features::{Component, FeatureClass, ValueInput};
use cw_sheetmetal::{
    body::SheetBody,
    enums::FlangeOrientations,
    flanges::{FlangeFeatureInput, FlangeFeatures},
    flatpattern::{ComponentFlatPattern, FlatPattern},
    rules::SheetMetalRules,
};
use serde::{Deserialize, Serialize};

/// The placement of a base flange relative to its profile plane.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SheetSide {
    /// Along the plane normal.
    Positive,
    /// Against the plane normal.
    Negative,
    /// Half the thickness on either side.
    Centered,
}

const GAUGE: &str = "Thickness";
const RADIUS: &str = "BendRadius";
const HEIGHT: &str = "Height";
const ANGLE: &str = "BendAngle";
fn bad(message: impl std::fmt::Display) -> DesignError {
    DesignError::bad_call(message.to_string())
}
fn value(values: &[(String, f64)], name: &str) -> DesignResult<f64> {
    values
        .iter()
        .find(|(k, v)| k == name && v.is_finite())
        .map(|(_, v)| *v)
        .ok_or_else(|| bad("invalid flange dimension"))
}

/// One independent sheet, including its material rule and the live bend graph.
pub(crate) struct Folded {
    features: FlangeFeatures,
}
impl Folded {
    pub(crate) fn base(
        plane: &SketchPlane,
        region: &SketchProfile,
        side: SheetSide,
        values: &[(String, f64)],
    ) -> DesignResult<Self> {
        if !region.voids.is_empty() {
            return Err(bad("select a closed region without inner loops"));
        }
        let thickness = value(values, GAUGE)?;
        let radius = value(values, RADIUS)?;
        if thickness <= 0. || radius < 0. {
            return Err(bad("invalid sheet thickness or bend radius"));
        }
        let library = SheetMetalRules::library();
        let template = library
            .default_rule()
            .or_else(|| library.item(0))
            .ok_or_else(|| bad("missing sheet metal rule"))?;
        let rules = SheetMetalRules::design("Sheet");
        let rule = rules.add_by_copy(&template, "Sheet").map_err(bad)?;
        rule.thickness().set_value(thickness).map_err(bad)?;
        rule.bend_radius().set_value(radius).map_err(bad)?;
        let mut features = FlangeFeatures::new();
        features.set_active_rule(Some(rule));
        let mut component = Component::new();
        let profile = component.add_profile(crate::feature_bridge::profile_geometry(
            plane,
            &region.outer,
        ));
        let mut input = features
            .create_base_flange_input(&component, vec![profile])
            .map_err(bad)?;
        input.set_orientation(match side {
            SheetSide::Positive => FlangeOrientations::SideOne,
            SheetSide::Negative => FlangeOrientations::SideTwo,
            SheetSide::Centered => FlangeOrientations::Centered,
        });
        features.add(FlangeFeatureInput::Base(input)).map_err(bad)?;
        let sheet = Self { features };
        sheet.body()?;
        Ok(sheet)
    }
    fn body(&self) -> DesignResult<SheetBody> {
        self.features
            .timeline()
            .bodies()
            .into_iter()
            .next()
            .ok_or_else(|| bad("the sheet could not be formed"))
    }
    pub(crate) fn shape(&self) -> Option<BRepBody> {
        crate::geometry::copy_body(self.body().ok()?.brep())
    }
    pub(crate) fn bend(
        &mut self,
        edges: &[usize],
        flipped: bool,
        values: &[(String, f64)],
    ) -> DesignResult<()> {
        let body = self.body()?;
        let available = body.edges();
        let picked = edges
            .iter()
            .map(|&i| {
                available
                    .get(i)
                    .copied()
                    .ok_or_else(|| bad("the flange edge no longer exists"))
            })
            .collect::<DesignResult<Vec<_>>>()?;
        let height = value(values, HEIGHT)?;
        let angle = value(values, ANGLE)?;
        if height <= 0. || picked.is_empty() {
            return Err(bad("select a flange edge and positive height"));
        }
        let mut request = self
            .features
            .create_edge_flange_input(picked, Some(ValueInput::Real(height)));
        request.set_angle(ValueInput::Real(angle));
        request.set_is_flipped(flipped);
        self.features
            .add(FlangeFeatureInput::Edge(request))
            .map_err(bad)?;
        self.body()?;
        Ok(())
    }
    fn unfold(&self, face: Option<usize>) -> DesignResult<FlatPattern> {
        let sheet = self.body()?;
        let anchor = match face {
            Some(i) => sheet.faces().get(i).copied(),
            None => sheet.largest_face(),
        };
        let mut product = ComponentFlatPattern::with_timeline(&self.features.timeline());
        product.create_flat_pattern(anchor).cloned().map_err(bad)
    }
}

impl Design {
    fn flange_inputs(&self, roles: &[&str], text: &[&str]) -> DesignResult<Vec<(String, f64)>> {
        roles
            .iter()
            .zip(text)
            .map(|(&role, s)| {
                let units = if role == ANGLE { "rad" } else { "cm" };
                Ok((role.to_owned(), self.evaluate_expression(s, units)?))
            })
            .collect()
    }

    fn sheet_region(
        &self,
        sketch: u64,
        profile: usize,
    ) -> DesignResult<(SketchPlane, SketchProfile)> {
        let state = &self.state;
        let g = state
            .sketches
            .sketches
            .get(&sketch)
            .filter(|_| {
                !state.is_rolled_back(sketch) && state.entry(sketch).is_some_and(|e| !e.suppressed)
            })
            .ok_or_else(|| bad("missing base flange sketch"))?;
        let region = profiles_of(&g.sketch)
            .into_iter()
            .nth(profile)
            .ok_or_else(|| bad("missing base flange profile"))?;
        Ok((g.frame.into(), region))
    }

    /// Add a sheet body from a closed sketch profile. Bare lengths use the design unit.
    ///
    /// # Errors
    /// An unavailable sketch, open profile or invalid thickness or bend radius.
    pub fn add_base_flange(
        &mut self,
        sketch: EntryKey,
        profile: usize,
        thickness: &str,
        bend_radius: &str,
        side: SheetSide,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let sketch = self.section_sketch(sketch)?;
            let (plane, region) = self.sheet_region(sketch, profile)?;
            let inputs = [thickness, bend_radius];
            let roles = [GAUGE, RADIUS];
            Folded::base(&plane, &region, side, &self.flange_inputs(&roles, &inputs)?)?;
            self.add_feature_with_geometry(
                FeatureClass::Flange,
                &roles,
                &inputs,
                FeatureGeometry::BaseFlange {
                    sketch,
                    profile,
                    side,
                },
            )
        })
    }

    fn folded_sheet(&self, index: u64) -> DesignResult<Folded> {
        let mut steps = Vec::new();
        let mut id = index;
        let mut seen = std::collections::BTreeSet::new();
        let mut sheet = loop {
            if !seen.insert(id)
                || self.state.is_rolled_back(id)
                || self.state.entry(id).is_none_or(|e| e.suppressed)
            {
                return Err(bad("missing upstream flange"));
            }
            let params = self.state.entry_parameters(id);
            match self.state.feature_geometry.get(&id) {
                Some(FeatureGeometry::BaseFlange {
                    sketch,
                    profile,
                    side,
                }) => {
                    let (plane, region) = self.sheet_region(*sketch, *profile)?;
                    break Folded::base(&plane, &region, *side, &params)?;
                }
                Some(FeatureGeometry::EdgeFlange {
                    source,
                    edges,
                    flipped,
                    ..
                }) => {
                    steps.push((edges, *flipped, params));
                    id = *source;
                }
                _ => return Err(bad("expected a sheet metal feature")),
            }
        };
        for (edges, flipped, values) in steps.into_iter().rev() {
            sheet.bend(edges, flipped, &values)?;
        }
        Ok(sheet)
    }

    /// The last flange that owns the selected body's bend history.
    ///
    /// # Errors
    /// Body is unavailable, modified by an unrelated feature or has no sheet history.
    pub fn sheet_metal_source(&self, body: usize) -> DesignResult<EntryKey> {
        api(|| {
            let key = *self
                .solid_body_keys()
                .get(&body)
                .ok_or_else(|| bad("select a sheet body"))?;
            let component = self.solid_body_components()[body];
            if component != self.active_component() {
                return Err(bad("activate the sheet's component"));
            }
            let mut source = key.source();
            let mut found = false;
            for entry in self
                .state
                .entries
                .iter()
                .take(self.state.marker)
                .filter(|e| !e.suppressed && e.component == self.state.active_component())
            {
                if entry.index == source {
                    found = true;
                    continue;
                }
                if !found {
                    continue;
                }
                if let Some(FeatureGeometry::EdgeFlange { source: parent, .. }) =
                    self.state.feature_geometry.get(&entry.index)
                    && *parent == source
                {
                    source = entry.index;
                    continue;
                }
                if self
                    .state
                    .modified_bodies(entry.index)
                    .contains(&(key.source(), key.ordinal()))
                {
                    return Err(bad("sheet topology has been changed by a solid operation"));
                }
            }
            if !found
                || !matches!(
                    self.state.feature_geometry.get(&source),
                    Some(FeatureGeometry::BaseFlange { .. } | FeatureGeometry::EdgeFlange { .. })
                )
            {
                return Err(bad("select a sheet-metal body"));
            }
            Ok(self.state.entry_key(source))
        })
    }

    fn sheet_body_slot(&self, source: u64) -> DesignResult<usize> {
        let body = self
            .solid_body_keys()
            .keys()
            .find(|&&b| {
                self.sheet_metal_source(b)
                    .is_ok_and(|e| self.entry_index(e).ok() == Some(source))
            })
            .copied()
            .ok_or_else(|| bad("select the current flange"))?;
        self.local_body(body)
    }

    /// Full-width edge flanges on the previous sheet feature, as one timeline edit.
    /// Edge slots use the folded body's edge order. Angles accept unit expressions.
    ///
    /// # Errors
    /// A stale or suppressed seed, invalid geometry, dimensions or bend selection.
    pub fn add_edge_flange(
        &mut self,
        source: EntryKey,
        edges: &[usize],
        height: &str,
        angle: &str,
        flipped: bool,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let source = self.entry_index(source)?;
            let mut sheet = self.folded_sheet(source)?;
            let body = self.sheet_body_slot(source)?;
            let inputs = [height, angle];
            let roles = [HEIGHT, ANGLE];
            sheet.bend(edges, flipped, &self.flange_inputs(&roles, &inputs)?)?;
            self.add_feature_with_geometry(
                FeatureClass::Flange,
                &roles,
                &inputs,
                FeatureGeometry::EdgeFlange {
                    source,
                    body,
                    edges: edges.to_vec(),
                    flipped,
                },
            )
        })
    }

    /// Unfold an entry's sheet using a stationary face, or its largest wall.
    /// The returned pattern owns its geometry and bend-line information.
    ///
    /// # Errors
    /// Unavailable sheet, invalid face or a bend the kernel cannot unfold.
    pub fn flange_flat_pattern(
        &self,
        key: EntryKey,
        face: Option<usize>,
    ) -> DesignResult<FlatPattern> {
        api(|| self.folded_sheet(self.entry_index(key)?)?.unfold(face))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn edge_flange_replays_through_archive_and_flattening() -> DesignResult<()> {
        use crate::document::{export_f3d_bytes, import_f3d_bytes};
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let base = d.add_base_flange(k, 0, "2.5 mm", "2.5 mm", SheetSide::Positive)?;
        assert_eq!(d.sheet_metal_source(0)?, base);
        let sheet = d.folded_sheet(d.entry_index(base)?)?.body()?;
        let i = sheet
            .edges()
            .into_iter()
            .position(|edge| {
                sheet.edge_ends(edge).is_some_and(|(a, b)| {
                    (a.y - 6.).abs() < 1e-7
                        && (b.y - 6.).abs() < 1e-7
                        && a.z.abs() < 1e-7
                        && b.z.abs() < 1e-7
                })
            })
            .unwrap();
        let wall = d.add_edge_flange(base, &[i], "20 mm", "90 deg", false)?;
        assert_eq!(d.sheet_metal_source(0)?, wall);
        assert_eq!(d.solid_bodies().len(), 1);
        assert!((d.solid_bodies()[0].bounding_box().min.z + 1.75).abs() < 1e-6);
        let flat = d.flange_flat_pattern(wall, None)?;
        assert_eq!(flat.bend_line_edges().len(), 2);
        assert!((flat.flat_body().bounding_box().max.x - 10.).abs() < 1e-6);
        let length = d.entry_parameters(wall)[0];
        d.set_parameter_expression(length, "3 cm")?;
        let after = d.flange_flat_pattern(wall, None)?;
        assert!(
            (after.flat_body().bounding_box().max.y - flat.flat_body().bounding_box().max.y - 1.)
                .abs()
                < 1e-6
        );
        let restored = import_f3d_bytes(&export_f3d_bytes(&d)?)?;
        let rebuilt = restored.flange_flat_pattern(restored.sheet_metal_source(0)?, None)?;
        assert_eq!(rebuilt.bend_line_edges().len(), 2);
        assert_eq!(
            rebuilt.flat_body().bounding_box(),
            after.flat_body().bounding_box()
        );
        d.undo()?;
        d.undo()?;
        assert_eq!(d.sheet_metal_source(0)?, base);
        assert_eq!(d.solid_bodies()[0].faces().len(), 6);
        Ok(())
    }

    #[test]
    fn plate_rebuilds_with_thickness_and_undo() -> DesignResult<()> {
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY)?;
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])?;
        let base = d.add_base_flange(k, 0, "2 mm", "2 mm", SheetSide::Centered)?;
        let shape = d.solid_bodies();
        assert_eq!(shape.len(), 1);
        assert!((shape[0].volume(1e-7).unwrap() - 12.).abs() < 1e-7);
        assert!((shape[0].bounding_box().min.z + 0.1).abs() < 1e-7);
        let t = d.entry_parameters(base)[0];
        d.set_parameter_expression(t, "1 mm")?;
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - 6.).abs() < 1e-7);
        d.undo()?;
        assert!((d.solid_bodies()[0].volume(1e-7).unwrap() - 12.).abs() < 1e-7);
        Ok(())
    }
}

//! The design members that place sketches, draw their curves, add extrudes, holes and
//! circular patterns with their geometry, and read the solid bodies the timeline builds.

use std::cell::RefCell;

use cw_brep::BRepBody;
use cw_features::FeatureClass;

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::geometry::{
    BodyOperation, FeatureGeometry, LiveFeature, SketchCurve, SketchGeometry, SketchPlane,
    SketchProfile, build_bodies, exceeds,
};
use crate::journal::Op;
use crate::state::EntryData;
use crate::types::EntryKey;

/// Built bodies of one design state: the design uid, the state revision and the bodies.
type CachedBodies = (u64, u64, std::rc::Rc<Vec<BRepBody>>);

thread_local! {
    /// The bodies last built.
    static BODIES: RefCell<Vec<CachedBodies>> = const { RefCell::new(Vec::new()) };
}

impl Design {
    /// Adds a sketch on a plane at the marker.
    ///
    /// # Errors
    /// Code 3 in a direct design; code 3 for an empty explicit name.
    pub fn add_sketch_on_plane(
        &mut self,
        name: Option<&str>,
        plane: SketchPlane,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if name.is_some_and(str::is_empty) {
                return Err(DesignError::bad_call("a sketch name must not be empty"));
            }
            self.commit(
                "create sketch",
                true,
                vec![Op::AddSketchOnPlane {
                    name: name.map(str::to_owned),
                    plane,
                }],
            )?;
            let index = self
                .state
                .marker
                .checked_sub(1)
                .and_then(|at| self.state.entries.get(at))
                .map(|e| e.index)
                .ok_or_else(|| DesignError::internal("the sketch was not added"))?;
            Ok(self.state.entry_key(index))
        })
    }

    /// The plane and curves of a sketch entry.
    ///
    /// # Errors
    /// Code 3 for a stale or non-sketch entry.
    pub fn sketch_geometry(&self, sketch: EntryKey) -> DesignResult<SketchGeometry> {
        api(|| {
            let index = self.sketch_index(sketch)?;
            Ok(self
                .state
                .sketch_geometry
                .get(&index)
                .cloned()
                .unwrap_or_default())
        })
    }

    /// Adds a curve to a sketch: one undo step.
    ///
    /// # Errors
    /// Code 3 for a stale or non-sketch entry or a degenerate curve.
    pub fn add_sketch_curve(&mut self, sketch: EntryKey, curve: SketchCurve) -> DesignResult<()> {
        api(|| {
            let index = self.sketch_index(sketch)?;
            let degenerate = match curve {
                SketchCurve::Line { start, end } => {
                    !exceeds((start[0] - end[0]).hypot(start[1] - end[1]), 1e-9)
                }
                SketchCurve::Circle { radius, .. } => !exceeds(radius, 1e-9),
            };
            if degenerate {
                return Err(DesignError::bad_call("the curve has no size"));
            }
            self.commit(
                "sketch curve",
                true,
                vec![Op::AddSketchCurve {
                    sketch: index,
                    curve,
                }],
            )
        })
    }

    /// The profiles of a sketch, in the sketch layer's order.
    ///
    /// # Errors
    /// Code 3 for a stale or non-sketch entry.
    pub fn sketch_profiles(&self, sketch: EntryKey) -> DesignResult<Vec<SketchProfile>> {
        Ok(self.sketch_geometry(sketch)?.profiles())
    }

    /// Adds an extrude of a sketch profile by a distance expression: one undo step.
    ///
    /// # Errors
    /// Code 3 for a stale or non-sketch entry, a profile index out of range or a distance
    /// that does not evaluate to a length.
    pub fn add_extrude(
        &mut self,
        sketch: EntryKey,
        profile: usize,
        distance: &str,
        operation: BodyOperation,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            let index = self.sketch_index(sketch)?;
            if profile >= self.sketch_profiles(sketch)?.len() {
                return Err(DesignError::bad_call("the sketch has no such profile"));
            }
            self.add_feature_with_geometry(
                FeatureClass::Extrude,
                &["AlongDistance", "TaperAngle"],
                &[distance, "0 deg"],
                FeatureGeometry::Extrude {
                    sketch: index,
                    profile,
                    operation,
                },
            )
        })
    }

    /// Adds a simple hole at a point, drilled along a direction: one undo step.
    ///
    /// # Errors
    /// Code 3 for a zero direction or expressions that do not evaluate to lengths.
    pub fn add_hole(
        &mut self,
        point: [f64; 3],
        direction: [f64; 3],
        diameter: &str,
        depth: &str,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if !exceeds(direction.iter().map(|c| c * c).sum::<f64>(), 1e-24) {
                return Err(DesignError::bad_call("the hole direction has no length"));
            }
            self.add_feature_with_geometry(
                FeatureClass::Hole,
                &["HoleDepth", "HoleDiameter", "TipAngle"],
                &[depth, diameter, "118 deg"],
                FeatureGeometry::Hole { point, direction },
            )
        })
    }

    /// Adds a circular pattern of feature entries around an axis: one undo step.
    ///
    /// # Errors
    /// Code 3 for no features, a stale or non-feature entry, a zero axis, or expressions
    /// that do not evaluate.
    pub fn add_circular_pattern(
        &mut self,
        features: &[EntryKey],
        origin: [f64; 3],
        axis: [f64; 3],
        quantity: &str,
        angle: &str,
    ) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if features.is_empty() {
                return Err(DesignError::bad_call("a pattern needs features"));
            }
            if !exceeds(axis.iter().map(|c| c * c).sum::<f64>(), 1e-24) {
                return Err(DesignError::bad_call("the pattern axis has no length"));
            }
            let mut indexes = Vec::with_capacity(features.len());
            for key in features {
                let index = self.entry_index(*key)?;
                if !matches!(
                    self.state.entry(index).map(|e| &e.data),
                    Some(EntryData::Feature { .. })
                ) {
                    return Err(DesignError::bad_call("the entry is not a feature"));
                }
                indexes.push(index);
            }
            self.add_feature_with_geometry(
                FeatureClass::CircularPattern,
                &["countU", "TotalAngle"],
                &[quantity, angle],
                FeatureGeometry::CircularPattern {
                    features: indexes,
                    origin,
                    axis,
                },
            )
        })
    }

    /// The solid bodies the live timeline builds, in build order.
    #[must_use]
    pub fn solid_bodies(&self) -> std::rc::Rc<Vec<BRepBody>> {
        let key = (self.state.uid, self.state.revision);
        if let Some(found) = BODIES.with(|cache| {
            cache
                .borrow()
                .iter()
                .find(|(u, r, _)| (*u, *r) == key)
                .map(|(_, _, b)| b.clone())
        }) {
            return found;
        }
        let live: Vec<LiveFeature<'_>> = self
            .state
            .entries
            .iter()
            .take(self.state.marker)
            .filter(|e| !e.suppressed)
            .filter_map(|e| {
                let geometry = self.state.feature_geometry.get(&e.index)?;
                Some(LiveFeature {
                    index: e.index,
                    geometry,
                    parameters: self.state.entry_parameters(e.index),
                })
            })
            .collect();
        let state = &self.state;
        let lookup = |index: u64| -> Option<SketchGeometry> {
            matches!(
                state.entry(index).map(|e| &e.data),
                Some(EntryData::Sketch { .. })
            )
            .then(|| {
                state
                    .sketch_geometry
                    .get(&index)
                    .cloned()
                    .unwrap_or_default()
            })
        };
        let bodies = std::rc::Rc::new(build_bodies(&live, &lookup));
        BODIES.with(|cache| {
            let mut cache = cache.borrow_mut();
            cache.retain(|(u, _, _)| *u != key.0);
            cache.push((key.0, key.1, bodies.clone()));
            // Only the designs drawn recently stay cached.
            if cache.len() > 8 {
                cache.remove(0);
            }
        });
        bodies
    }

    /// The geometric inputs of a feature entry, when it has them.
    ///
    /// # Errors
    /// Code 3 for a stale entry.
    pub fn feature_geometry(&self, entry: EntryKey) -> DesignResult<Option<FeatureGeometry>> {
        api(|| {
            let index = self.entry_index(entry)?;
            Ok(self.state.feature_geometry.get(&index).cloned())
        })
    }

    /// Adds a feature with its parameter roles and expressions and attaches its geometry,
    /// as one undo step; the new entry.
    fn add_feature_with_geometry(
        &mut self,
        class: FeatureClass,
        roles: &[&str],
        expressions: &[&str],
        geometry: FeatureGeometry,
    ) -> DesignResult<EntryKey> {
        self.commit(
            &format!("create {}", class.default_name()),
            true,
            vec![
                Op::AddFeature {
                    class: class.index(),
                    roles: roles.iter().map(|r| (*r).to_owned()).collect(),
                    expressions: expressions.iter().map(|e| (*e).to_owned()).collect(),
                },
                Op::AttachGeometry(geometry),
            ],
        )?;
        let index = self
            .state
            .marker
            .checked_sub(1)
            .and_then(|at| self.state.entries.get(at))
            .map(|e| e.index)
            .ok_or_else(|| DesignError::internal("the feature was not added"))?;
        Ok(self.state.entry_key(index))
    }

    /// The index of a live sketch entry.
    fn sketch_index(&self, sketch: EntryKey) -> DesignResult<u64> {
        let index = self.entry_index(sketch)?;
        match self.state.entry(index).map(|e| &e.data) {
            Some(EntryData::Sketch { .. }) => Ok(index),
            _ => Err(DesignError::bad_call("the entry is not a sketch")),
        }
    }
}

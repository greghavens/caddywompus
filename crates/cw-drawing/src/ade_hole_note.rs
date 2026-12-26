//! The hole-and-thread-note step: one note per hole or thread feature on each view.

use crate::ade::GeometryType;
use crate::ade_constraint::{
    ConstraintKind, DimensionRecipe, FungibleConstraint, HoleAndThreadNote,
};
use crate::ade_engine::EngineViewData;
use std::collections::BTreeMap;

/// The hole-note step's footprint bit.
pub const HOLE_NOTE_FOOTPRINT: u64 = 0x2000_0000;

/// The hole-note step's default priority.
pub const HOLE_NOTE_PRIORITY: i64 = 3500;

/// Run the hole-note step on every view until the recipe is full: the circles and arcs of
/// each hole or thread feature, in feature order, become one note.
pub fn run_hole_note_step(views: &[EngineViewData], recipe: &mut DimensionRecipe, priority: i64) {
    for v in 0..views.len() {
        if recipe.is_limit_reached() {
            break;
        }
        let mut by_feature: BTreeMap<u32, (crate::ade::CurveFeature, Vec<usize>)> = BTreeMap::new();
        for (i, c) in views[v].view.curves.iter().enumerate() {
            if c.geometry_type() != GeometryType::CircArc {
                continue;
            }
            let Some(f) = c.feature else {
                continue;
            };
            by_feature
                .entry(f.id())
                .or_insert((f, Vec::new()))
                .1
                .push(i);
        }
        for (_, (feature, curves)) in by_feature {
            let mut c = FungibleConstraint::new(ConstraintKind::HoleNote(HoleAndThreadNote {
                view: v,
                curves,
                feature,
            }));
            c.priority = priority;
            c.set_footprint(&[HOLE_NOTE_FOOTPRINT, 0, 0, 0]);
            recipe.add_dimension(views, c, None);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ade::{CurveFeature, CurveShape, EngineView, PointRole, ViewCurve, ViewPoint};
    use crate::ade_constraint::RecipeSettings;
    use crate::projection::{CurveOrigin, EdgeCurve3};
    use cw_math::{Point2, Vector3};

    fn circle(x: f64, feature: Option<CurveFeature>) -> ViewCurve {
        ViewCurve {
            origin: CurveOrigin::Silhouette {
                body: 0,
                face: cw_topology::FaceId::new(0),
            },
            shape: CurveShape::CircArc {
                center: Point2::new(x, 0.0),
                radius: 1.0,
                start: Point2::new(x + 1.0, 0.0),
                end: Point2::new(x + 1.0, 0.0),
                closed: true,
            },
            model: EdgeCurve3::Line {
                start: [x, 0.0, 0.0],
                end: [x, 0.0, 0.0],
            },
            visible: true,
            center: Some(ViewPoint {
                position: [x, 0.0, 0.0],
                curve: 0,
                role: PointRole::Center,
                vertex: None,
            }),
            feature,
        }
    }

    #[test]
    fn the_circles_of_each_feature_become_one_note_in_feature_order() {
        let curves = vec![
            circle(0.0, Some(CurveFeature::Hole(7))),
            circle(5.0, Some(CurveFeature::Thread(3))),
            circle(10.0, Some(CurveFeature::Hole(7))),
            circle(15.0, None),
        ];
        let ev = EngineView {
            view: crate::drawing::ViewId(1),
            children: Vec::new(),
            curves,
            points: Vec::new(),
            direction: Vector3::new(0.0, 0.0, -1.0),
            features: std::collections::BTreeMap::new(),
            frame: crate::ade::identity_frame().0,
            placement: crate::ade::identity_frame().1,
            extent_cache: Default::default(),
        };
        let views = vec![EngineViewData {
            view: ev,
            parent: None,
            dims: Vec::new(),
            loops: None,
            sections: Vec::new(),
        }];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_hole_note_step(&views, &mut r, HOLE_NOTE_PRIORITY);
        let notes: Vec<Vec<usize>> = r
            .groups
            .iter()
            .map(|g| {
                let c = &r.constraints[g.members[0]];
                assert_eq!(c.footprint, [HOLE_NOTE_FOOTPRINT, 0, 0, 0]);
                assert_eq!(c.priority, HOLE_NOTE_PRIORITY);
                let ConstraintKind::HoleNote(n) = &c.kind else {
                    panic!("not a note");
                };
                n.curves.clone()
            })
            .collect();
        assert_eq!(notes, vec![vec![1], vec![0, 2]]);
    }

    fn hole(diameter: f64) -> crate::ade::FeatureData {
        crate::ade::FeatureData::Hole(crate::ade::HoleFeatureData {
            hole_type: crate::ade::HoleType::Simple,
            diameter,
            depth: 5.0,
            counterbore_diameter: 0.0,
            counterbore_depth: 0.0,
            countersink_diameter: 0.0,
            countersink_angle: 0.0,
            through: false,
            separate_thread_feature: false,
            threaded: false,
            thread: crate::ade::ThreadSpec {
                id: 0,
                designation: String::new(),
                class: String::new(),
                direction: String::new(),
                depth: 0.0,
                full_length: false,
                modeled: false,
            },
        })
    }

    #[test]
    fn notes_on_alike_holes_of_one_radius_become_one_group() {
        let curves = vec![
            circle(0.0, Some(CurveFeature::Hole(1))),
            circle(5.0, Some(CurveFeature::Hole(2))),
            circle(10.0, Some(CurveFeature::Hole(3))),
        ];
        let features = [(1, hole(2.0)), (2, hole(2.0)), (3, hole(2.5))]
            .into_iter()
            .collect();
        let ev = EngineView {
            view: crate::drawing::ViewId(1),
            children: Vec::new(),
            curves,
            points: Vec::new(),
            direction: Vector3::new(0.0, 0.0, -1.0),
            features,
            frame: crate::ade::identity_frame().0,
            placement: crate::ade::identity_frame().1,
            extent_cache: Default::default(),
        };
        let views = vec![EngineViewData {
            view: ev,
            parent: None,
            dims: Vec::new(),
            loops: None,
            sections: Vec::new(),
        }];
        let mut r = DimensionRecipe::new(RecipeSettings::default());
        run_hole_note_step(&views, &mut r, HOLE_NOTE_PRIORITY);
        assert_eq!(r.groups.len(), 3);
        crate::ade_modifiers::run_similar_holes(&views, &mut r);
        let members: Vec<usize> = r.groups.iter().map(|g| g.members.len()).collect();
        assert_eq!(members, vec![2, 1]);
    }
}

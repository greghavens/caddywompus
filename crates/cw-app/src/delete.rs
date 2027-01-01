//! Delete: takes what is picked out of the design as one step, after asking when more than
//! that would go or fail.

use crate::browser::NodeKind;
use crate::shell::{Shell, timeline_entity_id};
use crate::viewport::{self, Source};
use cw_design::construction::entity::ConstructionKey;
use cw_design::error::DesignResult;
use cw_design::types::{BodyKey, EntryKey, OccurrencePath};
use cw_design::{Design, DesignType};
use eframe::egui;
use std::collections::BTreeMap;

/// What a Delete takes out.
#[derive(Clone, Debug, Default, PartialEq)]
struct Doomed {
    /// Each goes with the entry that made it, or by itself where there is no history.
    bodies: Vec<BodyKey>,
    /// Bodies a new Remove takes out, so that what made them stays.
    removed: Vec<BodyKey>,
    occurrences: Vec<OccurrencePath>,
    entries: Vec<EntryKey>,
    constructions: Vec<ConstructionKey>,
}

/// What Delete asks before it goes on.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Question {
    /// Bodies of a split: take them out with a Remove, or delete what made them.
    Split(Box<Asked>),
    /// Features that would go too, by their names.
    Dependents(Box<Asked>, Vec<String>),
}

/// The deletion a question is about.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Asked {
    doomed: Doomed,
    /// The document it is picked in.
    document: crate::documents::DocId,
}

/// The answer to a question.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Answer {
    Remove,
    Delete,
    Cancel,
}

impl Doomed {
    /// The timeline entries that go, each once.
    fn makers(&self, design: &Design) -> Vec<EntryKey> {
        let mut out = Vec::new();
        let made = (self.bodies.iter()).filter_map(|b| design.body_timeline_object(*b).ok()?);
        for key in made.chain(self.entries.iter().copied()) {
            if !out.contains(&key) {
                out.push(key);
            }
        }
        out
    }

    /// Takes everything out as one step; what could not go is told.
    fn perform(&self, design: &mut Design) -> Vec<String> {
        let mut failures = Vec::new();
        let mut tell = |r: DesignResult<bool>| {
            if let Err(e) = r {
                failures.push(e.message().to_owned());
            }
        };
        let direct = design.design_type() == DesignType::Direct;
        let mut entries = self.makers(design);
        // Bodies without an entry of their own can only be taken out.
        let loose = self
            .bodies
            .iter()
            .copied()
            .filter(|b| !direct && matches!(design.body_timeline_object(*b), Ok(None)));
        let removed: Vec<BodyKey> = self.removed.iter().copied().chain(loose).collect();
        let done = design.as_one_change("Delete", |design| {
            if !removed.is_empty() {
                tell(remove_bodies(design, &removed));
            }
            if direct && !self.bodies.is_empty() {
                tell(design.delete_direct_bodies(&self.bodies));
            }
            for key in &self.constructions {
                tell(design.delete_construction(key));
            }
            // The inner ones first, whose paths lead through the outer ones; an instance seen
            // through several goes once.
            let mut paths = self.occurrences.clone();
            paths.sort_by_key(|p| std::cmp::Reverse(p.depth()));
            let mut gone = Vec::new();
            for path in paths {
                if gone.contains(&path.leaf()) {
                    continue;
                }
                gone.push(path.leaf());
                // One in a component that went with another is gone as well.
                if design.occurrence_exists(&path) {
                    tell(design.delete_occurrence(path));
                }
            }
            entries.retain(|k| design.entry_kind(*k).is_some());
            if !entries.is_empty() {
                match design.delete_objects(&entries) {
                    Ok(false) => tell(Err(cw_design::error::DesignError::bad_call(
                        "one of the items cannot be deleted",
                    ))),
                    r => tell(r),
                }
            }
            Ok(())
        });
        if let Err(e) = done {
            failures.push(e.message().to_owned());
        }
        failures
    }
}

/// Takes bodies out with a Remove in the component of each, which is active meanwhile.
fn remove_bodies(design: &mut Design, bodies: &[BodyKey]) -> DesignResult<bool> {
    let owners = design.solid_body_components();
    let mut by_component = BTreeMap::<_, Vec<BodyKey>>::new();
    for (i, key) in design.solid_body_keys() {
        if bodies.contains(&key) {
            by_component.entry(owners[i]).or_default().push(key);
        }
    }
    design.in_components(by_component, |design, keys| {
        let places: Vec<usize> = (design.solid_body_keys().into_iter())
            .filter(|(_, k)| keys.contains(k))
            .map(|(i, _)| i)
            .collect();
        design.add_remove_bodies(&places).map(|_| ())
    })?;
    Ok(true)
}

impl Shell {
    /// Deletes what is selected: bodies, components, construction entities and timeline
    /// items.
    pub(crate) fn delete_selected(&mut self) {
        if self.delete_selected_curves() {
            return;
        }
        let nodes = self.selected_nodes();
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let picked: Vec<String> = (doc.selection.iter())
            .map(|s| s.entity.id().to_owned())
            .collect();
        if picked.is_empty() {
            self.status = "Nothing is selected".to_owned();
            return;
        }
        let mut doomed = Doomed::default();
        for node in nodes {
            match node.kind {
                NodeKind::Occurrence(path) => doomed.occurrences.push(path),
                NodeKind::Body(key) if !doomed.bodies.contains(&key) => doomed.bodies.push(key),
                _ => {}
            }
        }
        let prims = viewport::construction_scene(doc.design());
        let bar = crate::timeline::bar(doc.design());
        for id in &picked {
            if let Some(Source::Construction(k)) = (prims.iter())
                .find(|p| p.entity.as_ref().is_some_and(|e| e.id() == id))
                .map(|p| p.source.clone())
            {
                doomed.constructions.push(k);
            } else if let Some(item) = (bar.items.iter()).find(|i| timeline_entity_id(i.key) == *id)
            {
                doomed.entries.push(item.key);
            }
        }
        self.delete(doomed, false);
    }

    /// Deletes a timeline item, after asking about those that depend on it.
    pub(crate) fn delete_timeline_item(&mut self, key: EntryKey) {
        let doomed = Doomed {
            entries: vec![key],
            ..Doomed::default()
        };
        self.delete(doomed, false);
    }

    /// Asks what there is to ask, or deletes. `split` says that the question about split
    /// bodies was answered.
    fn delete(&mut self, doomed: Doomed, split: bool) {
        let Some(document) = self.app.documents.active_id() else {
            return;
        };
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let design = doc.design_mut();
        if design.design_type() == DesignType::Parametric {
            if !split && design.bodies_are_split(&doomed.bodies).unwrap_or(false) {
                self.delete_question = Some(Question::Split(Box::new(Asked { doomed, document })));
                return;
            }
            let makers = doomed.makers(design);
            let with = design.deletion_dependents(&makers).unwrap_or_default();
            if !with.is_empty() {
                let names = (with.iter())
                    .filter_map(|k| design.entry_name(*k).ok())
                    .collect();
                let mut all = doomed;
                all.entries.extend(with);
                let asked = Asked {
                    doomed: all,
                    document,
                };
                self.delete_question = Some(Question::Dependents(Box::new(asked), names));
                return;
            }
        }
        self.finish_delete(&doomed);
    }

    fn finish_delete(&mut self, doomed: &Doomed) {
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let failures = doomed.perform(doc.design_mut());
        doc.selection.clear();
        if !failures.is_empty() {
            self.status = format!("Delete: {}", failures.join("; "));
        }
    }

    fn answer_delete(&mut self, question: Question, answer: Answer) {
        let (Question::Split(asked) | Question::Dependents(asked, _)) = &question;
        if answer == Answer::Cancel || self.app.documents.active_id() != Some(asked.document) {
            return;
        }
        match question {
            Question::Split(asked) => {
                let mut doomed = asked.doomed;
                if answer == Answer::Remove {
                    doomed.removed = std::mem::take(&mut doomed.bodies);
                }
                self.delete(doomed, true);
            }
            Question::Dependents(asked, _) => self.finish_delete(&asked.doomed),
        }
    }

    /// The question Delete waits for.
    pub(crate) fn delete_window(&mut self, ctx: &egui::Context) {
        let Some(question) = self.delete_question.take() else {
            return;
        };
        let mut answer = ctx
            .input(|i| i.key_pressed(egui::Key::Escape))
            .then_some(Answer::Cancel);
        egui::Modal::new(egui::Id::unique("delete-question")).show(ctx, |ui| {
            ui.set_max_width(380.0);
            let choices: &[(&str, Answer)] = match &question {
                Question::Split(_) => {
                    ui.label(
                        "A picked body belongs to a split. Remove takes the body out and keeps \
                         the split in the timeline. Delete takes the features that made it out \
                         of the timeline.",
                    );
                    &[
                        ("Remove", Answer::Remove),
                        ("Delete", Answer::Delete),
                        ("Cancel", Answer::Cancel),
                    ]
                }
                Question::Dependents(_, names) => {
                    ui.label("These features depend on what is deleted and go with it:");
                    egui::ScrollArea::vertical()
                        .max_height(240.0)
                        .show(ui, |ui| {
                            for name in names {
                                ui.label(name);
                            }
                        });
                    &[("Delete", Answer::Delete), ("Cancel", Answer::Cancel)]
                }
            };
            ui.horizontal(|ui| {
                for (label, choice) in choices {
                    if ui.button(*label).clicked() {
                        answer = Some(*choice);
                    }
                }
            });
        });
        match answer {
            Some(answer) => self.answer_delete(question, answer),
            None => self.delete_question = Some(question),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Application;
    use crate::selection::Selection;
    use crate::shell::BrowserEntities;
    use cw_design::geometry::{PrimitiveShape, SketchPlane};

    /// A window on a design of boxes as wide as given.
    fn window(sizes: &[&str]) -> Shell {
        let mut s = Shell::new(Application::start(None));
        for x in sizes {
            design(&mut s)
                .add_primitive(
                    PrimitiveShape::Box,
                    SketchPlane::XY,
                    &[x, "2 cm", "1 cm"],
                    3,
                )
                .unwrap();
        }
        s
    }

    fn design(s: &mut Shell) -> &mut Design {
        s.app.documents.active_mut().unwrap().design_mut()
    }

    fn bodies(s: &mut Shell) -> usize {
        design(s).solid_bodies().len()
    }

    /// Picks the browser items wanted and presses Delete.
    fn delete(s: &mut Shell, wanted: impl Fn(&NodeKind) -> bool) {
        let tree = s.browser_tree().unwrap();
        let doc = s.app.documents.active_mut().unwrap();
        let entities = BrowserEntities::new(doc.design());
        doc.selection.clear();
        for (_, node) in tree.walk() {
            if wanted(&node.kind) {
                doc.selection.add(Selection {
                    entity: entities.resolve(&node.kind).unwrap(),
                    point: None,
                });
            }
        }
        s.status.clear();
        s.delete_selected();
    }

    fn answer(s: &mut Shell, answer: Answer) {
        let question = s.delete_question.take().unwrap();
        s.answer_delete(question, answer);
    }

    fn is_body(k: &NodeKind) -> bool {
        matches!(k, NodeKind::Body(_))
    }

    #[test]
    fn several_bodies_go_in_one_step() {
        let mut s = window(&["2 cm", "3 cm", "4 cm"]);
        delete(&mut s, is_body);
        assert!(s.delete_question.is_none());
        assert_eq!((bodies(&mut s), s.status.as_str()), (0, ""));
        s.app.undo().unwrap();
        assert_eq!(bodies(&mut s), 3);
    }

    #[test]
    fn dependents_are_asked_about_and_go_too() {
        let mut s = window(&["2 cm"]);
        design(&mut s).add_shell(0, &[], "1 mm").unwrap();
        delete(&mut s, is_body);
        assert!(matches!(&s.delete_question, Some(Question::Dependents(_, n)) if n.len() == 1));
        assert_eq!(bodies(&mut s), 1);
        answer(&mut s, Answer::Cancel);
        assert_eq!(design(&mut s).timeline_count().unwrap(), 2);
        delete(&mut s, is_body);
        answer(&mut s, Answer::Delete);
        assert_eq!(design(&mut s).timeline_count().unwrap(), 0);
        s.app.undo().unwrap();
        assert_eq!(design(&mut s).timeline_count().unwrap(), 2);
    }

    #[test]
    fn half_of_a_split_can_be_removed() {
        let mut s = window(&["2 cm"]);
        design(&mut s)
            .add_split_body(0, [0.0; 3], [1.0, 0.0, 0.0])
            .unwrap();
        let half = *design(&mut s).solid_body_keys().last_key_value().unwrap().1;
        let picked = |k: &NodeKind| matches!(k, NodeKind::Body(b) if *b == half);
        delete(&mut s, picked);
        answer(&mut s, Answer::Remove);
        assert_eq!((bodies(&mut s), s.status.as_str()), (1, ""));
        assert_eq!(design(&mut s).timeline_count().unwrap(), 3);
        s.app.undo().unwrap();
        assert_eq!(bodies(&mut s), 2);
        delete(&mut s, picked);
        answer(&mut s, Answer::Delete);
        // the split goes, the box is whole
        assert_eq!(bodies(&mut s), 1);
        assert_eq!(design(&mut s).timeline_count().unwrap(), 1);
    }

    #[test]
    fn a_direct_design_loses_the_picked_body() {
        let mut s = window(&["2 cm", "3 cm"]);
        design(&mut s).set_design_type(DesignType::Direct).unwrap();
        let first = design(&mut s).solid_body_keys()[&0];
        delete(&mut s, |k| matches!(k, NodeKind::Body(b) if *b == first));
        assert_eq!((bodies(&mut s), s.status.as_str()), (1, ""));
        s.app.undo().unwrap();
        assert_eq!(bodies(&mut s), 2);
    }

    #[test]
    fn components_seen_through_two_instances_go_once() {
        let mut s = window(&[]);
        let d = design(&mut s);
        let root = d.root_component_key();
        let identity = cw_design::types::IDENTITY;
        let outer = d.add_new_component(root, identity).unwrap();
        let component = d.occurrence_component(outer).unwrap();
        d.add_new_component(component, identity).unwrap();
        d.add_existing_component(root, component, identity).unwrap();
        let inside = |k: &NodeKind| matches!(k, NodeKind::Occurrence(p) if p.depth() == 2);
        delete(&mut s, inside);
        assert_eq!(s.status, "");
        let tree = s.browser_tree().unwrap();
        assert!(!tree.walk().iter().any(|(_, n)| inside(&n.kind)));
        s.app.undo().unwrap();
        // an instance and what is in it, and its sibling, in one step
        delete(&mut s, |k| matches!(k, NodeKind::Occurrence(_)));
        assert_eq!(s.status, "");
        let count = |s: &mut Shell| design(s).component_occurrences(root).unwrap().len();
        assert_eq!(count(&mut s), 0);
        s.app.undo().unwrap();
        assert_eq!(count(&mut s), 2);
    }
}

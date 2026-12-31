//! The versions of a saved design: a list of the saves its file holds, newest first, from
//! which one can be opened as a new document, made current again, or all but the latest
//! discarded.

use std::path::Path;
use std::time::{Duration, UNIX_EPOCH};

use eframe::egui;

use crate::documents::DocId;
use crate::shell::Shell;

/// The commands that open the list (Inspect → History, and the right-click menu's).
pub const IDS: [&str; 2] = ["ShowHistoryToolbarCmd", "ShowHistoryCmd"];

/// One row of the list.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Row {
    ordinal: usize,
    time: String,
    message: String,
}

/// The open list.
#[derive(Clone, Debug)]
pub(crate) struct VersionList {
    document: DocId,
    rows: Vec<Row>,
    /// Discarding was asked for and waits for a second click.
    confirm: bool,
}

/// What a click in the list asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Act {
    Open(usize),
    Restore(usize),
    Discard,
    Close,
}

fn rows(doc: &cw_design::Document) -> cw_design::DesignResult<Vec<Row>> {
    let times = doc.version_times()?;
    let mut rows: Vec<Row> = doc
        .versions()?
        .into_iter()
        .zip(times)
        .map(|((ordinal, message), time)| Row {
            ordinal,
            time: crate::recovery::format_date(UNIX_EPOCH + Duration::from_millis(time)),
            message,
        })
        .collect();
    rows.reverse();
    Ok(rows)
}

impl Shell {
    /// Opens the version list when `id` is one of [`IDS`]; returns whether it was.
    pub(crate) fn run_versions(&mut self, id: &str) -> bool {
        if !IDS.contains(&id) {
            return false;
        }
        let Some(doc) = self.app.documents.active() else {
            return true;
        };
        if doc.drawing.is_some() || doc.electronics.is_some() {
            "Only a design keeps its versions".clone_into(&mut self.status);
            return true;
        }
        if !doc.path().is_some_and(Path::is_file) {
            "Save the design first: its versions are kept in its file".clone_into(&mut self.status);
            return true;
        }
        let document = doc.id();
        let found = rows(&doc.doc).map_err(Into::into);
        if let Some(rows) = self.report_result("History", found) {
            self.exchange.versions = Some(VersionList {
                document,
                rows,
                confirm: false,
            });
        }
        true
    }

    /// Draws the version list while it is open.
    pub(crate) fn versions_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut list) = self.exchange.versions.take() else {
            return;
        };
        if self.app.documents.active_id() != Some(list.document) {
            return;
        }
        let mut act = ctx
            .input(|i| i.key_pressed(egui::Key::Escape))
            .then_some(Act::Close);
        egui::Window::new(egui::RichText::new("HISTORY").size(11.))
            .id(egui::Id::unique("versions"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 464., canvas.top() + 4.))
            .default_width(460.)
            .show(ctx, |ui| {
                let latest = list.rows.first().map(|r| r.ordinal);
                egui::ScrollArea::vertical()
                    .max_height((canvas.height() - 120.).max(80.))
                    .show(ui, |ui| {
                        egui::Grid::new("version-rows")
                            .num_columns(5)
                            .striped(true)
                            .spacing([12., 6.])
                            .show(ui, |ui| {
                                for row in &list.rows {
                                    ui.label(format!("V{}", row.ordinal));
                                    ui.label(&row.time);
                                    ui.label(&row.message);
                                    if ui.button("Open").clicked() {
                                        act = Some(Act::Open(row.ordinal));
                                    }
                                    let current = latest == Some(row.ordinal);
                                    let restore = egui::Button::new("Restore");
                                    if ui.add_enabled(!current, restore).clicked() {
                                        act = Some(Act::Restore(row.ordinal));
                                    }
                                    ui.end_row();
                                }
                            });
                    });
                ui.separator();
                ui.horizontal(|ui| {
                    let text = if list.confirm {
                        "Discard them for good"
                    } else {
                        "Discard Earlier Versions"
                    };
                    let several = list.rows.len() > 1;
                    if ui.add_enabled(several, egui::Button::new(text)).clicked() {
                        act = Some(Act::Discard);
                    }
                    if ui.button("Close").clicked() {
                        act = Some(Act::Close);
                    }
                });
            });
        match act {
            Some(Act::Discard) if !list.confirm => list.confirm = true,
            Some(act) => {
                self.version_act(list.document, act);
                return;
            }
            None => {}
        }
        self.exchange.versions = Some(list);
    }

    /// Carries out a choice made in the list.
    fn version_act(&mut self, id: DocId, act: Act) {
        match act {
            Act::Open(ordinal) => {
                let r = self.app.documents.open_version(id, ordinal);
                if self.report_result("Open Version", r).is_some() {
                    self.app.sync_workspace();
                    self.fit();
                }
            }
            Act::Restore(ordinal) => {
                let r = self.app.documents.restore_version(id, ordinal);
                if let Some(version) = self.report_result("Restore", r) {
                    self.status = format!("V{ordinal} is current again, saved as V{version}");
                }
            }
            Act::Discard => {
                let r = match self.app.documents.get_mut(id) {
                    Some(doc) => doc.doc.discard_earlier_versions().map_err(Into::into),
                    None => return,
                };
                if self.report_result("History", r).is_some() {
                    "The file keeps its latest version only".clone_into(&mut self.status);
                }
            }
            Act::Close => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Application;
    use cw_design::geometry::{PrimitiveShape, SketchPlane};

    fn add_box(shell: &mut Shell) {
        let doc = shell.app.documents.active_mut().unwrap();
        doc.design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["1 cm", "1 cm", "1 cm"],
                3,
            )
            .unwrap();
    }

    fn solids(shell: &Shell) -> usize {
        let doc = shell.app.documents.active().unwrap();
        doc.design().solid_bodies().len()
    }

    #[test]
    fn a_version_opens_beside_the_design_and_can_be_made_current() {
        let dir = tempfile::tempdir().unwrap();
        let mut shell = Shell::new(Application::start(None));
        let id = shell.app.documents.active_id().unwrap();
        assert!(shell.run_versions(IDS[0]));
        assert!(shell.exchange.versions.is_none() && shell.status().contains("Save"));
        add_box(&mut shell);
        shell
            .app
            .save_as(id, &dir.path().join("p.c3d"), "one")
            .unwrap();
        add_box(&mut shell);
        shell.app.documents.save(id, "two").unwrap();
        shell.run_command(IDS[0], "", &mut crate::shell::DesktopPrompter);
        let list = shell.exchange.versions.take().unwrap();
        let shown: Vec<_> = list
            .rows
            .iter()
            .map(|r| (r.ordinal, r.message.as_str()))
            .collect();
        assert_eq!(shown, [(2, "two"), (1, "one")]);
        assert!(list.rows.iter().all(|r| !r.time.is_empty()));

        shell.version_act(id, Act::Open(1));
        let copy = shell.app.documents.active().unwrap();
        assert!(copy.id() != id && !copy.is_saved());
        assert_eq!(copy.name(), "p v1");
        assert_eq!(solids(&shell), 1);

        shell.app.documents.activate(id).unwrap();
        add_box(&mut shell);
        shell.version_act(id, Act::Restore(1));
        assert_eq!(solids(&shell), 3, "unsaved work stays: {}", shell.status());
        shell.app.undo().unwrap();
        shell.version_act(id, Act::Restore(1));
        assert_eq!(solids(&shell), 1, "{}", shell.status());
        let doc = shell.app.documents.get(id).unwrap();
        assert!(!doc.is_modified());
        assert_eq!(doc.doc.versions().unwrap().len(), 3);
        shell.version_act(id, Act::Discard);
        let doc = shell.app.documents.get(id).unwrap();
        assert_eq!(doc.doc.versions().unwrap().len(), 1);
    }
}

//! The shell's side of crash recovery: the backup timer, the Recovered Documents dialog
//! (File → Open Recovered Documents, and on startup), and the question asked when a file
//! with a recovered document is opened.

use std::collections::BTreeSet;
use std::path::Path;
use std::time::{Duration, Instant};

use eframe::egui;

use crate::documents::{DocId, Prompter};
use crate::recovery::{Recovery, RecoveryEntry};
use crate::shell::Shell;

/// The dialog's title.
pub const DIALOG_TITLE: &str = "Recovered Documents";
/// The file column.
pub const FILE_COLUMN: &str = "File Name";
/// The date column.
pub const DATE_COLUMN: &str = "Recovered Date";
/// The button that opens the selected documents.
pub const RECOVER_BUTTON: &str = "Recover";
/// The button that deletes the selected documents.
pub const DELETE_BUTTON: &str = "Delete";
/// The warning colour of the header bar and icon.
const WARNING: egui::Color32 = egui::Color32::from_rgb(0xFA, 0xA2, 0x1B);
/// The button that closes the dialog.
pub const CLOSE_BUTTON: &str = "Close";

/// The Recovered Documents dialog while open.
#[derive(Debug, Default)]
pub(crate) struct RecoveryDialog {
    /// The recovered documents listed.
    pub entries: Vec<RecoveryEntry>,
    /// The selected rows.
    pub selected: BTreeSet<usize>,
}

/// The backup key of a document.
#[must_use]
pub fn backup_key(id: DocId) -> String {
    format!("doc-{}", id.0)
}

impl Shell {
    /// Starts crash recovery: this session's backups, and the Recovered Documents dialog
    /// when an earlier session left documents and the preference asks for it.
    pub fn start_recovery(&mut self, recovery: Option<Recovery>) {
        self.recovery = recovery;
        self.refresh_recovered();
        if self.chrome.recovered > 0
            && self
                .app
                .preferences
                .general
                .is_show_recover_documents_on_startup
        {
            self.open_recovery_dialog();
        }
    }

    /// Recounts the recovered documents.
    pub(crate) fn refresh_recovered(&mut self) {
        self.chrome.recovered = self.recovery.as_ref().map_or(0, |r| r.recovered().len());
    }

    /// Opens the Recovered Documents dialog.
    pub(crate) fn open_recovery_dialog(&mut self) {
        let entries = self
            .recovery
            .as_ref()
            .map(Recovery::recovered)
            .unwrap_or_default();
        self.recovery_dialog = Some(RecoveryDialog {
            entries,
            selected: BTreeSet::new(),
        });
    }

    /// Writes the due backups and drops those of documents saved or closed. Returns how
    /// long until the next backup is due.
    pub fn recovery_tick(&mut self, now: Instant) -> Option<Duration> {
        let rec = self.recovery.as_mut()?;
        let modified: BTreeSet<String> = self
            .app
            .documents
            .iter()
            .filter(|d| d.is_modified())
            .flat_map(|d| {
                let key = backup_key(d.id());
                [format!("{key}-partial"), key]
            })
            .collect();
        let stale: Vec<String> = rec
            .backed_up()
            .filter(|k| !modified.contains(*k))
            .map(str::to_owned)
            .collect();
        for k in stale {
            rec.discard(&k);
        }
        let minutes = self
            .app
            .preferences
            .general
            .automatic_recovery_backup_interval()
            .max(1);
        let interval = Duration::from_secs(60 * u64::from(minutes.unsigned_abs()));
        let last = *self.last_backup.get_or_insert(now);
        let elapsed = now.saturating_duration_since(last);
        if elapsed < interval {
            return Some(interval - elapsed);
        }
        // An edit in progress has the timeline rolled: the backup waits for its end.
        let editing = self
            .app
            .documents
            .iter()
            .any(|d| d.design().edited_feature().is_some());
        if editing {
            return Some(Duration::from_secs(5));
        }
        self.backup_now();
        self.last_backup = Some(now);
        Some(interval)
    }

    /// Backs up every modified document now.
    pub(crate) fn backup_now(&mut self) {
        let Some(rec) = self.recovery.as_mut() else {
            return;
        };
        let mut failed = Vec::new();
        let mut incomplete = Vec::new();
        for d in self.app.documents.iter().filter(|d| d.is_modified()) {
            if let Some(e) = &d.electronics {
                if rec
                    .backup_bytes(
                        &backup_key(d.id()),
                        d.name(),
                        d.path(),
                        crate::electronics::extension(e.kind),
                        &e.bytes(),
                    )
                    .is_err()
                {
                    failed.push(d.name().to_owned());
                }
                continue;
            }
            if d.drawing_edit_open() {
                // as the reference skips an asset in an edit session: the next backup after
                // the edit ends holds the outcome, never an unaccepted preview
                continue;
            }
            if let Some(sheet) = d.drawing() {
                // a template's backup stays a template
                let (kind, ext) = if d.is_drawing_template() {
                    (cw_drawing::persistence::FileKind::Template, "f2t")
                } else {
                    (cw_drawing::persistence::FileKind::Drawing, "f2d")
                };
                let ok = sheet.to_bytes(kind).is_ok_and(|bytes| {
                    rec.backup_bytes(&backup_key(d.id()), d.name(), d.path(), ext, &bytes)
                        .is_ok()
                });
                if !ok {
                    failed.push(d.name().to_owned());
                }
                continue;
            }
            let snapshot = d
                .form
                .as_ref()
                .filter(|form| form.modified())
                .map(|form| form.recovery_design(d.design()))
                .transpose();
            // Refresh committed edits independently while a cage is rejected.
            // Only one of the recovery entries may target the original file.
            let key = backup_key(d.id());
            let partial = format!("{key}-partial");
            let partial_name;
            let (target, name, path, design) = match &snapshot {
                Ok(form) => (
                    &key,
                    d.name(),
                    d.path(),
                    form.as_ref().unwrap_or_else(|| d.design()),
                ),
                Err(_) => {
                    partial_name = format!("{} (without pending form)", d.name());
                    let path = d.path().filter(|_| !rec.has_backup(&key));
                    (&partial, partial_name.as_str(), path, d.design())
                }
            };
            if !d
                .manufacturing_data()
                .and_then(|m| d.simulation_data().map(|s| (m, s)))
                .is_ok_and(|(product, studies)| {
                    rec.backup_product(
                        target,
                        name,
                        path,
                        design,
                        product.as_deref(),
                        studies.as_deref(),
                    )
                    .is_ok()
                })
            {
                failed.push(d.name().to_owned());
            } else if snapshot.is_err() {
                incomplete.push(d.name().to_owned());
            } else {
                rec.discard(&partial);
            }
        }
        if !failed.is_empty() {
            self.status = format!(
                "No recovery copy could be written for {}; save your work now",
                failed.join(", ")
            );
        }
        if !incomplete.is_empty() {
            let message = format!(
                "Recovery excluded pending form edits in {}",
                incomplete.join(", ")
            );
            if failed.is_empty() {
                self.status = message;
            } else {
                self.status.push_str(". ");
                self.status.push_str(&message);
            }
        }
    }

    /// Opens recovered documents; each one opened is deleted from the recovered list and
    /// backed up again under this session.
    pub(crate) fn recover_entries(&mut self, entries: &[RecoveryEntry]) {
        self.recover_entries_with(entries, &mut crate::shell::DesktopPrompter);
    }

    /// As [`Self::recover_entries`], asking `prompter` before closing an open document the
    /// recovered copy belongs to.
    pub(crate) fn recover_entries_with(
        &mut self,
        entries: &[RecoveryEntry],
        prompter: &mut dyn Prompter,
    ) {
        for e in entries {
            let open = e.original.as_deref().and_then(|path| {
                self.app
                    .documents
                    .iter()
                    .find(|d| d.path() == Some(path))
                    .map(crate::documents::OpenDocument::id)
            });
            if let Some(doc) = open {
                if !prompter.close_conflicting_document(&e.name) {
                    continue;
                }
                let r = self.app.close(doc, prompter);
                if self.report_result("Close", r).is_none() {
                    continue;
                }
            }
            match self.app.recover(e) {
                Ok(_) => Recovery::delete(e),
                Err(err) => {
                    self.status = format!(
                        "The recovered document {} could not be opened: {}",
                        e.name,
                        err.message()
                    );
                }
            }
        }
        self.backup_now();
        self.refresh_recovered();
    }

    /// Opens a file; when an earlier session left a recovered document of it, asks whether
    /// to open that instead (declining deletes it).
    pub(crate) fn open_file(&mut self, path: &Path, prompter: &mut dyn Prompter) {
        let found = self.recovery.as_ref().and_then(|r| r.recovered_for(path));
        if let Some(entry) = found {
            if prompter.open_recovered_instead(&entry.name) {
                self.recover_entries_with(std::slice::from_ref(&entry), prompter);
                return;
            }
            Recovery::delete(&entry);
            self.refresh_recovered();
        }
        let r = self.app.open(path);
        self.report_result("Open", r);
        self.tell_missing();
    }

    /// Draws the Recovered Documents dialog while open.
    pub(crate) fn recovery_window(&mut self, ctx: &egui::Context, prompter: &mut dyn Prompter) {
        let Some(mut dialog) = self.recovery_dialog.take() else {
            return;
        };
        let mut close = false;
        let mut recover = false;
        let mut delete = false;
        let modal = egui::Modal::new(egui::Id::unique("recovered-documents")).show(ctx, |ui| {
            ui.set_width(560.0);
            // Header: colour bar, warning icon, title and close button.
            ui.horizontal(|ui| {
                let (bar, _) = ui.allocate_exact_size(egui::vec2(4.0, 20.0), egui::Sense::hover());
                ui.painter().rect_filled(bar, 0.0, WARNING);
                ui.label(egui::RichText::new("⚠").color(WARNING));
                ui.label(egui::RichText::new(DIALOG_TITLE).strong().size(16.0));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.small_button("✕").clicked() {
                        close = true;
                    }
                });
            });
            ui.add_space(8.0);
            ui.label(
                egui::RichText::new(
                    "These documents have unsaved changes. Choose one to recover or delete.",
                )
                .strong(),
            );
            ui.add_space(6.0);
            egui::Grid::new("recovered-table")
                .num_columns(2)
                .striped(true)
                .min_col_width(240.0)
                .show(ui, |ui| {
                    ui.label(egui::RichText::new(FILE_COLUMN).strong());
                    ui.label(egui::RichText::new(DATE_COLUMN).strong());
                    ui.end_row();
                    for (i, e) in dialog.entries.iter().enumerate() {
                        let on = dialog.selected.contains(&i);
                        let r = ui.selectable_label(on, &e.name);
                        let tip = e
                            .original
                            .as_ref()
                            .map_or_else(|| e.name.clone(), |p| p.display().to_string());
                        let r = r.on_hover_text(tip);
                        ui.label(e.date_text());
                        if r.clicked() {
                            let multi = ui.input(|i| i.modifiers.command || i.modifiers.shift);
                            if !multi {
                                dialog.selected.clear();
                            }
                            if on && multi {
                                dialog.selected.remove(&i);
                            } else {
                                dialog.selected.insert(i);
                            }
                        }
                        ui.end_row();
                    }
                });
            ui.add_space(6.0);
            ui.label("You can come back to them later from the File menu.");
            ui.add_space(8.0);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let any = !dialog.selected.is_empty();
                if ui
                    .add_enabled(any, egui::Button::new(DELETE_BUTTON))
                    .clicked()
                {
                    delete = true;
                }
                if ui
                    .add_enabled(any, egui::Button::new(RECOVER_BUTTON))
                    .clicked()
                {
                    recover = true;
                }
                if ui.button(CLOSE_BUTTON).clicked() {
                    close = true;
                }
            });
        });
        if modal.should_close() {
            close = true;
        }
        let chosen: Vec<RecoveryEntry> = dialog
            .selected
            .iter()
            .filter_map(|&i| dialog.entries.get(i).cloned())
            .collect();
        if recover {
            self.recover_entries(&chosen);
            close = true;
        } else if delete {
            let names: Vec<String> = chosen.iter().map(|e| e.name.clone()).collect();
            if prompter.confirm_delete_recovered(&names) {
                for e in &chosen {
                    Recovery::delete(e);
                }
                self.refresh_recovered();
                dialog.entries = self
                    .recovery
                    .as_ref()
                    .map(Recovery::recovered)
                    .unwrap_or_default();
                dialog.selected.clear();
                if dialog.entries.is_empty() {
                    close = true;
                }
            }
        }
        if !close {
            self.recovery_dialog = Some(dialog);
        }
    }
}

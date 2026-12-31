//! The Unsaved changes prompt, drawn in the window: a warning icon, the message, the
//! "Automatic save on close" check box (the `isAutomaticSaveOnCloseEnabled` preference) and
//! the Save (default), Don't Save and Cancel buttons.
//!
//! Closing a document goes through [`Shell::request_close`]: an unmodified document closes
//! at once; a modified one that has a file is saved and closed when the preference is on;
//! any other modified document waits for the prompt. Quitting queues every modified
//! document and leaves once the queue is answered; Cancel stops the quit.

use std::path::PathBuf;

use eframe::egui;

use crate::documents::{DocId, Prompter, SaveChoice};
use crate::shell::{DesktopPrompter, Shell};

/// The prompt's title.
pub const TITLE: &str = "Unsaved changes";
/// The check box.
pub const AUTO_SAVE_LABEL: &str = "Automatic save on close";

/// The documents waiting for the prompt, and whether the window closes after them.
#[derive(Debug, Default)]
pub(crate) struct ClosePrompts {
    /// The documents still to ask about, first in front.
    pub queue: Vec<DocId>,
    /// The window is quitting.
    pub quitting: bool,
    /// The quit was answered; the next close request goes through.
    pub may_quit: bool,
}

/// A prompter that gives the answer already chosen, and asks the desktop for a file.
struct Answered(SaveChoice);

impl Prompter for Answered {
    fn save_changes(&mut self, _: &str) -> SaveChoice {
        self.0
    }

    fn drawing_path(&mut self, name: &str) -> Option<PathBuf> {
        DesktopPrompter.drawing_path(name)
    }
    fn electronics_path(&mut self, name: &str, extension: &str) -> Option<PathBuf> {
        DesktopPrompter.electronics_path(name, extension)
    }
    fn save_path(&mut self, suggested_name: &str) -> Option<PathBuf> {
        DesktopPrompter.save_path(suggested_name)
    }
}

impl Shell {
    /// Closes a document, asking first (in the window) when it has unsaved changes.
    pub fn request_close(&mut self, doc: DocId) {
        self.complete_feature_edit();
        let Some(d) = self.app.documents.get(doc) else {
            return;
        };
        if !d.is_modified() {
            let r = self.app.close(doc, &mut Answered(SaveChoice::DontSave));
            self.report_result("Close", r);
            return;
        }
        if self
            .app
            .preferences
            .general
            .is_automatic_save_on_close_enabled
            && d.is_saved()
        {
            let r = self.app.close(doc, &mut Answered(SaveChoice::Save));
            self.report_result("Close", r);
            return;
        }
        if !self.close_prompts.queue.contains(&doc) {
            self.close_prompts.queue.push(doc);
        }
    }

    /// The window was asked to close: leaves at once with nothing unsaved; otherwise keeps
    /// the window open and asks about each modified document.
    pub(crate) fn handle_close_request(&mut self, ctx: &egui::Context) {
        if !ctx.input(|i| i.viewport().close_requested()) {
            return;
        }
        if !self.close_prompts.may_quit {
            for doc in self.app.modified_documents() {
                self.request_close(doc);
            }
            if !self.close_prompts.queue.is_empty() {
                self.close_prompts.quitting = true;
                ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                return;
            }
        }
        if let Err(e) = self.app.store_user_files() {
            self.status = format!("Settings were not saved: {e}");
        }
    }

    /// Draws the prompt for the first waiting document and acts on the answer.
    pub(crate) fn close_prompt_window(&mut self, ctx: &egui::Context) {
        self.close_prompts
            .queue
            .retain(|d| self.app.documents.get(*d).is_some());
        let Some(&doc) = self.close_prompts.queue.first() else {
            if std::mem::take(&mut self.close_prompts.quitting) {
                self.close_prompts.may_quit = true;
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
            return;
        };
        let _ = self.app.documents.activate(doc);
        let (name, recovered) = self
            .app
            .documents
            .get(doc)
            .map(|d| (d.name().to_owned(), d.recovered))
            .unwrap_or_default();
        let message = if recovered {
            format!("If you don't save {name}, its recovery copy is deleted.")
        } else {
            format!("If you don't save, the changes to {name} are lost.")
        };
        let mut auto = self
            .app
            .preferences
            .general
            .is_automatic_save_on_close_enabled;
        let mut choice = None;
        egui::Modal::new(egui::Id::unique("unsaved-changes")).show(ctx, |ui| {
            ui.set_width(420.0);
            ui.label(egui::RichText::new(TITLE).strong().size(16.0));
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new("⚠")
                        .size(24.0)
                        .color(egui::Color32::from_rgb(0xFA, 0xA2, 0x1B)),
                );
                ui.label(&message);
            });
            ui.add_space(8.0);
            ui.checkbox(&mut auto, AUTO_SAVE_LABEL);
            ui.add_space(8.0);
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.button("Cancel").clicked() {
                    choice = Some(SaveChoice::Cancel);
                }
                if ui.button("Don't Save").clicked() {
                    choice = Some(SaveChoice::DontSave);
                }
                let save = ui.button("Save");
                save.request_focus();
                if save.clicked() {
                    choice = Some(SaveChoice::Save);
                }
            });
            if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                choice = Some(SaveChoice::Cancel);
            }
            if ui.input(|i| i.key_pressed(egui::Key::Enter)) && choice.is_none() {
                choice = Some(SaveChoice::Save);
            }
        });
        self.app
            .preferences
            .general
            .is_automatic_save_on_close_enabled = auto;
        match choice {
            None => {}
            Some(SaveChoice::Cancel) => {
                self.close_prompts.queue.clear();
                self.close_prompts.quitting = false;
            }
            Some(c) => {
                self.close_prompts.queue.remove(0);
                let r = self.app.close(doc, &mut Answered(c));
                if self.report_result("Close", r).is_none() {
                    // The save was cancelled: the document stays, and so does the window.
                    self.close_prompts.queue.clear();
                    self.close_prompts.quitting = false;
                }
            }
        }
    }
}

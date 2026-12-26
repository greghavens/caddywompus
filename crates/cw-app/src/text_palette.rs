//! The Text Commands palette: an output pane, one input line and the mode buttons (`Txt`
//! for text commands, `Py` for Python and `Js` for TypeScript).
//!
//! Behaviour:
//!
//! * **Enter.** A non-empty line moves to the end of the history (an equal earlier entry is
//!   removed); the history and completion positions reset. `?` prints the line and the basic
//!   help; `cls` (any case) clears the output; any other line, the empty one included, is
//!   queued and runs on the next idle turn in the mode it was typed in. The input then
//!   clears and the immediate text (empty for queued lines) is appended as a new paragraph.
//! * **Results.** Every outermost result event of the text-command processor appends the
//!   command, a space and its arguments, then a line break and the result text when there is
//!   one. A result text of exactly `TextCommandWindow.Clear` clears the output instead. Each
//!   event also clears the input line.
//! * **Program output.** Lines programs write to the console are appended as they arrive.
//! * **Up and Down** walk the history (Up from the end, wrapping to the newest entry; Down
//!   stops at the newest).
//! * **Tab** completes: the first press remembers the typed text, each further press moves
//!   to the next candidate (Ctrl+Tab to the previous one, not before the first). Text mode
//!   completes subject areas and commands; Python mode completes the host's Python API
//!   modules and falls back to text completion when there is no candidate. A completion
//!   replaces the input when it is not empty.
//! * **Mode.** The chosen mode is stored and restored at the next start.
//!
//! Appending follows plain-text pane rules: on an empty pane the text becomes the content,
//! otherwise it starts a new paragraph. `\r\n` and lone `\r` break lines.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::rc::Rc;

use cw_textcmd::{CommandEvent, TextCommandProcessor};
use eframe::egui::{self, Key, RichText, TextEdit};
use serde_json::{Value, json};

use crate::services::{PaletteMode, Services};
use crate::shell::Shell;
use crate::theme::font;

/// The file the palette keeps its mode in, in the configuration folder.
pub const STATE_FILE: &str = "text-commands.json";
/// The result text that clears the palette's output.
pub const CLEAR_RESULT: &str = "TextCommandWindow.Clear";
/// The input prompt in text mode.
pub const TEXT_PROMPT: &str = "Type Text Commands Here - Type '?' For Help";
/// The input prompt in Python mode.
pub const PYTHON_PROMPT: &str =
    "Type Python Commands here - Type 'app = cw.core.Application.get(); help(app)' for help";

/// What a result event asks of the palette.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Incoming {
    Append(String),
    Clear,
}

/// The palette's state.
#[derive(Debug)]
pub struct TextPalette {
    /// The output pane's text.
    pub output: String,
    /// The input line.
    pub input: String,
    history: Vec<String>,
    history_index: Option<usize>,
    tab_index: Option<usize>,
    tab_base: String,
    queued: VecDeque<(String, PaletteMode)>,
    incoming: Rc<RefCell<Vec<Incoming>>>,
    console_position: usize,
    stored_mode: Option<PaletteMode>,
    state_file: Option<PathBuf>,
}

impl TextPalette {
    /// A palette that shows `processor`'s result events. The stored mode is read from
    /// `state_file` (when given) into `mode`.
    #[must_use]
    pub fn new(
        processor: &Rc<TextCommandProcessor>,
        mode: &std::cell::Cell<PaletteMode>,
        state_file: Option<PathBuf>,
    ) -> Self {
        let incoming: Rc<RefCell<Vec<Incoming>>> = Rc::default();
        let sink = Rc::downgrade(&incoming);
        processor.observe_results(Rc::new(move |event: &CommandEvent| {
            if let Some(sink) = sink.upgrade() {
                sink.borrow_mut().push(incoming_for(event));
            }
        }));
        let stored_mode = state_file.as_deref().and_then(read_mode);
        if let Some(stored) = stored_mode {
            mode.set(stored);
        }
        Self {
            output: String::new(),
            input: String::new(),
            history: Vec::new(),
            history_index: None,
            tab_index: None,
            tab_base: String::new(),
            queued: VecDeque::new(),
            incoming,
            console_position: 0,
            stored_mode,
            state_file,
        }
    }

    /// The history, oldest first.
    #[must_use]
    pub fn history(&self) -> &[String] {
        &self.history
    }

    /// Appends `text` as plain text (see the module documentation).
    pub fn append(&mut self, text: &str) {
        let text = text.replace("\r\n", "\n").replace('\r', "\n");
        if !self.output.is_empty() {
            self.output.push('\n');
        }
        self.output.push_str(&text);
    }

    /// Clears the output.
    pub fn clear(&mut self) {
        self.output.clear();
    }

    /// Enter on the input line in `mode`.
    pub fn enter(&mut self, processor: &TextCommandProcessor, mode: PaletteMode) {
        let line = std::mem::take(&mut self.input);
        if !line.is_empty() {
            self.history.retain(|entry| *entry != line);
            self.history.push(line.clone());
            self.history_index = None;
            self.tab_index = None;
            self.tab_base.clear();
        }
        let immediate = if line == "?" {
            format!("{line}\r\n{}", processor.basic_help(true))
        } else if line.eq_ignore_ascii_case("cls") {
            self.clear();
            if mode == PaletteMode::TypeScript {
                self.queued.push_back((line, mode));
            }
            String::new()
        } else {
            self.queued.push_back((line, mode));
            String::new()
        };
        self.append(&immediate);
    }

    /// Up: the previous history entry.
    pub fn history_up(&mut self) {
        let count = self.history.len();
        if count == 0 {
            return;
        }
        let from = self.history_index.unwrap_or(count);
        let index = if from == 0 { count - 1 } else { from - 1 };
        self.history_index = Some(index);
        self.input.clone_from(&self.history[index]);
    }

    /// Down: the next history entry, stopping at the newest.
    pub fn history_down(&mut self) {
        let count = self.history.len();
        if count == 0 {
            return;
        }
        let index = self
            .history_index
            .map_or(0, |index| index + 1)
            .min(count - 1);
        self.history_index = Some(index);
        self.input.clone_from(&self.history[index]);
    }

    /// Tab (`backwards` for Ctrl+Tab) in `mode`.
    pub fn complete(
        &mut self,
        processor: &TextCommandProcessor,
        mode: PaletteMode,
        backwards: bool,
    ) {
        if self.tab_index.is_none() {
            self.tab_base.clone_from(&self.input);
        }
        let index = match (self.tab_index, backwards) {
            (None, false) => 0,
            (Some(index), false) => index + 1,
            (None | Some(0), true) => 0,
            (Some(index), true) => index - 1,
        };
        self.tab_index = Some(index);
        let candidate = match mode {
            PaletteMode::TypeScript => self.tab_base.clone(),
            PaletteMode::Text => processor.complete(&self.tab_base, index),
            PaletteMode::Python => {
                let python = python_api_completion(&self.tab_base, index);
                if python.is_empty() {
                    processor.complete(&self.tab_base, index)
                } else {
                    python
                }
            }
        };
        if !candidate.is_empty() {
            self.input = candidate;
        }
    }

    /// Takes the lines queued by Enter, oldest first.
    pub fn take_queued(&mut self) -> Vec<(String, PaletteMode)> {
        self.queued.drain(..).collect()
    }

    /// Applies the result events that arrived since the last call.
    pub fn apply_incoming(&mut self) {
        let incoming: Vec<Incoming> = self.incoming.borrow_mut().drain(..).collect();
        for item in incoming {
            self.input.clear();
            match item {
                Incoming::Append(text) => self.append(&text),
                Incoming::Clear => self.clear(),
            }
        }
    }

    /// Stores `mode` when it differs from the stored one.
    pub fn store_mode(&mut self, mode: PaletteMode) {
        if self.stored_mode == Some(mode) {
            return;
        }
        self.stored_mode = Some(mode);
        if let Some(path) = &self.state_file {
            let _ = write_mode(path, mode);
        }
    }

    /// One idle turn: runs the queued lines, then shows the new console lines and the
    /// result events.
    pub fn idle(&mut self, services: &mut Services, documents: &mut crate::documents::Documents) {
        for (line, mode) in self.take_queued() {
            services.run_palette_task(&line, mode, documents);
        }
        let (lines, position) = services.console_since(self.console_position);
        self.console_position = position;
        for line in lines {
            self.append(&line);
        }
        self.apply_incoming();
        self.store_mode(services.palette_mode.get());
    }
}

/// The palette text for a result event.
fn incoming_for(event: &CommandEvent) -> Incoming {
    if event.result.text == CLEAR_RESULT {
        Incoming::Clear
    } else {
        Incoming::Append(event.palette_text())
    }
}

/// Completion over the host's Python API modules. The host registers none, so there is
/// never a candidate and the palette falls back to text completion.
fn python_api_completion(_text: &str, _index: usize) -> String {
    String::new()
}

/// The keys the input line handles itself.
struct PaletteKeys {
    enter: bool,
    up: bool,
    down: bool,
    tab: bool,
    back_tab: bool,
}

/// The text selected in the output pane, when there is a selection.
fn selected_text(ctx: &egui::Context, id: egui::Id, text: &str) -> Option<String> {
    let state = egui::text_edit::TextEditState::load(ctx, id)?;
    let range = state.cursor.char_range()?;
    let [start, end] = range.sorted_cursors();
    if start.index == end.index {
        return None;
    }
    let (start, end): (usize, usize) = (start.index.into(), end.index.into());
    Some(text.chars().skip(start).take(end - start).collect())
}

/// Selects the whole output pane.
fn select_all(ctx: &egui::Context, id: egui::Id, text: &str) {
    let mut state = egui::text_edit::TextEditState::load(ctx, id).unwrap_or_default();
    let all = egui::text::CCursorRange::two(
        egui::text::CCursor::new(0),
        egui::text::CCursor::new(text.chars().count()),
    );
    state.cursor.set_char_range(Some(all));
    state.store(ctx, id);
}

fn mode_number(mode: PaletteMode) -> i64 {
    match mode {
        PaletteMode::Text => 0,
        PaletteMode::Python => 1,
        PaletteMode::TypeScript => 3,
    }
}

fn read_mode(path: &Path) -> Option<PaletteMode> {
    let text = std::fs::read_to_string(path).ok()?;
    let value: Value = serde_json::from_str(&text).ok()?;
    match value.get("scriptType").and_then(Value::as_i64)? {
        0 => Some(PaletteMode::Text),
        1 => Some(PaletteMode::Python),
        2 | 3 => Some(PaletteMode::TypeScript),
        _ => None,
    }
}

fn write_mode(path: &Path, mode: PaletteMode) -> std::io::Result<()> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    std::fs::write(path, json!({ "scriptType": mode_number(mode) }).to_string())
}

impl Shell {
    /// The Text Commands palette along the bottom of the window, while it is shown. The
    /// palette's idle work runs every frame, shown or not.
    pub(crate) fn text_commands_panel(&mut self, ui: &mut egui::Ui) {
        let Some(services) = self.services.as_mut() else {
            return;
        };
        let palette = self.text_palette.get_or_insert_with(|| {
            let file = services.folders().config.join(STATE_FILE);
            TextPalette::new(&services.processor, &services.palette_mode, Some(file))
        });
        palette.idle(services, &mut self.app.documents);
        if !self.chrome.text_commands {
            return;
        }
        let processor = Rc::clone(&services.processor);
        let mode_cell = Rc::clone(&services.palette_mode);
        egui::Panel::bottom("text-commands")
            .resizable(true)
            .default_size(180.0)
            .show_separator_line(true)
            .show(ui, |ui| {
                ui.label(RichText::new("TEXT COMMANDS").size(font::CAPTION).strong());
                let input_height = ui.spacing().interact_size.y + 4.0;
                egui::ScrollArea::vertical()
                    .stick_to_bottom(true)
                    .max_height((ui.available_height() - input_height).max(0.0))
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        let output_id = ui.make_persistent_id("text-commands-output");
                        let response = ui.add(
                            TextEdit::multiline(&mut palette.output.as_str())
                                .id(output_id)
                                .font(egui::TextStyle::Monospace)
                                .desired_width(f32::INFINITY),
                        );
                        response.context_menu(|ui| {
                            if ui.button("Clear").clicked() {
                                palette.clear();
                                ui.close();
                            }
                            if ui.button("Copy").clicked() {
                                if let Some(text) =
                                    selected_text(ui.ctx(), output_id, &palette.output)
                                {
                                    ui.ctx().copy_text(text);
                                }
                                ui.close();
                            }
                            if ui.button("Select All").clicked() {
                                select_all(ui.ctx(), output_id, &palette.output);
                                ui.close();
                            }
                        });
                    });
                ui.horizontal(|ui| {
                    let mut mode = mode_cell.get();
                    let prompt = match mode {
                        PaletteMode::Text => TEXT_PROMPT,
                        PaletteMode::Python => PYTHON_PROMPT,
                        PaletteMode::TypeScript => "",
                    };
                    let id = ui.make_persistent_id("text-commands-input");
                    if ui.memory(|memory| memory.has_focus(id)) {
                        let keys = ui.input_mut(|input| PaletteKeys {
                            enter: input.consume_key(egui::Modifiers::NONE, Key::Enter),
                            up: input.consume_key(egui::Modifiers::NONE, Key::ArrowUp),
                            down: input.consume_key(egui::Modifiers::NONE, Key::ArrowDown),
                            tab: input.consume_key(egui::Modifiers::NONE, Key::Tab),
                            back_tab: input.consume_key(egui::Modifiers::COMMAND, Key::Tab),
                        });
                        if keys.tab || keys.back_tab {
                            palette.complete(&processor, mode, keys.back_tab);
                        }
                        if keys.up {
                            palette.history_up();
                        }
                        if keys.down {
                            palette.history_down();
                        }
                        if keys.enter {
                            palette.enter(&processor, mode);
                        }
                    }
                    let buttons = 3.0 * (ui.spacing().interact_size.x + 8.0);
                    ui.add(
                        TextEdit::singleline(&mut palette.input)
                            .id(id)
                            .font(egui::TextStyle::Monospace)
                            .hint_text(prompt)
                            .desired_width((ui.available_width() - buttons).max(40.0)),
                    );
                    ui.radio_value(&mut mode, PaletteMode::Text, "Txt");
                    ui.radio_value(&mut mode, PaletteMode::Python, "Py");
                    ui.radio_value(&mut mode, PaletteMode::TypeScript, "Js");
                    if mode != mode_cell.get() {
                        mode_cell.set(mode);
                    }
                });
            });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_textcmd::{CommandResult, CommandSpec, Origin, Parameters};
    use std::cell::Cell;

    fn palette() -> (Rc<TextCommandProcessor>, TextPalette) {
        let processor = TextCommandProcessor::new();
        processor.register_area("Demo", false, "A demo area");
        processor.register(
            CommandSpec::new("Demo", "Echo", "echoes"),
            Rc::new(|p: &Parameters| CommandResult::ok(p.all().join(","))),
        );
        processor.register(
            CommandSpec::new("Demo", "Wipe", "clears the window"),
            Rc::new(|_: &Parameters| CommandResult::ok(CLEAR_RESULT)),
        );
        let mode = Cell::new(PaletteMode::Text);
        let palette = TextPalette::new(&processor, &mode, None);
        (processor, palette)
    }

    #[test]
    fn enter_queues_lines_and_events_append_results() {
        let (processor, mut palette) = palette();
        palette.input = "Demo.Echo a b".to_owned();
        palette.enter(&processor, PaletteMode::Text);
        assert_eq!(palette.input, "");
        assert_eq!(palette.output, "");
        let queued = palette.take_queued();
        assert_eq!(queued, [("Demo.Echo a b".to_owned(), PaletteMode::Text)]);
        processor.execute(&queued[0].0, Origin::Palette);
        palette.input = "typing".to_owned();
        palette.apply_incoming();
        assert_eq!(palette.input, "");
        assert_eq!(palette.output, "Demo.Echo a b\na,b");

        processor.execute("Demo.Wipe", Origin::Palette);
        palette.apply_incoming();
        assert_eq!(palette.output, "");
    }

    #[test]
    fn question_mark_and_cls_are_handled_at_once() {
        let (processor, mut palette) = palette();
        palette.input = "?".to_owned();
        palette.enter(&processor, PaletteMode::Text);
        let help = processor.basic_help(true).replace("\r\n", "\n");
        assert_eq!(palette.output, format!("?\n{help}"));
        assert!(palette.take_queued().is_empty());
        palette.input = "CLS".to_owned();
        palette.enter(&processor, PaletteMode::Text);
        assert_eq!(palette.output, "");
        // An empty line is queued (it closes a Python block) and appends an empty paragraph.
        palette.append("x");
        palette.enter(&processor, PaletteMode::Python);
        assert_eq!(palette.output, "x\n");
        assert_eq!(
            palette.take_queued(),
            [(String::new(), PaletteMode::Python)]
        );
        assert_eq!(palette.history(), ["?", "CLS"]);
    }

    #[test]
    fn history_moves_and_deduplicates() {
        let (processor, mut palette) = palette();
        for line in ["a", "b", "a"] {
            palette.input = line.to_owned();
            palette.enter(&processor, PaletteMode::Text);
        }
        assert_eq!(palette.history(), ["b", "a"]);
        palette.history_up();
        assert_eq!(palette.input, "a");
        palette.history_up();
        assert_eq!(palette.input, "b");
        palette.history_up();
        assert_eq!(palette.input, "a");
        palette.history_down();
        assert_eq!(palette.input, "a");
        palette.history_index = Some(0);
        palette.history_down();
        assert_eq!(palette.input, "a");
    }

    #[test]
    fn tab_cycles_completions_from_the_typed_text() {
        let (processor, mut palette) = palette();
        palette.input = "Demo.".to_owned();
        palette.complete(&processor, PaletteMode::Text, false);
        assert_eq!(palette.input, "Demo.Echo");
        palette.complete(&processor, PaletteMode::Text, false);
        assert_eq!(palette.input, "Demo.Wipe");
        palette.complete(&processor, PaletteMode::Text, true);
        assert_eq!(palette.input, "Demo.Echo");
        palette.complete(&processor, PaletteMode::Text, true);
        assert_eq!(palette.input, "Demo.Echo");
        // Python mode falls back to text completion.
        palette.tab_index = None;
        palette.input = "Dem".to_owned();
        palette.complete(&processor, PaletteMode::Python, false);
        assert_eq!(palette.input, "Demo.");
    }

    #[test]
    fn the_mode_is_stored_and_restored() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join(STATE_FILE);
        let processor = TextCommandProcessor::new();
        let mode = Cell::new(PaletteMode::Text);
        let mut first = TextPalette::new(&processor, &mode, Some(file.clone()));
        first.store_mode(PaletteMode::Python);
        let restored = Cell::new(PaletteMode::Text);
        let _second = TextPalette::new(&processor, &restored, Some(file.clone()));
        assert_eq!(restored.get(), PaletteMode::Python);
        first.store_mode(PaletteMode::TypeScript);
        let _third = TextPalette::new(&processor, &restored, Some(file));
        assert_eq!(restored.get(), PaletteMode::TypeScript);
        assert_eq!(mode_number(restored.get()), 3);
        std::fs::write(dir.path().join(STATE_FILE), r#"{"scriptType":2}"#).unwrap();
        assert_eq!(
            read_mode(&dir.path().join(STATE_FILE)),
            Some(PaletteMode::TypeScript)
        );
        first.input = "CLS".into();
        first.enter(&processor, PaletteMode::TypeScript);
        assert_eq!(
            first.take_queued(),
            [("CLS".into(), PaletteMode::TypeScript)]
        );
    }
}

//! Keyboard shortcuts and edit-command routing (ui-commands-file-io.md §5).
//!
//! A key is a `KeyCodes` value combined (OR) with `KeyboardModifiers` bits. Shortcut text uses
//! the key-sequence syntax `Ctrl+Shift+S`, `Alt+Ctrl+c`, `Ctrl+bracketright`; modifier and key
//! names are read case-insensitively, a single character names its key (letters by their
//! upper-case code).
//!
//! Registration: key 0 registers nothing; the combination Ctrl+Shift+Tab is stored as
//! Ctrl+Shift+Backtab; a (command, argument) pair first leaves every key it was bound to, so
//! a pair holds one key; then it is appended to the key's list (once). Delete and Backspace
//! always carry the same commands.
//!
//! Dispatch: nothing happens while shortcuts are disabled or for an auto-repeated key. An
//! unbound Enter (or keypad Return) is tried as Return. The bound commands are walked in list
//! order and the last one available in the current context wins, with its argument. It runs
//! at once when no command is active; with a command active it runs only when that command
//! is interactive and the winner is a different command (or re-running the same command is
//! allowed); otherwise the key is consumed.

use std::collections::BTreeMap;

use serde_json::{Value, json};

use crate::error::{AppError, AppResult, api};

/// `ShiftKeyboardModifier`.
pub const SHIFT: u32 = 0x0200_0000;
/// `CtrlKeyboardModifier`.
pub const CTRL: u32 = 0x0400_0000;
/// `AltKeyboardModifier`.
pub const ALT: u32 = 0x0800_0000;
/// `MetaKeyboardModifier`.
pub const META: u32 = 0x1000_0000;
/// The keypad modifier carried by keypad keys.
pub const KEYPAD: u32 = 0x2000_0000;
/// The modifier bits.
pub const MODIFIER_MASK: u32 = SHIFT | CTRL | ALT | META | KEYPAD;

/// `EscapeKeyCode`.
pub const KEY_ESCAPE: u32 = 0x0100_0000;
/// `TabKeyCode`.
pub const KEY_TAB: u32 = 0x0100_0001;
/// `BacktabKeyCode`.
pub const KEY_BACKTAB: u32 = 0x0100_0002;
/// `BackspaceKeyCode`.
pub const KEY_BACKSPACE: u32 = 0x0100_0003;
/// `ReturnKeyCode`.
pub const KEY_RETURN: u32 = 0x0100_0004;
/// `EnterKeyCode`.
pub const KEY_ENTER: u32 = 0x0100_0005;
/// `DeleteKeyCode`.
pub const KEY_DELETE: u32 = 0x0100_0007;

/// The named keys of the key-sequence syntax (lower-case) and their codes.
const NAMED_KEYS: &[(&str, u32)] = &[
    ("esc", KEY_ESCAPE),
    ("escape", KEY_ESCAPE),
    ("tab", KEY_TAB),
    ("backtab", KEY_BACKTAB),
    ("backspace", KEY_BACKSPACE),
    ("return", KEY_RETURN),
    ("enter", KEY_ENTER),
    ("ins", 0x0100_0006),
    ("insert", 0x0100_0006),
    ("del", KEY_DELETE),
    ("delete", KEY_DELETE),
    ("pause", 0x0100_0008),
    ("print", 0x0100_0009),
    ("sysreq", 0x0100_000a),
    ("clear", 0x0100_000b),
    ("home", 0x0100_0010),
    ("end", 0x0100_0011),
    ("left", 0x0100_0012),
    ("up", 0x0100_0013),
    ("right", 0x0100_0014),
    ("down", 0x0100_0015),
    ("pgup", 0x0100_0016),
    ("pageup", 0x0100_0016),
    ("pgdown", 0x0100_0017),
    ("pagedown", 0x0100_0017),
    ("menu", 0x0100_0055),
    ("space", 0x20),
    ("asterisk", 0x2a),
    ("plus", 0x2b),
    ("comma", 0x2c),
    ("minus", 0x2d),
    ("period", 0x2e),
    ("slash", 0x2f),
    ("colon", 0x3a),
    ("semicolon", 0x3b),
    ("less", 0x3c),
    ("equal", 0x3d),
    ("greater", 0x3e),
    ("question", 0x3f),
    ("bracketleft", 0x5b),
    ("backslash", 0x5c),
    ("bracketright", 0x5d),
    ("asciicircum", 0x5e),
    ("underscore", 0x5f),
    ("quoteleft", 0x60),
    ("braceleft", 0x7b),
    ("bar", 0x7c),
    ("braceright", 0x7d),
    ("asciitilde", 0x7e),
];

/// Parses key-sequence text into a key value; `None` for text that names no key.
#[must_use]
pub fn parse_key_sequence(text: &str) -> Option<u32> {
    let text = text.trim();
    if text.is_empty() {
        return None;
    }
    // A trailing "+" names the plus key ("Ctrl++").
    let (mods_text, key_text) = if let Some(head) = text.strip_suffix("++") {
        (head, "+")
    } else if text == "+" {
        ("", "+")
    } else {
        match text.rfind('+') {
            Some(at) => (&text[..at], &text[at + 1..]),
            None => ("", text),
        }
    };
    let mut value = 0;
    for m in mods_text.split('+').filter(|m| !m.is_empty()) {
        value |= match m.trim().to_ascii_lowercase().as_str() {
            "ctrl" | "control" => CTRL,
            "shift" => SHIFT,
            "alt" => ALT,
            "meta" => META,
            "num" | "keypad" => KEYPAD,
            _ => return None,
        };
    }
    let lower = key_text.trim().to_ascii_lowercase();
    let key = if let Some((_, code)) = NAMED_KEYS.iter().find(|(n, _)| *n == lower) {
        *code
    } else if let Some(n) = lower.strip_prefix('f').and_then(|d| d.parse::<u32>().ok()) {
        if (1..=35).contains(&n) {
            0x0100_0030 + n - 1
        } else {
            return None;
        }
    } else {
        let mut chars = lower.chars();
        match (chars.next(), chars.next()) {
            (Some(c), None) if c.is_ascii() && !c.is_ascii_control() => {
                u32::from(c.to_ascii_uppercase())
            }
            _ => return None,
        }
    };
    Some(value | key)
}

/// The key-sequence text of a key value (`Ctrl+Shift+S`).
#[must_use]
pub fn key_sequence_text(value: u32) -> String {
    let mut out = String::new();
    for (bit, name) in [
        (CTRL, "Ctrl"),
        (ALT, "Alt"),
        (SHIFT, "Shift"),
        (META, "Meta"),
        (KEYPAD, "Num"),
    ] {
        if value & bit != 0 {
            out.push_str(name);
            out.push('+');
        }
    }
    let key = value & !MODIFIER_MASK;
    let name = match key {
        KEY_ESCAPE => "Esc".to_owned(),
        KEY_TAB => "Tab".to_owned(),
        KEY_BACKTAB => "Backtab".to_owned(),
        KEY_BACKSPACE => "Backspace".to_owned(),
        KEY_RETURN => "Return".to_owned(),
        KEY_ENTER => "Enter".to_owned(),
        KEY_DELETE => "Del".to_owned(),
        0x20 => "Space".to_owned(),
        k if (0x0100_0030..=0x0100_0052).contains(&k) => format!("F{}", k - 0x0100_0030 + 1),
        k if k < 0x7f => char::from_u32(k).map_or_else(String::new, |c| c.to_string()),
        k => NAMED_KEYS
            .iter()
            .find(|(_, c)| *c == k)
            .map_or_else(|| format!("{k:#x}"), |(n, _)| (*n).to_owned()),
    };
    out.push_str(&name);
    out
}

/// The stored text of a key value: all lower case, the modifiers first in the order shift,
/// ctrl, alt, meta, keypad, special keys as lower-case words (`escape`, `return`, `delete`,
/// `space`, `backtab`) and punctuation as the character itself (`ctrl+,`, `shift+/`).
#[must_use]
pub fn stored_key_text(value: u32) -> String {
    let mut out = String::new();
    for (bit, name) in [
        (SHIFT, "shift"),
        (CTRL, "ctrl"),
        (ALT, "alt"),
        (META, "meta"),
        (KEYPAD, "num"),
    ] {
        if value & bit != 0 {
            out.push_str(name);
            out.push('+');
        }
    }
    let key = value & !MODIFIER_MASK;
    let name = match key {
        KEY_ESCAPE => "escape".to_owned(),
        KEY_DELETE => "delete".to_owned(),
        0x20 => "space".to_owned(),
        k if (0x0100_0030..=0x0100_0052).contains(&k) => format!("f{}", k - 0x0100_0030 + 1),
        k if k < 0x7f => {
            char::from_u32(k).map_or_else(String::new, |c| c.to_ascii_lowercase().to_string())
        }
        k => NAMED_KEYS
            .iter()
            .find(|(_, c)| *c == k)
            .map_or_else(|| format!("{k:#x}"), |(n, _)| (*n).to_owned()),
    };
    out.push_str(&name);
    out
}

/// One bound command: id and argument.
pub type Binding = (String, String);

/// The shortcut table.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct HotKeys {
    keys: BTreeMap<u32, Vec<Binding>>,
    /// The default key of each binding registered as a default.
    default_keys: BTreeMap<Binding, u32>,
    /// Shortcuts are ignored while disabled.
    pub disabled: bool,
    /// A shortcut may re-run the command already running.
    pub allow_same_command: bool,
}

/// What a key press did.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum KeyOutcome {
    /// No command is bound or available.
    Unhandled,
    /// The key was taken but nothing runs.
    Consumed,
    /// This command runs with this argument.
    Run(String, String),
}

impl HotKeys {
    /// An empty table.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    fn unregister_everywhere(&mut self, binding: &Binding) {
        for list in self.keys.values_mut() {
            list.retain(|b| b != binding);
        }
        self.keys.retain(|_, l| !l.is_empty());
    }

    fn append(&mut self, key: u32, binding: &Binding) {
        let list = self.keys.entry(key).or_default();
        if !list.contains(binding) {
            list.push(binding.clone());
        }
    }

    /// Binds a command (with its argument) to a key.
    pub fn register(&mut self, key: u32, command_id: &str, argument: &str) {
        if key == 0 {
            return;
        }
        let key = if key == CTRL | SHIFT | KEY_TAB {
            CTRL | SHIFT | KEY_BACKTAB
        } else {
            key
        };
        let binding = (command_id.to_owned(), argument.to_owned());
        self.unregister_everywhere(&binding);
        self.append(key, &binding);
        let mods = key & MODIFIER_MASK;
        match key & !MODIFIER_MASK {
            KEY_DELETE => self.append(mods | KEY_BACKSPACE, &binding),
            KEY_BACKSPACE => self.append(mods | KEY_DELETE, &binding),
            _ => {}
        }
    }

    /// Removes a command's binding.
    pub fn unregister(&mut self, command_id: &str, argument: &str) {
        self.unregister_everywhere(&(command_id.to_owned(), argument.to_owned()));
    }

    /// The commands bound to a key, in list order.
    #[must_use]
    pub fn bindings(&self, key: u32) -> &[Binding] {
        self.keys.get(&key).map_or(&[], Vec::as_slice)
    }

    /// The key of a command, when it has one (Delete before its Backspace twin).
    #[must_use]
    pub fn key_of(&self, command_id: &str, argument: &str) -> Option<u32> {
        let mut keys = self
            .keys
            .iter()
            .filter(|(_, l)| l.iter().any(|(c, a)| c == command_id && a == argument))
            .map(|(k, _)| *k);
        let first = keys.next()?;
        Some(if first & !MODIFIER_MASK == KEY_BACKSPACE {
            keys.find(|k| k & !MODIFIER_MASK == KEY_DELETE)
                .unwrap_or(first)
        } else {
            first
        })
    }

    /// Every key and its commands.
    pub fn iter(&self) -> impl Iterator<Item = (u32, &[Binding])> {
        self.keys.iter().map(|(k, l)| (*k, l.as_slice()))
    }

    /// Handles a key press. `available` tells whether a command can run in the current
    /// context; `active` is the running command (`None` when idle) and whether it is
    /// interactive.
    #[must_use]
    pub fn key_press(
        &self,
        key: u32,
        auto_repeat: bool,
        available: &dyn Fn(&str) -> bool,
        active: Option<(&str, bool)>,
    ) -> KeyOutcome {
        if self.disabled || auto_repeat {
            return KeyOutcome::Unhandled;
        }
        let mut list = self.bindings(key);
        if list.is_empty() {
            let mods = key & (MODIFIER_MASK & !KEYPAD);
            let base = key & !MODIFIER_MASK;
            if base == KEY_ENTER || (base == KEY_RETURN && key & KEYPAD != 0) {
                list = self.bindings(mods | KEY_RETURN);
            }
        }
        let Some((cmd, arg)) = list.iter().rev().find(|(c, _)| available(c)) else {
            return KeyOutcome::Unhandled;
        };
        match active {
            None => KeyOutcome::Run(cmd.clone(), arg.clone()),
            Some((running, interactive)) => {
                if interactive && (running != cmd || self.allow_same_command) {
                    KeyOutcome::Run(cmd.clone(), arg.clone())
                } else {
                    KeyOutcome::Consumed
                }
            }
        }
    }

    /// Reads the stored hotkey layout: a `hotkeys` array whose first element may carry
    /// `file_version`; each later element carries `hotkey_sequence` and `commands`
    /// (`command_id`, and `command_argument` from version 2 on). Elements without both are
    /// skipped. Every binding read replaces the command's current key.
    ///
    /// # Errors
    /// Code 3 when the text is not JSON or has no `hotkeys` array.
    pub fn read_stored(&mut self, text: &str) -> AppResult<usize> {
        api(|| {
            let v: Value = serde_json::from_str(text)
                .map_err(|e| AppError::bad_call(format!("the hotkey file is not JSON: {e}")))?;
            let list = v
                .get("hotkeys")
                .and_then(Value::as_array)
                .ok_or_else(|| AppError::bad_call("the hotkey file has no hotkeys"))?;
            let version = list
                .first()
                .and_then(|f| f.get("file_version"))
                .map_or(0, |fv| {
                    let text = match fv {
                        Value::String(s) => s.clone(),
                        other => other.to_string(),
                    };
                    text.trim().parse::<i64>().unwrap_or(0)
                });
            let mut read = 0;
            for entry in list.iter().skip(1) {
                let (Some(seq), Some(cmds)) = (
                    entry.get("hotkey_sequence").and_then(Value::as_str),
                    entry.get("commands").and_then(Value::as_array),
                ) else {
                    continue;
                };
                let Some(key) = parse_key_sequence(seq) else {
                    continue;
                };
                for c in cmds {
                    let Some(id) = c.get("command_id").and_then(Value::as_str) else {
                        continue;
                    };
                    let arg = if version > 1 {
                        c.get("command_argument")
                            .and_then(Value::as_str)
                            .unwrap_or("")
                    } else {
                        ""
                    };
                    self.register(key, id, arg);
                    read += 1;
                }
            }
            Ok(read)
        })
    }

    /// Writes the stored hotkey layout read by [`HotKeys::read_stored`] (version 2).
    #[must_use]
    pub fn write_stored(&self) -> String {
        let mut list = vec![json!({ "file_version": "2" })];
        for (key, bindings) in &self.keys {
            // The Backspace twin of a Delete binding is implied.
            if key & !MODIFIER_MASK == KEY_BACKSPACE
                && self.keys.get(&((key & MODIFIER_MASK) | KEY_DELETE)) == Some(bindings)
            {
                continue;
            }
            let commands: Vec<Value> = bindings
                .iter()
                .map(|b| {
                    json!({
                        "command_id": b.0,
                        "command_argument": b.1,
                        "isDefault": self.default_keys.get(b) == Some(key),
                    })
                })
                .collect();
            list.push(json!({
                "hotkey_sequence": stored_key_text(*key),
                "commands": commands,
            }));
        }
        json!({ "hotkeys": list }).to_string()
    }
}

/// One row of the default shortcut and edit-command table.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DefaultBinding {
    /// The command id.
    pub command_id: String,
    /// The default key text ("" for none).
    pub key: String,
    /// The edit commands, in preference order.
    pub edit_ids: Vec<String>,
    /// The module that declares it.
    pub module: String,
}

/// The bundled default table.
pub const DEFAULT_HOTKEYS: &str = include_str!("../data/hotkeys.txt");

/// Parses the default table (`command|key|edit;ids|module` per line).
#[must_use]
pub fn default_bindings() -> Vec<DefaultBinding> {
    DEFAULT_HOTKEYS
        .lines()
        .filter_map(|line| {
            let mut f = line.split('|');
            let command_id = f.next()?.to_owned();
            let key = f.next()?.to_owned();
            let edit_ids = f
                .next()?
                .split(';')
                .filter(|s| !s.is_empty())
                .map(str::to_owned)
                .collect();
            let module = f.next()?.to_owned();
            Some(DefaultBinding {
                command_id,
                key,
                edit_ids,
                module,
            })
        })
        .collect()
}

/// The default shortcuts the application binds in code rather than in the table: Undo and
/// Redo (bound when their definitions are made), the six visual styles on Ctrl+4 to Ctrl+9
/// (the argument is the `VisualStyles` member name, in enum order), Preferences and New
/// Design. They are ordinary default bindings once registered.
pub const CODE_DEFAULTS: [(&str, &str, &str); 10] = [
    ("UndoCommand", "", "ctrl+z"),
    ("RedoCommand", "", "ctrl+y"),
    ("ViewVisualStyleCommand", "ShadedVisualStyle", "ctrl+4"),
    (
        "ViewVisualStyleCommand",
        "ShadedWithHiddenEdgesVisualStyle",
        "ctrl+5",
    ),
    (
        "ViewVisualStyleCommand",
        "ShadedWithVisibleEdgesOnlyVisualStyle",
        "ctrl+6",
    ),
    ("ViewVisualStyleCommand", "WireframeVisualStyle", "ctrl+7"),
    (
        "ViewVisualStyleCommand",
        "WireframeWithHiddenEdgesVisualStyle",
        "ctrl+8",
    ),
    (
        "ViewVisualStyleCommand",
        "WireframeWithVisibleEdgesOnlyVisualStyle",
        "ctrl+9",
    ),
    ("PreferencesCommand", "", "ctrl+,"),
    ("NewDocumentCommand", "", "shift+ctrl+n"),
];

/// The order in which modules register their default shortcuts at start-up: the generic
/// application modules, then the design modules, then the drawing module. Within a module
/// the table order is kept.
pub const MODULE_ORDER: [&str; 8] = [
    "Neutron/Commands",
    "Neutron/Components",
    "Fusion/FusionSheetMetalUI",
    "Fusion/FusionSurfaceUI",
    "Fusion/FusionUI",
    "Fusion/PlasticFeaturesUI",
    "Fusion/TSplineUI",
    "FusionDoc/FusionDocUI",
];

impl HotKeys {
    /// Registers a default binding: skipped when the command already has a key (the first
    /// module to bind a command wins).
    pub fn register_default(&mut self, key: u32, command_id: &str, argument: &str) {
        if self.key_of(command_id, argument).is_none() {
            self.register(key, command_id, argument);
            if let Some(k) = self.key_of(command_id, argument) {
                self.default_keys
                    .insert((command_id.to_owned(), argument.to_owned()), k);
            }
        }
    }

    /// Whether a command holds its default key.
    #[must_use]
    pub fn is_default(&self, command_id: &str, argument: &str) -> bool {
        let b = (command_id.to_owned(), argument.to_owned());
        self.default_keys
            .get(&b)
            .is_some_and(|k| self.key_of(command_id, argument) == Some(*k))
    }

    /// The default shortcut table, registered module by module in start-up order, then the
    /// [`CODE_DEFAULTS`].
    #[must_use]
    pub fn defaults() -> Self {
        let table = default_bindings();
        let mut h = Self::new();
        for module in MODULE_ORDER {
            for b in table
                .iter()
                .filter(|b| b.module == module && !b.key.is_empty())
            {
                if let Some(key) = parse_key_sequence(&b.key) {
                    h.register_default(key, &b.command_id, "");
                }
            }
        }
        for (command, argument, key) in CODE_DEFAULTS {
            if let Some(key) = parse_key_sequence(key) {
                h.register_default(key, command, argument);
            }
        }
        h
    }
}

/// The edit command for a timeline item created by `command_id`: the first of the
/// creating command's edit ids that `applicable` accepts (for example the direct-modeling
/// variant in a direct design).
#[must_use]
pub fn edit_command_for(
    table: &[DefaultBinding],
    command_id: &str,
    applicable: &dyn Fn(&str) -> bool,
) -> Option<String> {
    table
        .iter()
        .filter(|b| b.command_id == command_id)
        .flat_map(|b| b.edit_ids.iter())
        .find(|e| applicable(e))
        .cloned()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn key_sequence_syntax() {
        assert_eq!(
            parse_key_sequence("Ctrl+Shift+S"),
            Some(CTRL | SHIFT | 0x53)
        );
        assert_eq!(parse_key_sequence("Alt+Ctrl+c"), Some(ALT | CTRL | 0x43));
        assert_eq!(parse_key_sequence("ctrl+w"), Some(CTRL | 0x57));
        assert_eq!(parse_key_sequence("Ctrl+bracketright"), Some(CTRL | 0x5d));
        assert_eq!(parse_key_sequence("Delete"), Some(KEY_DELETE));
        assert_eq!(parse_key_sequence("Escape"), Some(KEY_ESCAPE));
        assert_eq!(parse_key_sequence("F6"), Some(0x0100_0035));
        assert_eq!(parse_key_sequence("1"), Some(0x31));
        assert_eq!(parse_key_sequence("Ctrl++"), Some(CTRL | 0x2b));
        assert_eq!(parse_key_sequence(""), None);
        assert_eq!(parse_key_sequence("Hyper+x"), None);
        assert_eq!(parse_key_sequence("Ctrl+nosuchkey"), None);
        for text in [
            "Ctrl+Shift+S",
            "Alt+Ctrl+V",
            "F6",
            "Del",
            "Ctrl+bracketleft",
            "Shift+J",
        ] {
            let k = parse_key_sequence(text).unwrap();
            assert_eq!(parse_key_sequence(&key_sequence_text(k)), Some(k), "{text}");
        }
    }

    #[test]
    fn registration_rules() {
        let mut h = HotKeys::new();
        h.register(0, "Nothing", "");
        assert_eq!(h.iter().count(), 0);
        let e = parse_key_sequence("e").unwrap();
        let f = parse_key_sequence("f").unwrap();
        h.register(e, "A", "");
        h.register(e, "B", "");
        h.register(e, "A", "");
        assert_eq!(
            h.bindings(e),
            [
                ("B".to_owned(), String::new()),
                ("A".to_owned(), String::new())
            ]
        );
        h.register(f, "A", "");
        assert_eq!(h.bindings(e), [("B".to_owned(), String::new())]);
        assert_eq!(h.key_of("A", ""), Some(f));
        // The same command with another argument is a different pair.
        h.register(e, "A", "arg");
        assert_eq!(h.bindings(e).len(), 2);
        h.register(KEY_DELETE, "Del", "");
        assert_eq!(
            h.bindings(KEY_BACKSPACE),
            [("Del".to_owned(), String::new())]
        );
        h.register(CTRL | KEY_BACKSPACE, "Back", "");
        assert_eq!(
            h.bindings(CTRL | KEY_DELETE),
            [("Back".to_owned(), String::new())]
        );
        assert_eq!(h.key_of("Del", ""), Some(KEY_DELETE));
        h.register(CTRL | SHIFT | KEY_TAB, "T", "");
        assert_eq!(h.bindings(CTRL | SHIFT | KEY_BACKTAB).len(), 1);
        assert!(h.bindings(CTRL | SHIFT | KEY_TAB).is_empty());
        h.unregister("T", "");
        assert!(h.bindings(CTRL | SHIFT | KEY_BACKTAB).is_empty());
    }

    #[test]
    fn dispatch_rules() {
        let mut h = HotKeys::new();
        h.register(KEY_DELETE, "DeleteCommand", "");
        h.register(KEY_DELETE, "FusionDeleteCommand", "");
        h.register(KEY_RETURN, "CommitCommand", "");
        let all = |_: &str| true;
        let generic_only = |c: &str| c == "DeleteCommand";
        let none = |_: &str| false;
        assert_eq!(
            h.key_press(KEY_DELETE, false, &all, None),
            KeyOutcome::Run("FusionDeleteCommand".into(), String::new())
        );
        assert_eq!(
            h.key_press(KEY_DELETE, false, &generic_only, None),
            KeyOutcome::Run("DeleteCommand".into(), String::new())
        );
        assert_eq!(
            h.key_press(KEY_DELETE, false, &none, None),
            KeyOutcome::Unhandled
        );
        assert_eq!(
            h.key_press(KEY_DELETE, true, &all, None),
            KeyOutcome::Unhandled
        );
        assert_eq!(
            h.key_press(KEY_ENTER, false, &all, None),
            KeyOutcome::Run("CommitCommand".into(), String::new())
        );
        assert_eq!(
            h.key_press(KEYPAD | KEY_RETURN, false, &all, None),
            KeyOutcome::Run("CommitCommand".into(), String::new())
        );
        assert_eq!(
            h.key_press(KEY_DELETE, false, &all, Some(("Other", true))),
            KeyOutcome::Run("FusionDeleteCommand".into(), String::new())
        );
        assert_eq!(
            h.key_press(KEY_DELETE, false, &all, Some(("FusionDeleteCommand", true))),
            KeyOutcome::Consumed
        );
        assert_eq!(
            h.key_press(KEY_DELETE, false, &all, Some(("Other", false))),
            KeyOutcome::Consumed
        );
        h.allow_same_command = true;
        assert_eq!(
            h.key_press(KEY_DELETE, false, &all, Some(("FusionDeleteCommand", true))),
            KeyOutcome::Run("FusionDeleteCommand".into(), String::new())
        );
        h.disabled = true;
        assert_eq!(
            h.key_press(KEY_DELETE, false, &all, None),
            KeyOutcome::Unhandled
        );
    }

    #[test]
    fn stored_file_round_trip_and_versions() {
        let mut h = HotKeys::new();
        h.register(parse_key_sequence("Ctrl+S").unwrap(), "Save", "");
        h.register(KEY_DELETE, "Del", "x");
        let text = h.write_stored();
        let mut back = HotKeys::new();
        assert_eq!(back.read_stored(&text).unwrap(), 2);
        assert_eq!(back, h);
        // Version 1 ignores the argument; elements missing fields are skipped.
        let v1 = r#"{"hotkeys":[{"file_version":1},{"hotkey_sequence":"e","commands":[{"command_id":"Ex","command_argument":"zz"}]},{"commands":[]}]}"#;
        let mut h1 = HotKeys::new();
        assert_eq!(h1.read_stored(v1).unwrap(), 1);
        assert_eq!(h1.bindings(0x45), [("Ex".to_owned(), String::new())]);
        // No version at all: version 0.
        let v0 = r#"{"hotkeys":[{},{"hotkey_sequence":"q","commands":[{"command_id":"Q","command_argument":"a"}]}]}"#;
        let mut h0 = HotKeys::new();
        h0.read_stored(v0).unwrap();
        assert_eq!(h0.bindings(0x51), [("Q".to_owned(), String::new())]);
        assert!(HotKeys::new().read_stored("nope").is_err());
        assert!(HotKeys::new().read_stored("{}").is_err());
    }

    #[test]
    fn default_registration_order() {
        let h = HotKeys::defaults();
        let names =
            |key: u32| -> Vec<String> { h.bindings(key).iter().map(|(c, _)| c.clone()).collect() };
        // Generic first, design next, drawing last: the drawing command wins when it is
        // available, then the design one.
        assert_eq!(
            names(KEY_DELETE),
            [
                "DeleteCommand",
                "FusionDeleteCommand",
                "FusionDrawingEraseCmd"
            ]
        );
        assert_eq!(names(KEY_BACKSPACE), names(KEY_DELETE));
        // The paste command keeps the key of the first module that bound it.
        assert_eq!(names(CTRL | 0x56), ["PasteCommand"]);
        assert_eq!(names(CTRL | 0x53), ["PLM360SaveCommand"]);
        // A shared show/hide key carries both commands.
        assert_eq!(names(ALT | CTRL | 0x43).len(), 2);
        let design = |c: &str| c != "FusionDrawingEraseCmd";
        assert_eq!(
            h.key_press(KEY_DELETE, false, &design, None),
            KeyOutcome::Run("FusionDeleteCommand".into(), String::new())
        );
        let mut user = h.clone();
        // A user binding goes through the plain registration and always wins.
        user.register(KEY_DELETE, "PasteCommand", "");
        assert!(user.bindings(CTRL | 0x56).is_empty());
        user.register_default(CTRL | 0x56, "PasteCommand", "");
        assert!(user.bindings(CTRL | 0x56).is_empty());
    }

    #[test]
    fn default_table_and_edit_routing() {
        let table = default_bindings();
        assert_eq!(table.len(), 178);
        assert_eq!(table.iter().filter(|b| !b.key.is_empty()).count(), 61);
        assert_eq!(table.iter().filter(|b| !b.edit_ids.is_empty()).count(), 121);
        for b in table.iter().filter(|b| !b.key.is_empty()) {
            assert!(parse_key_sequence(&b.key).is_some(), "{}", b.key);
        }
        let direct = |e: &str| e.contains("Dc");
        let parametric = |e: &str| !e.contains("Dc");
        assert_eq!(
            edit_command_for(&table, "FusionHoleCommand", &direct).as_deref(),
            Some("FusionDcHoleEditCommand")
        );
        assert_eq!(
            edit_command_for(&table, "FusionHoleCommand", &parametric).as_deref(),
            Some("FusionHoleEditCommand")
        );
        assert_eq!(edit_command_for(&table, "NoSuchCommand", &parametric), None);
    }

    #[test]
    fn code_defaults_and_stored_text() {
        let h = HotKeys::defaults();
        assert_eq!(h.key_of("UndoCommand", ""), Some(CTRL | u32::from(b'Z')));
        assert_eq!(h.key_of("RedoCommand", ""), Some(CTRL | u32::from(b'Y')));
        assert_eq!(h.key_of("PreferencesCommand", ""), Some(CTRL | 0x2c));
        assert_eq!(
            h.key_of("NewDocumentCommand", ""),
            Some(SHIFT | CTRL | u32::from(b'N'))
        );
        assert_eq!(
            h.bindings(CTRL | u32::from(b'6')),
            [(
                "ViewVisualStyleCommand".to_owned(),
                "ShadedWithVisibleEdgesOnlyVisualStyle".to_owned()
            )]
        );
        assert!(h.bindings(SHIFT | CTRL | u32::from(b'Z')).is_empty());
        assert_eq!(h.key_of("CancelCommand", ""), Some(KEY_ESCAPE));
        assert_eq!(stored_key_text(CTRL | u32::from(b'Z')), "ctrl+z");
        assert_eq!(
            stored_key_text(SHIFT | CTRL | u32::from(b'S')),
            "shift+ctrl+s"
        );
        assert_eq!(stored_key_text(CTRL | ALT | u32::from(b'C')), "ctrl+alt+c");
        assert_eq!(stored_key_text(SHIFT | CTRL | 0x0100_0030), "shift+ctrl+f1");
        assert_eq!(stored_key_text(CTRL | 0x2c), "ctrl+,");
        assert_eq!(stored_key_text(SHIFT | 0x2f), "shift+/");
        for k in [KEY_ESCAPE, KEY_RETURN, KEY_DELETE, 0x20, KEY_BACKTAB] {
            let t = stored_key_text(k);
            assert_eq!(t, t.to_lowercase());
            assert_eq!(parse_key_sequence(&t), Some(k));
        }
        assert_eq!(stored_key_text(KEY_ESCAPE), "escape");
        let mut h2 = h.clone();
        assert!(h2.is_default("UndoCommand", ""));
        h2.register(CTRL | u32::from(b'U'), "UndoCommand", "");
        assert!(!h2.is_default("UndoCommand", ""));
        let v: Value = serde_json::from_str(&h2.write_stored()).unwrap();
        let list = v["hotkeys"].as_array().unwrap();
        let undo = list
            .iter()
            .find(|e| e["hotkey_sequence"] == "ctrl+u")
            .unwrap();
        assert_eq!(undo["commands"][0]["isDefault"], false);
        let redo = list
            .iter()
            .find(|e| e["hotkey_sequence"] == "ctrl+y")
            .unwrap();
        assert_eq!(redo["commands"][0]["isDefault"], true);
        let mut back = HotKeys::new();
        back.read_stored(&h2.write_stored()).unwrap();
        assert_eq!(back.key_of("UndoCommand", ""), Some(CTRL | u32::from(b'U')));
        assert_eq!(back.key_of("PreferencesCommand", ""), Some(CTRL | 0x2c));
    }
}

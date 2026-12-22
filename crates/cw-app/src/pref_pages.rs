//! The Preferences pages described by data (`data/preference-pages.txt`): each page's
//! options in the product's order with their type, default, range and choices. Their
//! values live in [`Preferences::pages`](crate::preferences::Preferences) by option id and
//! are saved with the other preferences.
//!
//! File format, one item per line (`#` starts a comment line):
//! - `page <page name>` starts a page (the name as the category tree shows it; a page
//!   under a parent is written `Parent/Page`).
//! - `bool <id> <default 0|1> <label>`
//! - `int <id> <default> <min> <max> <label>`
//! - `double <id> <default> <min> <max> <step> <label>`
//! - `text <id> <default or -> <label>`
//! - `choice <id> <default value> <label>` followed by `item <value> <label>` lines.
//! - `heading <text>`: a group caption.
//!
//! In defaults and item values, `_` stands for a space.

use std::collections::BTreeMap;
use std::sync::OnceLock;

use eframe::egui::{self, Ui};
use serde_json::{Value, json};

const DATA: &str = include_str!("../data/preference-pages.txt");

/// The kind of one option.
#[derive(Clone, Debug, PartialEq)]
pub enum Kind {
    /// A check box.
    Bool(bool),
    /// A whole number in a range.
    Int(i64, i64, i64),
    /// A number in a range with a step.
    Double(f64, f64, f64, f64),
    /// A text field.
    Text(String),
    /// A list: the default value and (value, label) items.
    Choice(String, Vec<(String, String)>),
    /// A group caption.
    Heading,
}

/// One option of a page.
#[derive(Clone, Debug, PartialEq)]
pub struct Item {
    /// The option id (empty for a heading).
    pub id: String,
    /// The label shown.
    pub label: String,
    /// Its kind and default.
    pub kind: Kind,
}

impl Item {
    /// The default value as stored.
    #[must_use]
    pub fn default_value(&self) -> Value {
        match &self.kind {
            Kind::Bool(b) => json!(b),
            Kind::Int(v, _, _) => json!(v),
            Kind::Double(v, _, _, _) => json!(v),
            Kind::Text(t) | Kind::Choice(t, _) => json!(t),
            Kind::Heading => Value::Null,
        }
    }
}

/// The pages, in file order: (page name, items).
#[must_use]
pub fn pages() -> &'static [(String, Vec<Item>)] {
    static PAGES: OnceLock<Vec<(String, Vec<Item>)>> = OnceLock::new();
    PAGES.get_or_init(|| parse(DATA))
}

/// The items of the page `name`, if the data describes it.
#[must_use]
pub fn page(name: &str) -> Option<&'static [Item]> {
    pages()
        .iter()
        .find(|(n, _)| n == name)
        .map(|(_, items)| items.as_slice())
}

fn parse(text: &str) -> Vec<(String, Vec<Item>)> {
    let mut out: Vec<(String, Vec<Item>)> = Vec::new();
    for line in text.lines() {
        let line = line.trim_end();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let (word, rest) = line.split_once(' ').unwrap_or((line, ""));
        if word == "page" {
            out.push((rest.to_owned(), Vec::new()));
            continue;
        }
        let Some((_, items)) = out.last_mut() else {
            continue;
        };
        let mut f = rest.splitn(2, ' ');
        let mut next = || f.next().unwrap_or("").to_owned();
        let item = match word {
            "heading" => Some(Item {
                id: String::new(),
                label: rest.to_owned(),
                kind: Kind::Heading,
            }),
            "bool" => {
                let id = next();
                let (d, label) = split1(&next());
                Some(Item {
                    id,
                    label,
                    kind: Kind::Bool(d == "1"),
                })
            }
            "int" => {
                let id = next();
                let (nums, label) = split_n(&next(), 3);
                let n = |i: usize| nums.get(i).and_then(|s| s.parse().ok()).unwrap_or(0);
                Some(Item {
                    id,
                    label,
                    kind: Kind::Int(n(0), n(1), n(2)),
                })
            }
            "double" => {
                let id = next();
                let (nums, label) = split_n(&next(), 4);
                let n = |i: usize| nums.get(i).and_then(|s| s.parse().ok()).unwrap_or(0.0);
                Some(Item {
                    id,
                    label,
                    kind: Kind::Double(n(0), n(1), n(2), n(3)),
                })
            }
            "text" => {
                let id = next();
                let (d, label) = split1(&next());
                let d = if d == "-" { String::new() } else { d.replace('_', " ") };
                Some(Item {
                    id,
                    label,
                    kind: Kind::Text(d),
                })
            }
            "choice" => {
                let id = next();
                let (d, label) = split1(&next());
                let d = if d == "-" { String::new() } else { d.replace('_', " ") };
                Some(Item {
                    id,
                    label,
                    kind: Kind::Choice(d, Vec::new()),
                })
            }
            "item" => {
                if let Some(Item {
                    kind: Kind::Choice(_, list),
                    ..
                }) = items.last_mut()
                {
                    let (v, label) = split1(rest);
                    list.push((v.replace('_', " "), label));
                }
                None
            }
            _ => None,
        };
        if let Some(i) = item {
            items.push(i);
        }
    }
    out
}

fn split1(s: &str) -> (String, String) {
    let (a, b) = s.split_once(' ').unwrap_or((s, ""));
    (a.to_owned(), b.to_owned())
}

fn split_n(s: &str, n: usize) -> (Vec<String>, String) {
    let mut parts: Vec<&str> = s.splitn(n + 1, ' ').collect();
    let label = if parts.len() > n {
        parts.pop().unwrap_or("").to_owned()
    } else {
        String::new()
    };
    (parts.into_iter().map(str::to_owned).collect(), label)
}

/// Draws the page `items` with the stored values `values` (missing values show their
/// defaults). Returns whether anything changed.
pub fn draw(ui: &mut Ui, items: &[Item], values: &mut BTreeMap<String, Value>) -> bool {
    let mut changed = false;
    for item in items {
        if item.kind == Kind::Heading {
            ui.label(egui::RichText::new(&item.label).strong());
            ui.end_row();
            continue;
        }
        let current = values
            .get(&item.id)
            .cloned()
            .unwrap_or_else(|| item.default_value());
        ui.label(&item.label);
        let new = match &item.kind {
            Kind::Bool(_) => {
                let mut on = current.as_bool().unwrap_or(false);
                ui.checkbox(&mut on, "").changed().then(|| json!(on))
            }
            Kind::Int(_, lo, hi) => {
                let mut v = current.as_i64().unwrap_or(*lo);
                ui.add(egui::DragValue::new(&mut v).range(*lo..=*hi))
                    .changed()
                    .then(|| json!(v))
            }
            Kind::Double(_, lo, hi, step) => {
                let mut v = current.as_f64().unwrap_or(*lo);
                ui.add(
                    egui::DragValue::new(&mut v)
                        .range(*lo..=*hi)
                        .speed(if *step > 0.0 { *step } else { 0.1 }),
                )
                .changed()
                .then(|| json!(v))
            }
            Kind::Text(_) => {
                let mut t = current.as_str().unwrap_or("").to_owned();
                ui.text_edit_singleline(&mut t).changed().then(|| json!(t))
            }
            Kind::Choice(_, list) => {
                let value = current.as_str().unwrap_or("").to_owned();
                // A value matching no item shows the first item, as the product's lists do.
                let shown = list
                    .iter()
                    .find(|(v, _)| *v == value)
                    .or_else(|| list.first())
                    .map_or("", |(_, t)| t.as_str());
                let mut picked = None;
                egui::ComboBox::from_id_salt(("pref", &item.id))
                    .width(250.0)
                    .selected_text(shown)
                    .show_ui(ui, |ui| {
                        for (v, t) in list {
                            if ui.selectable_label(*v == value, t).clicked() {
                                picked = Some(json!(v));
                            }
                        }
                    });
                picked
            }
            Kind::Heading => None,
        };
        ui.end_row();
        if let Some(v) = new {
            values.insert(item.id.clone(), v);
            changed = true;
        }
    }
    changed
}

/// Resets the options of `items` to their defaults.
pub fn restore(items: &[Item], values: &mut BTreeMap<String, Value>) {
    for i in items {
        values.remove(&i.id);
    }
}
